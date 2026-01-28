#include "fuzzyPID.h"
#include "rtthread.h"
#include "bsp_lora.h"
#include <string.h>
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "stm32f1xx_hal.h"
#include "app_lora_protocol.h"
#include "app_pid_test.h"

#define DOF 6
#define LOG_BUFFER_SIZE 200  // 最多保存100条日志
#define PID_TS 0.1f
/* ================================================================
 * 【全局变量】
 * ================================================================ */

volatile float target_temperature = 25.0f; 
volatile float current_temperature = 0.0f;
volatile float pid_out = 0.0f;
volatile uint8_t motor_state = 0;

volatile uint8_t is_matlab_mode = 0;       // 默认关闭 MATLAB 模式
uint8_t rx3_buf[20];                       // 接收缓冲区

volatile float g_pid_kp = 6.0537f;
volatile float g_pid_ki = 0.1351f;
volatile float g_pid_kd = 0.0f;

static float last_error = 0.0f;
static float integral_sum = 0.0f;
static ComStats_t com_stats = {0, 0, 0, 0, 0, 0};
static float output_sum = 0;

// 日志缓冲相关
static LogEntry_t log_buffer[LOG_BUFFER_SIZE];
static uint8_t log_index = 0;

extern volatile uint8_t is_lora_enable;
extern UART_HandleTypeDef huart3;

/* ================================================================
 * 【Fuzzy PID 相关数据】
 * ================================================================ */

static int rule_base[][qf_default] = {
        {PB, PB, PM, PM, PS, ZO, ZO},
        {PB, PB, PM, PS, PS, ZO, NS},
        {PM, PM, PM, PS, ZO, NS, NS},
        {PM, PM, PS, ZO, NS, NM, NM},
        {PS, PS, ZO, NS, NS, NM, NM},
        {PS, ZO, NS, NM, NM, NM, NB},
        {ZO, ZO, NM, NM, NM, NB, NB},
        {NB, NB, NM, NM, NS, ZO, ZO},
        {NB, NB, NM, NS, NS, ZO, ZO},
        {NB, NM, NS, NS, ZO, PS, PS},
        {NM, NM, NS, ZO, PS, PM, PM},
        {NM, NS, ZO, PS, PS, PM, PB},
        {ZO, ZO, PS, PS, PM, PB, PB},
        {ZO, ZO, PS, PM, PM, PB, PB},
        {PS, NS, NB, NB, NB, NM, PS},
        {PS, NS, NB, NM, NM, NS, ZO},
        {ZO, NS, NM, NM, NS, NS, ZO},
        {ZO, NS, NS, NS, NS, NS, ZO},
        {ZO, ZO, ZO, ZO, ZO, ZO, ZO},
        {PB, PS, PS, PS, PS, PS, PB},
        {PB, PM, PM, PM, PS, PS, PB}
};

static int mf_params[4 * qf_default] = {
    -3, -3, -2, 0,
    -3, -2, -1, 0,
    -2, -1,  0, 0,
    -1,  0,  1, 0,
     0,  1,  2, 0,
     1,  2,  3, 0,
     2,  3,  3, 0
};

static float fuzzy_pid_params[DOF][pid_params_count] = {
    {0.65f,  0,     0,    0, 0, 0, 1},
    {-0.34f, 0,     0,    0, 0, 0, 1},
    {-1.1f,  0,     0,    0, 0, 0, 1},
    {-2.4f,  0,     0,    0, 0, 0, 1},
    {1.2f,   0,     0,    0, 0, 0, 1},
    {1.2f,   0.05f, 0.1f, 0, 0, 0, 1}
};

/* ================================================================
 * 【日志缓冲函数】
 * ================================================================ */

/**
 * @brief 添加日志条目
 */
void add_log(uint8_t type, uint8_t* data, uint8_t len, float value)
{
    if (log_index >= LOG_BUFFER_SIZE) {
        log_index = 0;  // 循环覆盖
    }
    
    log_buffer[log_index].type = type;
    memcpy(log_buffer[log_index].data, data, len);
    log_buffer[log_index].len = len;
    log_buffer[log_index].value = value;
    log_buffer[log_index].timestamp = rt_tick_get();
    
    log_index++;
}

/**
 * @brief 显示最近的日志
 */
void show_recent_logs(int count)
{
    if (count > LOG_BUFFER_SIZE) count = LOG_BUFFER_SIZE;
    if (count > log_index) count = log_index;
    
    if (count == 0) {
        rt_kprintf(" No logs\n\n");
        return;
    }
    
    rt_kprintf("\n");
    rt_kprintf("╔════════════════════════════════════════════════════════════════════════╗\n");
    rt_kprintf("║                     Recent Communication Logs（%d num）                             ║\n", count);
    rt_kprintf("╚════════════════════════════════════════════════════════════════════════╝\n\n");
    
    rt_kprintf("| # | type | Raw Data (HEX)                              | Value       |\n");
    rt_kprintf("|---|------|-------------------------------------------|----------|\n");
    
    // 从最旧的日志开始显示
    int start_idx = (log_index >= count) ? (log_index - count) : 0;
    
    for (int i = 0; i < count; i++) {
        int idx = (start_idx + i) % LOG_BUFFER_SIZE;
        LogEntry_t* log = &log_buffer[idx];
        
        const char* type_str = (log->type == 0) ? "RX" : (log->type == 1) ? "TX" : "ERR";
        
        rt_kprintf("| %d | %s | ", i + 1, type_str);
        
        // 打印HEX数据
        for (uint8_t j = 0; j < log->len; j++) {
            rt_kprintf("%02X ", log->data[j]);
        }
        
        // 填充空白
        int hex_count = log->len * 3;
        for (int j = hex_count; j < 42; j++) {
            rt_kprintf(" ");
        }
        
        // 打印值
        int val_int = (int)log->value;
        int val_dec = (int)((log->value - val_int) * 100);
        if (val_dec < 0) val_dec = -val_dec;
        
        rt_kprintf("| %d.%02d    |\n", val_int, val_dec);
    }
    
    rt_kprintf("|---|------|-------------------------------------------|----------|\n\n");
}

/**
 * @brief 显示日志统计
 */
void show_log_stats(void)
{
    rt_kprintf("\n");
    rt_kprintf("╔════════════════════════════════════════════════════════════════════════╗\n");
    rt_kprintf("║                      日志统计信息                                      ║\n");
    rt_kprintf("╚════════════════════════════════════════════════════════════════════════╝\n\n");
    
    uint32_t rx_count = 0, tx_count = 0, err_count = 0;
    float min_val = 999999, max_val = -999999;
    float sum_val = 0;
    
    // 统计日志
    int total_logs = (log_index >= LOG_BUFFER_SIZE) ? LOG_BUFFER_SIZE : log_index;
    
    for (int i = 0; i < total_logs; i++) {
        LogEntry_t* log = &log_buffer[i];
        
        if (log->type == 0) rx_count++;
        else if (log->type == 1) tx_count++;
        else err_count++;
        
        if (log->value < min_val) min_val = log->value;
        if (log->value > max_val) max_val = log->value;
        sum_val += log->value;
    }
    
    rt_kprintf(" 日志数量:\n");
    rt_kprintf("  总记录数:      %d\n", total_logs);
    rt_kprintf("  接收(RX):   %d\n", rx_count);
    rt_kprintf("  发送(TX):   %d\n", tx_count);
    rt_kprintf("  错误(ERR):  %d\n\n", err_count);
    
    if (total_logs > 0) {
        rt_kprintf("?? 数值统计:\n");
        int min_int = (int)min_val, min_dec = (int)((min_val - min_int) * 100);
        if (min_dec < 0) min_dec = -min_dec;
        rt_kprintf("  最小值:     %d.%02d\n", min_int, min_dec);
        
        int max_int = (int)max_val, max_dec = (int)((max_val - max_int) * 100);
        if (max_dec < 0) max_dec = -max_dec;
        rt_kprintf("  最大值:     %d.%02d\n", max_int, max_dec);
        
        float avg = sum_val / total_logs;
        int avg_int = (int)avg, avg_dec = (int)((avg - avg_int) * 100);
        if (avg_dec < 0) avg_dec = -avg_dec;
        rt_kprintf("  平均值:     %d.%02d\n\n", avg_int, avg_dec);
    }
}

/**
 * @brief 清空日志
 */
void clear_logs(void)
{
    memset(log_buffer, 0, sizeof(log_buffer));
    log_index = 0;
    rt_kprintf("? 日志已清空\n\n");
}

/* ================================================================
 * 【日志打印函数实现】
 * ================================================================ */

/**
 * @brief 打印 HEX 格式的数据
 */
void print_hex_data(const char* name, uint8_t* data, uint8_t len)
{
    rt_kprintf("%s [%d bytes]: ", name, len);
    for (uint8_t i = 0; i < len; i++) {
        rt_kprintf("%02X ", data[i]);
    }
    rt_kprintf("\n");
}

/**
 * @brief 打印接收到的帧数据（调试用）
 */
void print_rx_frame(uint8_t* rx_buf, uint8_t len, uint8_t frame_type)
{
    if (frame_type == 0xA5) {
        rt_kprintf("[RX-Control] ");
    } else if (frame_type == 0xB6) {
        rt_kprintf("[RX-Param]   ");
    } else {
        rt_kprintf("[RX-Unknown] ");
    }
    
    print_hex_data("", rx_buf, len);
}

/**
 * @brief 打印发送的帧数据（调试用）
 */
void print_tx_frame(uint8_t* tx_buf, uint8_t len)
{
    rt_kprintf("[TX-Output]  ");
    print_hex_data("", tx_buf, len);
}

/**
 * @brief 打印错误帧信息
 */
void print_error_frame(uint8_t* rx_buf, uint8_t len)
{
    rt_kprintf("[RX-ERROR]   ");
    print_hex_data("", rx_buf, len);
    rt_kprintf("         → 校验失败 (帧头或帧尾错误)\n");
}

/**
 * @brief 更新统计信息
 * 【修复】删除了变量名中间的空格
 */
void update_com_stats(float output)
{
    com_stats.total_tx++;
    
    if (com_stats.total_tx == 1) {
        com_stats.min_output = output;
        com_stats.max_output = output;
    } else {
        if (output < com_stats.min_output) {
            com_stats.min_output = output;
        }
        if (output > com_stats.max_output) {
            com_stats.max_output = output;
        }
    }
    
    output_sum += output;
    com_stats.avg_output = output_sum / com_stats.total_tx;  // ? 修复：删除空格
}

/**
 * @brief 打印通讯统计信息
 * 【修复】删除了变量名中间的空格
 */
void print_com_stats(void)
{
    rt_kprintf("\n");
    rt_kprintf("╔════════════════════════════════════════════════════════╗\n");
    rt_kprintf("║                 通讯统计信息                          ║\n");
    rt_kprintf("╚════════════════════════════════════════════════════════╝\n");
    
    rt_kprintf("?? 通讯统计:\n");
    rt_kprintf("  总接收帧数:        %d\n", com_stats.total_rx);
    rt_kprintf("  总发送帧数:      %d\n", com_stats.total_tx);
    rt_kprintf("  错误帧数:        %d\n", com_stats.error_count);
    
    if (com_stats.total_tx > 0) {
        rt_kprintf("  接收率:          %.1f%%\n", 100.0f * (com_stats.total_tx - com_stats.error_count) / com_stats.total_tx);
    }
    
    rt_kprintf("\n?? 输出数据统计:\n");
    rt_kprintf("  最小值:          %.2f\n", com_stats.min_output);     // ? 修复：删除空格
    rt_kprintf("  最大值:           %.2f\n", com_stats.max_output);   // ? 修复：删除空格
    rt_kprintf("  平均值:          %.2f\n", com_stats.avg_output);    // ? 修复：删除空格
    
    rt_kprintf("\n");
}

/**
 * @brief 重置统计信息
 */
void reset_com_stats(void)
{
    com_stats.total_rx = 0;
    com_stats.total_tx = 0;
    com_stats.error_count = 0;
    com_stats.min_output = 0;
    com_stats.max_output = 0;
    com_stats.avg_output = 0;
    output_sum = 0;
    
    rt_kprintf("? 通讯统计已重置\n");
}

/**
 * @brief 重置 PID 状态
 */
void reset_pid_state(void)
{
    integral_sum = 0.0f;
    last_error = 0.0f;
    rt_kprintf("? PID 状态已重置 (E=0, I=0)\n");
}
MSH_CMD_EXPORT(reset_pid_state, Reset PID state);

/* ================================================================
 * 【UART3 中断回调函数】 - 【完整修复版本】
 * ================================================================ */

/**
 * 【修复版】完整的 PID 串口回调函数 
 * 包含 P(比例), I(积分), D(微分) 及 积分抗饱和
 * 
 * 支持两种帧类型：
 *   - 0xA5: 控制帧 (10字节) - MATLAB发送目标值和当前值
 *   - 0xB6: 参数帧 (14字节) - MATLAB发送PID参数
 */
void PID_UART3_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t head = rx3_buf[0];

    // ============================================================
    // Case A: PID Control Command (0xA5) - 10 byte frame
    // ============================================================
    if (head == 0xA5 && rx3_buf[9] == 0x5A) 
    {
        MatlabRxFrame_t *rx_frame = (MatlabRxFrame_t*)rx3_buf;
        float target = rx_frame->target;
        float current = rx_frame->current;

        // Start complete PID calculation
        
        // 1. Calculate current error
        float error = target - current;
        
        // 2. Integral accumulation
        integral_sum += error * PID_TS;

        // 3. Anti-windup
        if (integral_sum > 8000.0f) integral_sum = 8000.0f;
        else if (integral_sum < -8000.0f) integral_sum = -8000.0f;

        // 4. Calculate P, I, D outputs separately
        float p_out = g_pid_kp * error;
        float i_out = g_pid_ki * integral_sum;
        float d_out = g_pid_kd * (error - last_error) / PID_TS;

        // 5. Merge total output
        float total_out = p_out + i_out + d_out;

        // 6. Store error for next derivative
        last_error = error;
        
        // --------------------------------------------------------
        // Output limit
        // --------------------------------------------------------

        if (total_out > 1000.0f) total_out = 1000.0f;
        else if (total_out < 0.0f) total_out = 0.0f;

        // Build reply frame
        MatlabTxFrame_t tx_frame;
        tx_frame.header = 0xA5;
        tx_frame.output = total_out; 
        tx_frame.tail   = 0x5A;
        
        // Add log
        add_log(0, rx3_buf, 10, target);
        add_log(1, (uint8_t*)&tx_frame, sizeof(MatlabTxFrame_t), total_out);
        
        // Update statistics
        update_com_stats(total_out);
        com_stats.total_rx++;
        
        // Send reply
        HAL_UART_Transmit(&huart3, (uint8_t*)&tx_frame, sizeof(MatlabTxFrame_t), 10);
    }
    // ============================================================
    // Case B: Parameter Update Command (0xB6) - 14 byte frame
    // ============================================================
    else if (head == 0xB6 && rx3_buf[13] == 0x5A)
    {
        MatlabParamFrame_t *param_frame = (MatlabParamFrame_t*)rx3_buf;
        
        float new_kp = param_frame->new_kp;
        float new_ki = param_frame->new_ki;
        float new_kd = param_frame->new_kd;
        
        g_pid_kp = new_kp;
        g_pid_ki = new_ki;
        g_pid_kd = new_kd;
        
        // Reset integral state when parameters change dramatically
        integral_sum = 0.0f; 
        last_error = 0.0f;

        // Add parameter update log
        add_log(0, rx3_buf, 14, new_kp);
        
        // Update statistics
        com_stats.total_rx++;
        
        // Send ACK reply
        uint8_t ack_frame[3] = {0xB6, 0xAA, 0x5A};
        HAL_UART_Transmit(&huart3, ack_frame, 3, 10);
    }
    // ============================================================
    // Case C: Checksum error
    // ============================================================
    else
    {
        rt_kprintf("ERROR: Frame check failed (0x%02X)\n", head);
        add_log(2, rx3_buf, 14, 0);
        com_stats.error_count++;
    }

    // Clear overflow flag and restart reception
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    HAL_UART_Receive_IT(&huart3, rx3_buf, 14);
}

/* ================================================================
 * 【Fuzzy PID 测试函数】
 * ================================================================ */

void print_float(const char* tag, float val)
{
    int integer = (int)val;
    int decimal = (int)((val - integer) * 1000);
    if (decimal < 0) decimal = -decimal;
    rt_kprintf("%s:  %d.%03d\n", tag, integer, decimal);
}

void pid_sim(void) 
{
    rt_kprintf("Start Fuzzy PID Simulation...\n");
    struct PID **pid_vector = fuzzy_pid_vector_init(fuzzy_pid_params, 2.0f, 4, 1, 0, mf_params, rule_base, DOF);
    
    if (pid_vector == NULL) {
        rt_kprintf("Error:  Malloc failed!\n");
        return;
    }

    int control_id = 5; 
    float real = 0;     
    float idea = max_error * 0.9f; 
    bool direct[DOF] = {true, false, false, false, true, true};

    for (int j = 0; j < 1000; ++j) {
        int out = fuzzy_pid_motor_pwd_output(real, idea, direct[control_id], pid_vector[control_id]);
        real += (float)(out - middle_pwm_output) / (float)middle_pwm_output * (float)max_error * 0.1f;
        
        int r_int = (int)real;
        int r_dec = (int)((real - r_int) * 1000);
        if(r_dec < 0) r_dec = -r_dec;

        rt_kprintf("Step %d:  Out=%d, Real=%d.%03d\n", j, out, r_int, r_dec);
        rt_thread_mdelay(20); 
    }

    delete_pid_vector(pid_vector, DOF);
    rt_kprintf("Simulation Finished.\n");
}
MSH_CMD_EXPORT(pid_sim, Run Fuzzy PID Simulation);

void pid_test(void)
{
    rt_kprintf("Starting PID + LoRa Manual Packing Test...\n");
    struct PID **pid_vector = fuzzy_pid_vector_init(fuzzy_pid_params, 2.0f, 4, 1, 0, mf_params, rule_base, DOF);
    if (! pid_vector) return;

    int control_id = 5; 
    float real = 20.0f;
    float idea = max_error * 0.9f; 
    bool direct[DOF] = {true, false, false, false, true, true};
    static uint32_t global_seq = 0; 
    uint8_t tx_buf[10]; 

    for (int j = 0; j < 2000; ++j) {
        int out = fuzzy_pid_motor_pwd_output(real, idea, direct[control_id], pid_vector[control_id]);
        real += 0.01f; 
        if (real > 30.0f) real = 20.0f;

        if (j % 50 == 0) {
            tx_buf[0] = 0xAA;
            tx_buf[1] = 0x01;
            memcpy(&tx_buf[2], &real, 4);
            tx_buf[6] = (uint8_t)(global_seq & 0xFF);
            tx_buf[7] = (uint8_t)((global_seq >> 8) & 0xFF);
            tx_buf[8] = (uint8_t)((global_seq >> 16) & 0xFF);
            tx_buf[9] = (uint8_t)((global_seq >> 24) & 0xFF);

            int r_int = (int)real;
            int r_dec = (int)((real - r_int) * 100);
            if(r_dec<0) r_dec = -r_dec;
            rt_kprintf("[TX] Seq:%d | Temp:%d.%02d\n", global_seq, r_int, r_dec);

            LoRa_Send_Data(tx_buf, 10);
            global_seq++;
        }
        rt_thread_mdelay(20); 
    }

    delete_pid_vector(pid_vector, DOF);
    rt_kprintf("Test Finished.\n");
}
MSH_CMD_EXPORT(pid_test, Run PID Manual Pack);

/* ================================================================
 * 【MATLAB HIL 模式控制】
 * ================================================================ */

void pid_matlab(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: pid_matlab [0/1]\n");
        rt_kprintf("  pid_matlab 1  - Start MATLAB HIL mode\n");
        rt_kprintf("  pid_matlab 0  - Stop MATLAB HIL mode\n");
        return;
    }

    int enable = atoi(argv[1]);

    if (enable) {
        // ==================== 启动模式 ====================
        
        is_lora_enable = 0;
        rt_thread_mdelay(50);
        
        // 重置 PID 状态
        reset_pid_state();
        
        // 清空日志
        clear_logs();
        
        HAL_UART_AbortReceive(&huart3);
        __HAL_UART_FLUSH_DRREGISTER(&huart3);
        __HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_RXNE | UART_FLAG_ORE | 
                                       UART_FLAG_IDLE | UART_FLAG_TC);
        memset(rx3_buf, 0, sizeof(rx3_buf));
        
        reset_com_stats();
        
        HAL_StatusTypeDef status = HAL_UART_Receive_IT(&huart3, rx3_buf, 14);
        
        if (status == HAL_OK) {
            is_matlab_mode = 1;
            
            rt_kprintf("\n╔════════════════════════════════════╗\n");
            rt_kprintf("║   MATLAB HIL Mode STARTED         ║\n");
            rt_kprintf("╚════════════════════════════════════╝\n");
            rt_kprintf("  UART3:   PB10(TX) / PB11(RX)\n");
            rt_kprintf("  Baud:     115200\n");
            rt_kprintf("  PID State: Reset\n");
            rt_kprintf("  Logs:  Clear\n");
            rt_kprintf("  Waiting for MATLAB connection...\n\n");
        } else {
            rt_kprintf("[ERROR] UART3 Init Failed (code %d)\n", status);
            is_lora_enable = 1;
        }
        
    } else {
        // ==================== 退出模式 ====================
        
        HAL_UART_AbortReceive_IT(&huart3);
        rt_thread_mdelay(10);
        
        memset(rx3_buf, 0, sizeof(rx3_buf));
        __HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_RXNE | UART_FLAG_ORE);
        
        is_matlab_mode = 0;
        is_lora_enable = 1;
        
        print_com_stats();
        
        rt_kprintf("\n[System] MATLAB HIL Mode STOPPED.\n");
        rt_kprintf("[System] LoRa Resumed.\n");
    }
}
MSH_CMD_EXPORT(pid_matlab, Start/Stop MATLAB HIL Mode);

/* ================================================================
 * 【测试和统计命令】
 * ================================================================ */

void test_uart3(void)
{
    const char* msg = "Hello MATLAB!\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 100);
    rt_kprintf("Test message sent to UART3\n");
}
MSH_CMD_EXPORT(test_uart3, Test UART3 TX);

void com_stat_cmd(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: com_stat [show/reset]\n");
        rt_kprintf("  com_stat show   - 显示统计信息\n");
        rt_kprintf("  com_stat reset  - 重置统计信息\n");
        return;
    }
    
    if (strcmp(argv[1], "show") == 0) {
        print_com_stats();
    } else if (strcmp(argv[1], "reset") == 0) {
        reset_com_stats();
    } else {
        rt_kprintf("Unknown command: %s\n", argv[1]);
    }
}
MSH_CMD_EXPORT(com_stat_cmd, Show/reset communication statistics);

/* ================================================================
 * 【日志查看命令】
 * ================================================================ */

void log_show(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: log_show [count/all/stat/clear]\n");
        rt_kprintf("  log_show 10    - 显示最近10条日志\n");
        rt_kprintf("  log_show all   - 显示所有日志\n");
        rt_kprintf("  log_show stat  - 显示统计信息\n");
        rt_kprintf("  log_show clear - 清空日志\n");
        return;
    }
    
    if (strcmp(argv[1], "all") == 0) {
        show_recent_logs(LOG_BUFFER_SIZE);
    }
    else if (strcmp(argv[1], "stat") == 0) {
        show_log_stats();
    }
    else if (strcmp(argv[1], "clear") == 0) {
        clear_logs();
    }
    else {
        int count = atoi(argv[1]);
        show_recent_logs(count);
    }
}
MSH_CMD_EXPORT(log_show, Show communication logs);

void log_stat(void)
{
    show_log_stats();
}
MSH_CMD_EXPORT(log_stat, Show log statistics);

void log_clear(void)
{
    clear_logs();
}
MSH_CMD_EXPORT(log_clear, Clear all logs);
