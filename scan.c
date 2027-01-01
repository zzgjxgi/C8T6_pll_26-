#include "scan.h"
#include "pll_driver.h"
#include "adf4351.h"
#include "params.h"
#include "usart1_adc.h"
#include "stm32f10x_gpio.h"
#include "pin_config.h"
#include <stddef.h>
#include "cal_flash.h"
#include "stm32f10x_iwdg.h"
#include "flags_manager.h"

// ???????

uint8_t cal_step = CAL_IDLE;   // 校准步骤定义与初值
static uint16_t cal_index = 0; // 当前校准点索引 (0~99)



/*===================================================
*
* 启动扫描前的准备
* 起始频率，模式判断，延时配置，
==========================================================*/
void Scan_Start(void)
{

}

// 停止扫描
void Scan_Stop(void)
{
    scan_running_flag = 0;        // 清除频谱和扫频标志
    va_running_flag = 0;          // 清除矢量扫描标志
    chip_test_stop_flag = 0;      // 清除芯片测试标志
    single_scan_running_flag = 0; // 清除单频点扫描标志
    ChipFlag_ClearBiz();          /* ★ 只清业务域的芯片型号，不影响调试业务 */
}

//=========状态机。频谱仪扫频仪循环扫描产生频率模块 ==============
/*
 *步骤：空闲或置标志，当前频率与步进，写芯片并选择，读电压，调用发送
 *
=============================================================*/
void Scan_Process(void)
{
    switch (scan_step) {
    case STEP_IDLE:   // 空闲，等待启动命令
        if (scan_running_flag) {
            scan_step = STEP_FREQ;
            }
        break;
    case STEP_FREQ:   // 准备频率，首次频率赋值要准确，当前在Scan_Start首次赋值
        scan_current_val += scan_step_khz;// 当前频点 = 上次频率 + 步长
        if (scan_current_val > scan_end_val) scan_current_val = scan_start_val;  //判断回扫点
        scan_step = STEP_PLL;
        break;
    case STEP_PLL:    /// 写 PLL + 锁相等待
            if (!scan_running_flag) {
                scan_step = STEP_IDLE;
                break;
            }
         // 原有 PLL 和 TX/RX 逻辑
        if (g_system_mode == MODE_SWEEP || g_system_mode == MODE_SWEEP_STATIC) //若扫频，发射机同步工作
            {
            TX_RX_SWITCH_B_TX_ON();
            TX_Set_Freq_KHz(scan_current_val + tx_offset_khz);
            //RX1504_Freq_KHz(scan_current_val + tx_offset_khz);//临时调试直接用1504
            if (tx_lock_delay_ms > 0)
                delay_ms(tx_lock_delay_ms);
            else if (tx_lock_delay_us > 0)
                delay_us(tx_lock_delay_us);
            RX_Set_Freq_KHz(scan_current_val);
            if (rx_lock_delay_ms > 0)
                delay_ms(rx_lock_delay_ms);
            else if (rx_lock_delay_us > 0)
                delay_us(rx_lock_delay_us);
            } 
        else                                                    //否则，关闭发射机
            {
            TX_RX_SWITCH_B_TX_OFF();
            RX_Set_Freq_KHz(scan_current_val);
            //RX1504_Freq_KHz(scan_current_val);;//临时调试直接用1504

            if (rx_lock_delay_us > 0) delay_us(rx_lock_delay_us);
            }
        output_freq = scan_current_val;
        scan_step = STEP_ADC;   // 进入 ADC 读取
        break;
    case STEP_ADC:    // 读取 ADC（PB0），计算电压
        {
            uint16_t adc_val = ADC_Read(scan_step_khz);
            output_volt = (adc_val * 3300UL) / 4096;
            scan_step = STEP_SEND;
        }
        break;
    case STEP_SEND:   // 调用 Serial_Output 发送数据
        Serial_Output(output_freq, output_volt);
        // ?��??????????
        if (scan_running_flag) {
            scan_step = STEP_FREQ;
        } else {
            scan_step = STEP_IDLE;   // 停止
        }
        break;
    default:
        scan_step = STEP_IDLE;
        break;
    }
}

//=============矢量分析 状态机。  函数体 Vector_Analysis_Process==============
/**
 * @brief  矢量分析独立状态机，由主循环每圈调用
 */

void Vector_Analysis_Process(void)
{
    switch (va_step)
    {

    case VA_STEP_IDLE:
        if (va_running_flag)
        {
            va_step = VA_STEP_FREQ;
        }
        break;

    case VA_STEP_FREQ: // 频率步进 + 校准编号计算
        va_current_freq += scan_step_khz;
        if (va_current_freq > scan_end_val)
            va_current_freq = scan_start_val;
        // 计算校准表编号（仅在已校准且频率范围匹配时有效）
        if (cal_valid_flag &&
            scan_start_val == cal_start_khz &&
            scan_end_val == cal_end_khz)
        {
            uint32_t range = scan_end_val - scan_start_val;
            va_cal_index = (va_current_freq - scan_start_val) * (CAL_POINTS - 1) / range;
            if (va_cal_index >= CAL_POINTS)
                va_cal_index = CAL_POINTS - 1;
        }
        va_step = VA_STEP_PLL;
        break;

    case VA_STEP_PLL:
        if (!va_running_flag)
        {
            va_step = VA_STEP_IDLE;
            break;
        }
        // 暂时关闭发送中断，防止 SPI 写入时被串口中断干扰
        USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        ADF4351_SetFreq(va_current_freq);
        // 恢复 TXE 中断，继续发送
        USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
        va_step = VA_STEP_ADC;
        break;

    case VA_STEP_ADC: //  读取 ADC，应用校准补偿
    {
        output_freq = va_current_freq; /* 把 VA 当前频率赋给上传形参 */
        int32_t raw = ADC_Read_PB1_mV();

        // 判断校准可用：已校准 且 起止频率与校准时一致
        if (cal_valid_flag && scan_start_val == cal_start_khz && scan_end_val == cal_end_khz)
        {
            raw -= (int32_t)cal_volt[va_cal_index];      // 已校准，使用补偿，减去归一化校准值
            output_volt = (uint32_t)(raw + VOLT_OFFSET); // 补偿后电压可能为负或很小，加固定偏移保证上传非负
        }
        else
        {
            output_volt = (uint32_t)raw; // 若未校准，直接上传原始电压（自然非负）
        }
        va_step = VA_STEP_SEND;
    }
    break;

    case VA_STEP_SEND: // 发送 AA BB 帧
        Serial_Output(output_freq, output_volt);
        va_step = VA_STEP_IDLE; // 单次测量完成，回到空闲，由主循环决定是否继续
        break;
    default:
        va_step = VA_STEP_IDLE;
        break;
    }
}

//==============快速频率扫描状态机。  函数体Fast_Frequency_Scanning_Process===============
/**
 * @brief  以4351驱动的快速频率扫描状态机，独立运行，有别于原频谱扫描，由主循环每圈调用
 */
void Fast_Frequency_Scanning_Process(void)
{
    switch (ffs_step)
    {
    case FFS_STEP_IDLE:
        if (ffs_running_flag)
        {
            ffs_step = FFS_STEP_FREQ;
        }
        break;

    case FFS_STEP_FREQ: // 频率步进
        ffs_current_freq += scan_step_khz;
        if (ffs_current_freq > scan_end_val)
        {
            ffs_current_freq = scan_start_val;
        }
        // ffs_current_freq = ffs_current_freq +45100;
        ffs_step = FFS_STEP_PLL;
        break;

    case FFS_STEP_PLL:
        if (!ffs_running_flag)
        {
            ffs_step = FFS_STEP_IDLE;
            break;
        }
        // 暂时关闭发送中断，防止 SPI 写入时被串口中断干扰
        USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        ADF4351_SetFreq(ffs_current_freq);
        // 恢复 TXE 中断，继续发送
        USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
        ffs_step = FFS_STEP_ADC;
        break;

    case FFS_STEP_ADC:
    { //  读取 ADC
        // int32_t raw = ADC_Read_PB1_mV();//正常使用PB1
        int32_t raw = ADC_Read_PB0(); // 调试期间使用PB0
        output_volt = (uint32_t)raw;
        ffs_step = FFS_STEP_SEND;
        break;
    }

    case FFS_STEP_SEND:
        // 发送 AA BB 帧
        output_freq = ffs_current_freq;
        Serial_Output(output_freq, output_volt);
        ffs_step = FFS_STEP_IDLE; //  单次快速频幅测量完成，回到空闲，由主循环决定是否继续
        break;

    default: // 兜底，发现异常，步骤赋值空闲之后跳出。
        ffs_step = FFS_STEP_IDLE;
        break;
    }
}

/**================= 矢量校准状态机。函数体=============================
 * @brief  矢量分析校准独立状态机，由主循环每圈调用
 */
void Vector_Calibrate_Process(void)
{
    if (!va_cal_flag && cal_step != CAL_IDLE)
    {
        // 异常情况：强制复位所有校准变量
        cal_step = CAL_IDLE;
        cal_index = 0;
        return; // 直接返回，不执行 switch
    }
    switch (cal_step)
    {
    case CAL_IDLE:
        if (va_cal_flag)
        {
            cal_step = CAL_INIT;
        }
        break;

    case CAL_INIT: // 初始化校准参数
        cal_index = 0;
        cal_step = CAL_SET_FREQ;
        break;

    case CAL_SET_FREQ: // 计算频率并写入 ADF4351
    {
        // 计算当前校准点频率
        uint32_t range = scan_end_val - scan_start_val;
        uint32_t freq = scan_start_val + (range * cal_index) / (CAL_POINTS - 1);

        // SPI 保护
        USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        ADF4351_SetFreq(freq);
        USART_ITConfig(USART1, USART_IT_TXE, ENABLE);

        cal_step = CAL_WAIT;
    }
    break;

    case CAL_WAIT:     // 等待锁相环稳定
        delay_us(250); // 可根据实际调整
        cal_step = CAL_READ;
        break;

    case CAL_READ:
        cal_volt[cal_index] = (int16_t)ADC_Read_PB1_mV(); //  一次调用，已含平均
        cal_index++;
        if (cal_index >= CAL_POINTS)
        {
            cal_step = CAL_FINISH;
        }
        else
        {
            cal_step = CAL_SET_FREQ;
        }
        break;
    case CAL_FINISH: // 归一化并输出校准信息
    {
        // 记录归一化前的最大值
        int32_t raw_max = cal_volt[0];
        int32_t raw_min = cal_volt[0];
        for (int i = 1; i < CAL_POINTS; i++)
        {
            if (cal_volt[i] > raw_max)
                raw_max = cal_volt[i];
            if (cal_volt[i] < raw_min)
                raw_min = cal_volt[i];
        }

        // 归一化：所有值减去最小值
        for (int i = 0; i < CAL_POINTS; i++)
        {
            cal_volt[i] -= (int16_t)raw_min;
        }
        int32_t cal_max = raw_max - raw_min; // 归一化后的最大值
        int32_t cal_min = 0;                 // 归一化后的最小值

        // 设置校准有效标志并保存频率范围
        cal_valid_flag = 1;
        cal_start_khz = scan_start_val;
        cal_end_khz = scan_end_val;
        cal_point_count = CAL_POINTS;

        //// 清除校准请求
        va_cal_flag = 0;

        // 上报
        USART1_SendString("\r\n=== Calibration Done ===\r\n");
        USART1_SendString("Range: ");
        USART1_SendNum(cal_start_khz, NULL, " ~ ");
        USART1_SendNum(cal_end_khz, NULL, " kHz\r\n");
        USART1_SendString("Points: ");
        USART1_SendNum(CAL_POINTS, NULL, "\r\n");
        USART1_SendString("Volt Max: ");
        USART1_SendNum(cal_max, NULL, " mV\r\n");
        USART1_SendString("Volt Min: ");
        USART1_SendNum(cal_min, NULL, " mV\r\n");
        USART1_SendString("Offset: ");
        USART1_SendNum(VOLT_OFFSET, NULL, " mV\r\n");
        USART1_SendString("=========================\r\n");
        // 请求保存，但不在这里执行，交还给主循环执行
        cal_save_request = 1;
        cal_step = CAL_IDLE;
    }
    break;

    default:
        cal_step = CAL_IDLE;
        break;
    }
}

// 单点扫描状态机 PJ SJ
void single_Scan_Process(void)
{
    switch (single_step)
    {
    case SINGLE_STEP_IDLE:
        if (single_scan_running_flag)
        {
            single_step = SINGLE_STEP_FREQ;
        }
        break;

    case SINGLE_STEP_FREQ:
        /* 频率固定 single_freq，不步进 */
        single_step = SINGLE_STEP_PLL;
        break;

    case SINGLE_STEP_PLL:
        if (!single_scan_running_flag)
        {
            single_step = SINGLE_STEP_IDLE;
            break;
        }
        if (g_system_mode == MODE_SWEEP_STATIC)//只判断是否单点扫频
        {
            TX_RX_SWITCH_B_TX_ON();
            TX_Set_Freq_KHz(single_freq + tx_offset_khz);
            if (tx_lock_delay_ms > 0)
                delay_ms(tx_lock_delay_ms);
            else if (tx_lock_delay_us > 0)
                delay_us(tx_lock_delay_us);
            RX_Set_Freq_KHz(single_freq);
            if (rx_lock_delay_ms > 0)
                delay_ms(rx_lock_delay_ms);
            else if (rx_lock_delay_us > 0)
                delay_us(rx_lock_delay_us);
        }
        else                                //未判断是否单点频谱，直接进入
        {
            TX_RX_SWITCH_B_TX_OFF();
            RX_Set_Freq_KHz(single_freq);
            if (rx_lock_delay_us > 0)
                delay_us(rx_lock_delay_us);
        }
        output_freq = single_freq;
        single_step = SINGLE_STEP_ADC;
        break;

    case SINGLE_STEP_ADC:
        output_volt = ADC_Read_PB1_mV();
        single_step = SINGLE_STEP_SEND;
        break;

    case SINGLE_STEP_SEND:
        Serial_Output(output_freq, output_volt);
        /* 循环刷新：回 IDLE，下一轮继续 */
        single_step = SINGLE_STEP_IDLE;
        break;

    default:
        single_step = SINGLE_STEP_IDLE;
        break;
    }
}

//-------------频率步进检查和转存------------
uint16_t Get_Scan_Step(void)
{
    return scan_step_khz;
}

/* =================频率步进相关================== */
void TX_RX_SWITCH_B_TX_ON(void)
{
    GPIO_SetBits(GPIOA, GPIO_Pin_0);
}

/* =========== 发射开关控制（B号机关闭） ============ */
// 关闭发信机
void TX_RX_SWITCH_B_TX_OFF(void)
{
    GPIO_ResetBits(GPIOA, GPIO_Pin_0);
}

// SV命令预处理 从命令层分离出来
void VA_Prepare(void)
{
    /* 启动动作 */
    va_tick = sys_tick_us;
    scan_output_mode = 3;
    cal_step = CAL_IDLE;
    va_current_freq = scan_start_val - scan_step_khz;
    va_step = VA_STEP_IDLE;

    /* 校准状态判断 */
    if (cal_start_khz == scan_start_val && cal_end_khz == scan_end_val)
    {
        cal_valid_flag = 1;
    }
    else
    {
        cal_valid_flag = 0;
    }
    /* 判断 + 置标志 */
    Flags_StartRequest(START_CMD_VA); // 归口统一启动
}

// SF命令预处理 从命令层分离出来
void FFS_Prepare(void)
{
    /* 启动动作 */
    ffs_tick = sys_tick_us;
    scan_output_mode = 3;

    /* 强制其他状态机回空闲 */
    cal_step = CAL_IDLE;
    va_step = VA_STEP_IDLE;
    ffs_step = FFS_STEP_IDLE;

    /* 业务变量初始化 */
    ffs_current_freq = scan_start_val - scan_step_khz;

    /* 判断 + 置标志 */
    Flags_StartRequest(START_CMD_FFS);
}

// Su命令预处理 从命令层分离出来
void VA_Cal_Prepare(void)
{
    /* 启动动作 */
    va_tick = sys_tick_us;
    scan_output_mode = 3;

    /* 强制状态机回空闲 */
    cal_step = CAL_IDLE;
    va_step = VA_STEP_IDLE;

    /* 判断 + 置标志 */
    Flags_StartRequest(START_CMD_VA_CAL);
}

// PJ预处理函数
void PJ_Prepare(uint32_t freq)
{
    single_freq = freq;
    g_system_mode = MODE_SPECTRUM_STATIC;
    scan_output_mode = 3;
    Flags_StartRequest(START_CMD_SPECTRUM_SINGLE);
}
// SJ预处理函数
void SJ_Prepare(uint32_t freq)
{
    single_freq = freq;
    g_system_mode = MODE_SWEEP_STATIC;
    scan_output_mode = 3;
    Flags_StartRequest(START_CMD_SWEEP_SINGLE);
}