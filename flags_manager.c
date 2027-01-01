#include "flags_manager.h"
#include <stddef.h>   // 标准定义
// #include <stdio.h>
#include "usart1_adc.h"
#include "scan.h"
#include "params.h"
#include "events.h"
#include "chip_test.h"
#include "adf4351.h"
#include "pll_driver.h"



/* ============================================================
 * 全局实例
 * ============================================================ */
volatile flags_t g_flags;

volatile uint8_t Params_Send_Flag = 0;
volatile uint8_t Flags_Send_Flag  = 0;

volatile uint8_t params_tx_done_flag = 0;/* 辅助标志 参数帧发送完成标志：1=已发完，允许连续写芯片；0=未发完 */




/* 上一次忙状态 */
static uint32_t last_busy = 0;

/* ============================================================
 * CRC16-Modbus
 * ============================================================ */
static uint16_t Flags_CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ============================================================
 * 中间函数：置位请求标志
 * ============================================================ */
void Flags_RequestSend(void)
{
    Flags_Send_Flag = 1;
}

/* ============================================================
 * 调度函数：对接主循环
 *
 * 触发源一：忙状态变化（常态）—— 直接发送，顺带清触发源二
 * 触发源二：命令请求（特殊）—— 触发源一不成立时才判断
 * ============================================================ */
void Flags_Manager_Send(void)
{
    uint32_t current_busy = g_flags.raw & BUSY_MASK;

    /* ---- 触发源一：忙状态变化 ---- */
    if (current_busy != last_busy) {
        last_busy = current_busy;    /* 立即刷新 */
        Flags_Send_Flag = 0;         /* 顺带清命令请求 */
        //delay_ms(10);                /* 等上一次发送完成 */
        Flags_SendFrame();           /* 发送状态帧 */
        
        //delay_ms(10);                /* 等本次发送完成 */
        return;
    }

    /* ---- 触发源二：命令请求 ---- */
    if (Flags_Send_Flag == 1) {
        Flags_Send_Flag = 0;
        //Params_Send_Flag = 1; //同时请求发送参数帧，让上位机尽快显示芯片型号
        //delay_ms(10);
        Flags_SendFrame();
        //delay_ms(10);
    }
}

/* ============================================================
 * 发送函数：组装 + 发送状态帧
 *
 * 帧格式：EE FF | 04 | F0 F1 F2 F3 | CRC低 CRC高
 * 总长：9字节
 * ============================================================ */
void Flags_SendFrame(void)
{
    uint8_t  buf[9];
    uint16_t crc;
    uint16_t idx = 0;
    uint32_t flags_raw;

    flags_raw = g_flags.raw;   /* 快照 */

    buf[idx++] = 0xEE;
    buf[idx++] = 0xFF;
    buf[idx++] = 0x04;

    buf[idx++] = (uint8_t)(flags_raw & 0xFF);
    buf[idx++] = (uint8_t)((flags_raw >> 8)  & 0xFF);
    buf[idx++] = (uint8_t)((flags_raw >> 16) & 0xFF);
    buf[idx++] = (uint8_t)((flags_raw >> 24) & 0xFF);

    crc = Flags_CRC16(buf, idx);
    buf[idx++] = (uint8_t)(crc & 0xFF);
    buf[idx++] = (uint8_t)((crc >> 8) & 0xFF);

    UART1_SendBuffer(buf, (uint8_t)idx);
}

//从命令模块分离出来的 收拢集中管理各种立标启动类型.还包括有关立标
void Flags_StartRequest(uint8_t mode_code)//启动代码
{
    switch (mode_code) {

        case START_CMD_SPECTRUM://频谱模式
        { 
            scan_current_val = scan_start_val;  //绕过Scan_Start()函数，赋值当前扫描频率，作为第一频点。
            
            uint16_t err = Params_CheckPoints();//调用频率步长合理性函数,5000点
            if (err) {
                Event_Report(err, PARAM_IDX_SCAN_STEP_KHZ, 0);
                return;
            }

            g_system_mode = MODE_SPECTRUM ;//指定频谱模式
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */

            /* 互斥：停止其他业务 */            
            va_running_flag = 0; //4351独立通道可以不用关闭
            ffs_running_flag = 0;
            va_cal_flag = 0;
            all_pll_debug_flag = 0;
            scan_running_flag = 1;
            break;
        }
        case START_CMD_SWEEP://扫频模式
        { 
            scan_current_val = scan_start_val;  //绕过Scan_Start()函数，赋值当前扫描频率，作为第一频点。

            uint16_t err = Params_CheckPoints();//调用频率步长合理性函数，5000点
            if (err) {
                Event_Report(err, PARAM_IDX_SCAN_STEP_KHZ, 0);
                return;
            }
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */
            g_system_mode = MODE_SWEEP ;//指定频谱模式
            scan_running_flag = 1;
            break;
        }

        case START_CMD_SWEEP_SINGLE://单点扫频。频率、输出模式和扫描模式，都在已经预处理函数完成
        {
            single_step = SINGLE_STEP_IDLE;
            single_scan_running_flag = 1;
            break;
        }
        case START_CMD_SPECTRUM_SINGLE://单点频谱
            /* 互斥：停止其他业务 */
            scan_running_flag = 0;
            va_running_flag = 0; //4351独立通道可以不用关闭
            ffs_running_flag = 0;
            va_cal_flag = 0;
            all_pll_debug_flag = 0;

            /* 频率合法性检查 */
            if (single_freq < scan_start_val || single_freq > scan_end_val) //待查，要求落在当前配置的起止频率范围
            {
                Event_Report(0x0104, PARAM_IDX_CURRENT_FREQ, single_freq);
                return;
            }
            single_step = SINGLE_STEP_IDLE;
            single_scan_running_flag = 1;
            break;
        
        case START_CMD_VA:
             {
            ADF4351_PowerUp();//打开4351发射
            /* 互斥：停止其他业务 */
            ffs_running_flag = 0;
            scan_running_flag = 0;
            all_pll_debug_flag = 0;

            /* 点数上限检查 */           
            uint16_t err = Params_CheckPoints();
            if (err) {
                Event_Report(err, PARAM_IDX_SCAN_STEP_KHZ, 0);
                return;
                }
            }
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */
            va_running_flag = 1;
            break;

        case START_CMD_VA_CAL:
            ADF4351_PowerUp();//打开4351发射
            /* 互斥：停止其他业务 */
            scan_running_flag = 0;
            all_pll_debug_flag = 0;
            va_running_flag = 0;

            /* 范围合法性检查 */
            if (scan_end_val <= scan_start_val) {
                Event_Report(0x0106, PARAM_IDX_SCAN_START_VAL, 0);
                return;
            }
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */
            va_cal_flag = 1;
            break;

        case START_CMD_FFS:
            ADF4351_PowerUp();//打开4351发射
            Scan_Start();
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */
            ffs_running_flag = 1;
            break;

        case START_CMD_CHIP_CTR://CTR对所有芯片调试有效
            //判断调试芯片号 设置位图
             USART1_SendString("flags_manager.c_ case START_CMD_CHIP_CTR_chip_debug_type");// 临时调试打印正常
            USART1_SendNum(chip_debug_type, NULL, ",");
            USART1_SendNum(chip_debug_freq_khz, NULL, ","); 
            if (chip_debug_type == 4)
            {
                ADF4351_PowerUp();//如果芯片号CHIP_ADF4351，打开4351发射
            }
            ChipFlag_SetDebug(chip_debug_type);//刷新报告芯片型号 调试域置位，不可用全局芯片号，应当用芯片位图
            all_pll_debug_flag = 1;//包括所有芯片。待查，似乎调用脱节，插入打印试试            
            break;

        case START_CMD_CHIP_CTC://CTC连续调试非CTR
            chip_debug_CTC_flag = 1;
            break;
            
        case START_CMD_ADF4351TX_ON:   //YT,打开4351发射
            ADF4351_PowerUp();   //打开4351发射
            ADF4351_SetFreq(chip4351_debug_freq_khz);
            ChipFlag_AddDebug(CHIP_ADF4351);//独立置调试位4351并上报            
            break; 

        case START_CMD_MB1504_ON:   //Y2,打开1504发射
            //待修改命令表，直接走统一接口 CMD
            RX1504_Freq_KHz(chip1504_debug_freq_khz);
            ChipFlag_AddDebug(CHIP_MB1504);//独立置调试位1504并上报            
            break;
            
        case START_CMD_MB15E03_ON:   //Y2,打开1504发射
            //待修改命令表，直接走统一接口 CMD
            RX15E03_Freq_KHz(chip1504_debug_freq_khz);
            ChipFlag_AddDebug(CHIP_MB15E03);//独立置调试位1504并上报            
            break; 
   
        default:
            break;
    }
}

//从命令模块分离出来的stop 收拢集中管理各种停止类型
void Flags_StopRequest(uint8_t mode_code)//停止代码
{
    switch (mode_code) {

        case STOP_CMD_SPECTRUM:
        case STOP_CMD_SWEEP:
        case STOP_CMD_SWEEP_SINGLE:
        case STOP_CMD_SPECTRUM_SINGLE://单点扫描
            /* 互斥：停止其他业务 */
            scan_running_flag = 0;
            va_running_flag = 0; //4351独立通道可以不用关闭
            ffs_running_flag = 0;
            va_cal_flag = 0;
            all_pll_debug_flag = 0;
            single_step = SINGLE_STEP_IDLE;
            single_scan_running_flag = 0;
            break;

        case STOP_CMD_VA:
            /* 互斥：停止其他业务 */
            ffs_running_flag = 0;
            scan_running_flag = 0;
            all_pll_debug_flag = 0;
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */
            va_running_flag = 0;
            break;

        case STOP_CMD_VA_CAL:
            /* 互斥：停止其他业务 */
            // scan_running_flag = 0;
            // all_pll_debug_flag = 0;
            // va_running_flag = 0;
            // va_cal_flag = 0;
            break;

        case STOP_CMD_FFS:
            
            ChipFlag_ClearBiz();   /* ★ 清业务域旧位，只保留本次扫描芯片 */
            ffs_running_flag = 0;
            break;

        case STOP_CMD_CTR_OFF://停止CTR芯片
            all_pll_debug_flag = 0;//待查，似乎调用脱节，插入打印试试
            ChipFlag_ClearDebug();
            break;

        case STOP_CMD_4351TX_OFF://停止4351连续调试,停CTR4
            ADF4351_PowerDown();//关闭4351发射
            ChipFlag_RemoveDebug(CHIP_ADF4351);//独立清除4351调试位并上报
            break;

        case STOP_CMD_MB1504_OFF://停止4351连续调试,停CTR4
            ADF4351_PowerDown();//关闭4351发射
            ChipFlag_RemoveDebug(CHIP_MB1504);//独立清除15041调试位并上报
            break;

        default:
            break;
    }
}

/* ============================================================
 * 芯片标志管理
 * 原则：先判断再写，变化才置 params_dirty
 * ============================================================ */

/* 业务域芯片号 → 位映射 */
static uint32_t ChipFlag_BizBit(uint8_t chip_id)
{
    switch (chip_id) {
        case CHIP_MC145158: return CHIP_BIZ_MC145158;
        case CHIP_MC145156: return CHIP_BIZ_MC145156;
        case CHIP_MB1504:   return CHIP_BIZ_MB1504;
        case CHIP_MB15E03:  return CHIP_BIZ_MB15E03;
        case CHIP_ADF4351:  return CHIP_BIZ_ADF4351;
        default:            return 0;
    }
}

/* 调试域芯片号 → 位映射 */
static uint32_t ChipFlag_DbgBit(uint8_t chip_id)
{
    switch (chip_id) {
        case CHIP_MC145158: return CHIP_DBG_MC145158;
        case CHIP_MC145156: return CHIP_DBG_MC145156;
        case CHIP_MB1504:   return CHIP_DBG_MB1504;
        case CHIP_MB15E03:  return CHIP_DBG_MB15E03;
        case CHIP_ADF4351:  return CHIP_DBG_ADF4351;
        default:            return 0;
    }
}

/* ============================================================
 * 芯片型号 业务域置位
 * 波段表芯片：替换（清波段表掩码，置当前位）
 * ADF4351：置位（保留其他位）
 * ============================================================ */
void ChipFlag_SetBiz(uint8_t chip_id)
{
    uint32_t bit = ChipFlag_BizBit(chip_id);
    if (bit == 0) return;

    uint32_t new_flag;

    if (chip_id == CHIP_ADF4351) {
        new_flag = chip_flag | bit;
    } else {
        new_flag = (chip_flag & ~CHIP_BIZ_REPLACE_MASK) | bit;
    }

    if (new_flag != chip_flag) {
        chip_flag = new_flag;
        Params_RequestSend();
    }
}

/* ============================================================
 * 刷新报告芯片型号 调试域置位
 * 只置高8位对应位，不碰低8位
 * 不直接发送，只要置位，由主循环轮询，调用发送
 * ============================================================ */
void ChipFlag_SetDebug(uint8_t chip_id)
{
    uint32_t bit = ChipFlag_DbgBit(chip_id);
    //调试 上报
    // USART1_SendString("ChipFlag_SetDebug, chip_id=");
    // USART1_SendNum(chip_id, NULL, ", bit=");
    // USART1_SendNum(bit, NULL, ", before=");
    // USART1_SendNum(chip_flag, NULL, "\r\n");    
    if (bit == 0) return;
    uint32_t new_flag = (chip_flag & ~CHIP_DBG_MASK) | bit;
    if (new_flag != chip_flag) {
        chip_flag = new_flag;
        Params_RequestSend();
    }
    //调试
    // USART1_SendString("ChipFlag_SetDebug, after=");
    // USART1_SendNum(chip_flag, NULL, "\r\n");
}

/* ============================================================
 * 芯片型号 清全部 供T命令调用
 * 芯片位图chip_flag
 * ============================================================ */
void ChipFlag_ClearAll(void)
{
    if (chip_flag != 0) {
        chip_flag = 0;
        Params_RequestSend();
    }
}

/* ============================================================
 * 芯片型号 清业务域（低8位）供调用
 * 芯片位图chip_flag
 * ============================================================ */
void ChipFlag_ClearBiz(void)
{
    uint32_t new_flag = chip_flag & CHIP_DBG_MASK;// 调试域全部位

    if (new_flag != chip_flag) {
        chip_flag = new_flag;
        Params_RequestSend();
    }
}

/* ============================================================
 * 芯片型号 清调试域（高8位） 供调用
 * 芯片位图chip_flag
 * ============================================================ */
void ChipFlag_ClearDebug(void)
{
    uint32_t new_flag = chip_flag & CHIP_BIZ_MASK;// 业务域全部位

    if (new_flag != chip_flag) {
        chip_flag = new_flag;
        Params_RequestSend();
    }
}

/* ============================================================
 * 调试域单芯片置位
 * 只置高8位对应位，不清调试域其他位，不碰业务域
 * ============================================================ */
void ChipFlag_AddDebug(uint8_t chip_id)
{
    uint32_t bit = ChipFlag_DbgBit(chip_id);
    if (bit == 0) return;

    uint32_t new_flag = chip_flag | bit;

    if (new_flag != chip_flag) {
        chip_flag = new_flag;
        Params_RequestSend();
    }
}

/* ============================================================
 * 调试域单芯片清除
 * 只清高8位对应位，不动调试域其他位，不碰业务域
 * ============================================================ */
void ChipFlag_RemoveDebug(uint8_t chip_id)
{
    uint32_t bit = ChipFlag_DbgBit(chip_id);
    if (bit == 0) return;

    uint32_t new_flag = chip_flag & ~bit;

    if (new_flag != chip_flag) {
        chip_flag = new_flag;
        Params_RequestSend();
    }
}
