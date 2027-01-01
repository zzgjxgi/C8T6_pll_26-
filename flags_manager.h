#ifndef __FLAGS_MANAGER_H
#define __FLAGS_MANAGER_H

#include <stdint.h>

/* ============================================================
 * 请求标志
 * ============================================================ */
extern volatile uint8_t Params_Send_Flag;   /* 参数帧请求 */
extern volatile uint8_t Flags_Send_Flag;    /* 状态帧请求 */

/*辅助标志 参数帧发送完成标志：1=已发完，允许连续写芯片；0=未发完 */
extern volatile uint8_t params_tx_done_flag;

/* ============================================================
 * 状态标志位域结构体（4字节，小端）
 * ============================================================ */
typedef union {
    struct {
        uint32_t scan_running_flag          : 1;   /* bit0  */
        uint32_t single_scan_running_flag   : 1;   /* bit1  */
        uint32_t va_running_flag            : 1;   /* bit2  */
        uint32_t va_cal_flag                : 1;   /* bit3  */
        uint32_t cal_valid_flag             : 1;   /* bit4  */
        uint32_t ffs_running_flag           : 1;   /* bit5  */
        uint32_t all_pll_debug_flag : 1;   /* bit6  */
        uint32_t chip_debug_CTC_flag        : 1;   /* bit7  */
        uint32_t chip_test_stop_flag        : 1;   /* bit8  */
        uint32_t cal_save_request           : 1;   /* bit9  */
        uint32_t reserved                   : 22;  /* bit10~31 */
    } bits;
    uint32_t raw;
} flags_t;

extern volatile flags_t g_flags;

/* ============================================================
 * 忙状态掩码
 * 包含：bit0~bit3, bit5~bit7
 * 不包含：bit4(cal_valid_flag)、bit8(chip_test_stop_flag)、bit9(cal_save_request)
 * ============================================================ */
#define BUSY_MASK  ((1u<<0)|(1u<<1)|(1u<<2)|(1u<<3)|\
                    (1u<<5)|(1u<<6)|(1u<<7))

/* ============================================================
 * 宏映射：旧标志名 → g_flags.bits.xxx
 * ============================================================ */
#define scan_running_flag           g_flags.bits.scan_running_flag
#define single_scan_running_flag    g_flags.bits.single_scan_running_flag
#define va_running_flag             g_flags.bits.va_running_flag
#define va_cal_flag                 g_flags.bits.va_cal_flag
#define cal_valid_flag              g_flags.bits.cal_valid_flag
#define ffs_running_flag            g_flags.bits.ffs_running_flag
#define all_pll_debug_flag  g_flags.bits.all_pll_debug_flag
#define chip_debug_CTC_flag         g_flags.bits.chip_debug_CTC_flag
#define chip_test_stop_flag         g_flags.bits.chip_test_stop_flag
#define cal_save_request            g_flags.bits.cal_save_request

//启动类型，收拢集中管理
/* 启动请求类型 */
#define START_CMD_SPECTRUM        0
#define START_CMD_SWEEP           1
#define START_CMD_SPECTRUM_SINGLE 2
#define START_CMD_SWEEP_SINGLE    3
#define START_CMD_VA              4
#define START_CMD_VA_CAL          5
#define START_CMD_FFS             6
#define START_CMD_CHIP_CTR        7
#define START_CMD_CHIP_CTC        8
#define START_CMD_ADF4351TX_ON    9
#define START_CMD_MB1504_ON      10
#define START_CMD_MB15E03_ON     11


//停止类型，收拢集中管理
/* 停止请求类型 */
#define STOP_CMD_SPECTRUM        0
#define STOP_CMD_SWEEP           1
#define STOP_CMD_SPECTRUM_SINGLE 2
#define STOP_CMD_SWEEP_SINGLE    3
#define STOP_CMD_VA              4
#define STOP_CMD_VA_CAL          5
#define STOP_CMD_FFS             6
#define STOP_CMD_CTR_OFF         7
#define STOP_CMD_4351TX_OFF      8
#define STOP_CMD_MB1504_OFF      9
#define STOP_CMD_MB15E03_OFF      10

/* ============================================================
 * 芯片型号 芯片标志位定义
 * 低8位：业务芯片位图
 * 高8位：调试芯片位图
 * ============================================================ */
/* 业务芯片位图：低8位 */
#define CHIP_BIZ_MC145158   (1u << 0)
#define CHIP_BIZ_MC145156   (1u << 1)
#define CHIP_BIZ_MB1504     (1u << 2)
#define CHIP_BIZ_MB15E03    (1u << 3)
#define CHIP_BIZ_ADF4351    (1u << 4)

/* 调试芯片位图：高8位 */
#define CHIP_DBG_MC145158   (1u << 8)
#define CHIP_DBG_MC145156   (1u << 9)
#define CHIP_DBG_MB1504     (1u << 10)
#define CHIP_DBG_MB15E03    (1u << 11)
#define CHIP_DBG_ADF4351    (1u << 12)

/* 业务域“同一时刻只能有一个”的芯片掩码 */
#define CHIP_BIZ_REPLACE_MASK   (CHIP_BIZ_MC145158 | \
                                 CHIP_BIZ_MC145156 | \
                                 CHIP_BIZ_MB1504   | \
                                 CHIP_BIZ_MB15E03)

/* 业务域全部位 */
#define CHIP_BIZ_MASK           0x000000FFu

/* 调试域全部位 */
#define CHIP_DBG_MASK           0x0000FF00u


// /////////////////////////////////////////////////
// #define CHIP_FLAG_BIZ_MC145158   (1u << 0)
// #define CHIP_FLAG_BIZ_MC145156   (1u << 1)
// #define CHIP_FLAG_BIZ_MB1504     (1u << 2)
// #define CHIP_FLAG_BIZ_MB15E03    (1u << 3)
// #define CHIP_FLAG_BIZ_ADF4351    (1u << 4)

// #define CHIP_FLAG_DBG_MC145158   (1u << 8)
// #define CHIP_FLAG_DBG_MC145156   (1u << 9)
// #define CHIP_FLAG_DBG_MB1504     (1u << 10)
// #define CHIP_FLAG_DBG_MB15E03    (1u << 11)
// #define CHIP_FLAG_DBG_ADF4351    (1u << 12)

// /* 业务域中“同一时刻只能有一个”的芯片掩码
//  * 由调用点根据频率计算决定用哪个，不依赖波段表 */
// #define CHIP_BIZ_REPLACE_MASK   (CHIP_FLAG_BIZ_MC145158 | \
//                                  CHIP_FLAG_BIZ_MC145156 | \
//                                  CHIP_FLAG_BIZ_MB1504   | \
//                                  CHIP_FLAG_BIZ_MB15E03)

// /* 业务域位掩码：全部 */
// #define CHIP_BIZ_MASK            0x000000FFu

// /* 调试域位掩码：全部 */
// #define CHIP_DBG_MASK            0x0000FF00u

// /////////////////////////////////


/* ============================================================
 * 函数声明
 * ============================================================ */
void Flags_RequestSend(void);    /* 中间函数：置位请求标志 */
void Flags_Manager_Send(void);   /* 调度函数：对接主循环 */
void Flags_SendFrame(void);      /* 发送函数：组装 + 发送 */
void Flags_StartRequest(uint8_t mode_code);//启动类型，收拢集中管理
void Flags_StopRequest(uint8_t mode_code);//停止类型，收拢集中管理

/* ============================================================
 * 芯片标志管理函数
 * ============================================================ */
void ChipFlag_SetBiz(uint8_t chip_id);
void ChipFlag_SetDebug(uint8_t chip_id);
void ChipFlag_ClearAll(void);
void ChipFlag_ClearBiz(void);
void ChipFlag_ClearDebug(void);
/* 调试域单芯片增删，不碰业务域 */
void ChipFlag_AddDebug(uint8_t chip_id);      /* 置调试域某芯片位，不清其他调试位 */
void ChipFlag_RemoveDebug(uint8_t chip_id);   /* 清调试域某芯片位，不动其他调试位 */



#endif