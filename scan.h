#ifndef __SCAN_H
#define __SCAN_H

#include <stdint.h>

// 系统工作模式（扫描层使用）
#define MODE_SPECTRUM        0
#define MODE_SWEEP           1
#define MODE_SPECTRUM_STATIC 2
#define MODE_SWEEP_STATIC    3

/* 单点扫描步骤枚举 */
enum {
    SINGLE_STEP_IDLE = 0,
    SINGLE_STEP_FREQ,
    SINGLE_STEP_PLL,
    SINGLE_STEP_ADC,
    SINGLE_STEP_SEND,
};

// 外部变量声明（扫描相关
extern uint8_t  g_system_mode;

//extern uint32_t scan_start_val;
//extern uint32_t scan_end_val;

//extern uint16_t user_scan_step_khz;

extern uint32_t tx_lock_delay_ms;
//extern uint32_t tx_lock_delay_us;
extern uint32_t rx_lock_delay_ms;
//extern uint32_t rx_lock_delay_us;




// 函数声明


void Scan_Start(void);
void Scan_Stop(void);
void Scan_Process(void);
//void Set_Scan_Step(uint16_t step); //已经分离到参数管理模块
uint16_t Get_Scan_Step(void);
void VA_Prepare(void);//SV命令预处理 从命令层分离出来
void FFS_Prepare(void);//SF命令预处理 从命令层分离出来
void VA_Cal_Prepare(void);//Su命令预处理 从命令层分离出来
void single_Scan_Process(void);//单点扫描状态机 PJ SJ，从命令层和普通扫描分离出来
void SJ_Prepare(uint32_t freq);//SJ预处理函数
void PJ_Prepare(uint32_t freq);//PJ预处理函数
void SJ_Prepare(uint32_t freq);//SJ预处理函数

// 扫频输出信号控制（B号机）
void TX_RX_SWITCH_B_TX_ON(void);
void TX_RX_SWITCH_B_TX_OFF(void);

#endif /* __SCAN_H */