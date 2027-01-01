#include "params.h"
#include "stm32f10x.h"
#include "usart1_adc.h"
#include "pll_driver.h"
#include "dac_mc144110.h"
#include "help_text.h"
#include "adf4351.h"
#include "pin_config.h"
#include "stm32f10x_usart.h"
#include "stm32f10x.h"
#include "stm32f10x_iwdg.h"  
#include <stddef.h>          // 提供 NULL
#include "misc.h"
#include "cal_flash.h"
#include <string.h>
#include "flags_manager.h"
#include "events.h"

/**********************************************
//14参数纳入参数帧管理，改为结构他，宏映射
//
// ==================== 全局变量定义 ====================
uint32_t scan_start_val = 100000;//扫描起始频率(kc)，min
uint32_t scan_end_val   = 200000;//扫描起始频率(kc)，max
uint16_t scan_step_khz  = 100;//扫描步长（kc）
uint16_t user_scan_step_khz = 100;//当前扫描步长（kc）

uint32_t current_freq = 145000;//上电默认频率（kc）
uint32_t tx_freq_khz  = 145000;//上电默认发射频率（kc）
int16_t  tx_offset_khz = 0;//发射频率偏移量（kc）

uint32_t tx_lock_delay_us = 0;//发射延时
uint32_t rx_lock_delay_us = 0;//发射延时

uint16_t PRESCALER_P = 64;//预分频模数
uint32_t IF1  = 45100000UL;//接收中频（Hz）
uint16_t R_VAL = 2880;//R分频系数
uint32_t F_REF = 14400000UL;//PLL参考时钟频率（Hz）
uint8_t  current_band_index = 1;//
*/

volatile uint32_t scan_current_val = 0;//扫描状态机中的当前频点，抽出作为全局变量，作为集中启动的参数
uint8_t  g_system_mode     = MODE_SWEEP;//扫描工作模式
uint8_t  scan_output_mode  = 3;//扫描时adc采样输出模式

volatile uint8_t  freq_ready  = 0;//
volatile uint8_t  volt_ready  = 0;//
volatile uint32_t output_freq = 0;//串口上传数据帧中的频率数据（形参）
volatile uint32_t output_volt = 0;//串口上传数据帧中的电压数据（形参）

/////////
//芯片连续调试调度函数的变量	
// 定义全局变量（实际分配内存）

volatile uint8_t chip_debug_type = 0;        // 调试的芯片型号
volatile uint32_t chip_debug_freq_khz = 0;   // 芯片调试的频率（形参，单位：kHz）
volatile uint32_t chip_debug_count = 0;// 芯片连续调试的次数（形参，单位：kHz）
volatile uint8_t chip4351_debug_type;//4351独立通道发射，避免影响其他芯片工作
volatile uint8_t chip1504_debug_type;//1504独立通道发射，避免影响其他芯片工作
volatile uint32_t chip4351_debug_freq_khz ;//4351独立通道发射，避免影响其他芯片工作
volatile uint32_t chip1504_debug_freq_khz ;//1504独立通道发射，避免影响其他芯片工作



// 扫描状态机的步骤控制变量定义
uint8_t scan_step = STEP_IDLE;   // 初始空闲

//矢量分析步骤变量
uint8_t va_step = VA_STEP_IDLE;        // 初始空闲
//矢量分析状态标志

//快速频率扫描步骤变量
uint8_t ffs_step = FFS_STEP_IDLE;        // 初始空闲
//单点扫描步骤
uint8_t single_step = 0; // 初始空闲
//快速频率扫描状态标志

uint32_t va_current_freq = 0;////矢量分析状态机内的当前频率变量--------

uint32_t ffs_current_freq = 0;// 快速频率扫描状态机内的当前频率变量--------

/* ==================== 矢量校准变量定义 ==================== */
int16_t  cal_volt[CAL_POINTS] = {0};

uint32_t cal_start_khz = 0;// 矢量校准数组内的起始频率
uint32_t cal_end_khz = 0;// 矢量校准数组内的终止频率
uint16_t cal_point_count = 0;//// 矢量校准的点数（初始值500点）


uint32_t va_cal_index = 0;//矢量校准频点电压数组标号指针



//
uint32_t tx_lock_delay_ms = 0;
uint32_t rx_lock_delay_ms = 0;

// ==================== 单点频率扫描变量 ====================

uint32_t single_freq;//单点扫描频率
//uint8_t single_step;//单点步骤变量 （待完成）

// ==================== 调试用全局变量 ====================
static uint32_t sys_ms = 0;          // SysTick 毫秒计数器
static uint32_t last_tick_us = 0;    // DWT 上一次计数值
static uint32_t last_tick_ms = 0;    // PrintTime_ms 上一次毫秒值
static uint8_t  first_ms_call = 1;   // PrintTime_ms 首次调用标志


//


//===================基础函数:定时，延时，时间戳===================

//定义非阻塞延时,匹配状态机，在此定义之后在H文件声明
//增加状态机：注意先定义后声明
uint32_t scan_tick = 0;//扫描状态机时间地址指针
uint32_t va_tick = 0;//矢量状态机时间地址指针
uint32_t ffs_tick = 0;//快速频率扫描状态机时间地址指针
uint32_t vc_tick = 0;//校准状态机时间地址指针
uint32_t chip_tick = 0;//芯片连续调试状态机时间地址指针
uint32_t single_tick = 0;//单点扫描状态机时间地址指针
uint32_t chip_debug_tick = 0;   /* 芯片连续调试调度计时，CTR芯片连续测试限速 */


// ----------- SysTick 中断服务函数 对接标准库函数 为时间戳提供时钟----------------
void SysTick_Handler(void) {
    sys_ms++;   // 每 1ms 递增一次
}

// ==================== 初始化 ====================
void Debug_Init(void) {
    // 启动 DWT 周期计数器（微秒级计时）
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;//对接标准库函数
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_tick_us = 0;
    // 启动 SysTick，每 1ms 中断一次（72MHz 时钟下计数值为 72000）
    SysTick_Config(72000);
}
// ---------获取当前微秒时间戳（基于 CPU 周期计数）-------
uint32_t Get_Us_Tick(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000);
}



/*//============非阻塞延时检查（用于状态机）==================
*
*采用指针，可扩展状态机---------------
*注意：  *last_tick指针，由外部&scan_tick，&va_tick 和 &ffs_tick 等业务指向
*由主循环 Check_Delay_Us 调用，带参数：（指针,微秒）
*
------------------------------------------------------------*/
uint8_t Check_Delay_Us(uint32_t *last_tick, uint32_t delay_us)
{
    uint32_t now = Get_Us_Tick();
    if ((now - *last_tick) >= delay_us) {
        *last_tick = now;
        return 1;
    }
    return 0;
}
//====================延时函数=================
// 阻塞微秒延时
void delay_us(uint32_t us)
{
    uint32_t start = Get_Us_Tick();
    while ((Get_Us_Tick() - start) < us);
}

// 阻塞毫秒延时
void delay_ms(uint32_t ms)
{
    delay_us(ms * 1000);
}

// ==================== 打印微秒级时间戳 ====================
//微妙级
void PrintTime_us(uint8_t label) {
    uint32_t now = DWT->CYCCNT;
    uint32_t diff_us = (now - last_tick_us) / 72;  // 72 MHz → 1 tick = 13.9 ns
    last_tick_us = now;

    USART1_SendString("[us-");
    USART1_SendNum((uint32_t)label, NULL, "] now=");
    USART1_SendNum(now / 72, NULL, " us, +");
    USART1_SendNum(diff_us, NULL, " us\r\n");
}
// ==================毫秒级时间戳 ====================
void PrintTime_ms(uint32_t label) {
    uint32_t now_ms = sys_ms;
    uint32_t diff_ms = 0;

    if (first_ms_call) {
        first_ms_call = 0;
    } else {
        diff_ms = now_ms - last_tick_ms;
    }
    last_tick_ms = now_ms;

    USART1_SendString("[ms-");
    USART1_SendNum((uint32_t)label, NULL, "] now=");
    USART1_SendNum(now_ms, NULL, " ms, +");
    USART1_SendNum(diff_ms, NULL, " ms\r\n");
}


//=================单片机强制复位（软件复位方式）=======================
// 函数定义：具体的复位操作
void Safe_SystemReset(void)
{
    // 1. 关闭总中断，防止干扰
  //  __disable_irq();
	// 将 __disable_irq(); 替换为
__set_FAULTMASK(1);

    // 2. 【核心】硬件复位 USART1 整个外设（清空所有状态标志）
    RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;   // 拉低复位线
    __NOP(); __NOP(); __NOP(); __NOP();        // 短暂延时，确保硬件生效
    RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;  // 释放复位，外设已归零

    // 3. 双重保险：读取 SR 和 DR，清掉残余标志
    (void)USART1->SR;
    (void)USART1->DR;

    // 4. 内存屏障指令，保证上面的寄存器写操作已实际完成
    __DSB();
    __ISB();

    // 5. 执行系统内核复位
    NVIC_SystemReset();

    // 6. 兜底死循环（正常情况下不会执行到这里）
    while(1);
		// 在 RCC->APB2RSTR 操作之前，加入以下代码
RCC->APB1ENR = 0;
RCC->APB2ENR = 0;
RCC->AHBENR = 0;
SCB->AIRCR = 0x05FA0004; 
}


//=====================看门狗======================
// IWDG 初始化：设置超时时间约为 1 秒（基于 32kHz LSI）
void IWDG_Init(void)
{
    // 1. 使能写访问（使用正确的函数名）
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);  // 启用写访问[reference:2]

    // 2. 设置预分频器：64分频
    IWDG_SetPrescaler(IWDG_Prescaler_64);

    // 3. 设置重装载值：500
    IWDG_SetReload(500);

    // 4. 重装载计数器（喂狗）
    IWDG_ReloadCounter();

    // 5. 启动 IWDG
    IWDG_Enable();
}



//命令模块相关
SystemType_t g_system_type = SYS_LEGACY; // 默认旧系统模式145158

// DB23位操作
uint8_t adf4351_db23 = 1; // 定义并初始化 DB23 默认基波反馈
//4351细步进定义
uint32_t adf4351_channel_spacing = 0; // 默认0，使用固定MOD=4095

//电荷泵电流调整
uint8_t adf4351_charge_pump_code = 8; // 默认编码2（对应0.975mA）

//鉴相器频率选择
uint16_t adf4351_r_div = 100; // 默认100（PFD = 250kHz鉴相器频率高噪声明显小）

//4351功率调整
uint8_t adf4351_power_code = 1;   // 默认 -1 dBm

//
/****************************************************************
* 改进参数管理机制
*
*
*
*/

/* ============================================================
 * 全局参数实例
 * ============================================================ */

volatile param_t g_params;//结构体

//
uint16_t Params_CRC16(const uint8_t *data, uint16_t len)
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

//
void Params_Init(void)
{
    scan_start_val      = 150000;
    scan_end_val        = 450000;
    scan_step_khz       = 25;
    user_scan_step_khz  = 25;
    current_freq        = 150000;
    tx_freq_khz         = 150000;
    tx_offset_khz       = 0;
    tx_lock_delay_us    = 0;
    rx_lock_delay_us    = 0;
    PRESCALER_P         = 64;
    IF1                 = 45100000UL;
    R_VAL               = 2880;
    F_REF               = 14400000UL;
    current_band_index  = 1;
    pd_freq_hz = 5000;      /* 鉴相频率默认 5000 Hz */
    chip_flag = 0;
    /* 预留字段，无宏，直接用 g_params */
    g_params.p_param_16 = 0;
    g_params.p_param_17 = 0;
    g_params.p_param_18 = 0;
    g_params.p_param_19 = 0;
}
//参数Params  快照P Snapshot
void Params_Snapshot(param_t *dst)
{
    memcpy(dst, (const void *)&g_params, sizeof(param_t));
}

void Params_SendFrame(void)
{
    uint8_t  buf[85];
    param_t  snap;
    uint16_t crc;
    uint16_t idx = 0;
    Params_Snapshot(&snap);
	    // ★ 打印快照内容
/* ★ 临时调试：打印快照内容 */
	/*
USART1_SendString("=== SNAPSHOT ===\r\n");

USART1_SendString("IF1 = ");
USART1_SendHex(snap.IF1, 8);        // 8位十六进制
USART1_SendString("\r\n");

USART1_SendString("R_VAL = ");
USART1_SendHex(snap.R_VAL, 8);
USART1_SendString("\r\n");

USART1_SendString("F_REF = ");
USART1_SendHex(snap.F_REF, 8);
USART1_SendString("\r\n");

USART1_SendString("band = ");
USART1_SendHex(snap.current_band_index, 8);
USART1_SendString("\r\n");

USART1_SendString("sizeof = ");
USART1_SendHex((uint32_t)sizeof(param_t), 2);
USART1_SendString("\r\n");

USART1_SendString("=== END ===\r\n");
///////////
*/
	buf[idx++] = 0xCC;
    buf[idx++] = 0xDD;
    buf[idx++] = (uint8_t)sizeof(param_t);

    memcpy(&buf[idx], &snap, sizeof(param_t));
    idx += sizeof(param_t);

    crc = Params_CRC16(buf, idx);
    buf[idx++] = (uint8_t)(crc & 0xFF);
    buf[idx++] = (uint8_t)((crc >> 8) & 0xFF);
		
		///////////
		 /* ★ 临时调试：发送前的idx */
		 /*
    USART1_SendString("idx_before_send = ");
    USART1_SendHex((uint32_t)idx, 2);
    USART1_SendString("\r\n");
*/
    UART1_SendBuffer(buf, (uint8_t)idx);
		
		/////////////
		
		    /* ★ 临时调试：发送后的idx */
				/*
    USART1_SendString("idx_after_send = ");
    USART1_SendHex((uint32_t)idx, 2);
    USART1_SendString("\r\n");
		*/
}

//参数帧发送的调度函数：对接主循环与发送函数
//由各处的 params_dirty = 1  主循环轮询本函数   触发Params_SendFrame发送参数
void Params_Manager_Send(void)  // 或者 Params_Manager_Send
{
	if (Params_Send_Flag) {
        Params_Send_Flag = 0;       
        Params_SendFrame();   /* 发参数帧 */
        }
}
//
void Params_RequestSend(void) //参数请求刷新的中间函数置位标志
{
    Params_Send_Flag = 1;
}

//修改公共参数
//修改参考晶体频率
void Params_SetFRef(uint32_t Refer_Freq_hz)
{
    uint8_t  has_error = 0;
    uint16_t err_code  = 0;

    /* 1. 校验 */
    if (Refer_Freq_hz > 50000000UL) {
        has_error = 1;
        err_code  = EVENT_PARAM_FREF_OUT_OF_RANGE;
    }

    /* 2. 正确才写参数、刷新分频系数 */
    if (!has_error) {
        g_params.p_F_REF = Refer_Freq_hz;
        Update_R_VAL();
    }

    /* 3. 事务结束，错误才立标上报 */
    if (has_error) {
        Event_Report(err_code, PARAM_IDX_F_REF, Refer_Freq_hz);//还可以适当后移
    }
}
//刷新参考分频系数：参考频率变化时，鉴相器频率变化时
void Update_R_VAL(void)
{
    uint32_t r;

    if (pd_freq_hz == 0) {
        USART1_SendString("Error: pd_freq_hz is 0\r\n");
        return;
    }

    r = F_REF / pd_freq_hz;

    if (r < 8 || r > 16383) {
        USART1_SendString("Warning: R_VAL out of range, not updated\r\n");
        return;   /* 不写入，等上位机改参数后重做 */
    }

    R_VAL = r;
}

//起止频率（扫描范围：起始频率 终止频率 ： 从命令模块 R命令传递而来）
void Scan_Set_Range(uint32_t start_khz, uint32_t end_khz) 
{
    scan_start_val = start_khz; //起始频率，在参数模块定义，值从命令模块解析而来
    scan_end_val = end_khz;     //终止频率，在参数模块定义，值从命令模块解析而来

    // USART1_SendString("Scan_Set_Rang scan_start_val，scan_end_val: ");
    // USART1_SendNum(scan_start_val, NULL, ",");
    // USART1_SendNum(scan_end_val, NULL, "\r\n");
}

//步长处理 中间函数，从命令层分离出来
void Params_SetScanStep(uint32_t step)
{
    /* 1. 校验 */
    if (step < 1 || step > 10000) {
        Event_Report(EVENT_PARAM_STEP_OUT_OF_RANGE, PARAM_IDX_SCAN_STEP_KHZ, step);
        return;
    }

    /* 2. 值没变，什么都不做 */
    if (step == scan_step_khz) {
        return;
    }

    /* 3. 写参数 */
    scan_step_khz      = step;
    user_scan_step_khz = step;

    /* 4. 参数变更，校准失效 */
    cal_valid_flag = 0;

    /* 5. 刷新派生值 */
    Update_R_VAL();

    /* 6. 成功回传 */
    Params_RequestSend();
}

//其他芯片鉴相器频率 从命令层分离到参数管理
void Params_SetPdFreq(uint32_t p1)
{
    /* 1. 校验 */
    if (p1 < 1000 || p1 > 50000) {
        Event_Report(EVENT_PARAM_PD_OUT_OF_RANGE, PARAM_IDX_PD_FREQ_HZ, p1);
        return;
    }

    /* 2. 值没变，什么都不做 */
    if (p1 == pd_freq_hz) {
        return;
    }

    /* 3. 写参数、刷新 */
    pd_freq_hz = p1;
    Update_R_VAL();

    /* 4. 成功回传 */
    Params_RequestSend();
}

//检查扫描点数的合理性函数 供调用
/* 返回 0 表示通过，非 0 返回错误码 */
uint16_t Params_CheckPoints(void)
{
    uint32_t points;

    if (scan_step_khz == 0) {
        return EVENT_PARAM_STEP_OUT_OF_RANGE;   /* 兜底，防除零 */
    }

    points = (scan_end_val - scan_start_val) / scan_step_khz + 1;

    if (points > 5000) {
        return EVENT_PARAM_SWEEP_POINTS_OVERFLOW;
    }

    return 0;
}



/* ============================================================
 * 参数帧发送状态机 
 * 只负责：组帧、启动发送、等TC、置辅助标志
 * 不碰写芯片
 * 解决CTR命令连续调试 报告无芯片问题
 * ============================================================ */

#define PARAM_TX_TIMEOUT_US   25000UL   /* 25ms 超时 */

typedef enum {
    PARAM_TX_IDLE = 0,      /* 空闲，等请求 */
    PARAM_TX_WAIT_TC,       /* 已启动发送，等TC或超时 */
} ParamTxStep_t;

static ParamTxStep_t param_tx_step = PARAM_TX_IDLE;
static uint32_t      param_tx_start_tick = 0;

void Params_Tx_StateMachine(void)
{
    switch (param_tx_step) {

        case PARAM_TX_IDLE:
            if (Params_Send_Flag) {
                /* 清TC，防止上一次残留 */
                USART_ClearFlag(USART1, USART_FLAG_TC);   // USART_FLAG_TC：SET 是 1，RESET 是 0

                /* 组帧 + 启动发送（内部逻辑不变） */
                Params_SendFrame();

                /* 记录启动时刻 */
                param_tx_start_tick = Get_Us_Tick();

                param_tx_step = PARAM_TX_WAIT_TC;
            }
            break;

        case PARAM_TX_WAIT_TC:
            if (USART_GetFlagStatus(USART1, USART_FLAG_TC) == SET) {
                /* 正常完成 注意：SET 就是 1，RESET 就是 0*/
                Params_Send_Flag = 0;
                params_tx_done_flag = 1;     /* 允许写芯片 */
                param_tx_step = PARAM_TX_IDLE;
            } else if ((Get_Us_Tick() - param_tx_start_tick) >= PARAM_TX_TIMEOUT_US) {
                /* PARAM_TX_TIMEOUT_US是超时阈值。超时兜底：仍置辅助标志，避免连续调试死锁 */
                Params_Send_Flag = 0;
                params_tx_done_flag = 1;
                Event_Report(EVENT_PARAM_TX_TIMEOUT, EVENT_PARAM_NONE, 0);
                param_tx_step = PARAM_TX_IDLE;
            }
            /* 未完成且未超时，保持等待，回主循环 */
            break;

        default:
            param_tx_step = PARAM_TX_IDLE;
            break;
    }
}

// ==================== 系统集中初始化初始化 ====================
void System_Init(void) {
    Board_GPIO_Init();// 0. 集中配置所有 GPIO（必须最先执行）
		Debug_Init();  
		USART1_Init();
	  ADC1_Init();
		PLL_HW_Init();
		DAC_mc14410_Init();
		ADF4351_Init();
	  Show_Help();
	  IWDG_Init();
	  delay_ms(50);
	  Cal_Flash_Init();
		Params_Init();          // 上电初始化默认值
		Params_RequestSend();   //上电请求发送 
			  
}