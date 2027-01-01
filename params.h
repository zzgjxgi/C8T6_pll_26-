#ifndef __PARAMS_H
#define __PARAMS_H
#include <stdint.h>

// 数据传递标志与变量
extern volatile uint8_t  freq_ready;
extern volatile uint8_t  volt_ready;
extern volatile uint32_t output_freq;
extern volatile uint32_t output_volt;

// 状态标志
extern uint8_t  g_system_mode;
extern uint8_t  scan_output_mode;

// 普通频谱和扫频细分模式定义
extern uint8_t g_system_mode;//频谱和扫频细分模式变量



#define MODE_SPECTRUM        0   //普通频谱模式（单纯接收）
#define MODE_SWEEP           1   //普通扫频模式（收发同时进行
#define MODE_SPECTRUM_STATIC 2   // 单点频谱模式
#define MODE_SWEEP_STATIC    3   // 单点扫频模式


//总初始化
void System_Init(void);

//定时器中断声明，非阻塞延时声明，状态机时间指针声明
extern uint8_t Scan_Task_IsReady(void);
extern uint8_t Check_Delay_Us(uint32_t *last_tick, uint32_t delay_us);

extern uint32_t scan_tick;  //扫描状态机时间地址指针声明
extern uint32_t va_tick;    //矢量状态机时间地址指针声明
extern uint32_t ffs_tick;   //快速频率扫描状态机时间地址指针声明
extern uint32_t vc_tick;    //快速频率扫描状态机时间地址指针声明
extern uint32_t chip_tick;  //芯片连续调试状态机时间地址指针
extern uint32_t single_tick;//单点扫描
extern uint32_t chip_debug_tick;//CTR芯片连续测试限速

//芯片连续调试调度函数的变量	
extern volatile uint8_t chip_debug_type;
extern volatile uint32_t chip_debug_freq_khz;
extern volatile uint32_t chip_debug_count;
extern volatile uint8_t chip4351_debug_type;//4351独立通道发射，避免影响其他芯片工作
extern volatile uint32_t chip4351_debug_freq_khz ;//4351独立通道发射，避免影响其他芯片工作
extern volatile uint32_t chip1504_debug_freq_khz ;//4351独立通道发射，避免影响其他芯片工作

// ------扫描状态机的步骤控制-----
extern uint8_t scan_step;   // 步骤控制变量

// ---------扫频和频谱的当前频率变量--------
extern volatile uint32_t scan_current_val;

// ---------矢量分析的当前频率变量--------
extern uint32_t va_current_freq;   // 矢量分析当前频率 (kHz)

// ---------快速频率扫描的当前频率变量--------
extern uint32_t ffs_current_freq;    // 快速频率扫描当前频率 (kHz)

//
extern uint32_t single_freq;//单点扫描频率



/* ============== 状态机步骤枚举各自独立 ================= */

// --------频谱扫描步骤枚举------
enum {
    STEP_IDLE = 0,   // 空闲，返回主循环
    STEP_FREQ,       // 频率递增
    STEP_PLL,        // 写PLL + 锁相等待
    STEP_ADC,        // 读ADC + 计算电压（暂未启用）
    STEP_SEND,       // 调用Serial_Output发送（暂未启用）
    STEP_MAX
};

//-----------单点扫描步骤枚举（待完成）----------------
enum {
    single_step_IDLE = 0,
    single_step_FREQ,
    single_step_PLL,
    single_step_ADC,
    single_step_SEND,
};

// ---------矢量分析步骤枚举--------
enum {
    VA_STEP_IDLE = 0,   // 空闲，等待启动命令
    VA_STEP_FREQ,       // 频率递增
    VA_STEP_PLL,        // 写 PLL + 锁相等待
    VA_STEP_ADC,        // 读取 PB1 电压
    VA_STEP_SEND,       // 调用 Serial_Output 发送
    VA_STEP_MAX
};

// ---------快速频率扫描步骤枚举--------
enum {
    FFS_STEP_IDLE = 0,   // 空闲，等待启动命令
    FFS_STEP_FREQ,       // 频率递增
    FFS_STEP_PLL,        // 写 4351PLL + 锁相等待
    FFS_STEP_ADC,        // 读取 PB1 电压
    FFS_STEP_SEND,       // 调用 Serial_Output 发送
};

//-----------矢量校准步骤枚举----------------
typedef enum {
    CAL_IDLE = 0,
    CAL_INIT,
    CAL_SET_FREQ,
    CAL_WAIT,
    CAL_READ,
    CAL_FINISH
} CalStep_t;

//矢量分析、矢量校准、单点扫描状态机（函数）声明
void Vector_Analysis_Process(void);
void Vector_Calibrate_Process(void);
void Fast_Frequency_Scanning_Process(void);//����Ƶ��ɨ��
void single_Scan_Process(void);

//参数请求刷新的中间函数
void Params_RequestSend(void);

//
void Params_Tx_StateMachine(void);//CTR命令时 先发送参数帧的状态机

//矢量分析、矢量校准、快速频率扫描、单点扫描步骤控制声明
extern uint8_t cal_step;   // ��� cal_step �� scan.c �ж���Ϊȫ��
extern uint8_t va_step;
extern uint8_t ffs_step;
extern uint8_t single_step;

/* ==================== 矢量校准相关（矢量分析专用） ==================== */
#define CAL_POINTS       500          // 校准点数 占用内存，比如500*2字节
#define VOLT_OFFSET      1000         // 上传电压偏移量 (mV)

extern int16_t  cal_volt[CAL_POINTS]; // 归一化校准电压表

extern uint32_t cal_start_khz;        // 矢量校准数组内的起始频率
extern uint32_t cal_end_khz;          // 矢量校准数组内的终止频率
extern uint16_t cal_point_count;      // 矢量校准的点数（初始值500点）



extern uint32_t va_cal_index;   // 当前频率对应的校准表编号

//毫秒时间戳
void PrintTime_ms(uint32_t ms);
// params.h
//extern volatile uint8_t uart_tx_emergency_stop;
void Safe_SystemReset(void);
////////
//uint32_t Get_Us_Tick(void);//非阻塞声明，供事件错误码上传调用

//步长处理函数，从命令层分离出来
void Params_SetScanStep(uint32_t step);

//起止频率，全局变量，承接命令模块的起止频率参数
void Scan_Set_Range(uint32_t start_khz, uint32_t end_khz);

//收信发信 延时参数
extern uint32_t tx_lock_delay_ms;
extern uint32_t rx_lock_delay_ms;

//
void Params_Manager_Send(void);//请求变量发送
void Params_SetFRef (uint32_t fref_hz);//FR参考频率
void Params_SetPdFreq(uint32_t p1); //其他芯片鉴相器频率 从命令层分离到参数管理
void Update_R_VAL ();//刷新参考分频系数
uint16_t Params_CheckPoints(void);//检查扫描点数的合理性函数 供调用

//命令宏互斥
// params.h
typedef enum {
    SYS_LEGACY = 0,
    SYS_MODERN = 1
} SystemType_t;

extern SystemType_t g_system_type;;//系统模式（新ADF4351芯片,旧系统145158

//DB23λ��������
extern uint8_t adf4351_db23;    // 只声明，不赋值 DB23 默认基波反馈

//4351ϸ��������
extern uint32_t adf4351_channel_spacing;

//��ɱõ�������
extern uint8_t adf4351_charge_pump_code;   // 0~15

//������Ƶ��ѡ��
extern uint16_t adf4351_r_div;   // R 分频值（默认 125分频200KC）

//4351���ʵ���
extern uint8_t adf4351_power_code;   // 0~3，对应 -4, -1, +2, +5 dBm

/* ============================================================
 * 参数编号表（20个，对应参数帧中 20 × uint32）
 * ============================================================ */
#define PARAM_IDX_SCAN_START_VAL        0
#define PARAM_IDX_SCAN_END_VAL          1
#define PARAM_IDX_SCAN_STEP_KHZ         2
#define PARAM_IDX_USER_SCAN_STEP_KHZ    3
#define PARAM_IDX_CURRENT_FREQ          4
#define PARAM_IDX_TX_FREQ_KHZ           5
#define PARAM_IDX_TX_OFFSET_KHZ         6
#define PARAM_IDX_TX_LOCK_DELAY_US      7
#define PARAM_IDX_RX_LOCK_DELAY_US      8
#define PARAM_IDX_PRESCALER_P           9
#define PARAM_IDX_IF1                   10
#define PARAM_IDX_R_VAL                 11
#define PARAM_IDX_F_REF                 12
#define PARAM_IDX_CURRENT_BAND_INDEX    13
#define PARAM_IDX_PD_FREQ_HZ            14
#define PARAM_IDX_CHIP_FLAG               15
#define PARAM_IDX_PARAM_16              16
#define PARAM_IDX_PARAM_17              17
#define PARAM_IDX_PARAM_18              18
#define PARAM_IDX_PARAM_19              19

#define PARAM_COUNT                     20
#define PARAM_FRAME_LEN                 80     /* 20 × 4 */

/* ============================================================
 * 参数结构体（20 × uint32_t，天然4字节对齐，无需 packed）
 * ============================================================ */
typedef struct {
    uint32_t p_scan_start_val;        /* 0  */
    uint32_t p_scan_end_val;          /* 1  */
    uint32_t p_scan_step_khz;         /* 2  */
    uint32_t p_user_scan_step_khz;    /* 3  */
    uint32_t p_current_freq;          /* 4  */
    uint32_t p_tx_freq_khz;           /* 5  */
    uint32_t p_tx_offset_khz;         /* 6  */
    uint32_t p_tx_lock_delay_us;      /* 7  */
    uint32_t p_rx_lock_delay_us;      /* 8  */
    uint32_t p_PRESCALER_P;           /* 9  */
    uint32_t p_IF1;                   /* 10 */
    uint32_t p_R_VAL;                 /* 11 */
    uint32_t p_F_REF;                 /* 12 */
    uint32_t p_current_band_index;    /* 13 */
    uint32_t p_pd_freq_hz;            /* 14 */
    uint32_t p_chip_flag;             /* 15 芯片活动位图*/
    uint32_t p_param_16;              /* 16 */
    uint32_t p_param_17;              /* 17 */
    uint32_t p_param_18;              /* 18 */
    uint32_t p_param_19;              /* 19 */
} param_t;
/* ============================================================
 * 全局参数实例
 * ============================================================ */
extern volatile param_t g_params;

/**************************************
*宏映射这14个残留纳入参数帧管理
*
*随时可增加
**************************************/
#define scan_start_val      g_params.p_scan_start_val   //起始频率
#define scan_end_val        g_params.p_scan_end_val     //终止频率
#define scan_step_khz       g_params.p_scan_step_khz
#define user_scan_step_khz  g_params.p_user_scan_step_khz
#define current_freq        g_params.p_current_freq
#define tx_freq_khz         g_params.p_tx_freq_khz
#define tx_offset_khz       g_params.p_tx_offset_khz
#define tx_lock_delay_us    g_params.p_tx_lock_delay_us
#define rx_lock_delay_us    g_params.p_rx_lock_delay_us
#define PRESCALER_P         g_params.p_PRESCALER_P
#define IF1                 g_params.p_IF1
#define R_VAL               g_params.p_R_VAL
#define F_REF               g_params.p_F_REF
#define current_band_index  g_params.p_current_band_index
#define pd_freq_hz          g_params.p_pd_freq_hz
#define chip_flag           g_params.p_chip_flag

/* ============================================================
 * 函数声明
 * ============================================================ */
void     Params_Init(void);
void     Params_Snapshot(param_t *dst);
void     Params_SendFrame(void);
uint16_t Params_CRC16(const uint8_t *data, uint16_t len);

#endif