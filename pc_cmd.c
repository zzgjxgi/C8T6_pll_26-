#include "pc_cmd.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include "pll_driver.h"
#include "usart1_adc.h"
#include "params.h"
#include  "adf4351.h"
#include "dac_mc144110.h"
#include "help_text.h"
#include "chip_test.h"
#include "scan.h"
#include "pin_config.h" // 集中后的引脚定义与初始化
#include "cal_flash.h"
#include "flags_manager.h"
#include "events.h"

// extern int16_t tx_offset_khz;
extern uint8_t scan_output_mode;
extern SystemType_t g_system_type; // 定义在 params.c

#define CMD_BUF_MAX_LEN 64
static uint8_t cmd_buf[CMD_BUF_MAX_LEN];
static uint8_t cmd_len = 0;

// ==================== 命令类别枚举 ====================
typedef enum
{
    CAT_COMMON = 0,
    CAT_LEGACY = 1,
    CAT_MODERN = 2
} CmdCategory_t;

// ==================== 参数方案枚举 ====================
typedef enum
{
    PARAM_NONE,       // 无参数
    PARAM_U8,         // 1 个 uint8
    PARAM_U32,        // 1 个 uint32
    PARAM_U16,        // 1 个 uint16
    PARAM_I16,        // 1 个 int16
    PARAM_U32_U32,    // 2 个 uint32（逗号分隔）
    PARAM_U8_U32,     // uint8, uint32
    PARAM_U8_U32_U32, // uint8, uint32, uint32
    PARAM_U8_U8_U8,   // uint8, uint8, uint8（寄存器位操作）
} ParamScheme_t;

// ==================== 命令条目结构 ====================
typedef struct
{
    const char *keyword;
    CmdCategory_t category;
    void (*func)(uint32_t p1, uint32_t p2, uint32_t p3);
    ParamScheme_t param_scheme;
    uint8_t extra;
    const char *help;
} CmdEntry_t;

// ==================== 解析工具函数声明 ====================
static uint32_t parse_uint32(const char *s);
static uint8_t parse_uint8(const char *s);
static uint16_t parse_uint16(const char *s);
static int16_t parse_int16(const char *s);
static uint8_t parse_two_uint32(const char *s, uint32_t *a, uint32_t *b);
static uint8_t parse_uint8_uint32(const char *s, uint8_t *u8, uint32_t *u32);
static uint8_t parse_uint8_uint32_uint32(const char *s, uint8_t *u8, uint32_t *a, uint32_t *b);
static uint8_t parse_u8_u8_u8(const char *s, uint8_t *a, uint8_t *b, uint8_t *c);
// static void USART1_SendHex(uint32_t val, uint8_t digits);

// ==================== 处理器函数声明 ====================
static void Cmd_Help(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Status(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Params(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Flags(uint32_t p1, uint32_t p2, uint32_t p3);

static void Cmd_Clear(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Stop(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Sys_Legacy(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Sys_Modern(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_B_Query(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_B_Switch(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Step(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_ChannelSpacing(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_RDiv(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Offset(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_ChargePump(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Range(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Spectrum(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Spectrum_Single(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Sweep(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Sweep_Single(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CX(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_TX_Delay(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_RX_Delay(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_TX_Delay_MS(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_RX_Delay_MS(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_ADF4351(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CR(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CW(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CTP_Plus(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CTP_Minus(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CTP_Query(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_CTP_Set(uint32_t p1, uint32_t p2, uint32_t p3);
static void print_power(uint8_t code);
static void Cmd_Cal_Query(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Cal_Load(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_SetPdFreq(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_Refer_SetFreq(uint32_t p1, uint32_t p2, uint32_t p3);
static void Cmd_ChipTest(uint32_t p1, uint32_t p2, uint32_t p3);//定义CT命令中间函数
static void Cmd_Stop_OTHER(uint32_t p1, uint32_t p2, uint32_t p3);//定义停止类命令
static void Cmd_Transmit(uint32_t p1, uint32_t p2, uint32_t p3);//指定芯片发射
static void CMD_ChipTest_SetFreqRepeat(uint32_t p1, uint32_t p2, uint32_t p3);//CTR
static void CMD_ChipTest_SetFreqRepeat_CTC(uint32_t p1, uint32_t p2, uint32_t p3);//CTC


// ==================== 路由表定义 ====================
static const CmdEntry_t cmd_table[] = {
    // ===== 共用命令 =====
    {"H", CAT_COMMON, Cmd_Help, PARAM_NONE, 0, "H - Show command list"},
    {"HT", CAT_COMMON, (void *)Show_Help, PARAM_NONE, 0, "HT - Show hardware help"},
    {"Z", CAT_COMMON, Cmd_Status, PARAM_NONE, 0, "Z - Query status"},
    {"P", CAT_COMMON, Cmd_Params, PARAM_NONE, 0, "P - Params"},
    {"G", CAT_COMMON, Cmd_Flags, PARAM_NONE, 0, "G - Flags"},

    {"RST", CAT_COMMON, (void *)Cmd_SystemReset, PARAM_NONE, 0, "RST - Reset system"},
    {"CLR", CAT_COMMON, Cmd_Clear, PARAM_NONE, 0, "CLR - Clear waveform"},
    {"SYS0", CAT_COMMON, Cmd_Sys_Legacy, PARAM_NONE, 0, "SYS0 - Switch to legacy mode"},
    {"SYS1", CAT_COMMON, Cmd_Sys_Modern, PARAM_NONE, 0, "SYS1 - Switch to modern mode"},

    // ===== 传统芯片命令 =====

    {"BD", CAT_LEGACY, Cmd_B_Query, PARAM_NONE, 0, "BD - Query band"},
    {"B", CAT_LEGACY, Cmd_B_Switch, PARAM_U8, 0, "B<0~8> - Switch band"},
    {"F", CAT_LEGACY, (void *)Set_TX_RX_Freq, PARAM_U32, 0, "F<freq> - Set RX/TX freq"},
    {"Y", CAT_LEGACY, (void *)TX_Set_Freq_KHz, PARAM_U32, 0, "Y<freq> - Set TX freq only"},
    {"YT", CAT_LEGACY, Cmd_Transmit, PARAM_U8_U32, 0, "YT<chip>,<freq>"},//指定芯片发射
    {"M", CAT_LEGACY, Cmd_Step, PARAM_U16, 0, "M<step> - Set scan step"},
    {"O", CAT_LEGACY, Cmd_Offset, PARAM_I16, 0, "O[+|-]<offset> - TX offset"},
    {"R", CAT_LEGACY, Cmd_Range, PARAM_U32_U32, 0, "R<start>,<end> - Set scan range"},
    {"PA", CAT_LEGACY, Cmd_Spectrum, PARAM_NONE, 'A', "PA - Spectrum scan mode A"},
    {"PB", CAT_LEGACY, Cmd_Spectrum, PARAM_NONE, 'B', "PB - Spectrum scan mode B"},
    {"PC", CAT_LEGACY, Cmd_Spectrum, PARAM_NONE, 'C', "PC - Spectrum scan mode C"},
    {"PD", CAT_LEGACY, Cmd_Spectrum, PARAM_NONE, 'D', "PD - Spectrum scan mode D"},
    {"PJ", CAT_LEGACY, Cmd_Spectrum_Single, PARAM_U32, 0, "PJ<freq> - Spectrum single-point"},
    {"SA", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'A', "SA - Sweep scan mode A"},
    {"SB", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'B', "SB - Sweep scan mode B"},
    {"SC", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'C', "SC - Sweep scan mode C"},
    {"SD", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'D', "SD - Sweep scan mode D"},
    {"SJ", CAT_LEGACY, Cmd_Sweep_Single, PARAM_U32, 0, "SJ<freq> - Sweep single-point"},
    {"SV", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'V', "SV - Vector network analysis"},
    {"SU", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'U', "SU - Vector calibration"},
    {"SF", CAT_LEGACY, Cmd_Sweep, PARAM_NONE, 'F', "SF - Fast_Frequency_Scanning_Process"}, // 快速频率扫描
    {"SQ", CAT_LEGACY, Cmd_Cal_Query, PARAM_NONE, 0, "SQ - Query calibration status"},
    {"SL", CAT_LEGACY, Cmd_Cal_Load, PARAM_NONE, 0, "SL - Load calibration from Flash"},
    
    //{"CTR", CAT_LEGACY, (void *)ChipTest_SetFreqRepeat, PARAM_U8_U32_U32, 0, "CTR<chip>,<freq>,<count>"},
    {"CTR", CAT_LEGACY, CMD_ChipTest_SetFreqRepeat, PARAM_U8_U32, 0, "CTR<chip>,<freq>,<count>"},
    {"CTC", CAT_LEGACY, CMD_ChipTest_SetFreqRepeat_CTC, PARAM_U8_U32, 0, "CTR<chip>,<freq>,<count>"}, // CTC命令
    {"CT", CAT_LEGACY, (void *)Cmd_ChipTest, PARAM_U8_U32, 0, "CT<chip>,<freq>"},
    {"CJ", CAT_LEGACY, (void *)ChipTest_SetRef, PARAM_U32, 0, "CJ<ref_hz>"},
    {"CI", CAT_LEGACY, (void *)ChipTest_SetIF1, PARAM_U32, 0, "CI<if1_hz>"},
    {"CX", CAT_LEGACY, Cmd_CX, PARAM_U32, 0, "CX<xtal_hz>"},
    //停止命令
    {"T", CAT_COMMON, Cmd_Stop, PARAM_NONE, 0, "T - Stop scan"}, //独立的命名
    {"TA", CAT_LEGACY, Cmd_Stop_OTHER, PARAM_NONE, 'A', "TA - STOP_CMD_SPECTRUM A"},// T ALL 全部停止
    {"TO", CAT_LEGACY, Cmd_Stop_OTHER, PARAM_NONE, 'O', "TO - STOP_CMD_SPECTRUM O"},// 停止传统芯片扫描
    {"TM", CAT_LEGACY, Cmd_Stop_OTHER, PARAM_NONE, 'M', "TM - STOP_CMD_VA M"},//停止4351芯片扫描
    {"TC", CAT_LEGACY, Cmd_Stop_OTHER, PARAM_NONE, 'C', "TC - STOP_CMD_CTR_OFF C "},//停止传统芯片连续调试
    {"TR", CAT_LEGACY, Cmd_Stop_OTHER, PARAM_NONE, 'R', "TR - STOP_CMD_CTR_OFF R"},//停止传统芯片连续调试
    {"TX", CAT_LEGACY, Cmd_Stop_OTHER, PARAM_NONE, 'X', "TX - STOP_CMD_4351TX_OFF X"},//停止4351独立通道发射


    {"TL", CAT_LEGACY, Cmd_TX_Delay, PARAM_U32, 0, "TL<us> - TX delay us"},
    {"RL", CAT_LEGACY, Cmd_RX_Delay, PARAM_U32, 0, "RL<us> - RX delay us"},
    {"TLM", CAT_LEGACY, Cmd_TX_Delay_MS, PARAM_U32, 0, "TLM<ms> - TX delay ms"},
    {"RLM", CAT_LEGACY, Cmd_RX_Delay_MS, PARAM_U32, 0, "RLM<ms> - RX delay ms"},
    {"FR", CAT_LEGACY, Cmd_Refer_SetFreq, PARAM_U32, 0, "FR<freq>"},
    {"FPD", CAT_LEGACY, (void *)Cmd_SetPdFreq, PARAM_U32, 0, "FPD<freq> - Set phase detector freq (Hz)"},
    //{"TX", CAT_LEGACY, Cmd_TX, PARAM_U32, 0, "TX<freq>"},

    // ===== 现代芯片命令 =====
    {"A4351", CAT_MODERN, Cmd_ADF4351, PARAM_NONE, 0, "A4351_* - ADF4351 debug"},
    {"CR", CAT_COMMON, Cmd_CR, PARAM_U8, 0, "CR<reg> - Read ADF4351 register"},
    {"CW", CAT_COMMON, Cmd_CW, PARAM_U8_U8_U8, 0, "CW<reg>,<bit>,<val> - Write bit"},
    {"CS", CAT_COMMON, Cmd_ChannelSpacing, PARAM_U32, 0, "CS<spacing_hz> - Set channel spacing (Hz)"},
    {"CPF", CAT_COMMON, Cmd_RDiv, PARAM_U16, 0, "CPF<r_div> - Set R divider (1~1023)"},
    {"CPI", CAT_COMMON, Cmd_ChargePump, PARAM_U8, 0, "CPI<code> - Set charge pump code (0~15)"},
    {"CTP+", CAT_COMMON, Cmd_CTP_Plus, PARAM_NONE, 0, "CTP+ - Increase output power"},
    {"CTP-", CAT_COMMON, Cmd_CTP_Minus, PARAM_NONE, 0, "CTP- - Decrease output power"},
    {"CTP?", CAT_COMMON, Cmd_CTP_Query, PARAM_NONE, 0, "CTP? - Query output power"},
    {"CTP",  CAT_COMMON, Cmd_CTP_Set,   PARAM_U8,   0, "CTP<0~3> - Set output power level"},  // ← 新增，放最后
    //{"TX", CAT_COMMON, Cmd_TX, PARAM_U32, 0, "TX<freq>"},
    {NULL, 0, NULL, 0, 0, NULL}};

// ==================== 匹配函数 ====================
static const CmdEntry_t *match_command(const char *cmd)
{
    char cmd_upper[64];
    uint8_t i = 0;
    while (cmd[i] && i < sizeof(cmd_upper) - 1)
    {
        cmd_upper[i] = toupper(cmd[i]);
        i++;
    }
    cmd_upper[i] = '\0';

    for (const CmdEntry_t *p = cmd_table; p->keyword; p++)
    {
        uint8_t kw_len = strlen(p->keyword);
        if (strncmp(cmd_upper, p->keyword, kw_len) != 0)
            continue;
        char next = cmd_upper[kw_len];
        if (next == '\0' || next == ' ' || next == ',' || next == '-' || next == '+' ||
            (next >= '0' && next <= '9') || next == '_' || next == '?')
        {
            return p;
        }
    }
    return NULL;
}

// ==================== 解析工具函数实现 ====================
static uint32_t parse_uint32(const char *s)
{
    uint32_t val = 0;
    while (*s >= '0' && *s <= '9')
    {
        val = val * 10 + (*s - '0');
        s++;
    }
    return val;
}

static uint8_t parse_uint8(const char *s)
{
    return (uint8_t)parse_uint32(s);
}

static uint16_t parse_uint16(const char *s)
{
    return (uint16_t)parse_uint32(s);
}

static int16_t parse_int16(const char *s)
{
    int8_t sign = 1;
    if (*s == '+')
        s++;
    else if (*s == '-')
    {
        sign = -1;
        s++;
    }
    int16_t val = (int16_t)parse_uint32(s);
    return val * sign;
}

static uint8_t parse_two_uint32(const char *s, uint32_t *a, uint32_t *b)
{
    *a = parse_uint32(s);
    while (*s && *s != ',' && *s != '-')
        s++;
    if (*s == '\0')
        return 0;
    s++;
    *b = parse_uint32(s);
    return 1;
}

static uint8_t parse_uint8_uint32(const char *s, uint8_t *u8, uint32_t *u32)
{
    *u8 = parse_uint8(s);
    while (*s && *s != ',')
        s++;
    if (*s != ',')
        return 0;
    s++;
    *u32 = parse_uint32(s);
    return 1;
}


static uint8_t parse_uint8_uint32_uint32(const char *s, uint8_t *u8, uint32_t *a, uint32_t *b)
{
    unsigned int v1;
    unsigned long v2, v3;
    char tail;

    if (!s) return 0;
    if (sscanf(s, "%u,%lu,%lu%c", &v1, &v2, &v3, &tail) != 3)
        return 0;
    if (v1 > 255) return 0;

    *u8 = (uint8_t)v1;
    *a  = (uint32_t)v2;
    *b  = (uint32_t)v3;
    return 1;
}

static uint8_t parse_u8_u8_u8(const char *s, uint8_t *a, uint8_t *b, uint8_t *c)
{
    *a = parse_uint8(s);
    while (*s && *s != ',')
        s++;
    if (*s != ',')
        return 0;
    s++;
    *b = parse_uint8(s);
    while (*s && *s != ',')
        s++;
    if (*s != ',')
        return 0;
    s++;
    *c = parse_uint8(s);
    return 1;
}

/*
// ==================== 十六进制打印辅助函数 ====================
void USART1_SendHex(uint32_t val, uint8_t digits)
{
    char hex[] = "0123456789ABCDEF";
    char buf[9] = {0};
    for (int i = digits - 1; i >= 0; i--) {
        buf[i] = hex[val & 0xF];
        val >>= 4;
    }
    USART1_SendString(buf);
}
*/

//检查命令合法性
uint8_t  Is_Cmd_R_M_Allowed(void)
{
    // 禁止在扫描/校准/调试时修改频率范围
    if (scan_running_flag || va_running_flag || ffs_running_flag || va_cal_flag )
    {
        /* 第三方调试可见的文本 */
        USART1_SendString("Error: Scan/Cal in progress. Stop first (T command).\r\n");

        /* 上位机事件上报：设备忙，命令被拒，上下文带忙状态掩码 */
        Event_Report(EVENT_CMD_BUSY, EVENT_PARAM_NONE, g_flags.raw & BUSY_MASK);
       return 0;
    }
    return 1;   // 命令正常，则返回值1
}

// ==================== 命令处理器函数实现 ====================
// -------- 共用命令 --------
static void Cmd_Help(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    USART1_SendString("\r\n=== Commands ===\r\n");
    for (const CmdEntry_t *p = cmd_table; p->keyword; p++)
    {
        if (p->help)
        {
            USART1_SendString("  ");
            USART1_SendString((char *)p->help);
            USART1_SendString("\r\n");
        }
    }
    USART1_SendString("\r\n");
}

static void Cmd_Status(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    USART1_SendString("System: ");
    USART1_SendString((g_system_type == SYS_LEGACY) ? "LEGACY" : "MODERN");
    USART1_SendString("\r\n");
    if (PLL_Is_Locked())
        USART1_SendString("PLL1 Locked\r\n");
    else
        USART1_SendString("PLL1 Unlocked\r\n");
    if (PLL2_Is_Locked())
        USART1_SendString("PLL2 Locked\r\n");
    else
        USART1_SendString("PLL2 Unlocked\r\n");
    uint16_t adc_val = ADC_GetValue();
    uint32_t mv = (uint32_t)(adc_val * 3300 / 4096);
    USART1_SendString("RSSI Voltage: ");
    USART1_SendNum(mv / 1000, NULL, ".");
    USART1_SendNum(mv % 1000, NULL, " V\r\n");
    Params_RequestSend(); /* ★ Z 命令触发 刷新参数*/
    Flags_Send_Flag = 1;  // 请求标志帧发送
}

// 上位请求查看参数
static void Cmd_Params(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    Params_Send_Flag = 1;
}
// 上位请求查看标志
static void Cmd_Flags(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    Flags_Send_Flag = 1;
}

static void Cmd_Clear(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    USART1_SendString("Clear waveform (placeholder)\r\n");
}

//T 停止命令解析
static void Cmd_Stop(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;(void)p2;(void)p3;//不用参数
    // 【第一步】如果当前处于调试模式，退出调试
    if (all_pll_debug_flag == 1)
    {
        all_pll_debug_flag = 0; // 退出CTR调试模式
    }
    if (chip_debug_CTC_flag == 1)
    {
        chip_debug_CTC_flag = 0; // 退出CTC调试模式
    }
    if (single_scan_running_flag == 1)
    {
        single_scan_running_flag = 0; // 退出单频点扫描
    }
    // 【第二步】如果当前正在扫描，停止扫描
    if (scan_running_flag == 1)
    {
        Scan_Stop(); // 停止扫描（这个函数内部应该包含必要的清理）
    }
    va_running_flag = 0; // 退出矢量扫描
    scan_step_khz = user_scan_step_khz;
    TX_RX_SWITCH_B_TX_OFF();
    Flags_StopRequest( STOP_CMD_CTR_OFF);//关闭4351发射
    ffs_running_flag = 0; // 退出快速频率扫描
    //chip_flag = 0;   /* 待删除 */          
    params_tx_done_flag = 0;  /* 清参数帧发送完成标志 */ 
    ChipFlag_ClearAll();/* 清除芯片活动位图 */
  
}

//其他停止类 命令T(A,O,C,R,X)  待逐步收拢
static void Cmd_Stop_OTHER(uint32_t p1, uint32_t p2, uint32_t p3)
{
    char m = (char)p1;
    (void)p2;
    (void)p3;

    /* 命令回执 */
    USART1_SendString("T");
    USART1_SendByte((uint8_t)m);
    USART1_SendString("\r\n");

    if (m == 'A')
        Flags_StopRequest(STOP_CMD_SPECTRUM);//全部停止STOP_CMD_SPECTRUM
    else if (m == 'O' || m == 'M')
        Flags_StopRequest(STOP_CMD_SPECTRUM);// 停止传统芯片扫描
    //else if (m == 'M')
        //Flags_StopRequest(STOP_CMD_VA);//停止4351芯片扫描
    else if (m == 'C')
        Flags_StopRequest(STOP_CMD_CTR_OFF);//停止4351芯片连续调试,待细化分离
    else if (m == 'R')
        Flags_StopRequest(STOP_CMD_CTR_OFF);//停止传统芯片连续调试，待细化分离
    else if (m == 'X')
        Flags_StopRequest(STOP_CMD_4351TX_OFF);//停止代码，调用关闭4351发射 还有一种停止方法 YT4,0
}

//CTR 命令解释 // 对接命令模块 CTR 命令 p1/p2/p3 /
//void ChipTest_SetFreqRepeat(uint8_t p1, uint32_t p2, uint32_t p3)
void CMD_ChipTest_SetFreqRepeat(uint32_t p1, uint32_t p2, uint32_t p3)
{	
	chip_debug_type = p1; //全局芯片号，非芯片位图
	chip_debug_freq_khz = p2;
    (void)p3;
	//params_tx_done_flag = 0; /* 新一轮 CTR：先关“参数帧已发完”的门 */
	Flags_StopRequest(STOP_CMD_CTR_OFF);//先停止芯片连续调试
	
	USART1_SendString("CTR");// 只回执
	USART1_SendNum(p1, NULL, ",");
	USART1_SendNum(p2, NULL, "\r\n"); 
		

	// ChipFlag_ClearDebug();//清理芯片位图高八位 调试位图 应调整集中管理
	// ChipFlag_SetDebug(chip_debug_type);//刷新报告芯片型号 调试域置位，不可用全局芯片号，应当用芯片位图
	// Params_RequestSend();   /* 这里间接调用 发参数帧 */
	Flags_StartRequest(START_CMD_CHIP_CTR); //  置连续调试开关 集中置位，主循环轮询启动扫描，携带芯片号和频率参数调用CT 函数
}

//CTC 命令参数解析，对接命令模块
void CMD_ChipTest_SetFreqRepeat_CTC(uint32_t p1, uint32_t p2, uint32_t p3)
{
	// 对接命令模块 CTC 命令 p1/p2/p3 /
	//ChipFlag_ClearDebug();//清理芯片位图高八位 调试位图
	chip_debug_type = p1;
	chip_debug_freq_khz = p2;
    (void)p3;
	//chip_debug_count = p3;//不启用次数
	params_tx_done_flag = 0; /* 新一轮 CTR：先关“参数帧已发完”的门 */
	ChipFlag_ClearDebug();//清理芯片位图高八位 调试位图 

	// 只回执
	USART1_SendString("CMD_CTC P1,2,3= ");
	USART1_SendNum(p1, NULL, ",");
	USART1_SendNum(p2, NULL, "\r\n");

	//Params_SendFrame();   /* 立即发参数帧 */
	ChipFlag_SetDebug(chip_debug_type);//刷新报告芯片型号 调试域置位
	Params_RequestSend();   /* 这里间接调用 发参数帧 */
	Flags_StartRequest(START_CMD_CHIP_CTC);//置位后主循环轮询启动
}

static void Cmd_Sys_Legacy(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    g_system_type = SYS_LEGACY;
    USART1_SendString("SYSTEM: LEGACY\r\n");
}

static void Cmd_Sys_Modern(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    g_system_type = SYS_MODERN;
    USART1_SendString("SYSTEM: MODERN\r\n");
}

// -------- 传统芯片命令 --------
static void Cmd_B_Query(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    USART1_SendString("Band: ");
    USART1_SendNum(current_band_index, NULL, " (");
    USART1_SendNum(band_configs[current_band_index].freq_low, NULL, "-");
    USART1_SendNum(band_configs[current_band_index].freq_high, NULL, " kHz) ");
    USART1_SendString("Prescaler: ");
    USART1_SendNum(PRESCALER_P, NULL, " Chip: ");
    switch (band_configs[current_band_index].chip_type)
    {
    case CHIP_MC145158:
        USART1_SendString("MC145158");
        break;
    case CHIP_MC145156:
        USART1_SendString("MC145156");
        break;
    case CHIP_MB1504:
        USART1_SendString("MB1504");
        break;
    case CHIP_MB15E03:
        USART1_SendString("MB15E03");
        break;
    default:
        USART1_SendString("Unknown");
        break;
    }
    USART1_SendString("\r\n");
}

static void Cmd_B_Switch(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    uint8_t band = (uint8_t)p1;
    if (band < BAND_COUNT && band_configs[band].freq_low > 0)
    {
        for (int i = 0; i < BAND_COUNT; i++)
        {
            if (band_configs[i].gpio_pin != 0)
                GPIO_ResetBits(GPIOB, band_configs[i].gpio_pin);
        }
        GPIO_SetBits(GPIOB, band_configs[band].gpio_pin);
        PRESCALER_P = band_configs[band].prescaler;
        IF1 = band_configs[band].if_freq; // 参数被波段表绑定了
        current_band_index = band;
        USART1_SendString("Band switched to: ");
        USART1_SendNum(band_configs[band].freq_low, NULL, "-");
        USART1_SendNum(band_configs[band].freq_high, NULL, " kHz\r\n");
    }
    else
    {
        USART1_SendString("Invalid band\r\n");
    }
}

// 步长命令解析取参数
static void Cmd_Step(uint32_t p1, uint32_t p2, uint32_t p3)
{
    // 禁止在扫描/校准/调试时修改频率范围
    if (! Is_Cmd_R_M_Allowed() ) return;
    (void)p2;
    (void)p3;
    USART1_SendString("M");
    USART1_SendNum(p1, NULL, "\r\n");
    Params_SetScanStep(p1); /* 只取参数，交给参数管理 */
}

static void Cmd_Offset(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    int16_t offset = (int16_t)p1;
    offset = (offset / 5) * 5;
    tx_offset_khz = offset;
    USART1_SendString("TX offset set to: ");
    USART1_SendNum(offset, NULL, " kHz\r\n");
}

//CT命令解析参数的函数，从命令模块分离出来的
static void Cmd_ChipTest(uint32_t p1, uint32_t p2, uint32_t p3)
{
    uint8_t  chip_type = (uint8_t)p1;
    uint32_t freq_khz  = p2;
    (void)p3;
	// 只回执
	USART1_SendString("CT");
	USART1_SendNum(p1, NULL, ",");
	USART1_SendNum(p2, NULL, " \r\n ");
	//直观看芯片号
	USART1_SendString(" Cmd_ChipTest chip_type =  ");
	USART1_SendNum(chip_type, NULL, " \r\n  ");
    Params_SendFrame();   /* 立即强制发参数帧 */
    ChipFlag_SetDebug(chip_type);   /* 重复，★ 这里先 调用发送参数帧——报告芯片号 */
    ChipTest_SetFreq(chip_type, freq_khz);//然后 调用原有的CT业务函数，一次性写芯片
}

// R 命令设置频率范围
// static void Cmd_Range(uint32_t p1, uint32_t p2, uint32_t p3)
// {
//     // 禁止在扫描/校准/调试时修改频率范围
//     if (! Is_Cmd_R_M_Allowed() ) return;

//     (void)p3;
//     uint32_t start = p1, end = p2;

//     //待检查，为何没及时赋值 起始 终止 频率？

//     // cal_valid_flag = 0;   // 频率参数变更，校准失效
//     // 检查是否与校准时的频率范围一致
//     if (cal_start_khz == start && cal_end_khz == end)
//     {
//         cal_valid_flag = 1; // 匹配，恢复校准有效
//     }
//     else
//     {
//         cal_valid_flag = 0; // 不匹配，校准失效
//     }

//     if (start > 0 && end > start && end < 4400000)//在这里赋值起始频率 和 终止频率
//     {
//         Scan_Set_Range(start, end);

//         // 自动调整步进：范围 > 50MHz 且步进为默认 5kHz 时，改为 100kHz
//         uint32_t range = end - start;
//         if (range > 25000 && range < 50000)
//         {
//             scan_step_khz = 100;
//             user_scan_step_khz = 100;
//         }
//         if (range > 50000)
//         {
//             scan_step_khz = 500;
//             user_scan_step_khz = 500;
//         }
//         Params_RequestSend(); /* ★ 频率/步进改变，请求发送 */
//         USART1_SendString("Set scan range: ");
//         USART1_SendNum(start, NULL, ",");
//         USART1_SendNum(end, NULL, " kHz, step: ");
//         USART1_SendNum(scan_step_khz, NULL, " kHz\r\n");
//         USART1_SendString("user_scan_step_khz: ");
//         USART1_SendNum(user_scan_step_khz, NULL, "\n");
//     }
//     else
//     {
//         USART1_SendString("Range format: R<start>,<end> (e.g. R35000,4400000)\r\n");
//     }

//     // 主动上传校准情况
//     if (cal_start_khz == scan_start_val && cal_end_khz == scan_end_val)
//     {
//         cal_valid_flag = 1;
//         USART1_SendString("CAL_ACTIVE\r\n");
//     }
//     else
//     {
//         cal_valid_flag = 0;
//         USART1_SendString("CAL_INACTIVE:range_mismatch\r\n");
//     }
// }

static void Cmd_Range(uint32_t p1, uint32_t p2, uint32_t p3)
{
    // 禁止在扫描/校准/调试时修改频率范围
    if (! Is_Cmd_R_M_Allowed() ) return;

    (void)p3;
    uint32_t start = p1, end = p2;
    scan_start_val = p1; //起始频率，在参数模块定义，值从命令模块解析而来
    scan_end_val =  p2;     //终止频率，在参数模块定义，值从命令模块解析而来

    USART1_SendString("Cmd_Range scan_start_val，scan_end_val: ");
    USART1_SendNum(scan_start_val, NULL, ",");
    USART1_SendNum(scan_end_val, NULL, "\r\n");

    //待检查，为何没及时赋值 起始 终止 频率？

    // cal_valid_flag = 0;   // 频率参数变更，校准失效
    // 检查是否与校准时的频率范围一致
    if (cal_start_khz == start && cal_end_khz == end)
    {
        cal_valid_flag = 1; // 匹配，恢复校准有效
    }
    else
    {
        cal_valid_flag = 0; // 不匹配，校准失效
    }

    if (start > 0 && end > start && end < 4400000)//在这里赋值起始频率 和 终止频率
    {
        Scan_Set_Range(start, end);//当前由扫描模块管理，应当交给参数模块处理，待处理

        // // 自动调整步进：范围 > 50MHz 且步进为默认 5kHz 时，改为 100kHz
        // uint32_t range = end - start;
        // if (range > 25000 && range < 50000)
        // {
        //     scan_step_khz = 100;
        //     user_scan_step_khz = 100;
        // }
        // if (range > 50000)
        // {
        //     scan_step_khz = 500;
        //     user_scan_step_khz = 500;
        // }
        // Params_RequestSend(); /* ★ 频率/步进改变，请求发送 */
        // USART1_SendString("Set scan range: ");
        // USART1_SendNum(start, NULL, ",");
        // USART1_SendNum(end, NULL, " kHz, step: ");
        // USART1_SendNum(scan_step_khz, NULL, " kHz\r\n");
        // USART1_SendString("user_scan_step_khz: ");
        // USART1_SendNum(user_scan_step_khz, NULL, "\n");

    }
    else
    {
        USART1_SendString("Range format: R<start>,<end> (e.g. R35000,4400000)\r\n");
    }

    // 主动上传校准情况
    if (cal_start_khz == scan_start_val && cal_end_khz == scan_end_val)
    {
        cal_valid_flag = 1;
        USART1_SendString("CAL_ACTIVE\r\n");
    }
    else
    {
        cal_valid_flag = 0;
        USART1_SendString("CAL_INACTIVE:range_mismatch\r\n");
    }
}

//PA,PB,PC,PD
static void Cmd_Spectrum(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    char m = (char)p1;

    /* 命令回执 */
    USART1_SendString("P");
    USART1_SendByte((uint8_t)m);
    USART1_SendString("\r\n");

    if (m == 'A')
        scan_output_mode = 0;
    else if (m == 'B')
        scan_output_mode = 1;
    else if (m == 'C')
        scan_output_mode = 2;
    else if (m == 'D')
        scan_output_mode = 3;

    switch (m)
    {
    case 'A':
    case 'B':
    case 'C':
    case 'D':
    case 'J':
        Flags_StartRequest(START_CMD_SPECTRUM);
        //break;
    }
}


static void Cmd_Spectrum_Single(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    uint32_t freq = p1 ? p1 : 150000;

    /* 命令回执 */
    USART1_SendString("PJ");
    USART1_SendNum(freq, NULL, "\r\n");

    /* 预处理：设 single_freq、模式、输出模式 */
    PJ_Prepare(freq);
}


static void Cmd_Sweep_Single(uint32_t p1, uint32_t p2, uint32_t p3)
{
    // 禁止在扫描/校准/调试时修改频率参数
    if (! Is_Cmd_R_M_Allowed() ) return;

    (void)p2;
    (void)p3;

    uint32_t freq = p1 ? p1 : 150000;

    /* 命令回执 */
    USART1_SendString("SJ");
    USART1_SendNum(freq, NULL, "\r\n");

    /* 预处理 */
    SJ_Prepare(freq);
}


static void Cmd_Sweep(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    char m = (char)p1;
   
    /* 命令回执 */
    USART1_SendString("S");
    USART1_SendByte((uint8_t)m);
    USART1_SendString("\r\n");

    if (m == 'A')
        scan_output_mode = 0;
    else if (m == 'B')
        scan_output_mode = 1;
    else if (m == 'C')
        scan_output_mode = 2;
    else if (m == 'D')
        scan_output_mode = 3; 

    switch (m)
    {
    case 'A':
    case 'B':
    case 'C':
    case 'D':
        Flags_StartRequest(START_CMD_SWEEP);
        break;
    case 'V':
        USART1_SendString("SV command received\r\n"); /* 回执 */
        VA_Prepare();
        break; /* 保持 break */
    case 'U':
        USART1_SendString("SU command received\r\n"); /* 回执 */
        VA_Cal_Prepare();
        break;
    case 'F':
        USART1_SendString("SF command received\r\n"); /* 回执 */
        FFS_Prepare();
        break;
    default:
        break;
    }
}

// 校准查询与装载
static void Cmd_Cal_Query(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;

    if (cal_valid_flag)
    {
        USART1_SendString("CAL_AVAILABLE:");
        USART1_SendNum(cal_start_khz, "", "~");
        USART1_SendNum(cal_end_khz, "", ",points:");
        USART1_SendNum(cal_point_count, "", "\r\n");
    }
    else
    {
        USART1_SendString("CAL_INACTIVE:no_data\r\n");
    }
}

static void Cmd_Cal_Load(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;

    if (Cal_Flash_Load())
    {
        USART1_SendString("CAL_LOADED:");
        USART1_SendNum(cal_start_khz, "", "~");
        USART1_SendNum(cal_end_khz, "", ",points:");
        USART1_SendNum(cal_point_count, "", "\r\n");
    }
    else
    {
        USART1_SendString("CAL_LOAD_FAILED\r\n");
    }
}

static void Cmd_CX(uint32_t p1, uint32_t p2, uint32_t p3)
{
    // 禁止在扫描/校准/调试时修改频率参数
    if (! Is_Cmd_R_M_Allowed() ) return;
    (void)p2;
    (void)p3;
    if (p1 > 0)
    {
        uint32_t if1 = p1 + 455000UL;
        ChipTest_SetIF1(if1);
        USART1_SendString("XTAL set to ");
        USART1_SendNum(p1, 0, " Hz, IF1 = ");
        USART1_SendNum(if1, 0, " Hz\r\n");
    }
    else
    {
        USART1_SendString("Invalid XTAL\r\n");
    }
}

// -------- 延时命令 --------
static void Cmd_TX_Delay(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    tx_lock_delay_us = p1;
    USART1_SendString("TX lock delay set to: ");
    USART1_SendNum(p1, NULL, " us\r\n");
}

static void Cmd_RX_Delay(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    rx_lock_delay_us = p1;
    USART1_SendString("RX lock delay set to: ");
    USART1_SendNum(p1, NULL, " us\r\n");
}

static void Cmd_TX_Delay_MS(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    tx_lock_delay_ms = p1;
    USART1_SendString("TX lock delay set to: ");
    USART1_SendNum(p1, NULL, " ms\r\n");
}

static void Cmd_RX_Delay_MS(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    rx_lock_delay_ms = p1;
    USART1_SendString("RX lock delay set to: ");
    USART1_SendNum(p1, NULL, " ms\r\n");
}

// -------- ADF4351 调试（占位） --------
static void Cmd_ADF4351(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p1;
    (void)p2;
    (void)p3;
    USART1_SendString("ADF4351 debug command (placeholder)\r\n");
}

// ----------- 寄存器位操作命令 --------------
static void Cmd_CR(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    uint8_t reg = (uint8_t)p1;
    if (reg > 5)
    {
        USART1_SendString("Reg must be 0~5\r\n");
        return;
    }
    uint32_t val = ADF4351_ReadReg(reg);
    USART1_SendString("REG");
    USART1_SendNum(reg, 0, " = 0x");
    USART1_SendHex(val, 8);
    USART1_SendString(" (");
    USART1_SendNum(val, 0, ")\r\n");
}

// ==================== 设置频率步进（CS 命令） ====================
static void Cmd_ChannelSpacing(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    if (p1 == 0)
    {
        adf4351_channel_spacing = 0;
        USART1_SendString("Channel spacing disabled (fixed MOD=4095)\r\n");
        return;
    }
    if (p1 < 1 || p1 > 1000000)
    {
        USART1_SendString("Spacing out of range (1~1000000 Hz)\r\n");
        return;
    }
    adf4351_channel_spacing = p1;
    USART1_SendString("4351_Channel spacing set to ");
    USART1_SendNum(p1, 0, " Hz\r\n");
}

//----------- 电荷泵电流命令 --------------
static void Cmd_ChargePump(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    if (p1 > 15)
    {
        USART1_SendString("Charge pump code must be 0~15\r\n");
        return;
    }
    adf4351_charge_pump_code = (uint8_t)p1;
    USART1_SendString("Charge pump code set to ");
    USART1_SendNum(p1, 0, "\r\n");
}
//----------- 命令解释 参考频率（晶振）选择 -------------
void Cmd_Refer_SetFreq(uint32_t p1, uint32_t p2, uint32_t p3)
{
    // 禁止在扫描/校准/调试时修改频率参数
    if (! Is_Cmd_R_M_Allowed() ) return;
    uint32_t fr_Freq_hz = p1;
    (void)p2;
    (void)p3;
    USART1_SendString("FR");
    USART1_SendNum(fr_Freq_hz, NULL, "\r\n");
    Params_SetFRef(fr_Freq_hz); /* 只取参数，交给参数管理 */
}

// 命令解释 其他芯片鉴相器频率 FPD
void Cmd_SetPdFreq(uint32_t p1, uint32_t p2, uint32_t p3)
{
    uint32_t fpd_Freq_hz = p1;
    USART1_SendString("FPD");
    USART1_SendNum(p1, NULL, "\r\n");
    (void)p2;
    (void)p3;
    Params_SetPdFreq(fpd_Freq_hz);
}

//----------- 4351鉴相器频率选择 --------------
static void Cmd_RDiv(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;
    if (p1 < 1 || p1 > 1023)
    {
        USART1_SendString("R divider must be 1~1023\r\n");
        return;
    }
    adf4351_r_div = (uint16_t)p1;
    USART1_SendString("4351_R divider set to ");
    USART1_SendNum(p1, 0, " (PFD = ");
    USART1_SendNum(ADF_REF_CLK / p1, 0, " Hz)\r\n");
}

//-----------4351功率-----------
static void print_power(uint8_t code)
{
    const char *dbm_str[] = {"-4 dBm", "-1 dBm", "+2 dBm", "+5 dBm"};
    if (code > 3) {
        USART1_SendString("Invalid code\r\n");
        return;
    }
    USART1_SendString(dbm_str[code]);
    USART1_SendString(" (code ");
    USART1_SendNum(code, 0, ")\r\n");
}

static void Cmd_CTP_Plus(uint32_t p1, uint32_t p2, uint32_t p3) // 打印自增 + 1
{
    (void)p1;
    (void)p2;
    (void)p3;
    if (adf4351_power_code < 3)
    {
        adf4351_power_code++;
        USART1_SendString("Output power increased to ");
        print_power(adf4351_power_code);
    }
    else
    {
        USART1_SendString("Already at max power (+5dBm)\r\n");
    }
}

static void Cmd_CTP_Minus(uint32_t p1, uint32_t p2, uint32_t p3) // 打印自减 + 1
{
    (void)p1;
    (void)p2;
    (void)p3;
    if (adf4351_power_code > 0)
    {
        adf4351_power_code--;
        USART1_SendString("Output power decreased to ");
        print_power(adf4351_power_code);
    }
    else
    {
        USART1_SendString("Already at min power (-4dBm)\r\n");
    }
}

static void Cmd_CTP_Query(uint32_t p1, uint32_t p2, uint32_t p3) // 打印功率等级查询
{
    (void)p1;
    (void)p2;
    (void)p3;
    USART1_SendString("Output power: ");
    print_power(adf4351_power_code);
}

//直接设置功率
static void Cmd_CTP_Set(uint32_t p1, uint32_t p2, uint32_t p3)
{
    (void)p2;
    (void)p3;

    if (p1 > 3) {
        USART1_SendString("Invalid power level, must be 0~3\r\n");
        return;
    }

        adf4351_power_code = (uint8_t)p1;

    USART1_SendString("Output power set to ");
    print_power(adf4351_power_code);
}


//YT命令 解析  可以收拢所有芯片独立发送
// static void Cmd_Transmit(uint32_t p1, uint32_t p2, uint32_t p3)//指定芯片发射
// {
// 	chip4351_debug_type = p1;//修改了全局变量，可能影响其他芯片工作
// 	chip4351_debug_freq_khz = p2;//修改了全局变量，可能影响其他芯片工作
//     (void)p3;
	
//     // 只回执
// 	USART1_SendString("YT");
// 	USART1_SendNum(p1, NULL, ",");
// 	USART1_SendNum(p2, NULL, "\r\n");
//     if (chip4351_debug_freq_khz == 0) 
//         {Flags_StopRequest(STOP_CMD_4351TX_OFF); //调用集中启动
//         return;
//         }
//     else if (chip4351_debug_type == 4) {
//          Flags_StartRequest(START_CMD_4351TX_ON); //调用集中启动
//     }

// }

static void Cmd_Transmit(uint32_t p1, uint32_t p2, uint32_t p3)//指定芯片发射
{
	uint8_t CMD_debug_type = p1;//修改了全局变量，可能影响其他芯片工作
	uint32_t CMD_debug_freq_khz = p2;//修改了全局变量，可能影响其他芯片工作
    (void)p3;
	
    // 只回执
	USART1_SendString("YT");
	USART1_SendNum(p1, NULL, ",");
	USART1_SendNum(p2, NULL, "\r\n");
    if (CMD_debug_freq_khz == 0) 
        {Flags_StopRequest(STOP_CMD_4351TX_OFF); //调用集中关闭
         Flags_StopRequest(STOP_CMD_MB1504_OFF); //调用集中关闭，供报告芯片型号

        return;
        }
    else if (CMD_debug_type == 4) {
        chip4351_debug_freq_khz = CMD_debug_freq_khz;
        Flags_StartRequest(START_CMD_ADF4351TX_ON); //调用集中启动
    }
    else if (CMD_debug_type == 2) {
        chip1504_debug_freq_khz = CMD_debug_freq_khz;
        Flags_StartRequest(START_CMD_MB1504_ON); //调用集中启动    
    }
    else if (CMD_debug_type == 3) {
        chip1504_debug_freq_khz = CMD_debug_freq_khz;
        Flags_StartRequest(START_CMD_MB15E03_ON); //调用集中启动    
    }

}

//==========写入寄存器，位操作==========
static void Cmd_CW(uint32_t p1, uint32_t p2, uint32_t p3)
{
    uint8_t reg = (uint8_t)p1;
    uint8_t bit = (uint8_t)p2;
    uint8_t val = (uint8_t)p3;
    if (reg > 5 || bit > 31 || val > 1)
    {
        USART1_SendString("Usage: CW<reg>,<bit>,<val> (reg:0~5, bit:0~31, val:0/1)\r\n");
        return;
    }
    ADF4351_WriteBit(reg, bit, val);
    uint32_t new_val = ADF4351_ReadReg(reg);
    USART1_SendString("REG");
    USART1_SendNum(reg, 0, " bit");
    USART1_SendNum(bit, 0, " set to ");
    USART1_SendNum(val, 0, ", new value = 0x");
    USART1_SendHex(new_val, 8);
    USART1_SendString("\r\n");
}

// ==================== 统一分发器 ====================
static void Dispatch_Command(const CmdEntry_t *entry, const char *args)
{

    uint32_t p1 = 0, p2 = 0, p3 = 0; //关键，p1 / p2 / p3 是最终参数
    uint8_t u8 = 0, u8_2 = 0, u8_3 = 0;
    uint16_t u16 = 0;
    int16_t i16 = 0;
    switch (entry->param_scheme)
    {
    case PARAM_NONE:
        if (entry->extra)
        {
            entry->func(entry->extra, 0, 0);
        }
        else
        {
            entry->func(0, 0, 0);
        }
        return;

    case PARAM_U8:
        u8 = parse_uint8(args);
        p1 = u8;
        break;

    case PARAM_U32:
        p1 = parse_uint32(args);
        break;

    case PARAM_U16:
        u16 = parse_uint16(args);
        p1 = u16;
        break;

    case PARAM_I16:
        i16 = parse_int16(args);
        p1 = (uint32_t)i16;
        break;

    case PARAM_U32_U32:
        if (!parse_two_uint32(args, &p1, &p2))
        {
            USART1_SendString("Invalid format, expected two numbers separated by comma\r\n");
            return;
        }
        break;

    case PARAM_U8_U32:
        if (!parse_uint8_uint32(args, &u8, &p2))
        {
            USART1_SendString("Invalid format, expected <chip>,<freq>\r\n");
            return;
        }
        p1 = u8;
        break;

    case PARAM_U8_U32_U32:
        if (!parse_uint8_uint32_uint32(args, &u8, &p2, &p3))
        {
            USART1_SendString("Invalid format, expected <chip>,<freq>,<count>\r\n");
            return;
        }
        p1 = u8;
        break;

    case PARAM_U8_U8_U8:
        if (!parse_u8_u8_u8(args, &u8, &u8_2, &u8_3))
        {
            USART1_SendString("Invalid format, expected <reg>,<bit>,<val>\r\n");
            return;
        }
        p1 = u8;
        p2 = u8_2;
        p3 = u8_3;

        break;

    default:
        USART1_SendString("Internal error: unknown parameter scheme\r\n");
        return;
    }

    entry->func(p1, p2, p3);

}

// ==================== 单字符命令处理 ====================
static void Parse_Single_Cmd(uint8_t cmd)
{
    switch (cmd)
    {
    case 'A':
    case 'B':
    case 'C':
        scan_output_mode = (cmd == 'A') ? 0 : (cmd == 'B') ? 1
                                                           : 2;
        Scan_Start();
        break;
    case 'T':
        Cmd_Stop(0, 0, 0);
        break;
    case 'H':
        Cmd_Help(0, 0, 0);
        break;
    case 'P':
        Cmd_Params(0, 0, 0);
        break;
    case 'G':
        Cmd_Flags(0, 0, 0);
        break;

    case 'U':
        DAC_SetVoltageUp();
        break;
    case 'V':
        DAC_SetVoltageDown();
        break;
    case '1':
        DAC_SetChannel(1, 10);
        break;
    case 'R':
        Cmd_SystemReset();
        break;
    case 'Z':
        Cmd_Status(0, 0, 0);
        break;
    default:
        USART1_SendString("Unknown command\r\n");
        break;
    }
}

// ==================== 多字节命令入口 ====================
static void Parse_Multi_Cmd(uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0)//buf 是收到的整条命令字符串
        return;//空指针/空长度直接返回

    const CmdEntry_t *entry = match_command((const char *)buf);//在命令表里找匹配项
    if (!entry)
    {
        USART1_SendString("Unknown command\r\n");//表里没有这个命令 → 报"未知命令"
        return;
    }

    if ((entry->category == CAT_LEGACY && g_system_type == SYS_MODERN) ||
        (entry->category == CAT_MODERN && g_system_type == SYS_LEGACY))
    {
        USART1_SendString("Command not available in current mode\r\n");
        return;
        //命令分类（LEGACY/MODERN）和当前系统模式不匹配 → 拒绝执行
    }

    const char *args = (const char *)buf + strlen(entry->keyword);//跳过关键字，定位到参数
    while (*args == ' ')//跳过关键字后面的空格
        args++; //指向 参数

    Dispatch_Command(entry, args);//把 entry命令元信息 和 args参数字符串 传递出去
}

// ==================== 命令解析入口 ====================
static void Parse_UART_Cmd(uint8_t *buf, uint8_t len)
{

    if (len == 0)
        return;
    if (len == 1)
    {
        Parse_Single_Cmd(buf[0]); //去 单字节命令入口
    }
    else
    {
        Parse_Multi_Cmd(buf, len); // 去 多字节命令入口
    }
}

// ==================== 主循环命令处理 ====================
// static uint8_t dbg_cnt = 0;
void Cmd_Process(void)
{
    uint8_t dat;
    if (USART1_ReceiveByte(&dat))
    {
        if (dat == '\r' || dat == '\n')
        {

            cmd_buf[cmd_len] = '\0';
            Parse_UART_Cmd(cmd_buf, cmd_len); //调用解析器
            cmd_len = 0;
        }
        else
        {
            if (cmd_len < CMD_BUF_MAX_LEN - 1)
                cmd_buf[cmd_len++] = dat;
            else
            {
                cmd_len = 0;
                USART1_SendString("Command too long\r\n");
            }
        }
    }
}