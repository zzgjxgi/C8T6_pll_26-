#ifndef __ADF4351_H
#define __ADF4351_H

#include "stm32f10x.h"
#include <stdint.h>

// ==================== 寄存器位掩码 ====================
#define ADF4351_R_DIV_MASK  (0x03FFUL << 14)   // bit 23:14 = R 分频值
#define ADF4351_MOD_MASK    (0x0FFFUL << 3)    // bit 14:3 = MOD 值

// ==================== 结构体 ====================
typedef struct {
    // ---- 输入参数 ----
    uint32_t target_freq_khz;      // 目标输出频率 (kHz)
    uint32_t ref_freq_hz;          // 参考晶振频率 (Hz)
    uint8_t  db23;                 // 0/1
    uint32_t r_div;                // R 分频系数
    uint32_t channel_spacing_hz;   // 频率步进 (Hz)  ← 新增

    // ---- 计算参数 ----
    uint32_t int_part;
    uint32_t frac_part;
    uint32_t mod;                  // MOD 值
    uint32_t rfdiv;                // 输出分频值
    uint32_t rfdiv_enc;            // 输出分频编码
    uint32_t pfd_freq;             // PFD 频率 (Hz)
    uint64_t vco_freq;             // VCO 频率 (Hz)
    uint8_t  prescaler_mode;       // 0=4/5, 1=8/9

    // ---- 结果与状态 ----
    uint32_t actual_freq_khz;      // 实际可实现频率 (kHz)
    int32_t  freq_error_hz;        // 频率误差 (Hz)
    uint8_t  valid;                // 1=配置有效, 0=无效
} ADF4351_Params_t;

// ==================== 函数声明 ====================
//void ADF4351_GPIO_Init(void);
void ADF4351_Write(uint32_t fullData);
void ADF4351_Init(void);
void ADF4351_SetFreq(uint32_t freq_khz);
void ADF4351_PowerDown(void);
void ADF4351_PowerUp(void);
//void ADF4351_EnableDebug(uint8_t enable);

uint32_t ADF4351_ReadReg(uint8_t reg);
void ADF4351_WriteBit(uint8_t reg, uint8_t bit, uint8_t val);

// 新增内部接口
uint8_t ADF4351_CalcParams(ADF4351_Params_t *params);
uint8_t ADF4351_CheckParams(ADF4351_Params_t *params);

// -------以下两个请勿删除辅助函数打印时转换二进制十六进制 -----
// -------可以改造成1-32任意位数 转换并打印-------
void uint32_to_bin_str(uint32_t val, char *buf);
void USART1_SendHex(uint32_t val, uint8_t digits);



#endif