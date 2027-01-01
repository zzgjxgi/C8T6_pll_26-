#ifndef __PLL_DRIVER_H
#define __PLL_DRIVER_H

#include "stm32f10x.h"
#include <stdint.h>

// 函数声明
void BandSwitch_Init(void);
void BandSwitch_Set(uint32_t freq_khz);

// 波段频率范围（单位：kHz）
#define BAND_LOW_FREQ     85000   // （占位）
#define BAND_HIGH_FREQ    133000  // （占位）

//�������ýṹ��
typedef struct {
    uint32_t freq_low;       // 波段起始频率 (kHz)
    uint32_t freq_high;      // 波段终止频率 (kHz)
    uint16_t prescaler;      // 波段表预分频值
    uint32_t if_freq;        // 波段表中频 (Hz)
    uint16_t gpio_pin;       // 波段表PBx 控制引脚
    uint8_t  chip_type;      // 波段表芯片类型: （0=MC12017, 1=MB1504, 2=15E03 待改变）
		uint8_t  sw;                 // 波段表预分频选择：MB1504: 0=64/65,1=32/33; 15E03:0=64/65,1=128/129
    uint8_t  fc;                 //  波段表相位比较器极性（15E03）
    uint8_t  lds;                // 波段表LD输出选择（15E03）
} BandConfig_t;

#define BAND_COUNT  10

extern const BandConfig_t band_configs[BAND_COUNT];
//extern uint8_t   current_band_index;
//extern uint16_t  PRESCALER_P;
//extern uint32_t IF1;
//extern uint16_t  R_VAL;


//  PLL硬件初始化
void PLL_HW_Init(void);
// PLL锁定状态检测
uint8_t PLL_Is_Locked(void);
uint8_t PLL2_Is_Locked(void);
// 写入PLL配置数据（内部使用）
void PLL_Write(uint32_t dat, uint8_t ctrl);
void PLL2_Write(uint32_t dat, uint8_t ctrl);
//  设置接收频率
void RX_Set_Freq_KHz(uint32_t rx_khz);
// 设置发射频率（中频=0）
void TX_Set_Freq_KHz(uint32_t tx_khz);
// 同时设置收发同频（先发后收）
void Set_TX_RX_Freq(uint32_t freq_khz);

//扫描功能相关
void Scan_Set_Range(uint32_t start_khz, uint32_t end_khz);
//void Scan_Start(void);
void Scan_Stop(void);
void Scan_Process(void);
void Set_Scan_Step(uint16_t step);
uint16_t Get_Scan_Step(void);

//扫频输出信号控制开关（独立的B号机）
void TX_RX_SWITCH_B_TX_ON(void);
void TX_RX_SWITCH_B_TX_OFF(void);

//芯片写频函数声明
void MB1504_SendWord(uint32_t data, uint8_t bits, uint16_t le_pin);
void MB1504_Write_R(uint16_t r, uint8_t sw, uint16_t le_pin);
void MB1504_Write_NA(uint16_t n, uint8_t a, uint16_t le_pin);
void E1503_SendWord(uint32_t data, uint8_t bits, uint16_t le_pin);
void E1503_Write_R(uint16_t r, uint8_t sw, uint8_t fc, uint8_t lds, uint16_t le_pin);
void E1503_Write_NA(uint16_t n, uint8_t a, uint16_t le_pin);
void PLL_Write_145156(uint32_t send_word);

//直接指定1504扫描或收发
void RX1504_Freq_KHz(uint32_t rx_khz); 
void TX1504_Freq_KHz(uint32_t rx_khz);
void RX15E03_Freq_KHz(uint32_t rx_khz); 





#endif