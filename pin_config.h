#ifndef __PIN_CONFIG_H
#define __PIN_CONFIG_H

#include "stm32f10x.h"

/* ============ 引脚集中管理，统一初始化函数声明 =================== */
void Board_GPIO_Init(void);


/* ==================== ADF4351 硬件引脚定义 ==================== */
#define ADF4351_DATA_PIN    GPIO_Pin_1
#define ADF4351_CLK_PIN     GPIO_Pin_2
#define ADF4351_LE_PIN      GPIO_Pin_8       // 可根据需要改为组合引脚，如 (GPIO_Pin_3 | GPIO_Pin_8 | GPIO_Pin_12)
#define ADF4351_CE_PIN      GPIO_Pin_15

#define USART1_TX_PORT  GPIOA
#define USART1_TX_PIN   GPIO_Pin_9//串口引脚
#define USART1_RX_PORT  GPIOA
#define USART1_RX_PIN   GPIO_Pin_10//串口引脚
#define ADF4351_PORT    GPIOA
#define ADF4351_RCC     RCC_APB2Periph_GPIOA

/* 参考时钟 25MHz */
#define ADF_REF_CLK         25000000UL

/* 寄存器基础值（完整32位，低3位已包含） */
#define ADF4351_REG5_INIT   0x00580005UL
#define ADF4351_REG4_BASE   ( (0UL << 23) | (0UL << 20) | (1UL << 5) | (3UL << 3) | 4UL )
#define ADF4351_REG3_INIT   0x00000003UL
#define ADF4351_REG2_INIT   0x08004E42UL
#define ADF4351_REG1_BASE   0x00080001UL
#define ADF4351_REG0_INIT   0x00000000UL

/* ==================== 4351GPIO 操作宏 ==================== */
#define CLK_H()  GPIO_SetBits(ADF4351_PORT, ADF4351_CLK_PIN)
#define CLK_L()  GPIO_ResetBits(ADF4351_PORT, ADF4351_CLK_PIN)
#define DATA_H() GPIO_SetBits(ADF4351_PORT, ADF4351_DATA_PIN)
#define DATA_L() GPIO_ResetBits(ADF4351_PORT, ADF4351_DATA_PIN)
#define LE_H()   GPIO_SetBits(ADF4351_PORT, ADF4351_LE_PIN)
#define LE_L()   GPIO_ResetBits(ADF4351_PORT, ADF4351_LE_PIN)
#define CE_H()   GPIO_SetBits(ADF4351_PORT, ADF4351_CE_PIN)
#define CE_L()   GPIO_ResetBits(ADF4351_PORT, ADF4351_CE_PIN)

/* ==================== PLL 及射频控制引脚 ==================== */
#define PLL_CLK_PIN          GPIO_Pin_2
#define PLL_LE_PIN           GPIO_Pin_3
#define PLL_DATA_PIN         GPIO_Pin_1
#define PLL_LOCK_PIN         GPIO_Pin_5
#define PLL2_LE_PIN          GPIO_Pin_6
#define PLL2_LOCK_PIN        GPIO_Pin_7
#define PLL_GPIO_PORT        GPIOA

#define BAND_SWITCH_PIN      GPIO_Pin_4   // PB4 初始高电平
#define BAND_SWITCH_PORT     GPIOA

//#define BAND_GPIOB_PORT      GPIOB
//#define BAND_GPIOB_PIN4      GPIO_Pin_4//备用控制脚

#define TX_RX_SWITCH_PIN     GPIO_Pin_0
#define TX_RX_SWITCH_PORT    GPIOA

/* 波段控制输出引脚（原 PB11，现改为 PA12） */
#define BAND_CTRL_PIN        GPIO_Pin_12
#define BAND_CTRL_PORT       GPIOA

//===================ad8307_ADC输入控制=========================
//8307ADC1 输入引脚 
#define ADC1_IN_PORT        GPIOB
#define ADC1_IN_PIN         GPIO_Pin_0

//===================mc14410_DAC输出控制=========================
#define PLL_CLK_PIN          GPIO_Pin_2
#define PLL_DATA_PIN         GPIO_Pin_1
#define PLL_GPIO_PORT        GPIOA
#define PLL_ENABLE_PIN       GPIO_Pin_11
#define PLL_ENABLE_PORT      GPIOB


#endif