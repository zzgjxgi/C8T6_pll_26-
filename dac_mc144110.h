#ifndef __DAC_MC144110_H
#define __DAC_MC144110_H

#include "stm32f10x.h"

/* ---------- 引脚定义 ---------- */
#define PLL_CLK_PIN      GPIO_Pin_2
#define PLL_DATA_PIN     GPIO_Pin_1
#define PLL_GPIO_PORT    GPIOA
#define PLL_ENABLE_PIN   GPIO_Pin_11
#define PLL_ENABLE_PORT  GPIOB

/* ---------- 公共接口 ---------- */
void DAC_mc14410_Init(void);//初始化电平
void DAC_UpdateAll(void);                     // 刷新全部6路到芯片
void DAC_SetChannel(uint8_t ch, uint8_t val); // 设置任意通道 (1~6, 0~63)
void DAC_SetVoltageUp(void);                  // 第6路升压
void DAC_SetVoltageDown(void);                // 第6路降压
uint16_t DAC_GetCurrentVoltage(void);         // 获取第6路电压 (mV)
void DAC_SendCurrentVoltage(void);            // 串口回传电压信息

#endif