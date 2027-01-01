#include "pin_config.h"
#include "flags_manager.h"
/**
 * 统一初始化板上所有 GPIO（包括各种PLL,DAC,波段控制引脚）。
 * 包含以下防御措施，确保引脚不会被系统默认功能占用：
 * 1. 强制关闭 MCO，释放 PA8。
 * 2. 释放 JTAG 调试引脚（仅保留 SWD），释放 PA15。
 * 3. 重新初始化所有 ADF4351 引脚为推挽输出，并设置安全初始电平。
 */
void Board_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* --------------- 1. 时钟使能 ----------------- */
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* --------------- 2. 防御配置：关闭 MCO，避免 PA8 被占用 ---- */
    RCC_MCOConfig(RCC_MCO_NoClock);

    /* --------------- 3. 防御配置：释放 JTAG，保留 SWD（避免 PA15 被 JTDI 占用）---- */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /* --------------- 4. ADF4351 引脚初始化 ---- */
    GPIO_InitStructure.GPIO_Pin = ADF4351_DATA_PIN | ADF4351_CLK_PIN |
                                  ADF4351_LE_PIN | ADF4351_CE_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(ADF4351_PORT, &GPIO_InitStructure);

    /* --------------- 5. 4351初始化初始电平设置（与原 ADF4351_GPIO_Init 一致）---- */
    CE_H();     // CE 拉高
    LE_L();     // LE 拉低
    CLK_L();    // CLK 拉低
    DATA_L();   // DATA 拉低
			
		/* -------------- 6. PLL 及射频控制引脚初始化 ---- */
		GPIO_InitStructure.GPIO_Pin = PLL_CLK_PIN | PLL_DATA_PIN;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_Init(PLL_GPIO_PORT, &GPIO_InitStructure);

		GPIO_InitStructure.GPIO_Pin = PLL_LE_PIN;
		GPIO_Init(PLL_GPIO_PORT, &GPIO_InitStructure);

		GPIO_InitStructure.GPIO_Pin = PLL2_LE_PIN;
		GPIO_Init(PLL_GPIO_PORT, &GPIO_InitStructure);

		GPIO_InitStructure.GPIO_Pin = PLL_LOCK_PIN;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
		GPIO_Init(PLL_GPIO_PORT, &GPIO_InitStructure);

		GPIO_InitStructure.GPIO_Pin = PLL2_LOCK_PIN;
		GPIO_Init(PLL_GPIO_PORT, &GPIO_InitStructure);

		GPIO_InitStructure.GPIO_Pin = TX_RX_SWITCH_PIN;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_Init(TX_RX_SWITCH_PORT, &GPIO_InitStructure);

		// 波段开关（GPIOA）
		GPIO_InitStructure.GPIO_Pin = BAND_SWITCH_PIN;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
		GPIO_Init(BAND_SWITCH_PORT, &GPIO_InitStructure);

		// 初始电平（原 PLL_HW_Init 中的设置）
		GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN | PLL_LE_PIN | PLL2_LE_PIN);
		GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
		GPIO_ResetBits(BAND_SWITCH_PORT, BAND_SWITCH_PIN);

		/* ------------------- 7. GPIOB 波段控制引脚初始化 ---- */
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);   // 使能 GPIOB 时钟

		// 波段控制（PA12）
		GPIO_InitStructure.GPIO_Pin = BAND_CTRL_PIN;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_Init(BAND_CTRL_PORT, &GPIO_InitStructure);
		GPIO_ResetBits(BAND_CTRL_PORT, BAND_CTRL_PIN);   // 初始拉低
		
		/* -------------------- 8. USART1 引脚初始化 ---- */
    // TX: 复用推挽输出
    GPIO_InitStructure.GPIO_Pin = USART1_TX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(USART1_TX_PORT, &GPIO_InitStructure);

    // RX: 浮空输入
    GPIO_InitStructure.GPIO_Pin = USART1_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(USART1_RX_PORT, &GPIO_InitStructure);
		
		/* ------------------ 9.14410DAC输出控制引脚 ---- */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = PLL_CLK_PIN | PLL_DATA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;//推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(PLL_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = PLL_ENABLE_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;//推挽输出
    GPIO_Init(PLL_ENABLE_PORT, &GPIO_InitStructure);

    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN | PLL_DATA_PIN);
    GPIO_SetBits(PLL_ENABLE_PORT, PLL_ENABLE_PIN);
				
		
		/* ---- 10.   AD8307_ADC1 模拟输入引脚 ---- */
		GPIO_InitStructure.GPIO_Pin = ADC1_IN_PIN;
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
		GPIO_Init(ADC1_IN_PORT, &GPIO_InitStructure);
		
		/* ---- 11. ---- */
		
}