#include "chip_test.h"
#include "stm32f10x.h"
#include "stm32f10x_iwdg.h"
#include <stddef.h>
#include <stdint.h>
#include "pin_config.h" // 集中后的引脚定义与初始化
#include "pll_driver.h"
#include "usart1_adc.h"
#include "params.h"
#include "flags_manager.h"
#include "pc_cmd.h"
#include "help_text.h"


// #include "status_manager.h"


//=============各种芯片调试函数=======================
//------修改参考晶体频率-----------
void ChipTest_SetRef(uint32_t ref_hz)
{
	// 禁止在扫描/校准/调试时修改频率参数
    if (! Is_Cmd_R_M_Allowed() ) return;

	if (ref_hz < 1000000 || ref_hz > 50000000)
	{
		USART1_SendString("Ref out of range (1~50 MHz)\r\n");
		return;
	}
	if (ref_hz % 5000 != 0)
	{
		USART1_SendString("Error: Ref must be divisible by 5000 Hz!\r\n");
		return;
	}

	F_REF = ref_hz;				/* 写 g_params.p_F_REF */
								// R_VAL = F_REF / 5000;           /* 写 g_params.p_R_VAL */
	R_VAL = F_REF / pd_freq_hz; /* 写 g_params.p_R_VAL */
	if (R_VAL < 8)
		R_VAL = 8;
	if (R_VAL > 16383)
		R_VAL = 16383;

	USART1_SendString("Ref set to: ");
	USART1_SendNum(F_REF, NULL, " Hz, f_pd: 5000 Hz, R_VAL: ");
	USART1_SendNum(R_VAL, NULL, "\r\n");
}

//================单片机复位操作======================
// 复位单片机函数
void Cmd_SystemReset(void)
{
	USART1_SendString("Reset Triggered\r\n");
	delay_ms(2);
	//    __disable_irq();
	NVIC_SystemReset();
}

/**
 * @brief  CJ命令：修改测试用晶振频率（自动计算测试用R值）
 */

/**
 * @brief  芯片测试：指定芯片、频率和临时晶体频率
 * @param  chip_type  芯片类型
 * @param  freq_khz   频率，单位 kHz
 * @param  ref_hz     临时晶体频率，单位 Hz（如 12000000）
 */

/**
 * @brief  CI 命令：修改测试用中频频率
 * @param  if1_hz  中频频率，单位 Hz，范围 10 MHz ~ 50 MHz
 */
void ChipTest_SetIF1(uint32_t if1_hz)
{
	if (if1_hz < 0 || if1_hz > 50000000)
	{
		USART1_SendString("IF1 out of range (0~50 MHz)\r\n");
		return;
	}
	// test_IF1 = if1_hz;
	g_params.p_IF1 = if1_hz; // 直接修改快照参数，生效至重启前
	USART1_SendString("Test g_params.p_IF1 set to: ");
	USART1_SendNum(g_params.p_IF1, NULL, " Hz (");
	USART1_SendNum(g_params.p_IF1 / 1000, NULL, " kHz)\r\n");
}

/**
 * @brief  CR命令：单独修改测试用R值（备用）
 */
void ChipTest_SetR(uint16_t r_val)
{
	if (r_val < 8 || r_val > 16383)
	{
		USART1_SendString("R_VAL out of range (8~16383)\r\n");
		return;
	}
	R_VAL = r_val;
	USART1_SendString("R_VAL set to: ");
	USART1_SendNum(R_VAL, NULL, "\r\n");
}

/**
 * @brief  CT命令执行函数（非解析函数，非中间函数）：用测试参数写频，完成后立即恢复正常参数
 */
void ChipTest_SetFreq(uint8_t chip_type, uint32_t freq_khz)
{
	switch (chip_type)
	{
	case CHIP_MC145158:
		if (freq_khz > 250000)
			PRESCALER_P = 128;
		else
			PRESCALER_P = 64;
		// IF1 = test_IF1;
		break;

	case CHIP_MC145156:
		if (freq_khz > 250000)
			PRESCALER_P = 128;
		else
			PRESCALER_P = 64;
		// IF1 = test_IF1;
		break;

	case CHIP_MB1504:
		PRESCALER_P = 64;
		// IF1 = test_IF1;
		break;

	case CHIP_MB15E03:
		// IF1 = test_IF1;
		PRESCALER_P = 128;
		break;

	case CHIP_ADF4351:

		ADF4351_SetFreq(freq_khz);
		return; // 直接返回，不打印 N/A
	default:
		USART1_SendString("Unknown chip type\r\n");
		return;
	}

	uint32_t rx_hz = freq_khz * 1000UL;
	uint32_t lo_hz = rx_hz + IF1;
	uint32_t step = F_REF / R_VAL;
	uint32_t total_div = lo_hz / step;
	uint16_t N = total_div / PRESCALER_P;
	uint8_t A = total_div % PRESCALER_P;
	
	//  调用芯片驱动（写频）
	switch (chip_type)
	{
	case CHIP_MC145158:
		PLL_Write(R_VAL, 1);
		PLL_Write(((uint32_t)N << 7) | A, 0);
		PLL2_Write(R_VAL, 1);
		PLL2_Write(((uint32_t)N << 7) | A, 0);

		break;

	case CHIP_MC145156:
		// 数据格式：LAST DATA BIT IN (BIT NO. 19) lsb "A1 A2...A7 N1 N2   N10 SW2 SW1" MSB(FIRST DATA BIT IN (BIT NO. 1)
		PLL_Write_145156(((uint32_t)1 << 19) | ((uint32_t)0 << 18) | ((uint32_t)N << 7) | A);
		// PLL2_Write( ((uint32_t)1 << 19) | ((uint32_t)0 << 18) | ((uint32_t)N << 7) | A, 0 );
		break;

	case CHIP_MB1504:	{
		uint8_t sw = band_configs[current_band_index].sw; // 从波段表读取
		// 如果 MB1504 不需要 fc/lds，可以忽略
		MB1504_Write_R(R_VAL, sw, PLL_LE_PIN);
		MB1504_Write_NA(N, A, PLL_LE_PIN);
		break;
		}
	
	case CHIP_MB15E03:	{
		uint8_t sw = band_configs[current_band_index].sw;
		uint8_t fc = band_configs[current_band_index].fc;
		uint8_t lds = band_configs[current_band_index].lds;
		// ----- 仅提示不修正 -----
		uint16_t expected_p = (sw == 1) ? 64 : 128;
		if (PRESCALER_P != expected_p)
		{
			USART1_SendString("??  Warning: SW/PRESCALER_P mismatch!\r\n");
			USART1_SendString("   SW = ");
			USART1_SendNum(sw, 0, "");
			USART1_SendString("   PRESCALER_P = ");
			USART1_SendNum(PRESCALER_P, 0, "");
			USART1_SendString("   Expected = ");
			USART1_SendNum(expected_p, 0, "\r\n");
			USART1_SendString("   Continuing with current PRESCALER_P...\r\n");
			// 不修改 PRESCALER_P，继续执行
		}

		// ----- 正常计算 N/A -----
		uint32_t total_div = (freq_khz * 1000UL + IF1) / (F_REF / R_VAL);
		uint16_t N = total_div / PRESCALER_P;
		uint8_t A = total_div % PRESCALER_P;

		E1503_Write_R(R_VAL, sw, fc, lds, PLL_LE_PIN);
		E1503_Write_NA(N, A, PLL_LE_PIN);
		break;
	}
	}
}

/* ============================================================
 * CTR连续调试调度：两个标志都成立才写一次芯片
 * 不清任何标志，清了会导致只写一次就停
 * ============================================================ */
void chip_debug_last_CTR()
{
    if (all_pll_debug_flag == 0) {
        return;
    }
    if (params_tx_done_flag == 0) {
        return;
    }
	ChipTest_SetFreq_C(chip_debug_type, chip_debug_freq_khz); // 带芯片型号和频率参数。	
}

/* ============================================================
 * CTC 连续调试调度：两个标志都成立才写一次芯片
 * 不清任何标志，清了会导致只写一次就停
 * ============================================================ */
void chip_debug_CTC()
{
	if (chip_debug_CTC_flag == 0)
	{
		return;
	}
	    if (params_tx_done_flag == 0) {
        return;
    }
	// USART1_SendString("chip_debug_type,freq = ");
	// USART1_SendNum(chip_debug_type, NULL, ",");//避免上位机静默
	// USART1_SendNum(chip_debug_freq_khz, NULL, "   ");	
	ChipTest_SetFreq_C(chip_debug_type, chip_debug_freq_khz); // 带芯片型号和频率参数。
}



/*
 * @brief  专属于CTC命令的底层操作：用测试参数写频，完成后立即恢复正常参数
 * 当前文件独用，无声明,待抽出合并到芯片测试文件
 */
void ChipTest_SetFreq_C(uint8_t chip_type, uint32_t freq_khz)
{

	//uint8_t saved_band = current_band_index;
	//uint16_t saved_prescaler = PRESCALER_P; // 分频系数为可修改变量
	ChipFlag_SetDebug(chip_type);   /* ★ 在 switch 外面，先置位 */

	switch (chip_type)
	{
	case CHIP_MC145158:
		if (freq_khz > 225000)
			PRESCALER_P = 128;
		else
			PRESCALER_P = 64;
		// IF1 = test_IF1;
		break;

	case CHIP_MC145156:
		if (freq_khz > 225000)
			PRESCALER_P = 128;
		else
			PRESCALER_P = 64;
		// IF1 = test_IF1;
		break;

	case CHIP_MB1504:
		PRESCALER_P = 64;
		// IF1 = test_IF1;
		break;

	case CHIP_MB15E03:
		PRESCALER_P = 128;
		// IF1 = test_IF1;
		break;

	case CHIP_ADF4351:
		ADF4351_SetFreq(freq_khz);
		// USART1_SendString("ChipTest: freq ");
		// USART1_SendNum(freq_khz, NULL, " kHz, chip ");
		// USART1_SendNum(chip_type, NULL, "\r\n");
		return; // 直接返回，不打印 N/A
	default:
		USART1_SendString("Unknown chip type\r\n");
		return;
	}

	// 4. 计算 N/A
	uint32_t rx_hz = freq_khz * 1000UL;
	uint32_t lo_hz = rx_hz + IF1;
	uint32_t step = F_REF / R_VAL;
	uint32_t total_div = lo_hz / step;
	uint16_t N = total_div / PRESCALER_P;
	uint8_t A = total_div % PRESCALER_P;

	// 5. 调用芯片驱动（写频）
	switch (chip_type)
	{
	case CHIP_MC145158:
		PLL_Write(R_VAL, 1);				  // 控制位1写R寄存器
		PLL_Write(((uint32_t)N << 7) | A, 0); // 控制位0写NA寄存器
		PLL2_Write(R_VAL, 1);				  // 写PLL2，发射VCO，不加中频
		PLL2_Write(((uint32_t)N << 7) | A, 0);
		break;

	case CHIP_MB1504:
	{
		uint8_t sw = 0;
		MB1504_Write_R(R_VAL, sw, PLL_LE_PIN);
		MB1504_Write_NA(N, A, PLL_LE_PIN);
		break;
	}

	case CHIP_MB15E03:
	{
		uint8_t sw = 0;
		uint8_t fc = 1;
		uint8_t lds = 1;
		// ----- 计算 N/A 并调用15E03写寄存器-----
		uint32_t total_div = (freq_khz * 1000UL + IF1) / (F_REF / R_VAL);
		uint16_t N = total_div / PRESCALER_P;
		uint8_t A = total_div % PRESCALER_P;
		E1503_Write_R(R_VAL, sw, fc, lds, PLL_LE_PIN); // 移位引脚共用，已经定义
		E1503_Write_NA(N, A, PLL_LE_PIN);
		break;
	}
	}

	// 6. 打印调试参数，恢复正常参数（写完频率后立刻恢复）

	// 先打印芯片参数，避免被覆盖。此打印可屏蔽，避免干扰spi写寄存器
	// 以下打印待优化，一次性显示在上位机日志栏，状态栏或参数栏
	USART1_SendString("ChipTest: freq ");
	USART1_SendNum(freq_khz, NULL, " kHz, chip ");
	USART1_SendNum(chip_type, NULL, "  ");
	USART1_SendString("  N:");
	USART1_SendNum(N, 0, "");
	USART1_SendString("  A:");
	USART1_SendNum(A, 0, "");
	USART1_SendString("  R:");
	USART1_SendNum(R_VAL, 0, "");
	USART1_SendString("  P:");
	USART1_SendNum(PRESCALER_P, 0, "");
	USART1_SendString("  IF1:");
	USART1_SendNum(IF1, 0, "");

	USART1_SendString("\r\n");
}

// === 新增：停止函数置位（供外部调用） ===注意：似乎没使用到
void ChipTest_RepeatStop(void)
{
	chip_test_stop_flag = 1;
}

//=== 新增：芯片测试时强制停止CTR执行并复位 ===
void CTR_stop(void)
{
	// ★ 仅在非扫描模式下且停止标志置位时软复位
	// ★ 必须深入循环移位操作函数中才能复位，教训
	if (!scan_running_flag && chip_test_stop_flag)
	{
		delay_ms(1);
		//			uart_tx_emergency_stop = 1;
		chip_test_stop_flag = 1;
		//		  delay_ms(1);
		//			Safe_SystemReset();
	}
}