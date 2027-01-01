#ifndef __CHIP_TEST_H
#define __CHIP_TEST_H

#include <stdint.h>
#include "adf4351.h"

/* 芯片编号 用于调试域 芯片 型号报告  */
#define CHIP_MC145158   0
#define CHIP_MC145156   1
#define CHIP_MB1504     2
#define CHIP_MB15E03    3
#define CHIP_ADF4351    4

void ChipTest_SetFreq(uint8_t chip_type, uint32_t freq_khz);
void ChipTest_SetFreq_C(uint8_t chip_type, uint32_t freq_khz);
void ChipTest_SetRef(uint32_t ref_hz);
void ChipTest_SetR(uint16_t r_val);
//void ChipTest_SetFreqRepeat(uint8_t chip_type, uint32_t freq_khz, uint32_t count);
//void ChipTest_SetFreqRepeat(uint8_t chip_type, uint32_t freq_khz);
//void ChipTest_SetFreqRepeat_CTC(uint8_t chip_type, uint32_t freq_khz);
void ChipTest_SetIF1(uint32_t if1_hz);   // 设置测试中频
void ChipTest_RepeatStop(void);//  新增：专用停止控制接口,注意：似乎没使用到
void CTR_stop(void);//芯片测试CTR强制停止并复位

void chip_debug_last_CTR();//芯片连续调试调度函数
void chip_debug_CTC();//芯片连续调试调度函数对接CTC命令处理函数

#endif

