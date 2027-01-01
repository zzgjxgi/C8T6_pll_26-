#ifndef __HELP_TEXT_H
#define __HELP_TEXT_H

#include <stdint.h>   // 提供 uint8_t、uint32_t 等类型

void Show_Help(void);
void Debug_Init(void);

// 调试用带时间戳打印
// 调试时间戳工具
void PrintTime_us(uint8_t label);
//void PrintTime_ms(uint8_t label);
//单片机复位函数声明
void Cmd_SystemReset(void);



#endif