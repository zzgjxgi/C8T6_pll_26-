#ifndef __PC_CMD_H
#define __PC_CMD_H

#include "stm32f10x.h"

/**
 * @brief 串口1命令处理主函数（原调用入口，保持名称不变）
 */
void Cmd_Process(void);

uint8_t Is_Cmd_R_M_Allowed(void);/* 命令检查。返回类型按实际定义，无参就写 void */


#endif