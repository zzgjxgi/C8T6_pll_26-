#ifndef __CAL_FLASH_H
#define __CAL_FLASH_H

#include <stdint.h>
#include "params.h"

/* Flash 存储地址定义 */
#define CAL_FLASH_ADDR   0x0800FC00   // 最后一页起始地址（1KB页）
#define CAL_FLASH_PAGE   63           // 页号（STM32F103C8T6 共64页，编号0~63）

/* 魔数定义 */
#define CAL_MAGIC        0x564E4143   // "VNA" 的 ASCII 码

/* 校准数据结构体 */
typedef struct {
    uint32_t magic;                // 魔数，用于判断数据是否有效
    uint32_t start_khz;            // 校准起始频率
    uint32_t end_khz;              // 校准终止频率
    uint16_t point_count;          // 校准点数
    uint16_t reserved;             // 保留，用于对齐
    int16_t  cal_volt[CAL_POINTS];        // 校准电压表（CAL_POINTS=300）
    uint32_t checksum;             // 校验和
} CalFlashData_t;

/* 对外接口函数 */
void Cal_Flash_Init(void);         // 上电初始化，加载Flash中的校准数据
uint8_t Cal_Flash_Save(void);      // 保存当前校准数据到Flash
uint8_t Cal_Flash_Load(void);      // 从Flash读取并校验校准数据

#endif