#include "cal_flash.h"
#include "params.h"
#include "usart1_adc.h"
#include "stm32f10x_flash.h"
#include "stm32f10x_iwdg.h"
//#include "status_manager.h"
#include "flags_manager.h"

/* 全局校准数据缓冲区，避免大结构体占用栈空间 */
static CalFlashData_t cal_flash_data;

/* 计算校验和 */
static uint32_t Cal_Flash_Checksum(CalFlashData_t *data)
{
    uint32_t sum = 0;
    uint16_t *p = (uint16_t *)data;
    // 跳过 checksum 字段本身（最后4字节）
    for (uint16_t i = 0; i < (sizeof(CalFlashData_t) - 4) / 2; i++) {
        sum += p[i];
    }
    return sum;
}

/* 从Flash读取校准数据并校验 */
uint8_t Cal_Flash_Load(void)
{
    uint16_t *src = (uint16_t *)CAL_FLASH_ADDR;
    uint16_t *dst = (uint16_t *)&cal_flash_data;

    // 读取整个结构体
    for (uint16_t i = 0; i < sizeof(CalFlashData_t) / 2; i++) {
        dst[i] = src[i];
    }

    // 验证魔数和校验和
    if (cal_flash_data.magic != CAL_MAGIC) {
        return 0;
    }

    uint32_t calc_sum = Cal_Flash_Checksum(&cal_flash_data);
    if (calc_sum != cal_flash_data.checksum) {
        return 0;
    }

    // 校验通过，恢复校准数据到全局变量
    cal_start_khz = cal_flash_data.start_khz;
    cal_end_khz = cal_flash_data.end_khz;
    cal_point_count = cal_flash_data.point_count;

    for (uint16_t i = 0; i < cal_flash_data.point_count; i++) {
        cal_volt[i] = cal_flash_data.cal_volt[i];
    }
    cal_valid_flag = 1;
    return 1;
}

/* 保存当前校准数据到Flash */
uint8_t Cal_Flash_Save(void)
{
    // 填充全局数据缓冲区
    cal_flash_data.magic = CAL_MAGIC;
    cal_flash_data.start_khz = cal_start_khz;
    cal_flash_data.end_khz = cal_end_khz;
    cal_flash_data.point_count = cal_point_count;
    cal_flash_data.reserved = 0;

    for (uint16_t i = 0; i < cal_point_count; i++) {
        cal_flash_data.cal_volt[i] = cal_volt[i];
    }

    cal_flash_data.checksum = Cal_Flash_Checksum(&cal_flash_data);

    // ===== 擦除页 =====
    IWDG_ReloadCounter();
    __disable_irq();

    FLASH_Unlock();
    FLASH_ErasePage(CAL_FLASH_ADDR);
    FLASH_Lock();

    __enable_irq();
    IWDG_ReloadCounter();

    // ===== 写入数据 =====
    IWDG_ReloadCounter();
    __disable_irq();

    FLASH_Unlock();
    uint16_t *src = (uint16_t *)&cal_flash_data;
    for (uint16_t i = 0; i < sizeof(CalFlashData_t) / 2; i++) {
        FLASH_ProgramHalfWord(CAL_FLASH_ADDR + i * 2, src[i]);
    }
    FLASH_Lock();

    __enable_irq();
    IWDG_ReloadCounter();

    // 验证写入
    return Cal_Flash_Load();//校验正确后返回return 1否则0,供主循环判断
}

/* 上电初始化，加载Flash中的校准数据 */
void Cal_Flash_Init(void)
{
    USART1_SendString("Cal_Flash_Init called\r\n");

    if (Cal_Flash_Load()) {
        USART1_SendString("Cal loaded: ");
        USART1_SendNum(cal_start_khz, "", "~");
        USART1_SendNum(cal_end_khz, "", " kHz, points: ");
        USART1_SendNum(cal_point_count, "", "\r\n");
    } else {
        USART1_SendString("Cal data invalid or missing\r\n");
    }
}