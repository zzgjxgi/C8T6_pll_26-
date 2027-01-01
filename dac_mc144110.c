#include "dac_mc144110.h"
#include "pin_config.h"
#include "flags_manager.h"
/*
 * dac_mc144110.c
 *
 * 驱动 MC144110P 六通道 6-bit DAC (DIP-18封装)
 * 协议：36-bit 纯数据帧，MSB 优先，CLK 下降沿移位，ENB 上升沿锁存。
 * 最后移入的字对应 Q1，最先移入的对应 Q6。
 * 发送顺序：Q6 (索引5) → Q5 → Q4 → Q3 → Q2 → Q1 (索引0)
 */

#include "dac_mc144110.h"
#include "usart1_adc.h"                // 您的串口发送头文件
#include "params.h"

/* ---------- 全局通道数据 ---------- */
// 6路台阶缓存，上电初始值均为 32（中间值）
static uint8_t dac_channels[6] = {32, 32, 32, 32, 32, 32}; // 索引1~6对应Q1~Q6

/* ============================================================
 *   第4路 (Q4) 专用实测校准表 (mV)
 *   目前全为 0，等待硬件校准后填入 64 个实际测量值。
 *   校准方法：台阶0→63依次输出，用万用表测第11脚电压并填入。
 *   其他通道不受此表影响。
 * ============================================================ */
static const uint16_t DAC_CH4_CAL_TABLE[64] = {
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0
};

/* ---------- 低层硬件操作 ---------- */

static void DAC_WriteBit(uint8_t bit)
{
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);     // CLK = 0
    if (bit)
        GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
    else
        GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
    for (volatile uint8_t d = 0; d < 10; d++);      // 数据建立时间

    GPIO_SetBits(PLL_GPIO_PORT, PLL_CLK_PIN);       // CLK = 1
    for (volatile uint8_t d = 0; d < 10; d++);
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);     // CLK = 0，产生下降沿
}

static void DAC_Send36Bits(void)
{
    // Q6→Q1 顺序（索引5→0），每个字 MSB 先发
    for (int8_t ch = 5; ch >= 0; ch--)
    {
        uint8_t val = dac_channels[ch] & 0x3F;
        for (int8_t b = 5; b >= 0; b--)
        {
            DAC_WriteBit((val >> b) & 0x01);
        }
    }
}

/**
 * @brief  刷新全部 6 路输出（ENB低→发36位→ENB高）
 */
void DAC_UpdateAll(void)
{
    GPIO_ResetBits(PLL_ENABLE_PORT, PLL_ENABLE_PIN); // ENB = 0，允许移位
    for (volatile uint8_t d = 0; d < 5; d++);
    DAC_Send36Bits();
    for (volatile uint8_t d = 0; d < 5; d++);
    GPIO_SetBits(PLL_ENABLE_PORT, PLL_ENABLE_PIN);   // ENB ↑，锁存输出
}

/* ---------- 公共接口 ---------- */
//
void DAC_mc14410_Init(void)
{
    DAC_UpdateAll();
    DAC_SetChannel(3, 40);
    DAC_SetChannel(4, 0);
    DAC_SetChannel(5, 15);
}

/**
 * @brief  独立设置任意通道 (ch=1~6, val=0~63)
 */
void DAC_SetChannel(uint8_t ch, uint8_t val)
{
    if (ch >= 1 && ch <= 6 && val <= 63)
    {
        dac_channels[ch-1] = val;
        DAC_UpdateAll();
    }
}

/**
 * @brief  第4路升压 (U 命令)
 */
void DAC_SetVoltageUp(void)
{
    if (dac_channels[3] < 63)        // 索引3对应Q4
    {
        dac_channels[3]++;
        DAC_UpdateAll();
    }
    DAC_SendCurrentVoltage();
}

/**
 * @brief  第4路降压 (D 命令)
 */
void DAC_SetVoltageDown(void)
{
    if (dac_channels[3] > 0)
    {
        dac_channels[3]--;
        DAC_UpdateAll();
    }
    DAC_SendCurrentVoltage();
}

/**
 * @brief  获取第4路当前电压值 (mV)
 *         优先使用实测校准表；若表尚未校准(全0)，则返回原始台阶值供参考。
 */
uint16_t DAC_GetCurrentVoltage(void)
{
    uint8_t step = dac_channels[3];

    // 检查校准表是否已填入数据（非全0即可用）
    uint8_t table_empty = 1;
    for (uint8_t i = 0; i < 64; i++)
    {
        if (DAC_CH4_CAL_TABLE[i] != 0)
        {
            table_empty = 0;
            break;
        }
    }

    if (!table_empty)
    {
        return DAC_CH4_CAL_TABLE[step];       // 返回实测校准值
    }
    else
    {
        return (uint16_t)step;                // 校准前暂时返回台阶编号
    }
}

/**
 * @brief  串口回传第4路电压
 */
void DAC_SendCurrentVoltage(void)
{
    uint16_t v = DAC_GetCurrentVoltage();
    USART1_SendString("DAC CH4: step=");
    USART1_SendByte('0' + (dac_channels[3] / 10) % 10);
    USART1_SendByte('0' + dac_channels[3] % 10);
    USART1_SendString(", voltage=");
    if (v >= 1000) USART1_SendByte('0' + v / 1000);
    USART1_SendByte('0' + (v / 100) % 10);
    USART1_SendByte('0' + (v / 10) % 10);
    USART1_SendByte('0' + v % 10);
    USART1_SendString(" mV\r\n");
}

/*
// 单独控制任意通道的标准调用
将第1路设为台阶15
DAC_SetChannel(1, 15);

// 将第3路设为台阶60
DAC_SetChannel(3, 60);

// 将第6路设为台阶0（最小输出）
DAC_SetChannel(6, 0);
*/

/*
// 逐步增加衰减（提高输出电压）
for (int i = 0; i < 63; i++) {
    DAC_SetVoltageUp();
    Delay_ms(50);
}

// 逐步降低衰减（降低输出电压）
for (int i = 63; i > 0; i--) {
    DAC_SetVoltageDown();
    Delay_ms(50);
}
*/