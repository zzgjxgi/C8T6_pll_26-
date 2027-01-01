#include "pll_driver.h"
#include "pc_cmd.h"
#include "usart1_adc.h"
#include "chip_test.h"        // 提供 Cmd_Process, CTR_stop
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
//#include "stm32f10x.h"
#include "stm32f10x_iwdg.h"
#include "params.h"           // 可能原有全局变量定义，现在集中在本文件定义
#include "pin_config.h"       // 引脚定义
#include <stddef.h>
#include "flags_manager.h"

/* ==================== 底层驱动实现 ==================== */

/* ==================== 波段配置表 ==================== */
const BandConfig_t band_configs[BAND_COUNT] = 
{
    {  88000, 110000,  64, 45100000, BAND_CTRL_PIN,  CHIP_MC145158, 0, 0, 0 },
    { 110000, 180000,  64, 45100000, BAND_CTRL_PIN,  CHIP_MC145158, 0, 0, 0 },
    { 180000, 250000,  64, 45100000, BAND_CTRL_PIN,  CHIP_MC145158, 0, 0, 0 },
    { 250000, 320000,  64, 45100000, BAND_CTRL_PIN,  CHIP_MB1504,   0, 0, 0 },
    { 320000, 400000,  64, 45100000, BAND_CTRL_PIN,  CHIP_MB1504,   0, 0, 0 },
    { 400000, 550000,  64, 45100000, BAND_CTRL_PIN,  CHIP_MB1504,   0, 0, 0 },
	{ 550000, 700000, 128, 45100000, BAND_CTRL_PIN,  CHIP_MB15E03,  0, 1, 1 },
    { 700000, 900000, 128, 45100000, BAND_CTRL_PIN,  CHIP_MB15E03,  0, 1, 1 },
    { 900000,1200000, 128, 45100000, BAND_CTRL_PIN,  CHIP_MB15E03,  0, 1, 1 },
    {       0,      0,   0,       0,         0,       0,            0, 0, 0 }
    
};

// ==================== MB145158 驱动 ====================
static void PLL_Write_LE(uint32_t dat, uint8_t ctrl, uint16_t le_pin) 
{
    uint8_t bit_len = (ctrl == 1) ? 15 : 18;
    uint32_t send_data = (dat << 1) | (ctrl & 0x01);
    int8_t i;
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
    GPIO_ResetBits(PLL_GPIO_PORT, le_pin);
    for(i = bit_len - 1; i >= 0; i--) {
        GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
       __NOP(); __NOP();
        if((send_data >> i) & 0x01)
            GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        else
            GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        __NOP();

        GPIO_SetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
       __NOP(); __NOP();
			
    }
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
    __NOP();
    GPIO_SetBits(PLL_GPIO_PORT, le_pin);
    __NOP();
    GPIO_ResetBits(PLL_GPIO_PORT, le_pin);
		__NOP();
    GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
    CTR_stop();

}

// ==================== MB1145156 驱动 ====================
void PLL_Write_145156(uint32_t send_word) 
{
    uint8_t i;
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_LE_PIN);
    delay_us(1);
    for(i = 19; i != 0xFF; i--) {
        GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
        __NOP(); __NOP();
        if((send_word >> i) & 0x01)
            GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        else
            GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        __NOP();
        GPIO_SetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
        __NOP(); __NOP();
    }
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
    delay_us(1);
    GPIO_SetBits(PLL_GPIO_PORT, PLL_LE_PIN);
    __NOP();
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_LE_PIN);
    GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);

}

// ==================== MB1504 驱动 ====================
// 底层串行逐位移位
void MB1504_SendWord(uint32_t data, uint8_t bits, uint16_t le_pin) 
{
    GPIO_ResetBits(PLL_GPIO_PORT, le_pin);
    delay_us(1);
    for (int i = bits - 1; i >= 0; i--) {
        GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
        delay_us(1);
        if ((data >> i) & 1)
            GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        else
            GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        delay_us(1);
        GPIO_SetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
        delay_us(1);
    }
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
    delay_us(1);
    GPIO_SetBits(PLL_GPIO_PORT, le_pin);
    delay_us(1);
    GPIO_ResetBits(PLL_GPIO_PORT, le_pin);
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);

}

// 写入R 
void MB1504_Write_R(uint16_t r, uint8_t sw, uint16_t le_pin) 
{
    uint32_t word = ((uint32_t)(sw & 1) << 15) | ((r & 0x3FFF) << 1) | 1;
    MB1504_SendWord(word, 16, le_pin);
}

//写入 N A 
void MB1504_Write_NA(uint16_t n, uint8_t a, uint16_t le_pin) 
{
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
    delay_us(1);
    uint32_t word = ((uint32_t)(n & 0x7FF) << 8) | ((a & 0x7F) << 1) | 0;
    MB1504_SendWord(word, 19, le_pin);
}

// ==================== MB15E03 驱动 ====================
// 底层串行逐位移位
void E1503_SendWord(uint32_t data, uint8_t bits, uint16_t le_pin) 
{
    GPIO_ResetBits(PLL_GPIO_PORT, le_pin);
    delay_us(1);
    for (int i = bits - 1; i >= 0; i--) {
        GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
        if ((data >> i) & 1)
            GPIO_SetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        else
            GPIO_ResetBits(PLL_GPIO_PORT, PLL_DATA_PIN);
        delay_us(1);
        GPIO_SetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
        delay_us(1);
    }
    GPIO_ResetBits(PLL_GPIO_PORT, PLL_CLK_PIN);
    delay_us(1);
    GPIO_SetBits(PLL_GPIO_PORT, le_pin);
    delay_us(1);
    GPIO_ResetBits(PLL_GPIO_PORT, le_pin);

}

// 写入R
void E1503_Write_R(uint16_t r, uint8_t sw, uint8_t fc, uint8_t lds, uint16_t le_pin) 
{
    uint32_t word = ((uint32_t)(lds & 1) << 17) |
                    ((uint32_t)(fc  & 1) << 16) |
                    ((uint32_t)(sw  & 1) << 15) |
                    ((r & 0x3FFF) << 1) |
                    1;
    E1503_SendWord(word, 18, le_pin);
}

//写入 N A 
void E1503_Write_NA(uint16_t n, uint8_t a, uint16_t le_pin) 
{
    uint32_t word = ((uint32_t)n << 8) |
                    ((a & 0x7F) << 1) |
                    0;
    E1503_SendWord(word, 19, le_pin);
}


// ==================== 形成接收频率设置 ====================
void RX_Set_Freq_KHz(uint32_t rx_khz) 
{
    uint32_t rx_hz = rx_khz * 1000UL;
    uint32_t lo_hz = rx_hz + IF1;
    uint32_t step  = F_REF / R_VAL;
    uint32_t total_div = lo_hz / step;
    uint16_t N = total_div / PRESCALER_P;
    uint8_t A = total_div % PRESCALER_P;
    current_freq = rx_khz; //形成频率，全局变量
	  BandSwitch_Set(rx_khz);//波段配置判断
    uint8_t chip = band_configs[current_band_index].chip_type;
    uint8_t sw   = band_configs[current_band_index].sw;

    if (chip == CHIP_MC145158) {
        PLL_Write(R_VAL, 1);
        PLL_Write(((uint32_t)N << 7) | A, 0);
    } else if (chip == CHIP_MB1504) {
        MB1504_Write_R(R_VAL, sw, PLL_LE_PIN);
        MB1504_Write_NA(N, A, PLL_LE_PIN);
    } else if (chip == CHIP_MB15E03) {
        uint8_t fc  = band_configs[current_band_index].fc;
        uint8_t lds = band_configs[current_band_index].lds;
        E1503_Write_R(R_VAL, sw, fc, lds, PLL_LE_PIN);
        E1503_Write_NA(N, A, PLL_LE_PIN);
    }
    
    /* ★ 写芯片之后，根据 chip 置位 */
    ChipFlag_SetBiz(chip);  /* ★ 调用 准备报告芯片信息 */
    
}

/*==========================================================
 *  1504 扫描接收参数计算
 *  计算  N  A  写死：P=64 , sw = 0
 *  绕过波段表，形成接收频率设置 
 *  指定芯片1504
 *  带频率参数调用
=============================================================*/
void RX1504_Freq_KHz(uint32_t rx_khz) 
{
    uint32_t rx_hz = rx_khz * 1000UL;//频率千赫兹转换赫兹
    uint32_t lo_hz = rx_hz + IF1;//本振频率 = 实参频率 + 中频
    uint32_t step  = F_REF / R_VAL; //频率间隔（扫描步长）= 参考频率 / R分频系数（注意，可能被改变）
    uint32_t total_div = lo_hz / step;//总分频比,1504芯片11位N主计数器（16~2047）
    uint16_t N = total_div / 64;// N = 总分频比 / 模数（64或32）
    uint8_t A = total_div % 64;// A = （总分频比 / 模数）的余数
    current_freq = rx_khz; //对外暴露“当前频率”，全局变量（注意，可能被改变）

    
    USART1_SendString("RX1504_Freq_KHz   R , N , A ,current_freq =  ");
	USART1_SendNum(R_VAL, NULL, ",");
    USART1_SendNum(N, NULL, ",");
	USART1_SendNum(A, NULL, "\r\n");
    USART1_SendNum(current_freq , NULL, ",");
   


    MB1504_Write_R(R_VAL, 0, PLL_LE_PIN);//指定：模数64，LE脚GPIO_Pin_3
    MB1504_Write_NA(N, A, PLL_LE_PIN);
        
    /* ★ 写芯片之后，根据 chip 置位 */
    //ChipFlag_SetBiz(CHIP_MB1504);  /* ★ 调用 准备报告芯片信息 */
    ChipFlag_SetBiz(2);  /* ★ 调用 准备报告芯片信息 */
    
}

/*==========================================================
 *  1504 扫描发射参数计算
 *  计算  N  A  
 *  绕过波段表，形成发射频率设置 
 *  指定芯片1504
 *  带频率参数调用
=============================================================*/
void TX1504_Freq_KHz(uint32_t tx_khz) 
{

    uint32_t tx_hz = tx_khz * 1000UL;
    uint32_t step  = F_REF / R_VAL;
    uint32_t total_div = tx_hz / step;
    uint16_t N = total_div / 64;
    uint8_t A = total_div % 64;
    tx_freq_khz = tx_khz;//对外暴露“当前发射频率”，全局变量（注意，可能被改变）


    MB1504_Write_R(R_VAL, 0, PLL2_LE_PIN);
    MB1504_Write_NA(N, A, PLL2_LE_PIN);

    /* ★ 写芯片之后，根据 chip 置位 */
    //ChipFlag_SetBiz(CHIP_MB1504);  /* ★ 调用 准备报告芯片信息 */
    ChipFlag_SetBiz(2);  /* ★ 调用 准备报告芯片信息 */
    
}

// ==================== 形成发射频率设置 ====================
void TX_Set_Freq_KHz(uint32_t tx_khz) 
{
    uint32_t tx_hz = tx_khz * 1000UL;
    uint32_t step  = F_REF / R_VAL;
    uint32_t total_div = tx_hz / step;
    uint16_t N = total_div / PRESCALER_P;
    uint8_t A = total_div % PRESCALER_P;
    tx_freq_khz = tx_khz;//业务修改全局变量，待核查
    BandSwitch_Set(tx_khz);//波段配置判断
    uint8_t chip = band_configs[current_band_index].chip_type;
    uint8_t sw   = band_configs[current_band_index].sw;

    if (chip == CHIP_MC145158) {
        PLL2_Write(R_VAL, 1);
        PLL2_Write(((uint32_t)N << 7) | A, 0);
    } else if (chip == CHIP_MB1504) {
        MB1504_Write_R(R_VAL, sw, PLL2_LE_PIN);
        MB1504_Write_NA(N, A, PLL2_LE_PIN);
    } else if (chip == CHIP_MB15E03) {
        uint8_t fc  = band_configs[current_band_index].fc;
        uint8_t lds = band_configs[current_band_index].lds;
        E1503_Write_R(R_VAL, sw, fc, lds, PLL2_LE_PIN);
        E1503_Write_NA(N, A, PLL2_LE_PIN);
    }

    /* ★ 写芯片之后，根据 chip 置位 */
    ChipFlag_SetBiz(chip);  /* ★ 调用 准备报告芯片信息 */

}

/*==========================================================
 *  1504 扫描接收参数计算
 *  计算  N  A  写死：P=64 , sw = 0
 *  绕过波段表，形成接收频率设置 
 *  指定芯片1504
 *  带频率参数调用
=============================================================*/
void RX15E03_Freq_KHz(uint32_t rx_khz) 
{
    uint32_t rx_hz = rx_khz * 1000UL;//频率千赫兹转换赫兹
    uint32_t lo_hz = rx_hz + IF1;//本振频率 = 实参频率 + 中频
    uint32_t step  = F_REF / R_VAL; //频率间隔（扫描步长）= 参考频率 / R分频系数（注意，可能被改变）
    uint32_t total_div = lo_hz / step;//总分频比,1504芯片11位N主计数器（16~2047）
    uint16_t N = total_div / 128;// N = 总分频比 / 模数（64或128）
    uint8_t A = total_div % 128;// A = （总分频比 / 模数）的余数
    current_freq = rx_khz; //对外暴露“当前频率”，全局变量（注意，可能被改变）  

    
    USART1_SendString("RX15E03_Freq_KHz   R , N , A ,rx_hz =  ");
	USART1_SendNum(R_VAL, NULL, ",");
    USART1_SendNum(N, NULL, ",");
	USART1_SendNum(A, NULL, "\r\n");
    USART1_SendNum(rx_hz , NULL, ",");  


    E1503_Write_R(R_VAL, 0, 1, 1, PLL_LE_PIN);//指定：模数128，LE脚GPIO_Pin_3 待核实
    E1503_Write_NA(N, A, PLL_LE_PIN);
        
    /* ★ 写芯片之后，根据 chip 置位 */
    //ChipFlag_SetBiz(CHIP_MB1504);  /* ★ 调用 准备报告芯片信息 */
    ChipFlag_SetBiz(3);  /* ★ 调用 准备报告芯片信息 */
    
}


void Set_TX_RX_Freq(uint32_t freq_khz) 
{
    TX_Set_Freq_KHz(freq_khz);
    delay_us(1);
    RX_Set_Freq_KHz(freq_khz);
}

// ==================== 波段切换 ====================
void BandSwitch_Init(void) 
{
    // 无需额外操作
}

void BandSwitch_Set(uint32_t freq_khz) 
{
    int matched = -1;
    for (int i = 0; i < BAND_COUNT; i++) {
        if (band_configs[i].freq_low == 0 && band_configs[i].freq_high == 0)
            break;
        if (freq_khz >= band_configs[i].freq_low && 
            freq_khz <= band_configs[i].freq_high) {
            matched = i;
            break;
        }
    }
    
    if (matched < 0 || (uint32_t)matched == current_band_index)
    return;
    
    for (int i = 0; i < BAND_COUNT; i++) {
        if (band_configs[i].gpio_pin != 0)
            GPIO_ResetBits(GPIOB, band_configs[i].gpio_pin);
    }
    
    GPIO_SetBits(GPIOB, band_configs[matched].gpio_pin);
    
    PRESCALER_P = band_configs[matched].prescaler;
    IF1  = band_configs[matched].if_freq;//参数被波段表绑定了，待优化？
    current_band_index = matched;
}

// ==================== PLL_GPIO 初始化 ====================
void PLL_HW_Init(void) 
{
    // 引脚定义和初始化已迁移至 pin_config.h 集中管理
    RX_Set_Freq_KHz(150000); // 复位后默认频率
}

uint8_t PLL_Is_Locked(void) 
{
    return GPIO_ReadInputDataBit(PLL_GPIO_PORT, PLL_LOCK_PIN) == SET ? 1 : 0;
}

uint8_t PLL2_Is_Locked(void) 
{
    return GPIO_ReadInputDataBit(PLL_GPIO_PORT, PLL2_LOCK_PIN) == SET ? 1 : 0;
}

void PLL_Write(uint32_t dat, uint8_t ctrl) 
{
    PLL_Write_LE(dat, ctrl, PLL_LE_PIN);
}

void PLL2_Write(uint32_t dat, uint8_t ctrl) 
{
    PLL_Write_LE(dat, ctrl, PLL2_LE_PIN);
    __NOP();
}