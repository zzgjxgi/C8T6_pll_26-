#include "adf4351.h"
#include "stm32f10x.h"
#include "stm32f10x_iwdg.h"
#include "pll_driver.h"
#include "usart1_adc.h"
#include "chip_test.h"
#include "help_text.h"
#include <stddef.h>
#include "params.h"
#include "pc_cmd.h"
#include "pin_config.h" // 集中后的引脚定义与初始化
#include "flags_manager.h"

// ==================== 缓存数组 ====================
static uint32_t reg_cache[6] = {0};

// ===========ADF4351驱动, 高速SPI写入32位数据 ==============
void ADF4351_Write(uint32_t adf_dat)
{
    uint8_t i;
    /*
          //切勿删除下列打印，不影响扫描。静态可观察寄存器配置是否正确
        //CTR4命令示波器捕捉寄存器写32位数据时必须临时注释掉，否则只能看到R5寄存器
          // 勿删除！！现在开始，所有的打印都用 entry_flag 而不是全局变量
        if (all_pll_debug_flag == 0  ) {
            char bin_buf[40];
                uint32_to_bin_str(adf_dat, bin_buf);
        USART1_SendString("[ADF] ");
        USART1_SendHex(adf_dat, 8);
        USART1_SendString(" ");
        USART1_SendString(bin_buf);
        USART1_SendString("\r\n");
    }
    */
    LE_L();
    for (i = 0; i < 32; i++)
    {
        if (adf_dat & 0x80000000)
            DATA_H();
        else
            DATA_L();
        CLK_L();
        __NOP();
        __NOP();
        CLK_H();
        __NOP();
        __NOP();
        adf_dat <<= 1;
    }
    LE_H();
    __NOP();
    __NOP();
    LE_L();
}

// ==================== ADF4351_寄存器初始化 ====================
void ADF4351_Init(void)
{
    uint32_t reg5 = 0x00580005; // bit23:22=01（数字锁定检测）
    uint32_t reg4 = 0x00DC803C;
    uint32_t reg3 = 0x00848000 | (150 << 3);
    uint32_t reg2 = 0x08004E42;
    uint32_t reg1 = 0x00080001 | (4095 << 3) | (0 << 20);
    uint32_t reg0 = 0x00000000;

    // 写入顺序固定：R5 → R4 → R3 → R2 → R1 → R0
    ADF4351_Write(reg5);
    reg_cache[5] = reg5;
    ADF4351_Write(reg4);
    reg_cache[4] = reg4;
    ADF4351_Write(reg3);
    reg_cache[3] = reg3;
    ADF4351_Write(reg2);
    reg_cache[2] = reg2;
    ADF4351_Write(reg1);
    reg_cache[1] = reg1;
    ADF4351_Write(reg0);
    reg_cache[0] = reg0;
    delay_ms(1);
}

// ==================== 参数计算（第一步） ====================
uint8_t ADF4351_CalcParams(ADF4351_Params_t *params)
{
    if (!params)
        return 0;
    uint64_t freq_hz = (uint64_t)params->target_freq_khz * 1000ULL;
    uint32_t PFD = params->ref_freq_hz / params->r_div;
    uint32_t RFdiv = 1;
    uint64_t VCO_freq = 0;
    // ---- 确定 RFdiv ----
    while (1)
    {
        VCO_freq = freq_hz * RFdiv;
        if (VCO_freq >= 2200000000ULL && VCO_freq <= 4400000000ULL)
            break;
        RFdiv <<= 1;
        if (RFdiv > 64)
        {
            USART1_SendString("ADF4351: cannot find VCO range\r\n");
            return 0;
        }
    }

    // ---- 固定 MOD = 4095 ----
    uint32_t MOD = 4095;

    // 计算 N
    uint64_t total_div = VCO_freq * MOD / PFD;
    uint32_t int_part = (uint32_t)(total_div / MOD);
    uint32_t frac_part = (uint32_t)(total_div % MOD);

    // ---- 预分频器模式 ----
    uint8_t prescaler_mode = (VCO_freq > 3600000000ULL) ? 1 : 0;

    // ---- 填充结构体 ----
    params->int_part = int_part;
    params->frac_part = frac_part;
    params->mod = MOD;
    params->rfdiv = RFdiv;
    params->pfd_freq = PFD;
    params->vco_freq = VCO_freq;
    params->prescaler_mode = prescaler_mode;

    // 实际频率与误差（用于验证）
    uint64_t actual_vco_final = (uint64_t)int_part * PFD +
                                (uint64_t)frac_part * PFD / MOD;
    uint64_t actual_freq_final = actual_vco_final / RFdiv;
    params->actual_freq_khz = (uint32_t)(actual_freq_final / 1000);
    params->freq_error_hz = (int32_t)((actual_freq_final > freq_hz) ? (actual_freq_final - freq_hz) : (freq_hz - actual_freq_final));

    // rfdiv_enc
    switch (RFdiv)
    {
    case 1:
        params->rfdiv_enc = 0;
        break;
    case 2:
        params->rfdiv_enc = 1;
        break;
    case 4:
        params->rfdiv_enc = 2;
        break;
    case 8:
        params->rfdiv_enc = 3;
        break;
    case 16:
        params->rfdiv_enc = 4;
        break;
    case 32:
        params->rfdiv_enc = 5;
        break;
    case 64:
        params->rfdiv_enc = 6;
        break;
    case 128:
        params->rfdiv_enc = 7;
        break;
    default:
        params->rfdiv_enc = 0;
        break;
    }

    params->valid = 1;
    /*
        请勿删除
        if (all_pll_debug_flag == 0 ) {

    // ---- 验证打印（第一步：只打印，不修改逻辑） ----
    USART1_SendString("[VERIFY] R_div=");
    USART1_SendNum(params->r_div, "", ", PFD=");
    USART1_SendNum(PFD, "", " Hz, RFdiv=");
    USART1_SendNum(RFdiv, "", ", INT=");
    USART1_SendNum(int_part, "", ", FRAC=");
    USART1_SendNum(frac_part, "", ", error=");
    USART1_SendNum(params->freq_error_hz, "", " Hz\r\n");
    }
    */
    return 1;
}

// ==================== 参数检查 （第二步）====================
uint8_t ADF4351_CheckParams(ADF4351_Params_t *params)
{
    if (!params || !params->valid)
        return 0;

    if (params->r_div < 1 || params->r_div > 1023)
    {
        USART1_SendString("ADF4351: R divider out of range (1~1023)\r\n");
        return 0;
    }

    uint32_t int_min = (params->prescaler_mode == 1) ? 75 : 23;
    if (params->int_part < int_min || params->int_part > 65535)
    {
        USART1_SendString("ADF4351: INT out of range\r\n");
        return 0;
    }

    if (params->mod < 2 || params->mod > 4095)
    {
        USART1_SendString("ADF4351: MOD out of range\r\n");
        return 0;
    }

    if (params->frac_part >= params->mod)
    {
        USART1_SendString("ADF4351: FRAC out of range\r\n");
        return 0;
    }

    if (params->rfdiv_enc > 7)
    {
        USART1_SendString("ADF4351: RFdiv encoding out of range\r\n");
        return 0;
    }

    return 1;
}

// ==================== 设置频率 （第三步包括计算、构造、写寄存器）====================
void ADF4351_SetFreq(uint32_t freq_khz)
{   
    if (freq_khz < 35000 || freq_khz > 4400000)
    {
        USART1_SendString("ADF4351: freq out of range\r\n");
        //ADF4351_PowerDown();//关闭发射
        return;
    }
    
    //ADF4351_PowerUp() ; //打开发射

    // ---- 准备参数 ----
    ADF4351_Params_t params;
    params.target_freq_khz = freq_khz;
    params.ref_freq_hz = ADF_REF_CLK;
    params.db23 = adf4351_db23;
    params.r_div = adf4351_r_div; // 由 CPF 命令设置

    // ---- 计算 ----
    if (!ADF4351_CalcParams(&params))
    {
        USART1_SendString("ADF4351: CalcParams failed\r\n");
        return;
    }

    // ---- 检查 ----
    if (!ADF4351_CheckParams(&params))
    {
        USART1_SendString("ADF4351: CheckParams failed\r\n");
        return;
    }

    // ---- 开始构造并有条件写寄存器（R5-R1有条件写入，R0无条件写入） ----
    uint32_t reg5 = 0x00580005;
    if (reg_cache[5] != reg5)
    {
        ADF4351_Write(reg5);
        reg_cache[5] = reg5; // 新值写入，同步更新缓存
    }

    uint32_t reg4 = 0x0000003C;
    reg4 &= ~(0x03UL << 3);
    reg4 |= ((uint32_t)(adf4351_power_code & 0x03) << 3);
    reg4 &= ~(0x07UL << 20);
    reg4 |= ((uint32_t)params.rfdiv_enc << 20);
    reg4 &= ~(0x01UL << 23);
    reg4 |= ((uint32_t)params.db23 << 23);
    if (reg_cache[4] != reg4)
    {
        ADF4351_Write(reg4);
        reg_cache[4] = reg4; // 新值写入，同步更新缓存
    }

    uint32_t reg3 = 0x00000000;   // 相位再同步，待研究
    reg3 |= ((uint32_t)150 << 3); // 相位再同步的超时计数器12BIT,DB14-DB3
    reg3 |= 3;                    // 低3位=011（R3地址）
    if (reg_cache[3] != reg3)
    {
        ADF4351_Write(reg3);
        reg_cache[3] = reg3; // 新值写入，同步更新缓存
    }

    uint32_t reg2 = 0x08004E42;
    reg2 &= ~(0x03FFUL << 14); // 清除 R 分频位 (bit 23:14)
    reg2 &= ~(0x0FUL << 9);    // 清除电荷泵电流位 (bit 12:9)
    reg2 |= ((uint32_t)params.r_div << 14);
    reg2 |= ((uint32_t)(adf4351_charge_pump_code & 0x0F) << 9); // ← 写入电流码
    if (reg_cache[2] != reg2)
    {
        ADF4351_Write(reg2);
        reg_cache[2] = reg2; // 新值写入，同步更新缓存
    }

    uint32_t reg1 = 0x00080001;
    reg1 &= ~(0x0FFFUL << 3); // 清除 MOD 位
    reg1 |= (params.mod << 3);
    if (params.prescaler_mode == 1)
    {
        reg1 |= (1UL << 27);
    }
    if (reg_cache[1] != reg1)
    {
        ADF4351_Write(reg1);
        reg_cache[1] = reg1; // 新值写入，同步更新缓存
    }

    uint32_t reg0 = (params.int_part << 15) | (params.frac_part << 3) | 0;
    reg_cache[0] = reg0; // 新值缓存
    ADF4351_Write(reg0); // reg0 必须无条件写入,至此完成写寄存器
    
    //延时等待并报告芯片型号
    delay_us(400);       // 写入后等待稳定
    ChipFlag_SetBiz(CHIP_ADF4351);

    /*
        请勿删除
   // ---- 验证打印：写入之前确认寄存器值 ----
    if (all_pll_debug_flag == 0 ) {
        USART1_SendString("[VERIFY] reg2 will be written: 0x");
    USART1_SendHex(reg2, 8);
    USART1_SendString(", R=");
    USART1_SendNum(params.r_div, "", "\r\n");
    }
    */
    /*
    // ---- 写入寄存器（顺序 R5→R4→R3→R2→R1→R0） ----
    ADF4351_Write(reg5); reg_cache[5] = reg5;
    ADF4351_Write(reg4); reg_cache[4] = reg4;
    ADF4351_Write(reg3); reg_cache[3] = reg3;
    ADF4351_Write(reg2); reg_cache[2] = reg2;
    ADF4351_Write(reg1); reg_cache[1] = reg1;
    ADF4351_Write(reg0); reg_cache[0] = reg0;

    delay_ms(2);
    */

    /*
        请勿删除
        if (!all_pll_debug_flag && !scan_running_flag) {
        USART1_SendString("[ADF] Result: ");
        USART1_SendNum(freq_khz, (char*)"", " kHz, VCO=");
        USART1_SendNum((uint32_t)(params.vco_freq/1000), (char*)"", " kHz, INT=");
        USART1_SendNum(params.int_part, (char*)"", ", FRAC=");
        USART1_SendNum(params.frac_part, (char*)"", ", error=");
        USART1_SendNum(params.freq_error_hz, (char*)"", " Hz\r\n");
    }
    */
}

// ==================== 电源片选控制 ====================
void ADF4351_PowerDown(void) { CE_L(); }//关闭发射
void ADF4351_PowerUp(void) { CE_H(); }//打开发射

// ==================== 读0-5寄存器缓存 ====================
uint32_t ADF4351_ReadReg(uint8_t reg)
{
    if (reg > 5)
        return 0;
    return reg_cache[reg];
}

// ==================== 修改指定寄存器位 ====================
void ADF4351_WriteBit(uint8_t reg, uint8_t bit, uint8_t val)
{
    if (reg > 5 || bit > 31 || val > 1)
        return;
    uint32_t new_val = reg_cache[reg];
    if (val)
        new_val |= (1UL << bit);
    else
        new_val &= ~(1UL << bit);
    ADF4351_Write(new_val);
    reg_cache[reg] = new_val;
    if (reg == 4 && bit == 23)
    {
        adf4351_db23 = val;
    }
}

// ==以下请勿删除辅助函数打印时转换寄存器二进制 十六进制 ======
// ---------可以改造成1-32任意位数 转换并打印------------
void uint32_to_bin_str(uint32_t val, char *buf)
{
    int i;
    for (i = 31; i >= 0; i--)
    {
        if ((i + 1) % 4 == 0 && i != 31)
            *buf++ = ' ';
        *buf++ = (val & (1UL << i)) ? '1' : '0';
    }
    *buf = '\0';
}
