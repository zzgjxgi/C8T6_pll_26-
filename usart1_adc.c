#include "usart1_adc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include "misc.h"
#include "params.h"
#include "pll_driver.h"   // 提供 delay_us()
#include <stddef.h>   // 提供 NULL
#include "pin_config.h"          // 集中后的引脚定义与初始化
#include "flags_manager.h"


// 串口接收缓冲区实例
USART1_RxBuffer_t usart1_rx_buf = {
    .head = 0,
    .tail = 0,
    .len = 0,
    .rx_complete = 0
};

// USART1中断服务函数声明
void USART1_IRQHandler(void);

// ADC PB0通道函数定义
uint16_t ADC_Read(uint32_t step_khz);
uint16_t ADC_Read_PB0(void);//调试期间使用，三次平均，与频率无关

// 格式化串口发送函数定义 AA BB
void Serial_Output(uint32_t freq, uint32_t volt);

//非阻塞延时
volatile uint32_t sys_tick_us = 0;


// 串口1初始化（中断方式）
void USART1_Init(void)
{
    USART_InitTypeDef USART_InitStruct;
   // NVIC_InitTypeDef NVIC_InitStruct;

    // 使能 USART1 外设时钟（GPIO 时钟已在 Board_GPIO_Init 中使能）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    // 串口配置 115200 8N1
    USART_InitStruct.USART_BaudRate = 115200;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStruct);

    // 配置中断优先级
    NVIC_InitTypeDef NVIC_InitStructure;
		NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
		NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
		NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
		NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
		NVIC_Init(&NVIC_InitStructure);

    // 启用接收中断
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    // 启用串口
    USART_Cmd(USART1, ENABLE);
}

// 发送单个字节
void USART1_SendByte(uint8_t ch)
{
    USART_SendData(USART1, ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

// 发送字符串
void USART1_SendString(const char *str)
{
    while (*str) {
        USART1_SendByte(*str++);
    }
}

// 读取接收缓冲区数据
uint8_t USART1_ReadBuffer(uint8_t *data, uint16_t max_len)
{
    if (usart1_rx_buf.rx_complete == 0 || usart1_rx_buf.len == 0)
        return USART1_RX_ERR;

    uint16_t i = 0;
    // 读取数据直到缓冲区为空或达到最大长度
    while (usart1_rx_buf.len > 0 && i < max_len)
    {
        data[i++] = usart1_rx_buf.buf[usart1_rx_buf.tail];
        usart1_rx_buf.tail = (usart1_rx_buf.tail + 1) % USART1_RX_BUF_SIZE;
        usart1_rx_buf.len--;
    }
    data[i] = '\0'; // 字符串结束符
    usart1_rx_buf.rx_complete = 0; // 清除完成标志
    return USART1_RX_OK;
}

// 清空接收缓冲区
void USART1_ClearBuffer(void)
{
    usart1_rx_buf.head = 0;
    usart1_rx_buf.tail = 0;
    usart1_rx_buf.len = 0;
    usart1_rx_buf.rx_complete = 0;
}

// USART1中断服务函数
//参考stm32f10x_it.c 中修改 USART1 中断服务函数
void USART1_IRQHandler(void)
{
    /* --- 接收中断（原有逻辑完整保留） --- */
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t rx_data = USART_ReceiveData(USART1); // 读取接收数据
        
        // 环形缓冲区未满时写入数据
        if (usart1_rx_buf.len < USART1_RX_BUF_SIZE)
        {
            usart1_rx_buf.buf[usart1_rx_buf.head] = rx_data;
            usart1_rx_buf.head = (usart1_rx_buf.head + 1) % USART1_RX_BUF_SIZE;
            usart1_rx_buf.len++;

            // 检测回车换行（命令结束标志）
            if (rx_data == '\n' || rx_data == '\r')
            {
                usart1_rx_buf.rx_complete = 1;
            }
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE); // 清除中断标志
    }

    /* --- 发送中断（新增，从发送缓冲区取数据） --- */
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
    {
        if (tx_head != tx_tail)                         // 缓冲区有数据
        {
            USART_SendData(USART1, tx_ring_buf[tx_tail]);
            tx_tail = (tx_tail + 1) % TX_BUF_SIZE;
        }
        else                                            // 缓冲区空，关闭发送中断
        {
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        }
    }
}



/*void USART1_IRQHandler(void)
{
    uint8_t rx_data;
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        rx_data = USART_ReceiveData(USART1); // 读取接收数据
        
        // 环形缓冲区未满时写入数据
        if (usart1_rx_buf.len < USART1_RX_BUF_SIZE)
        {
            usart1_rx_buf.buf[usart1_rx_buf.head] = rx_data;
            usart1_rx_buf.head = (usart1_rx_buf.head + 1) % USART1_RX_BUF_SIZE;
            usart1_rx_buf.len++;

            // 检测回车换行（命令结束标志）
            if (rx_data == '\n' || rx_data == '\r')
            {
                usart1_rx_buf.rx_complete = 1;
            }
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE); // 清除中断标志
    }
}
*/
// ADC1初始化 PB0 通道8
void ADC1_Init(void)
{
    ADC_InitTypeDef ADC_InitStruct;

//以下两条使能 ADC1 外设时钟和设置 ADC 工作时钟分频  
	
	  // 使能 ADC1 时钟（GPIOB 时钟已在 Board_GPIO_Init 中使能）
	  RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    // ADC 时钟配置
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    ADC_InitStruct.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStruct.ADC_ScanConvMode = DISABLE;
    ADC_InitStruct.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStruct.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStruct.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStruct.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStruct);

    ADC_Cmd(ADC1, ENABLE);

    // 校准
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}


// 读取PB0 ADC值
uint16_t ADC_GetValue(void)
{
    ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_71Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);
}


// 在 usart1_adc.c 末尾添加（或合适位置）
uint8_t USART1_ReceiveByte(uint8_t *dat)
{
    if (usart1_rx_buf.len > 0) {
        *dat = usart1_rx_buf.buf[usart1_rx_buf.tail];
        usart1_rx_buf.tail = (usart1_rx_buf.tail + 1) % USART1_RX_BUF_SIZE;
        usart1_rx_buf.len--;
        return 1;   // 成功读取一个字节
    }
    return 0;       // 缓冲区无数据
}

/***************************************************
 * 
 *串口阻塞式发送函数
 *数字转十进制 ASCII 字符串
 *适合打印调试文字、数字日志
 * @brief ???????+???(?????)
 * @param num ??????(0~999999)
 * @param prefix ?????(?? NULL)
 * @param suffix ?????(?? NULL)
 */
void USART1_SendNum(uint32_t num, const char* prefix, const char* suffix)
{
    if(prefix) USART1_SendString((char*)prefix);
    
    char num_str[16] = {0};
    uint8_t i = 0;
    if(num == 0) {
        num_str[i++] = '0';
    } else {
        while(num > 0) {
            num_str[i++] = (num % 10) + '0';
            num /= 10;
        }
    }
    // ?????
    for(uint8_t j = 0; j < i/2; j++) {
        char tmp = num_str[j];
        num_str[j] = num_str[i-1-j];
        num_str[i-1-j] = tmp;
    }
    USART1_SendString(num_str);
    
    if(suffix) USART1_SendString((char*)suffix);
}


/***********************************************
*
*环形缓冲区定义 
*
*/
#define TX_BUF_SIZE  256                      // 缓冲区大小，可存25帧
uint8_t  tx_ring_buf[TX_BUF_SIZE];     // 环形缓冲区
volatile uint16_t tx_head = 0;         // 写指针（主循环写入）
volatile uint16_t tx_tail = 0;         // 读指针（中断读取）

 
/***************************************************
 *
 * 串口环形发送函数
 * 原始字节写入环形发送 FIFO，触发 TXE 中断
 * 发送底层：中断驱动，**函数入队后马上返回**，不等待发送完成
 * 适合自定义小端二进制帧
 * @brief  将数据写入环形缓冲区，并启动中断发送
 * @param  buf: 数据指针
 * @param  len: 数据长度（字节）
 * @note   函数名保持 UART1_SendBuffer 不变，原有调用无需修改
 */
void UART1_SendBuffer(const uint8_t *buf, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        uint16_t next = (tx_head + 1) % TX_BUF_SIZE;
        while (next == tx_tail);              // // 如果缓冲区满，等待一个字节空位
        tx_ring_buf[tx_head] = buf[i];
        tx_head = next;
    }
    USART_ITConfig(USART1, USART_IT_TXE, ENABLE);// 启动 TXE 中断发送
}



/***********************************************
 * 
 * ADC0 采样数据滤波函数
 * @brief  根据步进值进行 ADC 多次采样并取平均
 * @param  step_khz  当前扫描步进 (kHz)，用于决定平均次数
 * @return 平均值 (12位原始ADC值)
 *  读取电压
 */
uint16_t ADC_Read(uint32_t step_khz) {
    uint32_t sum = 0;
    uint8_t cnt = 3;

    if (step_khz < 5)        { cnt = 3; }
    else if (step_khz < 50)  { cnt = 3; }
    else if (step_khz < 100) { cnt = 3; }
    else if (step_khz < 2000){ cnt = 4; }
    else                     { cnt = 6; }

    for (int i = 0; i < cnt; i++) {
        if (step_khz >= 100 && step_khz < 2000) delay_us(80);
        else if (step_khz >= 2000) delay_us(100);
        else if (step_khz >= 50 && step_khz < 100) delay_us(50);
        else if (step_khz >= 5) delay_us(20);
        else delay_us(10);
        sum += ADC_GetValue();
    }
    return (uint16_t)(sum / cnt);
}

/*****************************************************
 * 
 * ADC0 调试期间使用PB0读取电压函数
 * @brief   ADC 3次采样并取平均
 * @param  与频率无关
 * @return 平均值 (12位原始ADC值)
 *  读取电压
*/
uint16_t ADC_Read_PB0(void) {
    uint32_t sum = 0;
    uint8_t cnt = 3;
    for (int i = 0; i < cnt; i++) {
				sum += ADC_GetValue();
    }
    return (uint16_t)(sum / cnt);
}




/******************************************************
	*
	* 自定义帧组装函数
	* 串口带帧头组装输出
	* 十字节完整帧格式：AA BB 频率4字节 电压4字节
	* 对应代码中的输出格式：模式三：scan_output_mode == 3
	*
*/
void Serial_Output(uint32_t freq, uint32_t volt) {
    if (scan_output_mode == 0) {
        USART1_SendNum(freq, NULL, ",");
        USART1_SendNum(volt, NULL, "\r\n");
    } else if (scan_output_mode == 3) {
        struct __attribute__((packed)) {
            uint8_t  head[2];
            int32_t  freq_khz;
            int32_t  volt_mv;
        } frame = {{0xAA, 0xBB}, (int32_t)freq, (int32_t)volt};
        UART1_SendBuffer((uint8_t*)&frame, sizeof(frame));
    }
    // 其他模式可按需扩展
}


/*****************************************************
 *
 *	ADC1读取函数
 * 读取 PB1 (ADC1_IN9) 电压,（供矢量分析用）
 * @brief  读取 PB1 (ADC1_IN9) 电压，返回毫伏值
 * @retval 电压值，单位 mV
 */
uint16_t ADC_Read_PB1_mV(void)
{
    uint32_t sum = 0;
    uint8_t cnt = 3;
    for (int i = 0; i < cnt; i++) {
        delay_us(1);
        ADC_RegularChannelConfig(ADC1, ADC_Channel_9, 1, ADC_SampleTime_71Cycles5);
        ADC_SoftwareStartConvCmd(ADC1, ENABLE);
        while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
        sum += ADC_GetConversionValue(ADC1);
    }
    return (uint16_t)((sum * 3300UL / cnt) >> 12);
}


/*
uint16_t ADC_Read_PB1_mV(void)
{
    // 配置规则通道为 PB1 (ADC1_IN9)
    ADC_RegularChannelConfig(ADC1, ADC_Channel_9, 1, ADC_SampleTime_71Cycles5);
    // 启动转换
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    // 等待转换完成
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    // 读取并转换为毫伏（3.3V 参考，12位）
    return (ADC_GetConversionValue(ADC1) * 3300UL) >> 12;
}
*/

// ==================== 十六进制打印辅助函数 ====================
void USART1_SendHex(uint32_t val, uint8_t digits)
{
    char hex[] = "0123456789ABCDEF";
    char buf[9] = {0};
    for (int i = digits - 1; i >= 0; i--) {
        buf[i] = hex[val & 0xF];
        val >>= 4;
    }
    USART1_SendString(buf);
}


////////////////////////////////////////////////////////////////

/**
 *
 * @brief  阻塞式发送缓冲区
 */
/*
void UART1_SendBuffer(const uint8_t *buf, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
        USART_SendData(USART1, buf[i]);
    }
    // 等待最后一个字节的传输完成（可选，取决于是否需要确保发送完毕才返回）
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
}
*/