#ifndef __USART1_ADC_H
#define __USART1_ADC_H

#include "stm32f10x.h"
#include <stdint.h>
uint8_t USART1_ReceiveByte(uint8_t *dat);
void USART1_SendNum(uint32_t num, const char* prefix, const char* suffix);


// 串口接收缓冲区配置
#define USART1_RX_BUF_SIZE 64
#define USART1_RX_OK       0x01
#define USART1_RX_ERR      0x00

// 全局接收缓冲区结构体
typedef struct {
    uint8_t buf[USART1_RX_BUF_SIZE];
    uint16_t head;    // 数据写入指针
    uint16_t tail;    // 数据读取指针
    uint16_t len;     // 有效数据长度
    uint8_t rx_complete; // 接收完成标志（回车换行结束）
} USART1_RxBuffer_t;

extern USART1_RxBuffer_t usart1_rx_buf;

/////////////////////////////
void USART1_Init(void);
void USART1_SendByte(uint8_t ch);
void USART1_SendString(const char *str);
uint8_t USART1_ReadBuffer(uint8_t *data, uint16_t max_len);
void USART1_ClearBuffer(void);
//////////////////////////////////
void ADC1_Init(void);
uint16_t ADC_GetValue(void);

//延时函数声明
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);

//非阻塞延时
extern volatile uint32_t sys_tick_us;

//// ADC PB0通道函数声明
extern uint16_t ADC_Read(uint32_t step_khz);
extern uint16_t ADC_Read_PB0(void);//调试期间使用，三次平均，与频率无关

// 格式化串口发送函数声明 AA BB
extern void Serial_Output(uint32_t freq, uint32_t volt);


//串口中断
#define TX_BUF_SIZE  256
extern uint8_t         tx_ring_buf[TX_BUF_SIZE];
extern volatile uint16_t tx_head;
extern volatile uint16_t tx_tail;

//读取 PB1 (ADC1_IN9) 电压
uint16_t ADC_Read_PB1_mV(void);

///////////
void UART1_SendBuffer(const uint8_t *buf, uint8_t len);
/////////////
// 十六进制打印辅助函数声明
void USART1_SendHex(uint32_t val, uint8_t digits);
#endif