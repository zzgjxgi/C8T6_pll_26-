#include "events.h"
#include "params.h"
#include "usart1_adc.h"

//事件帧 错误码 管理 发送

/* 待发事件 */
static uint16_t pending_code    = 0;
static uint8_t  pending_param   = EVENT_PARAM_NONE;
static uint32_t pending_context = 0;

/* 请求事件帧发送 标志 */
volatile uint8_t Events_Send_Flag = 0;

/* 上报：只记录 + 置位 */
void Event_Report(uint16_t code, uint8_t param_id, uint32_t context)
{
    pending_code    = code;
    pending_param   = param_id;
    pending_context = context;
    Events_Send_Flag = 1;
}

/* 调度：主循环调用 */
void Events_Manager_Send(void)
{
    if (Events_Send_Flag) {
        Events_Send_Flag = 0;
        Events_SendFrame(); //发送事件帧
    }
}

/* 发送：从 pending_xxx 读，组装发送 */
void Events_SendFrame(void)
{
    uint8_t  buf[12];
    uint16_t crc;
    uint16_t idx = 0;

    buf[idx++] = EVENT_FRAME_HEAD1;
    buf[idx++] = EVENT_FRAME_HEAD2;
    buf[idx++] = 0x07;
    buf[idx++] = (uint8_t)(pending_code & 0xFF);
    buf[idx++] = (uint8_t)((pending_code >> 8) & 0xFF);
    buf[idx++] = pending_param;
    buf[idx++] = (uint8_t)(pending_context & 0xFF);
    buf[idx++] = (uint8_t)((pending_context >> 8)  & 0xFF);
    buf[idx++] = (uint8_t)((pending_context >> 16) & 0xFF);
    buf[idx++] = (uint8_t)((pending_context >> 24) & 0xFF);

    crc = Params_CRC16(buf, idx);
    buf[idx++] = (uint8_t)(crc & 0xFF);
    buf[idx++] = (uint8_t)((crc >> 8) & 0xFF);

    UART1_SendBuffer(buf, (uint8_t)idx);
}