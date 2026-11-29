/* TJC屏PA2发送→屏RX，PA3接收←屏TX，USART2 115200 8N1。 */
#ifndef __TJC_USART_HMI_H
#define __TJC_USART_HMI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define TJC_UART          huart2
#define TJC_UART_INS      USART2
#define TJC_UART_IRQn     USART2_IRQn
extern UART_HandleTypeDef huart2;

#define RINGBUFFER_LEN    500u

void tjc_init(void);

typedef enum
{
    TJC_EVENT_NONE = 0,
    TJC_EVENT_OK,
    TJC_EVENT_TOUCH,
    TJC_EVENT_POSITION_REQUEST,
    TJC_EVENT_CALIBRATE,
    TJC_EVENT_PANEL_ACTION,
    TJC_EVENT_JOYSTICK,
    TJC_EVENT_CHESS_PLACE,
    TJC_EVENT_CHESS_START,
    TJC_EVENT_CHESS_CONFIRM,
    TJC_EVENT_CHESS_CANCEL
} TJC_EventType_t;

enum
{
    TJC_PANEL_MAGNET_TOGGLE = 1,
    TJC_PANEL_SERVO_UP,
    TJC_PANEL_SERVO_DOWN,
    TJC_PANEL_MAGNET_STATUS
};

typedef struct
{
    TJC_EventType_t type;
    uint16_t x;
    uint16_t y;
    uint8_t sid;
    uint8_t mode; /* 0/1: center/specified for place, machine/player black for game */
    uint8_t targets[4]; /* black1, white1, black2, white2 */
    uint8_t first; /* 0: automatic or player first */
} TJC_Event_t;

uint8_t tjc_take_event(TJC_Event_t *event);

/* 整包复制到模块缓冲后中断发送。1=已接收，0=忙/过长；调用者可稍后重试。 */
uint8_t tjc_send_string(char *str);
uint8_t tjc_send_txt(char *objname, char *attribute, char *txt);
uint8_t tjc_send_val(char *objname, char *attribute, int val);
uint8_t tjc_send_nstring(char *str, unsigned char str_length);
uint8_t tjc_send_position(uint16_t px, uint16_t py, uint8_t valid);

typedef enum
{
    TJC_CHESS_TX_IDLE = 0,
    TJC_CHESS_TX_PENDING,
    TJC_CHESS_TX_COMPLETE,
    TJC_CHESS_TX_ABORTED
} TJC_ChessTxResult_t;

/* One UART transfer, with FF FF FF after each command. Game uses step=-1. */
uint8_t tjc_send_chess_snapshot(uint8_t sid, uint32_t board, uint8_t state,
                                int32_t ms, int8_t step);
TJC_ChessTxResult_t tjc_chess_tx_result(void);

void     initRingBuffer(void);
void     write1ByteToRingBuffer(uint8_t data);
void     deleteRingBuffer(uint16_t size);
uint16_t getRingBufferLength(void);
uint8_t  read1ByteFromRingBuffer(uint16_t position);

extern uint8_t RxBuffer[1];

#define usize      getRingBufferLength()
#define code_c()   initRingBuffer()
#define udelete(x) deleteRingBuffer(x)
#define u(x)       read1ByteFromRingBuffer(x)

#ifdef __cplusplus
}
#endif

#endif
