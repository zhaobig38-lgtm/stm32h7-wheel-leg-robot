#ifndef BSP_USART10_H
#define BSP_USART10_H
#include "main.h"

#define SEND_DATA_CHECK   1
#define READ_DATA_CHECK   0
#define FRAME_HEADER      0xA5
#define FRAME_TAIL        0x7D
#define RECEIVE_DATA_SIZE 8

/*
 * ESP32 -> STM32 UART10 receive frame, 115200-8N1:
 *   [0] FRAME_HEADER 0xA5
 *   [1] key: Menu=1, View=2, A=4, B=8, X=16, Y=32, LB=64, RB=128
 *   [2] turn:  right stick X, signed int8_t
 *   [3] front: left stick Y, signed int8_t
 *   [4] roll:  left stick X, signed int8_t
 *   [5] leg:   -right stick Y, signed int8_t
 *   [6] checksum: byte sum of [0]..[5]
 *   [7] FRAME_TAIL 0x7D
 */
#define CONNECT_KEY_START       1U    /* Menu: enable/start */
#define CONNECT_KEY_PREJUMP     2U    /* View: prepare jump */
#define CONNECT_KEY_JUMP        4U    /* A: jump */
#define CONNECT_KEY_ROLL_ZERO   8U    /* B: reset roll zero */
#define CONNECT_KEY_AUTOLEG     16U   /* X: toggle auto leg length */
#define CONNECT_KEY_AUTOTURN    32U   /* Y: toggle auto turn */
#define CONNECT_KEY_FASTTURN    64U   /* LB: toggle fast turn */
#define CONNECT_KEY_MOVEJUMP    128U  /* RB: move jump */
#define SEND_DATA_SIZE    43
#define ESP32_FRAME_CHECK 0x5A

typedef struct
{
  uint8_t tx[SEND_DATA_SIZE];
} send_data_t;

typedef struct
{
  uint8_t rx[RECEIVE_DATA_SIZE];
  uint8_t key;
  uint8_t last_key;
} rev_data_t;

extern void connect_usart10_init(void);
extern void connect_usart10_process(void);
extern void connect_uart10_init(void);
extern uint8_t Check_Sum(uint8_t Count_Number, uint8_t *buffer);


#endif
