/* Bản giả HAL FDCAN / CMSIS, chỉ đủ để biên dịch zdt_can.c và app_time.h trên máy tính. */
#ifndef STUB_MAIN_H
#define STUB_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { volatile uint32_t ECR, PSR, CCCR, TXBRP, TXFQS; } FDCAN_GlobalTypeDef;
typedef struct { FDCAN_GlobalTypeDef *Instance; volatile uint32_t ErrorCode; struct { uint32_t TxFIFOQSA; } msgRam; } FDCAN_HandleTypeDef;
typedef struct { struct { uint32_t BaudRate; } Init; } UART_HandleTypeDef;
typedef struct { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
typedef struct { uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat,
                          TxEventFifoControl, MessageMarker; } FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t Identifier, IdType, DataLength; } FDCAN_RxHeaderTypeDef;
#define FDCAN_DLC_BYTES_0 0u
#define FDCAN_DLC_BYTES_1 1u
#define FDCAN_DLC_BYTES_2 2u
#define FDCAN_DLC_BYTES_3 3u
#define FDCAN_DLC_BYTES_4 4u
#define FDCAN_DLC_BYTES_5 5u
#define FDCAN_DLC_BYTES_6 6u
#define FDCAN_DLC_BYTES_7 7u
#define FDCAN_DLC_BYTES_8 8u
enum { FDCAN_EXTENDED_ID = 1, FDCAN_FILTER_MASK, FDCAN_FILTER_TO_RXFIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
       FDCAN_DATA_FRAME, FDCAN_ESI_ACTIVE, FDCAN_BRS_OFF, FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, FDCAN_RX_FIFO0 };
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE  0x01u
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST 0x02u
#define FDCAN_IT_TX_FIFO_EMPTY         0x04u
#define FDCAN_IT_BUS_OFF               0x08u
#define FDCAN_IT_ARB_PROTOCOL_ERROR    0x10u
#define HAL_FDCAN_ERROR_PROTOCOL_ARBT  0x20u
#define FDCAN_ECR_TEC_Pos 0
#define FDCAN_ECR_TEC_Msk 0xFFu
#define FDCAN_ECR_REC_Pos 8
#define FDCAN_ECR_REC_Msk 0x7F00u
#define FDCAN_ECR_CEL_Pos 16
#define FDCAN_ECR_CEL_Msk 0xFF0000u
#define FDCAN_PSR_LEC_Pos 0
#define FDCAN_PSR_LEC_Msk 0x7u
#define FDCAN_PSR_ACT_Pos 3
#define FDCAN_PSR_ACT_Msk 0x18u
#define FDCAN_PSR_EP 0x20u
#define FDCAN_PSR_EW 0x40u
#define FDCAN_PSR_BO 0x80u
#define FDCAN_TXFQS_TFGI_Pos 8
#define FDCAN_TXFQS_TFGI_Msk 0x300u
#define FDCAN_CCCR_INIT 1u
#define __DMB() ((void)0)
#define CLEAR_BIT(r, b) ((r) &= ~(b))
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h);
void Error_Handler(void);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t it, uint32_t buf);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *th, uint8_t *d);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *rh, uint8_t *d);
#define GPIOA ((void *)0)
#define GPIO_PIN_3 8u
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
GPIO_PinState HAL_GPIO_ReadPin(void *port, uint16_t pin);
/* DWT: 1 "chu kỳ" = 1 µs */
typedef struct { volatile uint32_t DEMCR; } StubCoreDebug;
typedef struct { volatile uint32_t CYCCNT, CTRL; } StubDwt;
extern StubCoreDebug g_stub_cd;
extern StubDwt g_stub_dwt;
extern uint32_t SystemCoreClock;
#define CoreDebug (&g_stub_cd)
#define DWT (&g_stub_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk 1u
#define DWT_CTRL_CYCCNTENA_Msk 1u
/* v0.33: PRIMASK giả; test_cpu_load.c kiểm rằng lần nào che ngắt cũng được trả lại đúng */
extern uint32_t g_stub_primask;
static inline uint32_t __get_PRIMASK(void) { return g_stub_primask; }
static inline void __set_PRIMASK(uint32_t m) { g_stub_primask = m; }
static inline void __disable_irq(void) { g_stub_primask = 1u; }
#endif
