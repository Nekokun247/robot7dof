/**
 * @file    pc_link.h
 * @brief   Giao thức nhị phân giữa máy tính và MCU qua USART1.
 *
 *  Khung:  AA 55 | LEN | CMD | SEQ | PAYLOAD[LEN] | CRC16_L CRC16_H
 *          CRC16-CCITT (poly 0x1021, init 0xFFFF) tính trên LEN..PAYLOAD.
 *          Mọi số nhiều byte trong PAYLOAD là little-endian.
 *  Trả lời: CMD | 0x80, cùng SEQ, PAYLOAD[0] = mã trạng thái (enum Error).
 */
#ifndef PC_LINK_H
#define PC_LINK_H

#include "main.h"
#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

#define PC_MAX_PAYLOAD      96 /* command / legacy state */
#define PC_MAX_TX_PAYLOAD   208 /* extended telemetry */
#define PC_TELEMETRY_CMD    0xc0
#define PC_TELEMETRY_V2_SIZE 191
#define PC_TELEMETRY_V3_SIZE 207

#define PC_CMD_PING             0x01
#define PC_CMD_GET_STATE        0x02
#define PC_CMD_DIAG 3
void     PcLink_Init(void);
bool     PcLink_Post(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len);
TickType_t PcLink_LastRxTick(void);
uint32_t PcLink_CrcErrors(void);
uint32_t PcLink_FramesOk(void);
/* Five cumulative diagnostic counters, serialized little-endian. */
void PcLink_ReportTxDiag(uint8_t *out);

/* Gọi từ callback HAL */
void     PcLink_UartRxEvent(uint16_t pos);
void     PcLink_UartTxCplt(void);
void     PcLink_UartError(void);
UART_HandleTypeDef *PcLink_Huart(void);

#endif
