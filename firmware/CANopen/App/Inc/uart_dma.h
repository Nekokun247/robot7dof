/**
 * @file    uart_dma.h
 * @brief   UART dùng DMA cả hai chiều.
 *
 *  RX: DMA vòng (Circular) + ngắt IDLE/HT/TC -> dữ liệu được chép vào một
 *      FreeRTOS stream buffer; task đọc bằng UartDma_Read() (chặn có timeout).
 *  TX: không chặn. UartDma_StartTx() chỉ chờ lần truyền TRƯỚC xong (nếu có),
 *      khởi động DMA rồi trả về ngay; CPU rảnh trong lúc DMA đẩy dữ liệu.
 *      Bộ đệm truyền vào StartTx phải giữ nguyên tới khi DMA xong
 *      -> dùng bộ đệm đôi (xem pc_link.c) hoặc UartDma_Write() (tự chép).
 *
 *  Mỗi cổng UART chỉ nên có MỘT task gửi (pcTx cho USART1, servo cho USART2).
 */
#ifndef UART_DMA_H
#define UART_DMA_H

#include "main.h"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "semphr.h"
#include <stdbool.h>

typedef struct {
    UART_HandleTypeDef   *huart;
    uint8_t              *rx_dma_buf;
    uint16_t              rx_dma_size;
    volatile uint16_t     rx_old_pos;      /* 0..size; size = consumed end sentinel */
    StreamBufferHandle_t  rx_sb;
    uint8_t              *tx_buf;       /* bộ đệm nội bộ cho UartDma_Write */
    uint16_t              tx_size;
    SemaphoreHandle_t     tx_idle;      /* "có sẵn" = không có lần truyền DMA nào đang chạy */
    volatile uint32_t     rx_overflow;  /* số byte bị mất do stream buffer đầy */
    volatile uint32_t     err_count;
    volatile uint32_t     tx_bytes;
    volatile uint32_t     tx_timeouts;
    volatile uint32_t     tx_start_errors;
    volatile uint32_t     hal_errors;
    volatile uint32_t     ore, fe, ne, pe, dma_errors, rx_restart_errors;
} UartDma;

/* Gọi trước khi scheduler chạy */
void   UartDma_Init(UartDma *u, UART_HandleTypeDef *huart,
                    uint8_t *rx_dma_buf, uint16_t rx_dma_size,
                    uint8_t *tx_buf, uint16_t tx_size, size_t rx_sb_size);
/* Gọi trong task (sau khi scheduler chạy) để bắt đầu nhận */
void   UartDma_Start(UartDma *u);

/* Thời gian truyền len byte (ms) + 5 ms dự phòng, theo baudrate thực */
TickType_t UartDma_TxTimeout(const UartDma *u, uint16_t len);

/* TX không chặn, zero-copy: buf phải giữ nguyên tới khi truyền xong */
bool   UartDma_StartTx(UartDma *u, const uint8_t *buf, uint16_t len, TickType_t wait_prev);
/* TX không chặn, có chép vào bộ đệm nội bộ (tiện cho gói nhỏ) */
bool   UartDma_Write(UartDma *u, const uint8_t *data, uint16_t len, TickType_t wait_prev);
/* Chờ lần truyền đang chạy (nếu có) kết thúc */
bool   UartDma_WaitTxDone(UartDma *u, TickType_t timeout);

size_t UartDma_Read(UartDma *u, uint8_t *buf, size_t max, TickType_t timeout);
void   UartDma_Flush(UartDma *u);

/* Gọi từ các callback HAL (ngữ cảnh ngắt) */
void   UartDma_OnRxEvent(UartDma *u, uint16_t pos);
void   UartDma_OnTxCplt(UartDma *u);
void   UartDma_OnError(UartDma *u);

#endif
