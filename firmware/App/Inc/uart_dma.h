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
    volatile uint16_t     rx_old_pos;
    StreamBufferHandle_t  rx_sb;
    uint8_t              *tx_buf;       /* bộ đệm nội bộ cho UartDma_Write */
    uint16_t              tx_size;
    SemaphoreHandle_t     tx_idle;      /* "có sẵn" = không có lần truyền DMA nào đang chạy */
    volatile uint32_t     rx_overflow;  /* số byte bị mất do stream buffer đầy */
    volatile uint32_t     err_count;    /* tổng số lần lỗi (giữ nghĩa cũ: báo trong SERVO_CFG) */
    volatile uint32_t     tx_bytes;
    /* v0.24: tách theo loại (đọc từ huart->ErrorCode lúc HAL báo lỗi) */
    volatile uint32_t     err_ore;      /* tràn: byte mới tới khi byte cũ chưa được DMA lấy */
    volatile uint32_t     err_fe;       /* lỗi khung: không thấy bit stop (sai baud, nhiễu, đứt dây) */
    volatile uint32_t     err_ne;       /* nhiễu trên đường RX */
    volatile uint32_t     err_pe;       /* lỗi chẵn lẻ (không dùng parity: thường = 0) */
    volatile uint32_t     err_dma;      /* lỗi DMA (RX hoặc TX) */
    volatile uint32_t     rx_restarts;  /* số lần khởi động lại DMA RX (sau lỗi hoặc do UartDma_Service) */
    volatile uint32_t     rx_restart_fail; /* HAL từ chối khởi động lại (sẽ thử lại ở UartDma_Service) */
    volatile uint32_t     rx_bad_event; /* HAL báo vị trí ngoài bộ đệm (không được xảy ra) */
    volatile uint32_t     rx_bytes;     /* số byte đã nhận (đưa vào stream buffer hoặc bị tràn) */
} UartDma;

/* v0.24: ảnh chụp bộ đếm để báo về PC (LINK_DIAG) */
typedef struct {
    uint32_t ore, fe, ne, pe, dma, restarts, restart_fail, rx_overflow, bad_event, rx_bytes, tx_bytes;
} UartDmaStats;
void   UartDma_GetStats(const UartDma *u, UartDmaStats *s);
void   UartDma_ClearStats(UartDma *u);
/* Gọi định kỳ từ task nhận (vd. mỗi lần UartDma_Read hết thời gian chờ): nếu việc nhận DMA đã dừng
 * (HAL không còn ở trạng thái nhận tới IDLE) thì khởi động lại. Không có lệnh này, một lần khởi động
 * lại thất bại trong ngắt lỗi sẽ làm MCU "điếc" vĩnh viễn trên cổng đó (PC thấy như mất kết nối). */
void   UartDma_Service(UartDma *u);
/* v0.28: khởi tạo lại hẳn UART + DMA + chân (HAL DeInit / Init). Chỉ gọi từ task DUY NHẤT vừa gửi vừa nhận trên cổng đó. */
bool   UartDma_Reinit(UartDma *u);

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
