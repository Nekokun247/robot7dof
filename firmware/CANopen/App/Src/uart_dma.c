/**
 * @file    uart_dma.c
 */
#include "uart_dma.h"
#include <string.h>

void UartDma_Init(UartDma *u, UART_HandleTypeDef *huart,
                  uint8_t *rx_dma_buf, uint16_t rx_dma_size,
                  uint8_t *tx_buf, uint16_t tx_size, size_t rx_sb_size)
{
    memset(u, 0, sizeof(*u));
    u->huart       = huart;
    u->rx_dma_buf  = rx_dma_buf;
    u->rx_dma_size = rx_dma_size;
    u->tx_buf      = tx_buf;
    u->tx_size     = tx_size;
    u->rx_sb       = xStreamBufferCreate(rx_sb_size, 1);
    u->tx_idle     = xSemaphoreCreateBinary();
    configASSERT(u->rx_sb && u->tx_idle);
    xSemaphoreGive(u->tx_idle);                /* ban đầu: rảnh */
}

void UartDma_Start(UartDma *u)
{
    u->rx_old_pos = 0;
    /* DMA RX phải được cấu hình Circular trong CubeMX */
    if (HAL_UARTEx_ReceiveToIdle_DMA(u->huart, u->rx_dma_buf, u->rx_dma_size) != HAL_OK)
        u->rx_restart_errors++;
}

TickType_t UartDma_TxTimeout(const UartDma *u, uint16_t len)
{
    uint32_t ms = (uint32_t)len * 10000u / u->huart->Init.BaudRate + 5u;
    return pdMS_TO_TICKS(ms);
}

/* Chiếm quyền truyền: chờ lần trước xong. Quá hạn -> huỷ lần trước (bị treo). */
static void acquire_tx(UartDma *u, TickType_t wait_prev)
{
    if (xSemaphoreTake(u->tx_idle, wait_prev) != pdTRUE) {
        HAL_UART_AbortTransmit(u->huart);
        u->err_count++;
        u->tx_timeouts++;
        /* semaphore vẫn ở trạng thái "đang bận"; lần truyền mới sẽ trả lại khi xong */
    }
}

static bool start_dma(UartDma *u, const uint8_t *buf, uint16_t len)
{
    if (HAL_UART_Transmit_DMA(u->huart, (uint8_t *)buf, len) != HAL_OK) {
        u->err_count++;
        u->tx_start_errors++;
        xSemaphoreGive(u->tx_idle);            /* không khởi động được -> trả quyền */
        return false;
    }
    u->tx_bytes += len;
    return true;
}

bool UartDma_StartTx(UartDma *u, const uint8_t *buf, uint16_t len, TickType_t wait_prev)
{
    if (len == 0) return false;
    acquire_tx(u, wait_prev);
    return start_dma(u, buf, len);
}

bool UartDma_Write(UartDma *u, const uint8_t *data, uint16_t len, TickType_t wait_prev)
{
    if (len == 0 || len > u->tx_size) return false;
    acquire_tx(u, wait_prev);                  /* bộ đệm nội bộ chỉ được ghi khi DMA đã xong */
    memcpy(u->tx_buf, data, len);
    return start_dma(u, u->tx_buf, len);
}

bool UartDma_WaitTxDone(UartDma *u, TickType_t timeout)
{
    if (xSemaphoreTake(u->tx_idle, timeout) != pdTRUE) return false;
    xSemaphoreGive(u->tx_idle);
    return true;
}

size_t UartDma_Read(UartDma *u, uint8_t *buf, size_t max, TickType_t timeout)
{
    return xStreamBufferReceive(u->rx_sb, buf, max, timeout);
}

void UartDma_Flush(UartDma *u)
{
    xStreamBufferReset(u->rx_sb);
}

/* ----------------------------- ngữ cảnh ngắt ----------------------------- */
static void push_isr(UartDma *u, const uint8_t *p, size_t n, BaseType_t *woken)
{
    size_t sent = xStreamBufferSendFromISR(u->rx_sb, p, n, woken);
    if (sent < n) u->rx_overflow += (uint32_t)(n - sent);
}

/* Gọi khi: IDLE (hết một cụm byte), HT (nửa bộ đệm), TC (hết bộ đệm).
 * pos = vị trí ghi hiện tại của DMA trong bộ đệm vòng. */
void UartDma_OnRxEvent(UartDma *u, uint16_t pos)
{
    BaseType_t woken = pdFALSE;
    uint16_t old = u->rx_old_pos;

    if (pos != old) {
        if (pos > old) {
            push_isr(u, &u->rx_dma_buf[old], pos - old, &woken);
        } else {                                /* DMA đã quay vòng */
            push_isr(u, &u->rx_dma_buf[old], u->rx_dma_size - old, &woken);
            if (pos > 0) push_isr(u, u->rx_dma_buf, pos, &woken);
        }
    }
    u->rx_old_pos = (pos >= u->rx_dma_size) ? 0 : pos;
    portYIELD_FROM_ISR(woken);
}

void UartDma_OnTxCplt(UartDma *u)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(u->tx_idle, &woken);
    portYIELD_FROM_ISR(woken);
}

void UartDma_OnError(UartDma *u)
{
    /* Lỗi ORE/FE/NE: HAL có thể đã dừng DMA RX -> khởi động lại việc nhận.
     * v0.19: trước đó chuyển nốt các byte DMA đã nhận mà chưa báo (trước đây bị bỏ mất, có thể
     * là nửa câu trả lời của servo hoặc nửa khung lệnh từ PC). */
    u->err_count++;
    u->hal_errors++;
    uint32_t errors = HAL_UART_GetError(u->huart);
    if (errors & HAL_UART_ERROR_ORE) u->ore++;
    if (errors & HAL_UART_ERROR_FE) u->fe++;
    if (errors & HAL_UART_ERROR_NE) u->ne++;
    if (errors & HAL_UART_ERROR_PE) u->pe++;
    if (errors & HAL_UART_ERROR_DMA) u->dma_errors++;
    if (u->huart->hdmarx) {
        uint16_t pos = (uint16_t)(u->rx_dma_size - __HAL_DMA_GET_COUNTER(u->huart->hdmarx));
        if (pos <= u->rx_dma_size) UartDma_OnRxEvent(u, pos);
    }
    HAL_UART_AbortReceive(u->huart);
    u->rx_old_pos = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(u->huart, u->rx_dma_buf, u->rx_dma_size) != HAL_OK)
        u->rx_restart_errors++;
}
