/**
 * @file    uart_dma.c
 */
#include "uart_dma.h"
#include "uart_rx_span.h"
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

/* v0.25: bắt đầu nhận DMA rồi TẮT ngắt lỗi (EIE).
 * HAL G4 coi mọi lỗi FE/NE/ORE khi nhận bằng DMA là lỗi "chặn": huỷ DMA RX rồi gọi ErrorCallback; firmware
 * cũ phải khởi động lại -> mất các byte đang tới (thấy trên robot: ne = rx_restarts = 11, skipped_bytes = 2).
 * Ở chế độ UART thường (không smartcard), USART vẫn chuyển byte kèm cờ lỗi sang DMA và tiếp tục nhận; khung
 * PC / servo đã có CRC / checksum nên byte hỏng bị loại ở lớp trên. Vì vậy cờ lỗi chỉ cần ĐẾM:
 * UartDma_Service đọc ISR, cộng vào bộ đếm rồi xoá cờ. Ngắt lỗi DMA (TE) vẫn qua ErrorCallback như cũ. */
static HAL_StatusTypeDef rx_begin(UartDma *u)
{
    HAL_StatusTypeDef st = HAL_UARTEx_ReceiveToIdle_DMA(u->huart, u->rx_dma_buf, u->rx_dma_size);
    if (st == HAL_OK) ATOMIC_CLEAR_BIT(u->huart->Instance->CR3, USART_CR3_EIE);
    return st;
}

void UartDma_Start(UartDma *u)
{
    u->rx_old_pos = 0;
    /* DMA RX phải được cấu hình Circular trong CubeMX */
    if (rx_begin(u) != HAL_OK) u->rx_restart_fail++;   /* UartDma_Service sẽ thử lại */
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
        (void)xSemaphoreTake(u->tx_idle, 0);   /* v0.28: ngắt TC có thể vừa trả quyền ngay trước Abort: bỏ lần trả đó */
        /* semaphore vẫn ở trạng thái "đang bận"; lần truyền mới sẽ trả lại khi xong */
    }
}

static bool start_dma(UartDma *u, const uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_UART_Transmit_DMA(u->huart, (uint8_t *)buf, len);
    if (st != HAL_OK) {                        /* v0.28: HAL / DMA kẹt ở trạng thái bận: huỷ hẳn rồi thử lại một lần. Trước đây
                                                * chỉ trả quyền, nên nếu kẹt thật thì mọi lần gửi sau đều thất bại mãi */
        HAL_UART_AbortTransmit(u->huart);
        st = HAL_UART_Transmit_DMA(u->huart, (uint8_t *)buf, len);
    }
    if (st != HAL_OK) {
        u->err_count++;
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
 * pos = vị trí ghi hiện tại của DMA trong bộ đệm vòng (0..size; size = vừa quay về đầu).
 * v0.24: dùng uart_rx_span() - sửa lỗi phát lại cả bộ đệm khi TC và IDLE cùng báo pos = size
 * (xem uart_rx_span.h). Mọi ngắt gọi hàm này của một cổng có cùng mức ưu tiên NVIC (USART1 và DMA
 * kênh 1 = 7; USART2 và DMA kênh 3 = 6) nên không lồng nhau. */
static void rx_event_isr(UartDma *u, uint16_t pos, BaseType_t *woken)
{
    UartRxSpan sp = uart_rx_span(u->rx_old_pos, pos, u->rx_dma_size);
    if (sp.invalid) { u->rx_bad_event++; return; }
    if (sp.first_len)  push_isr(u, &u->rx_dma_buf[sp.first_off], sp.first_len, woken);
    if (sp.second_len) push_isr(u, u->rx_dma_buf, sp.second_len, woken);
    u->rx_bytes += (uint32_t)sp.first_len + sp.second_len;
    u->rx_old_pos = sp.new_old;
}

void UartDma_OnRxEvent(UartDma *u, uint16_t pos)
{
    BaseType_t woken = pdFALSE;
    rx_event_isr(u, pos, &woken);
    portYIELD_FROM_ISR(woken);
}

void UartDma_OnTxCplt(UartDma *u)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(u->tx_idle, &woken);
    portYIELD_FROM_ISR(woken);
}

/* Khởi động lại việc nhận DMA từ đầu bộ đệm. Gọi trong ngắt, hoặc trong vùng găng ở task. */
static void rx_restart(UartDma *u)
{
    HAL_UART_AbortReceive(u->huart);
    u->rx_old_pos = 0;
    u->rx_restarts++;
    if (rx_begin(u) != HAL_OK)
        u->rx_restart_fail++;                  /* UartDma_Service sẽ thử lại */
}

void UartDma_OnError(UartDma *u)
{
    /* Lỗi ORE/FE/NE/PE khi nhận bằng DMA: HAL coi là lỗi "chặn", đã dừng DMA RX -> khởi động lại.
     * v0.19: trước đó chuyển nốt các byte DMA đã nhận mà chưa báo.
     * v0.24: đếm theo loại lỗi; ErrorCode còn nguyên tới khi lần nhận mới bắt đầu. */
    uint32_t ec = u->huart->ErrorCode;
    u->err_count++;
    if (ec & HAL_UART_ERROR_ORE) u->err_ore++;
    if (ec & HAL_UART_ERROR_FE)  u->err_fe++;
    if (ec & HAL_UART_ERROR_NE)  u->err_ne++;
    if (ec & HAL_UART_ERROR_PE)  u->err_pe++;
    if (ec & HAL_UART_ERROR_DMA) u->err_dma++;

    BaseType_t woken = pdFALSE;
    if (u->huart->hdmarx) {
        uint16_t pos = (uint16_t)(u->rx_dma_size - __HAL_DMA_GET_COUNTER(u->huart->hdmarx));
        rx_event_isr(u, pos, &woken);          /* pos ngoài khoảng: bị đếm rx_bad_event, bỏ qua */
    }
    rx_restart(u);
    portYIELD_FROM_ISR(woken);
}

void UartDma_Service(UartDma *u)
{
    taskENTER_CRITICAL();                      /* che ngắt USART/DMA (ưu tiên 6, 7 > configMAX_SYSCALL 5) */
    /* v0.25: cờ lỗi nhận (ngắt lỗi đã tắt, xem rx_begin). Mỗi cờ giữ tới khi xoá nên đây là số lần PHÁT HIỆN
     * (nhiều lỗi giữa 2 lần gọi chỉ đếm 1): đủ để thấy đường truyền có vấn đề. */
    USART_TypeDef *r = u->huart->Instance;
    uint32_t isr = r->ISR & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE);
    if (isr) {
        if (isr & USART_ISR_ORE) u->err_ore++;
        if (isr & USART_ISR_NE)  u->err_ne++;
        if (isr & USART_ISR_FE)  u->err_fe++;
        if (isr & USART_ISR_PE)  u->err_pe++;
        u->err_count++;
        r->ICR = ((isr & USART_ISR_ORE) ? USART_ICR_ORECF : 0u) | ((isr & USART_ISR_NE) ? USART_ICR_NECF : 0u) |
                 ((isr & USART_ISR_FE) ? USART_ICR_FECF : 0u) | ((isr & USART_ISR_PE) ? USART_ICR_PECF : 0u);
    }
    bool rx_dead = (u->huart->RxState != HAL_UART_STATE_BUSY_RX) ||
                   (u->huart->ReceptionType != HAL_UART_RECEPTION_TOIDLE);
    if (rx_dead) rx_restart(u);
    taskEXIT_CRITICAL();
}

bool UartDma_Reinit(UartDma *u)
{
    (void)HAL_UART_Abort(u->huart);
    (void)HAL_UART_DeInit(u->huart);           /* MspDeInit: tắt ngắt, DMA, trả chân */
    bool ok = HAL_UART_Init(u->huart) == HAL_OK;   /* MspInit: cấu hình lại chân, DMA, ngắt; giữ nguyên huart->Init */
    xStreamBufferReset(u->rx_sb);
    (void)xSemaphoreTake(u->tx_idle, 0);
    xSemaphoreGive(u->tx_idle);
    u->rx_old_pos = 0;
    if (ok) ok = rx_begin(u) == HAL_OK;
    if (!ok) u->rx_restart_fail++;             /* UartDma_Service thử lại phần nhận */
    return ok;
}

void UartDma_GetStats(const UartDma *u, UartDmaStats *s)
{
    s->ore = u->err_ore; s->fe = u->err_fe; s->ne = u->err_ne; s->pe = u->err_pe; s->dma = u->err_dma;
    s->restarts = u->rx_restarts; s->restart_fail = u->rx_restart_fail;
    s->rx_overflow = u->rx_overflow; s->bad_event = u->rx_bad_event;
    s->rx_bytes = u->rx_bytes; s->tx_bytes = u->tx_bytes;
}

void UartDma_ClearStats(UartDma *u)
{
    taskENTER_CRITICAL();
    u->err_ore = u->err_fe = u->err_ne = u->err_pe = u->err_dma = 0;
    u->rx_restarts = u->rx_restart_fail = u->rx_overflow = u->rx_bad_event = 0;
    u->rx_bytes = u->tx_bytes = 0;
    taskEXIT_CRITICAL();                       /* err_count giữ nguyên (SERVO_CFG báo số tích luỹ) */
}
