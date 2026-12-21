/**
 * @file    uart_rx_span.h
 * @brief   v0.24: tính đoạn byte mới trong bộ đệm DMA vòng (UART RX "ReceiveToIdle" của HAL).
 *
 *  Hàm thuần (không đụng phần cứng), dùng chung cho firmware và test trên máy tính
 *  (firmware/tests/test_uart_rx_span.c).
 *
 *  HAL báo vị trí ghi `pos` của DMA ở 3 sự kiện: HT (nửa bộ đệm), TC (hết bộ đệm), IDLE (hết một cụm).
 *  pos nằm trong 0..size; pos == size nghĩa là DMA vừa ghi tới mép và đã quay về đầu, tức ô 0.
 *
 *  Lỗi của v0.23 (đã tái hiện): khi một cụm byte kết thúc ĐÚNG ở mép bộ đệm, HAL gọi callback HAI lần
 *  với pos = size: lần 1 do TC, lần 2 do IDLE (stm32g4xx_hal_uart.c, nhánh "nb_remaining_rx_data ==
 *  RxXferSize" khi DMA vòng). Mã cũ đặt con trỏ về 0 sau lần 1, rồi ở lần 2 thấy size > 0 nên đẩy lại
 *  TOÀN BỘ bộ đệm cũ lên bộ phân tích khung -> các khung cũ (đúng CRC) bị thực thi lại.
 *
 *  Cách làm ở đây: chuẩn hoá vị trí về 0..size-1 trước khi so sánh. Hai lần báo cùng một vị trí thì
 *  lần sau không có byte mới. Vì HAL báo ít nhất mỗi nửa bộ đệm (HT/TC), giữa hai lần báo không thể
 *  có đủ `size` byte mới, nên "vị trí bằng nhau" luôn nghĩa là "không có gì mới".
 */
#ifndef UART_RX_SPAN_H
#define UART_RX_SPAN_H

#include <stdint.h>

typedef struct {
    uint16_t first_off;     /* đoạn 1: [first_off, first_off + first_len) */
    uint16_t first_len;
    uint16_t second_len;    /* đoạn 2 (khi quay vòng): [0, second_len) */
    uint16_t new_old;       /* vị trí đã đọc mới (0..size-1), lưu lại cho lần sau */
    uint8_t  invalid;       /* 1: pos > size hoặc tham số sai -> bỏ qua sự kiện, giữ nguyên con trỏ */
} UartRxSpan;

/* old: vị trí đã đọc trước đó (0..size-1); pos: vị trí HAL báo (0..size). */
static inline UartRxSpan uart_rx_span(uint16_t old, uint16_t pos, uint16_t size)
{
    UartRxSpan s = { 0u, 0u, 0u, old, 0u };
    if (size == 0u || old >= size || pos > size) {
        s.invalid = 1u;
        return s;
    }
    uint16_t cur = (pos == size) ? 0u : pos;
    s.new_old = cur;
    if (cur == old) return s;                       /* không có byte mới (vd. TC rồi IDLE cùng ở mép) */
    if (cur > old) {
        s.first_off = old;
        s.first_len = (uint16_t)(cur - old);
    } else {                                        /* DMA đã quay vòng */
        s.first_off  = old;
        s.first_len  = (uint16_t)(size - old);
        s.second_len = cur;
    }
    return s;
}

#endif /* UART_RX_SPAN_H */
