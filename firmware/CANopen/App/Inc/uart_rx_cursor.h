#ifndef UART_RX_CURSOR_H
#define UART_RX_CURSOR_H

#include <stdint.h>

/* HAL circular RX callbacks report offsets in [0,size]. In particular, TC
 * followed by IDLE at the boundary can report size twice. Keep size as the
 * consumed-end sentinel until bytes from the next lap have been received.
 * HT/TC must remain enabled and serviced in chronological order. */
typedef struct {
    uint16_t first_offset, first_len, second_len, next;
} UartRxSpan;

static inline UartRxSpan uart_rx_span(uint16_t size, uint16_t old, uint16_t pos)
{
    /* A raw DMA counter at reloaded NDTR can also report zero. */
    if (pos == 0 && old != 0)
        pos = size;
    UartRxSpan s = {old, 0, 0, pos};
    if (pos >= old) {
        s.first_len = pos - old;
    } else {
        s.first_len = size - old;
        s.second_len = pos;
    }
    return s;
}
#endif
