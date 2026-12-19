#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "uart_rx_cursor.h"

static uint8_t dma[256], expected[8192], actual[8192];
static uint16_t cursor, size;
static unsigned produced, consumed;

static void event(uint16_t pos)
{
    UartRxSpan s = uart_rx_span(size, cursor, pos);
    assert(s.first_offset + s.first_len <= size && s.second_len <= size);
    assert(consumed + s.first_len + s.second_len <= produced);
    memcpy(actual+consumed, dma+s.first_offset, s.first_len);
    consumed += s.first_len;
    memcpy(actual+consumed, dma, s.second_len);
    consumed += s.second_len;
    cursor = s.next;
}

/* Deliver a request as DMA would: HT and TC during reception, IDLE after
 * the request (including the duplicate size notification after TC). */
static void request(unsigned n)
{
    while (n--) {
        assert(produced < sizeof expected);
        uint8_t b = (uint8_t)(produced*13u + produced/256u);
        dma[produced % size] = expected[produced] = b;
        ++produced;
        uint16_t pos = produced % size;
        if (pos == size/2) event(pos);
        if (!pos) event(size);
    }
    uint16_t pos = produced % size;
    event(pos ? pos : size);
    assert(consumed == produced);
    assert(!memcmp(actual, expected, consumed));
}

int main(void)
{
    for (unsigned i=0; i<2; i++) {
        size = i ? 128 : 256;
        produced=consumed=cursor=0;
        request(7); request(7); request(7); request(10);
        for (unsigned j=0; j<215; j++) request(7);
        assert(produced==1536 && cursor==size);
        /* Same boundary, including NDTR reloaded to size and raw pos 0. */
        event(size); event(0); event(size);
        assert(consumed==produced);
        for (unsigned j=0; j<600; j++) request(7);
        assert(consumed==produced);
        /* Long bursts, repeated HT, TC and IDLE at ordinary offsets. */
        request(size*2+size/2);
        event(cursor);
        assert(consumed==produced && !memcmp(actual, expected, consumed));
    }
    UartRxSpan s=uart_rx_span(256, 250, 5);
    assert(s.first_offset==250 && s.first_len==6 && s.second_len==5 && s.next==5);
    puts("PASS UART DMA circular cursor: 1536-byte boundary, repeated TC/IDLE, NDTR zero, 128/256-byte rings and continuous RX");
}
