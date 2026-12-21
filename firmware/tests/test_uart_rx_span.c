/* Test uart_rx_span(): tính đoạn byte mới trong bộ đệm DMA vòng.
 * Mô phỏng chuỗi sự kiện của HAL G4 (HT, TC, IDLE; kể cả TC rồi IDLE cùng báo pos = size)
 * và so sánh với cách tính của v0.23 để chứng minh lỗi phát lại đã hết. */
#include "test_common.h"
#include "uart_rx_span.h"
#include <string.h>

/* ---------- bộ nhận dùng hàm mới ---------- */
typedef struct { uint8_t *dma; uint16_t size, old; uint8_t out[1 << 16]; uint32_t n; uint32_t invalid; } RxNew;
static void new_event(RxNew *r, uint16_t pos)
{
    UartRxSpan s = uart_rx_span(r->old, pos, r->size);
    if (s.invalid) { r->invalid++; return; }
    memcpy(&r->out[r->n], &r->dma[s.first_off], s.first_len); r->n += s.first_len;
    memcpy(&r->out[r->n], r->dma, s.second_len);              r->n += s.second_len;
    r->old = s.new_old;
}

/* ---------- bộ nhận chép nguyên logic v0.23 (UartDma_OnRxEvent) ---------- */
typedef struct { uint8_t *dma; uint16_t size, old; uint8_t out[1 << 16]; uint32_t n; } RxOld;
static void old_event(RxOld *r, uint16_t pos)
{
    uint16_t old = r->old;
    if (pos != old) {
        if (pos > old) { memcpy(&r->out[r->n], &r->dma[old], pos - old); r->n += pos - old; }
        else {
            memcpy(&r->out[r->n], &r->dma[old], r->size - old); r->n += r->size - old;
            if (pos > 0) { memcpy(&r->out[r->n], r->dma, pos); r->n += pos; }
        }
    }
    r->old = (pos >= r->size) ? 0 : pos;
}

static void unit_cases(void)
{
    UartRxSpan s;
    s = uart_rx_span(0, 10, 256);  CHECK_EQ(s.first_off, 0); CHECK_EQ(s.first_len, 10); CHECK_EQ(s.second_len, 0); CHECK_EQ(s.new_old, 10);
    s = uart_rx_span(10, 10, 256); CHECK_EQ(s.first_len, 0); CHECK_EQ(s.second_len, 0); CHECK_EQ(s.new_old, 10);
    s = uart_rx_span(200, 256, 256); CHECK_EQ(s.first_off, 200); CHECK_EQ(s.first_len, 56); CHECK_EQ(s.second_len, 0); CHECK_EQ(s.new_old, 0);
    /* lỗi v0.23: lần báo thứ 2 với pos = size (IDLE ngay sau TC) phải không có byte nào */
    s = uart_rx_span(0, 256, 256); CHECK_EQ(s.first_len, 0); CHECK_EQ(s.second_len, 0); CHECK_EQ(s.new_old, 0); CHECK_EQ(s.invalid, 0);
    s = uart_rx_span(200, 5, 256); CHECK_EQ(s.first_off, 200); CHECK_EQ(s.first_len, 56); CHECK_EQ(s.second_len, 5); CHECK_EQ(s.new_old, 5);
    s = uart_rx_span(255, 0, 256); CHECK_EQ(s.first_off, 255); CHECK_EQ(s.first_len, 1); CHECK_EQ(s.second_len, 0); CHECK_EQ(s.new_old, 0);
    s = uart_rx_span(0, 257, 256); CHECK_EQ(s.invalid, 1); CHECK_EQ(s.new_old, 0);
    s = uart_rx_span(256, 3, 256); CHECK_EQ(s.invalid, 1);
    s = uart_rx_span(0, 0, 0);     CHECK_EQ(s.invalid, 1);
    s = uart_rx_span(64, 128, 128); CHECK_EQ(s.first_len, 64); CHECK_EQ(s.new_old, 0);
}

/* Mô phỏng DMA vòng + HAL. Mỗi cụm có len byte; sau mỗi byte nếu DMA chạm HT/TC thì HAL báo;
 * hết cụm thì IDLE. Với TC, đôi khi (do ngắt trễ) đã có thêm vài byte của vòng mới trước khi HAL đọc NDTR.
 * Trả về số lần bản v0.23 nhận sai. */
static void simulate(uint16_t size, int rounds, int *old_wrong_out, int *edge_hits_out)
{
    static uint8_t dma[512];
    static RxNew rn; static RxOld ro;
    static uint8_t sent[1 << 16];
    memset(&rn, 0, sizeof rn); memset(&ro, 0, sizeof ro); memset(dma, 0, sizeof dma);
    rn.dma = ro.dma = dma; rn.size = ro.size = size;
    uint32_t wpos = 0, nsent = 0;
    int edge_hits = 0;

    for (int r = 0; r < rounds && nsent < 60000; r++) {
        /* cụm: thường ngắn; 1/4 số cụm được chọn để kết thúc ĐÚNG ở mép bộ đệm */
        uint32_t len = 1 + rnd_n(90);
        if (rnd_n(4) == 0) { uint32_t to_edge = size - (wpos % size); len = to_edge ? to_edge : size; }
        if (len > size / 2) len = size / 2;                    /* HAL luôn báo ít nhất mỗi nửa bộ đệm */
        uint32_t pending_tc = 0;                               /* TC chưa báo */
        for (uint32_t i = 0; i < len; i++) {
            uint8_t b = (uint8_t)rnd();
            dma[wpos % size] = b; sent[nsent++] = b; wpos++;
            uint32_t p = wpos % size;
            if (p == size / 2) { new_event(&rn, (uint16_t)p); old_event(&ro, (uint16_t)p); }       /* HT */
            if (p == 0) {                                                                         /* TC */
                if (rnd_n(3) == 0 && i + 1 < len) pending_tc = 1 + rnd_n(3);  /* ngắt trễ: đã có thêm byte */
                else { new_event(&rn, size); old_event(&ro, size); }
            }
            if (pending_tc && --pending_tc == 0) {
                uint16_t q = (uint16_t)(wpos % size);
                new_event(&rn, q); old_event(&ro, q);
            }
        }
        if (pending_tc) { uint16_t q = (uint16_t)(wpos % size); new_event(&rn, q ? q : size); old_event(&ro, q ? q : size); }
        /* IDLE: NDTR == size (đúng mép) -> HAL báo RxXferSize; ngược lại báo size - NDTR */
        uint16_t p = (uint16_t)(wpos % size);
        if (p == 0) edge_hits++;
        new_event(&rn, p == 0 ? size : p);
        old_event(&ro, p == 0 ? size : p);
    }
    CHECK_EQ(rn.invalid, 0);
    CHECK_EQ(rn.n, nsent);
    CHECK(memcmp(rn.out, sent, nsent) == 0);
    *old_wrong_out = (ro.n != nsent || memcmp(ro.out, sent, nsent) != 0);
    *edge_hits_out = edge_hits;
}

int main(void)
{
    unit_cases();
    int any_old_wrong = 0, edges = 0;
    for (int k = 0; k < 200; k++) {
        int ow = 0, eh = 0;
        simulate((k & 1) ? 256 : 128, 400, &ow, &eh);
        any_old_wrong |= ow; edges += eh;
    }
    CHECK(edges > 0);            /* mô phỏng có tạo tình huống kết thúc đúng mép */
    CHECK(any_old_wrong);        /* bản v0.23 nhận sai trong tình huống đó (tái hiện lỗi) */
    printf("  cụm kết thúc đúng mép: %d; bản v0.23 sai: %s\n", edges, any_old_wrong ? "có (đúng như dự đoán)" : "không");
    return test_done("test_uart_rx_span");
}
