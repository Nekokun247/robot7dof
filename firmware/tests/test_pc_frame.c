/* Test pc_frame: bộ tách khung có tìm lại header + bộ lọc khung lặp.
 * So sánh với bộ tách v0.23 (máy trạng thái chép nguyên trong file này). */
#include "test_common.h"
#include "pc_frame.h"
#include <string.h>

#define MAXP 96

/* ---------- CRC tính từng bit (như v0.23) để đối chiếu bảng ---------- */
static uint16_t crc_bitwise(const uint8_t *d, size_t n, uint16_t crc)
{
    while (n--) {
        crc ^= (uint16_t)((uint16_t)(*d++) << 8);
        for (int i = 0; i < 8; i++) crc = (uint16_t)((crc & 0x8000u) ? (((unsigned)crc << 1) ^ 0x1021u) : ((unsigned)crc << 1));
    }
    return crc;
}

/* ---------- ghi nhận khung nhận được ---------- */
typedef struct { uint8_t cmd, seq, len; uint8_t p[256]; } Fr;
typedef struct { Fr f[4096]; int n; } FrList;
static void on_frame(void *ctx, uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t len, uint16_t crc)
{
    (void)crc;
    FrList *l = (FrList *)ctx;
    if (l->n >= 4096) return;
    Fr *f = &l->f[l->n++];
    f->cmd = cmd; f->seq = seq; f->len = len; memcpy(f->p, p, len);
}

static size_t build(uint8_t *o, uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t len)
{
    o[0] = 0xAA; o[1] = 0x55; o[2] = len; o[3] = cmd; o[4] = seq;
    memcpy(&o[5], p, len);
    uint16_t c = crc_bitwise(&o[2], (size_t)len + 3u, 0xFFFF);
    o[5 + len] = (uint8_t)c; o[6 + len] = (uint8_t)(c >> 8);
    return (size_t)len + 7u;
}

/* ---------- bộ tách v0.23 (pc_link.c PcRxTask), giữ nguyên logic ---------- */
typedef enum { S_H1, S_H2, S_LEN, S_CMD, S_SEQ, S_PAY, S_C1, S_C2 } PState;
typedef struct { PState s; uint8_t fr[MAXP + 3]; uint8_t idx, need, crc_lo; } OldP;
static void old_feed(OldP *o, const uint8_t *in, size_t n, FrList *out)
{
    for (size_t i = 0; i < n; i++) {
        uint8_t b = in[i];
        switch (o->s) {
        case S_H1:  if (b == 0xAA) o->s = S_H2; break;
        case S_H2:  o->s = (b == 0x55) ? S_LEN : (b == 0xAA ? S_H2 : S_H1); break;
        case S_LEN: if (b > MAXP) { o->s = S_H1; break; } o->fr[0] = b; o->need = b; o->idx = 1; o->s = S_CMD; break;
        case S_CMD: o->fr[o->idx++] = b; o->s = S_SEQ; break;
        case S_SEQ: o->fr[o->idx++] = b; o->s = o->need ? S_PAY : S_C1; break;
        case S_PAY: o->fr[o->idx++] = b; if (--o->need == 0) o->s = S_C1; break;
        case S_C1:  o->crc_lo = b; o->s = S_C2; break;
        case S_C2: {
            uint16_t rx = (uint16_t)(o->crc_lo | (b << 8));
            if (rx == crc_bitwise(o->fr, o->idx, 0xFFFF)) on_frame(out, o->fr[1], o->fr[2], &o->fr[3], o->fr[0], rx);
            o->s = S_H1; break;
        }
        }
    }
}

static int same_frame(const Fr *a, const Fr *b)
{
    return a->cmd == b->cmd && a->seq == b->seq && a->len == b->len && memcmp(a->p, b->p, a->len) == 0;
}

static void feed_chunked(PcfParser *p, const uint8_t *d, size_t n, FrList *out)
{
    size_t i = 0;
    while (i < n) {
        size_t k = 1 + rnd_n(80);
        if (k > n - i) k = n - i;
        pcf_feed(p, &d[i], k, on_frame, out);
        i += k;
    }
}

static uint8_t  g_stream[1 << 17];
static FrList   g_ref, g_new, g_old;

static void test_crc_table(void)
{
    uint8_t d[300];
    for (int k = 0; k < 200; k++) {
        size_t n = rnd_n(300);
        for (size_t i = 0; i < n; i++) d[i] = (uint8_t)rnd();
        CHECK_EQ(pcf_crc16_ccitt(d, n, 0xFFFF), crc_bitwise(d, n, 0xFFFF));
    }
    /* giá trị chuẩn CRC-16/CCITT-FALSE của "123456789" = 0x29B1 */
    CHECK_EQ(pcf_crc16_ccitt((const uint8_t *)"123456789", 9, 0xFFFF), 0x29B1);
}

/* Luồng sạch: mọi khung đều nhận đúng, đúng thứ tự, không đếm lỗi; trùng với bộ tách v0.23 */
static void test_clean_stream(void)
{
    PcfParser p; pcf_init(&p, MAXP);
    OldP o; memset(&o, 0, sizeof o);
    memset(&g_ref, 0, sizeof g_ref); memset(&g_new, 0, sizeof g_new); memset(&g_old, 0, sizeof g_old);
    size_t n = 0;
    for (int k = 0; k < 3000 && n < sizeof(g_stream) - 200; k++) {
        Fr *f = &g_ref.f[g_ref.n++];
        f->cmd = (uint8_t)rnd(); f->seq = (uint8_t)k; f->len = (uint8_t)rnd_n(MAXP + 1);
        for (int i = 0; i < f->len; i++) f->p[i] = (uint8_t)((rnd_n(4) == 0) ? 0xAA : rnd());   /* nhiều AA trong dữ liệu */
        n += build(&g_stream[n], f->cmd, f->seq, f->p, f->len);
    }
    feed_chunked(&p, g_stream, n, &g_new);
    old_feed(&o, g_stream, n, &g_old);
    CHECK_EQ(g_new.n, g_ref.n);
    CHECK_EQ(g_old.n, g_ref.n);
    int ok = 1;
    for (int i = 0; i < g_ref.n && i < g_new.n; i++) ok &= same_frame(&g_new.f[i], &g_ref.f[i]);
    CHECK(ok);
    CHECK_EQ(p.crc_err, 0); CHECK_EQ(p.len_err, 0); CHECK_EQ(p.skipped, 0);
    CHECK_EQ(p.frames_ok, (uint32_t)g_ref.n);
}

/* Header giả có LEN lớn ngay trước các khung đúng: v0.23 nuốt mất khung, bản mới thì không */
static void test_false_header(void)
{
    PcfParser p; pcf_init(&p, MAXP);
    OldP o; memset(&o, 0, sizeof o);
    memset(&g_new, 0, sizeof g_new); memset(&g_old, 0, sizeof g_old);
    uint8_t s[600]; size_t n = 0;
    s[n++] = 0xAA; s[n++] = 0x55; s[n++] = 90; s[n++] = 0x12;          /* rác: header giả, LEN = 90 */
    uint8_t pay[4] = { 1, 2, 3, 4 };
    for (int k = 0; k < 5; k++) n += build(&s[n], 0x35, (uint8_t)k, pay, 4);
    pcf_feed(&p, s, n, on_frame, &g_new);
    old_feed(&o, s, n, &g_old);
    CHECK_EQ(g_new.n, 0);                 /* header giả LEN 90 còn chờ đủ 97 byte */
    pcf_idle(&p, on_frame, &g_new);       /* đường truyền im lặng -> bỏ header giả, tìm lại */
    CHECK_EQ(g_new.n, 5);
    CHECK_EQ(p.n, 0);
    CHECK(g_old.n < 5);
    CHECK_EQ(p.stale, 1);
    printf("  header giả LEN=90: v0.23 nhận %d/5 khung, v0.24 nhận %d/5\n", g_old.n, g_new.n);

    /* LEN > max -> len_err, khung đúng ngay sau vẫn nhận được */
    pcf_init(&p, MAXP); memset(&g_new, 0, sizeof g_new);
    n = 0; s[n++] = 0xAA; s[n++] = 0x55; s[n++] = 200;
    n += build(&s[n], 0x01, 7, pay, 0);
    pcf_feed(&p, s, n, on_frame, &g_new);
    CHECK_EQ(g_new.n, 1); CHECK_EQ(p.len_err, 1);

    /* "AA AA 55": header bắt đầu ở AA thứ hai */
    pcf_init(&p, MAXP); memset(&g_new, 0, sizeof g_new);
    n = 0; s[n++] = 0xAA; n += build(&s[n], 0x02, 9, pay, 3);
    for (size_t i = 0; i < n; i++) pcf_feed(&p, &s[i], 1, on_frame, &g_new);     /* từng byte */
    CHECK_EQ(g_new.n, 1); CHECK_EQ(g_new.f[0].seq, 9); CHECK_EQ(p.skipped, 1);
}

/* Biên LEN: 96 nhận, 97 coi là header giả */
static void test_len_boundary(void)
{
    PcfParser p; pcf_init(&p, MAXP);
    memset(&g_new, 0, sizeof g_new);
    uint8_t s[400], pay[255]; memset(pay, 0x5A, sizeof pay);
    size_t n = build(s, 0x11, 1, pay, MAXP);
    n += build(&s[n], 0x11, 2, pay, MAXP + 1);           /* LEN 97: bị từ chối */
    n += build(&s[n], 0x11, 3, pay, 0);
    pcf_feed(&p, s, n, on_frame, &g_new);
    CHECK_EQ(g_new.n, 2);
    CHECK_EQ(g_new.f[0].seq, 1); CHECK_EQ(g_new.f[1].seq, 3);
    CHECK(p.len_err >= 1);
}

/* Nhiễu: lật bit / chèn / xoá byte ngẫu nhiên. Mọi khung KHÔNG bị nhiễu chạm vào phải nhận được;
 * bản mới nhận được ít nhất mọi khung mà bản v0.23 nhận được. Không có khung nào ngoài tập đã gửi. */
static void test_noise(void)
{
    int total_new = 0, total_old = 0, total_clean = 0;
    for (int round = 0; round < 60; round++) {
        PcfParser p; pcf_init(&p, MAXP);
        OldP o; memset(&o, 0, sizeof o);
        memset(&g_ref, 0, sizeof g_ref); memset(&g_new, 0, sizeof g_new); memset(&g_old, 0, sizeof g_old);
        static uint8_t clean_flag[4096];
        size_t n = 0;
        for (int k = 0; k < 400; k++) {
            Fr *f = &g_ref.f[g_ref.n];
            f->cmd = (uint8_t)(0x10 + rnd_n(0x30)); f->seq = (uint8_t)k; f->len = (uint8_t)rnd_n(40);
            for (int i = 0; i < f->len; i++) f->p[i] = (uint8_t)rnd();
            /* rác giữa các khung, có khi là header giả */
            if (rnd_n(6) == 0) { g_stream[n++] = 0xAA; g_stream[n++] = 0x55; g_stream[n++] = (uint8_t)rnd_n(MAXP + 1); }
            if (rnd_n(8) == 0) { int g = 1 + (int)rnd_n(5); while (g--) g_stream[n++] = (uint8_t)rnd(); }
            size_t st = n;
            n += build(&g_stream[n], f->cmd, f->seq, f->p, f->len);
            clean_flag[g_ref.n] = 1;
            if (rnd_n(10) == 0) { g_stream[st + rnd_n((uint32_t)(n - st))] ^= (uint8_t)(1u << rnd_n(8)); clean_flag[g_ref.n] = 0; }
            g_ref.n++;
        }
        feed_chunked(&p, g_stream, n, &g_new);
        pcf_idle(&p, on_frame, &g_new);   /* cuối luồng: PC ngừng gửi */
        old_feed(&o, g_stream, n, &g_old);
        /* mọi khung nhận được phải là khung đã gửi (đúng nội dung), theo thứ tự tăng */
        int j = 0, ok_subset = 1;
        for (int i = 0; i < g_new.n; i++) {
            while (j < g_ref.n && !same_frame(&g_new.f[i], &g_ref.f[j])) j++;
            if (j >= g_ref.n) { ok_subset = 0; break; }
            j++;
        }
        CHECK(ok_subset);
        /* bản mới nhận đủ mọi khung sạch (header giả đứng trước chỉ làm chậm, không làm mất) */
        int clean = 0, got_clean = 0;
        for (int i = 0; i < g_ref.n; i++) if (clean_flag[i]) {
            clean++;
            for (int q = 0; q < g_new.n; q++) if (same_frame(&g_new.f[q], &g_ref.f[i])) { got_clean++; break; }
        }
        CHECK_EQ(got_clean, clean);
        CHECK(g_new.n >= g_old.n);
        total_new += g_new.n; total_old += g_old.n; total_clean += clean;
    }
    printf("  nhiễu: %d khung sạch; v0.24 nhận %d, v0.23 nhận %d (gồm cả khung sạch)\n", total_clean, total_new, total_old);
}

static void test_dup_guard(void)
{
    PcfDupGuard g; pcf_dup_init(&g, 1000);
    CHECK(!pcf_dup_check(&g, 0x11, 5, 10, 0xBEEF, 100));
    CHECK(pcf_dup_check(&g, 0x11, 5, 10, 0xBEEF, 150));        /* lặp trong cửa sổ */
    CHECK_EQ(g.hits, 1);
    CHECK(!pcf_dup_check(&g, 0x11, 6, 10, 0xBEEF, 160));       /* khác SEQ */
    CHECK(!pcf_dup_check(&g, 0x12, 5, 10, 0xBEEF, 170));       /* khác lệnh */
    CHECK(!pcf_dup_check(&g, 0x11, 5, 10, 0xBEEE, 180));       /* khác nội dung */
    CHECK(!pcf_dup_check(&g, 0x11, 5, 10, 0xBEEF, 1101 + 100));/* quá cửa sổ: hợp lệ */
    pcf_dup_clear(&g);
    CHECK(!pcf_dup_check(&g, 0x11, 6, 10, 0xBEEF, 1300));      /* sau khi xoá (PING): hợp lệ */
    /* vòng 32 mục: mục cũ nhất bị đẩy ra */
    pcf_dup_init(&g, 100000);
    for (int i = 0; i < (int)PCF_DUP_N; i++) CHECK(!pcf_dup_check(&g, 0x35, (uint8_t)i, 4, 1, 10));
    CHECK(pcf_dup_check(&g, 0x35, 0, 4, 1, 20));
    CHECK(!pcf_dup_check(&g, 0x35, 200, 4, 1, 20));            /* đẩy mục seq 0 ra */
    CHECK(!pcf_dup_check(&g, 0x35, 0, 4, 1, 30));
    /* tràn bộ đếm thời gian 32 bit */
    pcf_dup_init(&g, 1000);
    CHECK(!pcf_dup_check(&g, 1, 1, 0, 0, 0xFFFFFF00u));
    CHECK(pcf_dup_check(&g, 1, 1, 0, 0, 0x00000010u));
    /* RobotLink tăng SEQ mỗi khung: 255 khung liên tiếp cùng nội dung không bao giờ bị coi là lặp */
    pcf_dup_init(&g, 1000);
    int dups = 0;
    for (int i = 0; i < 2000; i++) dups += pcf_dup_check(&g, 0x35, (uint8_t)(i + 1), 34, 0x1234, (uint32_t)i);
    CHECK_EQ(dups, 0);
}

/* v0.32: khung gửi lại được trả bằng đúng câu trả lời của lần thực thi, kể cả khi có khung khác xen giữa */
static void test_dup_reply(void)
{
    PcfDupGuard g; pcf_dup_init(&g, 1000);
    uint8_t a[PCF_REPLY_MAX + 1u];
    for (unsigned i = 0; i < sizeof a; i++) a[i] = (uint8_t)i;
    CHECK(!pcf_dup_check(&g, 0x18, 1, 5, 0x11, 10)); pcf_dup_store(&g, a, 3);
    CHECK(!pcf_dup_check(&g, 0x35, 2, 34, 0x22, 11)); pcf_dup_store(&g, &a[5], 11);
    CHECK(!pcf_dup_check(&g, 0x29, 3, 3, 0x33, 12)); pcf_dup_store(&g, a, PCF_REPLY_MAX);
    CHECK(!pcf_dup_check(&g, 0x26, 4, 0, 0x44, 13)); pcf_dup_store(&g, a, PCF_REPLY_MAX + 1u);   /* quá dài: không giữ, không tràn */
    CHECK_EQ(g.e[g.last].rep_len, 0);
    CHECK(pcf_dup_check(&g, 0x18, 1, 5, 0x11, 50)); CHECK_EQ(g.e[g.last].rep_len, 3); CHECK(!memcmp(g.e[g.last].rep, a, 3));
    CHECK(pcf_dup_check(&g, 0x35, 2, 34, 0x22, 51)); CHECK_EQ(g.e[g.last].rep_len, 11); CHECK_EQ(g.e[g.last].rep[0], 5);
    CHECK(pcf_dup_check(&g, 0x29, 3, 3, 0x33, 52)); CHECK_EQ(g.e[g.last].rep_len, PCF_REPLY_MAX);
    for (int i = 0; i < (int)PCF_DUP_N; i++) CHECK(!pcf_dup_check(&g, 0x35, (uint8_t)(10 + i), 34, 7, 60));   /* mục cũ bị dùng lại */
    CHECK_EQ(g.e[g.last].rep_len, 0);                          /* không trả nhầm câu trả lời của lệnh trước */
    CHECK(!pcf_dup_check(&g, 0x18, 1, 5, 0x11, 61));
}

int main(void)
{
    test_crc_table();
    test_clean_stream();
    test_false_header();
    test_len_boundary();
    test_noise();
    test_dup_guard();
    test_dup_reply();
    return test_done("test_pc_frame");
}
