/**
 * @file    pc_frame.h
 * @brief   v0.24: bộ tách khung PC -> MCU và bộ lọc khung lặp. Mã thuần C (không FreeRTOS / HAL),
 *          test trên máy tính bằng firmware/tests/test_pc_frame.c.
 *
 *  Khung:  AA 55 | LEN | CMD | SEQ | PAYLOAD[LEN] | CRC16_L CRC16_H   (CRC16-CCITT trên LEN..PAYLOAD)
 *
 *  Khác bộ tách của v0.23 (máy trạng thái từng byte):
 *   - Gặp LEN quá lớn hoặc sai CRC, v0.23 bỏ luôn mọi byte đã đọc của khung hỏng. Nếu "AA 55" giả
 *     (do nhiễu hoặc nằm trong dữ liệu) mang LEN lớn, bộ tách nuốt tới ~100 byte phía sau, kể cả
 *     các khung đúng nằm trong đó. Bản này giữ các byte trong bộ đệm và tìm lại header từ byte ngay
 *     sau "AA" hỏng, nên khung đúng phía sau không bị mất (giống bộ tách phía PC trong pc_tool.py).
 *   - Với luồng byte sạch, kết quả giống hệt v0.23 (test so sánh hai bản).
 */
#ifndef PC_FRAME_H
#define PC_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PCF_HDR0        0xAAu
#define PCF_HDR1        0x55u
#define PCF_OVERHEAD    7u                      /* AA 55 LEN CMD SEQ ... CRC_L CRC_H */
#define PCF_MAX_PAYLOAD 255u
#define PCF_BUF_SIZE    (PCF_MAX_PAYLOAD + PCF_OVERHEAD + 1u)

uint16_t pcf_crc16_ccitt(const uint8_t *d, size_t n, uint16_t crc);

/* Gọi mỗi khi tách được một khung đúng CRC. payload trỏ vào bộ đệm của parser, chỉ hợp lệ trong lúc gọi. */
typedef void (*PcfFrameCb)(void *ctx, uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len, uint16_t crc);

typedef struct {
    uint8_t  buf[PCF_BUF_SIZE];
    uint16_t n;                 /* số byte đang giữ */
    uint8_t  max_payload;       /* LEN lớn hơn mức này = header giả */
    /* bộ đếm (chỉ tăng; người dùng tự đọc) */
    uint32_t frames_ok;
    uint32_t crc_err;           /* header + LEN hợp lệ nhưng sai CRC */
    uint32_t len_err;           /* LEN > max_payload */
    uint32_t skipped;           /* số byte bị bỏ khi tìm header (rác giữa các khung) */
    uint32_t stale;             /* số lần bỏ khung dở dang vì đường truyền im lặng (pcf_idle) */
} PcfParser;

void pcf_init(PcfParser *p, uint8_t max_payload);
void pcf_reset(PcfParser *p);   /* bỏ mọi byte đang giữ (bộ đếm giữ nguyên) */
void pcf_feed(PcfParser *p, const uint8_t *data, size_t n, PcfFrameCb cb, void *ctx);
/* Gọi khi đường truyền im lặng (PCF_IDLE_MS không có byte mới) mà bộ đệm còn byte: khung dở dang
 * không thể hoàn thành nữa, nên coi header của nó là giả và tìm lại từ byte kế tiếp, cho tới khi
 * hết byte. Nhờ vậy một header giả mang LEN lớn không giữ các khung đúng phía sau chờ mãi khi PC
 * gửi ít (vd. chỉ một lệnh STOP rồi chờ trả lời). v0.23 không có cơ chế này. */
#define PCF_IDLE_MS     50u     /* > mọi khoảng hở hợp lệ giữa các byte của MỘT khung (USB, usbipd) */
void pcf_idle(PcfParser *p, PcfFrameCb cb, void *ctx);

/* ---------------- Bộ lọc khung lặp (phòng vệ thứ hai) ----------------
 * Một khung lệnh thay đổi trạng thái (cmd, seq, len, crc) trùng hệt một khung đã nhận trong
 * PCF_DUP_N khung gần nhất VÀ trong window_ms thì bị bỏ (không thực thi, không trả lời) và được đếm.
 * PC (RobotLink) tăng SEQ sau mỗi khung, nên một khung hợp lệ không thể trùng cả SEQ lẫn nội dung với
 * một khung trong 255 khung trước nó. Người gọi xoá lịch sử khi nhận PING (PC mở kết nối mới, SEQ
 * bắt đầu lại), để một chương trình chạy lại ngay không bị nhầm là khung lặp.
 *
 * v0.32: mỗi mục còn giữ câu trả lời đã gửi. PC không thấy trả lời thì gửi lại NGUYÊN khung đó (cùng SEQ): nếu lệnh chưa tới,
 * nó được thực thi như thường; nếu lệnh đã tới mà câu trả lời bị mất, MCU gửi lại câu trả lời cũ và KHÔNG thực thi lần hai.
 * Nhờ vậy gửi lại an toàn với mọi lệnh, kể cả MOVE, GRIPPER, HOME_SEQ. v0.24..v0.31 bỏ khung lặp trong im lặng. */
#define PCF_DUP_N       32u
#define PCF_REPLY_MAX   72u         /* dài nhất trong các lệnh qua bộ lọc: TRAJ_TRIM 68 byte */

typedef struct {
    uint32_t t_ms;
    uint16_t crc;
    uint8_t  cmd, seq, len, used;
    uint8_t  rep_len;               /* 0 = chưa có / quá dài để giữ */
    uint8_t  rep[PCF_REPLY_MAX];
} PcfDupEntry;

typedef struct {
    PcfDupEntry e[PCF_DUP_N];
    uint8_t     next;
    uint8_t     last;           /* mục của lần pcf_dup_check gần nhất: khung lặp trùng với nó, hoặc khung mới vừa ghi */
    uint32_t    window_ms;
    uint32_t    hits;           /* số khung bị bỏ vì lặp */
} PcfDupGuard;

void pcf_dup_init(PcfDupGuard *g, uint32_t window_ms);
void pcf_dup_clear(PcfDupGuard *g);   /* xoá lịch sử (giữ bộ đếm) */
/* true = khung lặp (nên bỏ). false = khung mới, đã được ghi vào lịch sử. */
bool pcf_dup_check(PcfDupGuard *g, uint8_t cmd, uint8_t seq, uint8_t len, uint16_t crc, uint32_t now_ms);
/* Giữ câu trả lời của khung vừa được pcf_dup_check ghi vào lịch sử. */
void pcf_dup_store(PcfDupGuard *g, const uint8_t *reply, uint8_t n);

#endif /* PC_FRAME_H */
