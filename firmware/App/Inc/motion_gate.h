/**
 * @file    motion_gate.h
 * @brief   v0.29: MỘT bảng luật duy nhất cho mọi lệnh gây chuyển động. Thuần C (không HAL, không FreeRTOS), không giữ
 *          trạng thái: vào là ảnh chụp trạng thái robot, ra là "được / không được, vì sao, khớp nào".
 *
 *  Trước v0.29 mỗi đường lệnh tự kiểm một phần (robot.c hỏi "đang homing không", traj.c hỏi "driver online không", chỉ
 *  bridge trên PC hỏi "đã homing chưa", homing không hỏi gì), nên có lỗ: homing nhận khi quỹ đạo đang chạy, MCU nhận quỹ
 *  đạo khi chưa homing. Giờ robot.c / traj.c / home_seq.c đều hỏi mg_check() trong khi giữ mutex của lớp robot, nên quyết
 *  định và việc thực hiện không bị xen giữa.
 *
 *  Số trong enum đi qua đường truyền (MOTION_STATUS, telemetry): chỉ THÊM ở cuối, không đổi nghĩa. PC: pc_tool.MOTION_*.
 */
#ifndef MOTION_GATE_H
#define MOTION_GATE_H

#include <stdbool.h>
#include <stdint.h>

#define MG_STEPPERS   0x3Fu          /* bit0..5 = J1..J6 */
#define MG_J7         0x40u

typedef enum {
    MG_A_NONE = 0,
    MG_A_TRAJ,           /* STREAM_SETUP, TRAJ_BEGIN */
    MG_A_MOVE,           /* MOVE_JOINTS, MOVE_SYNC */
    MG_A_SEQ_HOME,       /* chuỗi homing */
    MG_A_SEQ_PARK,       /* chuỗi về 0 */
    MG_A_HOME_ONE,       /* HOME 0x13: 9A cho từng driver (homing_tool) */
    MG_A_SET_ZERO,
    MG_A_ENABLE,
    MG_A_RAW,            /* ZDT_RAW mang lệnh gây chuyển động / đổi toạ độ */
    MG_A_SERVO_J7        /* SERVO_MOVE cho J7 */
} MgAct;

typedef enum {
    MG_R_NONE = 0,
    MG_R_SEQ,            /* chuỗi homing / về 0 đang giữ quyền chuyển động */
    MG_R_TRAJ,           /* quỹ đạo đang giữ quyền chuyển động */
    MG_R_OFFLINE,        /* driver không trả lời, chưa đọc được vị trí, hoặc vừa có lại liên lạc chưa kiểm xong */
    MG_R_DIR,            /* chưa đọc được chiều driver (1A) */
    MG_R_NOT_HOMED,
    MG_R_J7,             /* servo J7 không trả lời */
    MG_R_POWER_LOST,     /* chỉ dùng làm lý do DỪNG: driver mất nguồn, gốc toạ độ không còn đúng */
    MG_R_STOPPING,       /* v0.34: đang hãm sau STOP (tối đa ~0.6 s), tự hết */
    MG_R_ESTOP           /* v0.35: nút START / E-STOP đang nhả */
} MgReason;

typedef enum {
    MG_S_UNKNOWN = 0,    /* firmware cũ gửi 0 ở byte này */
    MG_S_NO_DRIVER,      /* chưa đủ 6 driver trả lời */
    MG_S_UNHOMED,
    MG_S_HOMING,
    MG_S_PARKING,
    MG_S_READY,
    MG_S_RUN             /* đang có phiên quỹ đạo */
} MgState;

typedef struct {
    bool    seq;         /* chuỗi homing / park đang chạy hoặc đã được yêu cầu */
    bool    parking;
    bool    traj;        /* phiên quỹ đạo đang mở */
    bool    estop;       /* v0.35: nút E-STOP đang nhả */
    bool    unarmed;     /* v0.35.1: từ lúc cấp nguồn chưa nhấn nút lần nào */
    bool    stopping;    /* v0.34: đang hãm sau STOP */
    bool    j7_ok;
    uint8_t online;      /* bit j: driver trả lời, vị trí còn mới, toạ độ đã kiểm sau lần mất liên lạc gần nhất */
    uint8_t dir_known;
    uint8_t homed;
} MgIn;

typedef struct {
    uint8_t reason;      /* MgReason; MG_R_NONE = được phép */
    uint8_t joints;      /* khớp gây ra từ chối (bit0..6 = J1..J7), 0 = không gắn với khớp nào */
    bool    slow;        /* được phép nhưng chỉ ở tốc độ jog chậm (có khớp chưa homing) */
} MgOut;

static inline MgOut mg_no(uint8_t reason, uint8_t joints)
{
    MgOut o = { reason, joints, false };
    return o;
}

/* mask: các khớp mà lệnh tác động (bit0..6). Thứ tự kiểm = thứ tự người dùng phải xử lý. */
static inline MgOut mg_check(const MgIn *in, MgAct act, uint8_t mask)
{
    const MgOut ok = { MG_R_NONE, 0, false };
    /* v0.35: E-STOP đứng trên mọi luật. Chỉ bật / nhả lực motor là còn được (cần để gỡ người hoặc vật bị kẹp) */
    if (in->estop && act != MG_A_NONE && act != MG_A_ENABLE) return mg_no(MG_R_ESTOP, 0);
    /* v0.35.1: chưa nhấn START lần nào: được jog (chậm, vì chưa homing) để đưa tay về tư thế chờ, chưa được homing / chạy quỹ đạo */
    if (in->unarmed && (act == MG_A_SEQ_HOME || act == MG_A_SEQ_PARK)) return mg_no(MG_R_ESTOP, 0);
    if (in->seq) return mg_no(MG_R_SEQ, 0);                     /* chuỗi đang chạy: không ai khác được ra lệnh */

    /* v0.34: đang hãm: không nhận chuyển động mới. Homing / về 0 thì được (tự dừng hẳn mọi motor trước), nhả lực cũng được. */
    if (in->stopping && act != MG_A_NONE && act != MG_A_SEQ_HOME && act != MG_A_SEQ_PARK && act != MG_A_ENABLE) return mg_no(MG_R_STOPPING, 0);

    uint8_t m = mask & MG_STEPPERS, bad;
    switch (act) {
    case MG_A_TRAJ:
        if ((bad = MG_STEPPERS & (uint8_t)~in->online) != 0)    return mg_no(MG_R_OFFLINE, bad);
        if ((bad = MG_STEPPERS & (uint8_t)~in->dir_known) != 0) return mg_no(MG_R_DIR, bad);
        if ((bad = MG_STEPPERS & (uint8_t)~in->homed) != 0)     return mg_no(MG_R_NOT_HOMED, bad);
        if (!in->j7_ok)                                         return mg_no(MG_R_J7, MG_J7);
        if (in->unarmed)                                        return mg_no(MG_R_ESTOP, 0);
        return ok;
    case MG_A_MOVE: {
        if ((bad = m & (uint8_t)~in->dir_known) != 0) return mg_no(MG_R_DIR, bad);
        MgOut o = ok;
        o.slow = (m & (uint8_t)~(in->homed & in->online)) != 0;
        return o;
    }
    case MG_A_SEQ_HOME:                                         /* quỹ đạo đang chạy: người gọi huỷ + dừng nó trước */
    case MG_A_HOME_ONE:
    case MG_A_ENABLE:
        return ok;
    case MG_A_SEQ_PARK:
        if ((bad = MG_STEPPERS & (uint8_t)~in->homed) != 0) return mg_no(MG_R_NOT_HOMED, bad);
        return ok;
    case MG_A_SET_ZERO:
    case MG_A_RAW:
    case MG_A_SERVO_J7:
        return in->traj ? mg_no(MG_R_TRAJ, 0) : ok;
    case MG_A_NONE:
    default:
        return ok;
    }
}

static inline MgState mg_state(const MgIn *in)
{
    if (in->seq)  return in->parking ? MG_S_PARKING : MG_S_HOMING;
    if (in->traj) return MG_S_RUN;
    if ((in->online & MG_STEPPERS) != MG_STEPPERS) return MG_S_NO_DRIVER;
    if ((in->homed & MG_STEPPERS) != MG_STEPPERS)  return MG_S_UNHOMED;
    return MG_S_READY;
}

/* Lệnh thô tới driver ZDT (mã lệnh, manual chương 5) */
#define MG_RAW_MOTION  0x01u         /* làm motor chạy */
#define MG_RAW_COORD   0x02u         /* đổi gốc / chiều / đơn vị toạ độ: phải homing lại */
static inline uint8_t mg_raw_class(uint8_t code)
{
    switch (code) {
    case 0x9A:                                                  /* home: chạy và đặt lại gốc */
    case 0x06:                                                  /* v0.32: cân chỉnh encoder: motor tự quay */
        return MG_RAW_MOTION | MG_RAW_COORD;
    case 0xFD: case 0xFB: case 0xFC: case 0xCD: case 0xCB: case 0xF1: case 0xF5: case 0xF6: case 0xFF: case 0xAA:
    case 0xC5: case 0xC6:                                       /* v0.32: mô-men / tốc độ có giới hạn */
        return MG_RAW_MOTION;
    case 0x0A:                                                  /* đặt vị trí hiện tại = 0 */
    case 0x0F:                                                  /* khôi phục mặc định */
    case 0x08:                                                  /* v0.32: khởi động lại driver: mất toạ độ */
    case 0xD4: case 0xD5: case 0x4F: case 0x48:                 /* chiều dương, loại firmware, độ phân giải góc, cấu hình */
        return MG_RAW_COORD;
    default:                                                    /* đọc; FE / 9C (dừng); F3; 0E; ... : luôn cho qua */
        return 0;
    }
}

#endif /* MOTION_GATE_H */
