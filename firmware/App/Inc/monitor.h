/**
 * @file    monitor.h
 * @brief   v0.30: ĐO và GHI việc thực hiện lệnh. Module này không gửi lệnh nào và không dừng robot trong bất kỳ trường hợp nào;
 *          việc tự dừng theo các số đo này thuộc v0.31, sau khi có số liệu thật để chọn ngưỡng.
 *
 *  1. Sai số bám: mỗi quỹ đạo kết thúc bằng một báo cáo (track.h), PC đọc bằng TRAJ_REPORT (0x2E).
 *  2. Hộp đen: ghi tư thế, lệnh, tuổi số đọc, cờ kẹt... mỗi MON_REC_MS vào vòng nhớ MON_REC_LEN bản ghi (~5 s). Có sự cố thì ghi
 *     thêm MON_POST_MS rồi đóng băng, chờ PC đọc bằng REC (0x2F).
 *
 *  Phân chia task: task traj (ưu tiên 4) chỉ chép điểm vừa gửi (Mon_TrajBegin / Mon_TrajPoint). Mọi phép tính và việc ghi nằm
 *  trong PollTask (ưu tiên thấp nhất) qua Mon_Service, nên không ảnh hưởng nhịp quỹ đạo. Dữ liệu chung bảo vệ bằng vùng găng ngắn.
 */
#ifndef MONITOR_H
#define MONITOR_H

#include "app_config.h"
#include "robot.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

/* Lý do đóng băng hộp đen. Số đi qua đường truyền: chỉ THÊM ở cuối. PC: pc_tool.REC_REASON. */
typedef enum {
    REC_NONE = 0,
    /* thao tác bình thường: tự ghi tiếp khi có quỹ đạo mới */
    REC_STOP,            /* STOP khi đang chạy */
    REC_SEQ,             /* homing / về 0 huỷ quỹ đạo */
    REC_MANUAL,          /* PC yêu cầu */
    /* sự cố: giữ tới khi PC xoá */
    REC_POWER_LOST,      /* driver mất nguồn */
    REC_LINK_LOST,       /* mất liên lạc PC trong phiên trực tuyến */
    REC_STALL,           /* driver báo kẹt trong quỹ đạo */
    REC_SILENT           /* không có số đọc vị trí mới quá MOTION_POS_FRESH_MS trong quỹ đạo */
} RecReason;
#define REC_IS_FAULT(r)  ((r) >= REC_POWER_LOST)

enum { REC_ST_RUN = 0, REC_ST_POST = 1, REC_ST_FROZEN = 2 };

#define REC_NO_CMD  (-32768)     /* q_cmd khi không có quỹ đạo */
#define REC_ITEM_LEN 46u
typedef struct __attribute__((packed)) {
    uint32_t t_ms;
    uint16_t point;              /* số điểm đã phát (16 bit thấp) */
    uint8_t  state;              /* 4 bit thấp MgState, 4 bit cao TRAJ_* */
    uint8_t  cmd_age;            /* ms từ lúc gửi điểm q_cmd (chạm trần 255) */
    int16_t  q_cmd[NUM_JOINTS];  /* 0.01° */
    int16_t  q_meas[NUM_JOINTS]; /* 0.01° */
    uint8_t  age[NUM_JOINTS];    /* tuổi số đọc từng khớp (ms, chạm trần 255) */
    uint8_t  stall;              /* bit j: driver J(j+1) báo kẹt / bảo vệ kẹt */
    uint8_t  online;             /* Robot_OnlineMask */
    uint8_t  grip;               /* xung gripper / 10 us */
} RecItem;
_Static_assert(sizeof(RecItem) == REC_ITEM_LEN, "RecItem đổi bố cục: sửa pc_tool.REC_ITEM_FMT");

void Mon_TrajBegin(uint16_t dt_ms);                                /* task traj: bắt đầu phát */
void Mon_TrajPoint(TickType_t now, const int32_t q[NUM_JOINTS]);   /* task traj: vừa gửi một điểm */
void Mon_Trigger(RecReason why, uint8_t joints);                   /* mọi task; không gọi từ ngắt hay trong vùng găng */
void Mon_Service(void);                                            /* PollTask, mỗi vòng */

bool     Mon_FaultPending(void);                                   /* hộp đen đang giữ một sự cố PC chưa đọc */
uint8_t  Mon_CmdAge(void);                                         /* ms từ điểm gần nhất, 255 = không có / quá lâu */

#define MON_REPORT_LEN 95u
bool     Mon_BuildReport(uint8_t *out);                            /* TRAJ_REPORT: false = chưa có quỹ đạo nào */

#define MON_INFO_LEN   18u
void     Mon_RecInfo(uint8_t *out);
uint8_t  Mon_RecRead(uint16_t from, uint8_t max_items, uint8_t *out, uint8_t *gen);   /* số bản ghi; 0 = chưa đóng băng / hết */
void     Mon_RecClear(void);

#endif /* MONITOR_H */
