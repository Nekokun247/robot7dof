/**
 * @file    pc_link.h
 * @brief   Giao thức nhị phân giữa máy tính và MCU qua USART1.
 *
 *  Khung:  AA 55 | LEN | CMD | SEQ | PAYLOAD[LEN] | CRC16_L CRC16_H
 *          CRC16-CCITT (poly 0x1021, init 0xFFFF) tính trên LEN..PAYLOAD.
 *          Mọi số nhiều byte trong PAYLOAD là little-endian.
 *  Trả lời: CMD | 0x80, cùng SEQ, PAYLOAD[0] = mã trạng thái (RbStatus).
 */
#ifndef PC_LINK_H
#define PC_LINK_H

#include "main.h"
#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

#define PC_MAX_PAYLOAD      96

/* Lệnh PC -> MCU */
#define PC_CMD_PING             0x01
#define PC_CMD_GET_STATE        0x02
#define PC_CMD_SET_TELEMETRY    0x03
#define PC_CMD_ENABLE           0x10
#define PC_CMD_MOVE_JOINTS      0x11
#define PC_CMD_STOP             0x12
#define PC_CMD_HOME             0x13
#define PC_CMD_SET_ZERO         0x14
#define PC_CMD_CLEAR_PROTECT    0x15
#define PC_CMD_STREAM_SETUP     0x16
#define PC_CMD_STREAM_POINT     0x17
#define PC_CMD_SERVO_MOVE       0x18
#define PC_CMD_SERVO_TORQUE     0x19
#define PC_CMD_ZDT_RAW          0x20
#define PC_CMD_SERVO_RAW        0x21
#define PC_CMD_SET_FORWARD      0x22
#define PC_CMD_HOME_SEQ         0x23    /* u8 action: 1 = homing, 2 = về 0 (park), 0 = huỷ */
#define PC_CMD_GRIPPER          0x25    /* u8 state (0 mở, 1 đóng, 2 bình thường) [, u16 time_ms] */
#define PC_CMD_SERVO_CFG        0x26    /* v0.19: [u16 period_ms, u16 lead_ms, u16 t_ms, u8 trim_mask, u8 trim_tol_us,
                                           u8 trim_max_us, u8 flags] (10 B, hoặc 0 B = chỉ đọc)
                                           -> báo cáo SERVO_REPORT_LEN byte (zl_servo.h). Không lưu flash. */
#define PC_CMD_SERVO_LOG        0x27    /* v0.20: [u8 from [, u8 clear]] -> nhật ký sự kiện servo (zl_servo.h) */
#define PC_CMD_SAFETY_CFG       0x28    /* v0.21: [u16 wd_ms, u8 vlim_pct, u8 flags] (4 B, hoặc 0 B = chỉ đọc)
                                           -> [u16 wd_ms, u8 vlim_pct, u8 flags, u32 số lần dừng, u8 lý do cuối,
                                               u32 số nhịp bị SLS kéo chậm]. Chỉ khi quỹ đạo TRAJ đang chạy.
                                           flags bit0 = ONLINE (đọc vị trí 30 ms). Lý do: 1 = mất liên lạc PC */
#define PC_CMD_TRAJ_TRIM        0x29    /* v0.22: [u16 keep, u8 flags] cắt bộ đệm quỹ đạo, chỉ giữ keep điểm kế tiếp
                                           (bỏ phần còn lại, PC gửi tiếp từ next_index mới - phiên KHÔNG bị huỷ).
                                           flags bit0 = END: coi như TRAJ_END sau các điểm giữ lại (dừng êm dọc
                                           đường). -> [u8 state, u32 next_index, u32 played, u16 số điểm giữ,
                                           7 x i32 điểm cuối giữ lại, 7 x i32 điểm trước đó] (0.01°) */
#define PC_CMD_TRAJ_SCALE       0x2A    /* v0.23: [u16 permille, u16 ramp_ms] (4 B, hoặc 0 B = chỉ đọc) hệ số thời gian phát
                                           lại quỹ đạo đang đệm: 1000 = bình thường, 0 = dừng TRÊN đường (bộ đệm giữ
                                           nguyên, gửi lại 1000 để chạy tiếp); r tiến về đích theo dốc ramp_ms cho cả
                                           quãng 0 <-> 1000 (0 = tức thì). -> [u8 state, u16 r hiện tại ‰, u16 đích ‰,
                                           u32 played, u8 fill]. Chỉ khi quỹ đạo TRAJ đang chạy; BEGIN đặt lại 1000. */
#define PC_CMD_LINK_DIAG        0x2B    /* v0.24: [u8 page [, u8 clear]] -> chẩn đoán đường truyền (page 0) / nhịp quỹ đạo +
                                           tuổi số đọc vị trí (page 1) / v0.25: bus CAN, lô lệnh, driver tự gửi (page 2) /
                                           v0.25.1: nhật ký lỗi giao thức CAN (page 3).
                                           v0.26: lập lịch bus CAN (page 4). v0.27: Response của driver, kiểm chứng nhận biết hoàn thành (page 5). v0.28: bus servo (page 6).
                                           v0.32: câu trả lời gửi lại, độ trễ STOP (page 7).
                                           clear = 1: xoá bộ đếm của trang SAU khi đọc.
                                           Bố cục: xem build_link_diag trong pc_link.c và pc_tool.parse_link_diag */
#define PC_CMD_CAN_CFG          0x2C    /* v0.25: [] đọc / [u8 auto_ms] đặt chu kỳ driver tự gửi vị trí (v0.26: mặc định 0, chỉ để thử nghiệm): 0 = tắt (MCU hỏi
                                           0x36 như v0.24), 5..100 ms. Không lưu khi tắt nguồn; từ chối khi quỹ đạo
                                           đang chạy. -> [u8 auto_ms, u8 alive_mask (bit j = khớp J(j+1) đang tự gửi)].
                                           Firmware tự đặt 0 nếu có lỗi CAN kéo dài (ZDT_AUTO_TRIP_*). */
#define PC_CMD_MOTION_STATUS    0x2D    /* v0.29: [] -> trạng thái chuyển động, vì sao quỹ đạo chưa chạy được, lần từ chối và
                                           lần firmware tự dừng gần nhất. Bố cục: Motion_BuildStatus (motion.c) */
#define PC_CMD_TRAJ_REPORT      0x2E    /* v0.30: [] -> báo cáo sai số bám của quỹ đạo gần nhất đã kết thúc (Mon_BuildReport, monitor.c).
                                           Có sau khi phát hết ~MON_TAIL_MS; ERR_PARAM = chưa có quỹ đạo nào */
#define PC_CMD_REC              0x2F    /* v0.30: hộp đen. [u8 0] thông tin (Mon_RecInfo) | [u8 1, u16 from] đọc -> [u16 from, u8 lần đóng
                                           băng, n x RecItem] (n = 0: chưa đóng băng hoặc hết) | [u8 2] xoá, ghi tiếp | [u8 3]
                                           đóng băng ngay để xem */
#define PC_CMD_MOVE_SYNC        0x24    /* mask, 7 x i32 pos, u8 speed_pct, u16 min_time_ms -> trả u32 T_ms */
#define PC_CMD_BOOTLOADER       0x30    /* "BOOT" (4 byte) -> trả OK, dừng motor, nhảy vào bootloader ROM
                                           (nạp lại firmware qua USART1 bằng tools/flash_uart.py) */

/* Gói MCU -> PC chủ động gửi (0xC0..; trả lời lệnh nằm trong 0x81..0xBF) */
#define PC_CMD_GET_DIAG         0x31    /* -> thời gian chạy, nguyên nhân reset, bộ đếm lỗi, stack từng task */
#define PC_CMD_GET_TASKS        0x32    /* -> tên các task (ASCII, cách nhau bởi dấu phẩy), cùng thứ tự GET_DIAG */
#define PC_CMD_TRAJ_BEGIN       0x34    /* u16 dt_ms, u8 prefill, u16 vel_gain_x100 -> u8 dung lượng, u8 số điểm/khung */
#define PC_CMD_TRAJ_POINTS      0x35    /* u32 index điểm đầu, n x (7 x i32 cdeg, u16 gripper_us) (n = 1..3) */
#define PC_CMD_TRAJ_END         0x36    /* không còn điểm: phát hết rồi dừng */
#define PC_CMD_TRAJ_STATUS      0x37    /* -> trạng thái đầy đủ */

/* Mã trả lời = CMD | 0x80 phải nằm trong 0x80..0xBF (0xC0.. là sự kiện): mọi lệnh phải < 0x40.
 * (v0.14 đầu tiên dùng 0x40..0x43 -> trả lời 0xC0..0xC3 trùng mã sự kiện, PC không nhận được.) */
_Static_assert(PC_CMD_TRAJ_STATUS < 0x40 && PC_CMD_GET_TASKS < 0x40 && PC_CMD_GRIPPER < 0x40 &&
               PC_CMD_SERVO_CFG < 0x40 && PC_CMD_SERVO_LOG < 0x40 && PC_CMD_SAFETY_CFG < 0x40 && PC_CMD_TRAJ_TRIM < 0x40 && PC_CMD_TRAJ_SCALE < 0x40 &&
               PC_CMD_LINK_DIAG < 0x40 && PC_CMD_CAN_CFG < 0x40 && PC_CMD_MOTION_STATUS < 0x40 && PC_CMD_TRAJ_REPORT < 0x40 && PC_CMD_REC < 0x40,
               "ma lenh PC phai < 0x40");

#define PC_EVT_TELEMETRY        0xC0
#define PC_EVT_ZDT_RESP         0xC1
#define PC_EVT_SERVO_RESP       0xC2
#define PC_EVT_ZDT_STATUS       0xC3    /* addr, code, status (9F/E2/EE/9E). 9F: driver báo, hoặc MCU tự nhận biết (v0.27) */
#define PC_EVT_HOME_SEQ         0xC4    /* state, joint (1..6), error (xem home_seq.h) */

void     PcLink_Init(void);
bool     PcLink_Post(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len);
/* v0.24: gửi telemetry với SEQ là bộ đếm tăng dần (0..255): PC đếm được gói telemetry bị mất.
 * (Trước v0.24 SEQ của telemetry luôn = 0; PC cũ bỏ qua SEQ của gói sự kiện nên vẫn tương thích.) */
bool     PcLink_PostTelemetry(const uint8_t *payload, uint8_t len);
uint16_t PcLink_TelemetryPeriod(void);
TickType_t PcLink_LastRxTick(void);
uint32_t PcLink_CrcErrors(void);
uint32_t PcLink_FramesOk(void);

/* Gọi từ callback HAL */
void     PcLink_UartRxEvent(uint16_t pos);
void     PcLink_UartTxCplt(void);
void     PcLink_UartError(void);
UART_HandleTypeDef *PcLink_Huart(void);

#endif
