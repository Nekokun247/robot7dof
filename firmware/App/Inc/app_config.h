/**
 * @file    app_config.h
 * @brief   Cấu hình toàn hệ thống: khớp, tỉ số truyền, giới hạn, chu kỳ task.
 *          Đây là file DUY NHẤT bạn cần sửa khi thay đổi cơ khí / thông số.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

#define FW_VERSION_MAJOR        0
#define FW_VERSION_MINOR        32
#define FW_VERSION_PATCH        0       /* PING chỉ báo major.minor; patch nằm trong LINK_DIAG trang 3 */

/* ============================== Số lượng ================================= */
#define NUM_STEPPERS            6       /* J1..J6, driver ZDT_X42S, ID CAN 1..6 */
#define NUM_SERVOS              2       /* servo bus ZL: ID 0 = J7, ID 1 = gripper */
#define SERVO_ID_J7             0
#define SERVO_ID_GRIPPER        1

/* ============================== Driver ZDT =============================== */
/* S_PosTDP = Enable  ->  góc trong lệnh vị trí (FD/FB/CD/CB/FC) có đơn vị 0.01°.
 * Nếu sau này tắt S_PosTDP thì đổi thành 10 (đơn vị 0.1°). */
#define ZDT_POS_CMD_SCALE       100     /* số đơn vị lệnh / 1 độ trục motor */

/* Lệnh đọc 0x36 (X firmware): manual ghi "góc = giá trị / 10", nhưng khi S_PosTDP = Enable thì giá
 * trị đọc về CŨNG được nhân 100 (0.01°). Đã kiểm chứng trên robot (v0.11): với 10, góc đọc về
 * lớn gấp đúng 10 lần góc đặt ở cả 6 khớp. Tắt S_PosTDP thì đổi lại thành 10.                     */
#define ZDT_POS_READ_SCALE      100     /* số đơn vị đọc / 1 độ trục motor */

/* Chiều của giá trị đọc 0x36. Kiểm chứng trên robot: lệnh FD dùng chiều tuyệt đối (byte hướng
 * 00 = CW), còn vị trí đọc về theo chiều dương đặt ở menu Dir của driver. Driver đặt Dir = CCW
 * thì vị trí đọc về ngược dấu so với lệnh -> firmware tự đảo dấu KHI ĐỌC (theo bit MotDir, 1A).
 * Ép tay từng khớp nếu cần: 0 = tự động theo Dir, +1 = không đảo, -1 = luôn đảo.                  */
#define ZDT_READ_SIGN           { 0, 0, 0, 0, 0, 0 }

#define ZDT_VEL_MAX_X10         30000   /* 3000.0 RPM - giới hạn của X firmware */
#define ZDT_ACC_MAX             65535   /* RPM/s */

#define ZDT_POLL_PERIOD_MS      50      /* chu kỳ đọc vị trí + cờ của cả 6 khớp (bình thường) */
#define ZDT_POLL_PERIOD_STREAM_MS 200   /* chu kỳ khi đang stream quỹ đạo (giảm tải bus) */
#define ZDT_POLL_PERIOD_ONLINE_MS 30    /* trong phiên quỹ đạo, khi KHÔNG có lô lệnh (đang nạp / hụt điểm; v0.26.1). Lúc có
                                           lô thì vị trí do lịch sau lô đọc (ZDT_PB_*), PollTask nghỉ */
#define ZDT_POLL_FLAGS_DIV_STREAM 4     /* khi stream: cờ 0x3C chỉ đọc 1 trong 4 vòng */
#define ZDT_CFG_READ_DIV        5       /* v0.27: đọc cấu hình driver (0x42): xét 1 driver mỗi 5 vòng poll, khi rảnh */
#define ZDT_STREAM_HOLD_MS      300     /* sau điểm stream cuối cùng bao lâu thì coi là hết stream */
#define ZDT_ONLINE_TIMEOUT_MS   1000    /* quá thời gian này không có phản hồi => offline
                                           (phải lớn hơn chu kỳ poll khi stream) */
#define ZDT_BOOT_DELAY_MS       1500    /* chờ driver khởi động sau khi cấp nguồn */

/* v0.25: driver TỰ GỬI vị trí (lệnh 0x11 "periodic report", mã 0x36) mỗi ZDT_AUTO_POS_MS thay cho việc MCU hỏi
 * lần lượt từng khớp. Đã thử trên robot (21/12/2026): driver J4 gửi đúng 10 ms qua CAN, kể cả khi Response = Reached.
 *  - Khi khởi động (sau ZDT_BOOT_DELAY_MS) firmware gửi 0x11 cho cả 6 driver: bật (giá trị này) hoặc tắt (0).
 *  - Khớp nào không thấy báo cáo tự gửi trong ZDT_AUTO_STALE_MS (driver vừa khởi động lại, driver cũ không hỗ trợ...)
 *    thì MCU quay lại hỏi 0x36 như v0.24 và gửi lại 0x11 (tối đa mỗi ZDT_AUTO_RETRY_MS; sau ZDT_AUTO_RETRY_MAX lần
 *    liền không được thì giãn ra ZDT_AUTO_RETRY_SLOW_MS).
 *  - Đổi được khi đang chạy bằng lệnh CAN_CFG (0x2C) để so sánh A/B trên robot.
 *  0 = tắt (giống v0.24). Tải CAN: 6 khớp x 100 khung/s ~ 16 % bus 500 kbps.
 *  v0.26: MẶC ĐỊNH TẮT. Driver trả lời bằng đúng ID mà MCU dùng để ra lệnh cho nó, nên báo cáo tự gửi (theo đồng hồ
 *  riêng của driver) va chạm với lệnh của MCU (đo 22/12/2026: 16 lỗi bit1, khung MCU 0x400, MCU vào Error Passive;
 *  va chạm kéo dài khi robot rảnh). Vị trí khi chạy quỹ đạo nay do MCU đọc theo lịch (ZDT_PB_*). Lúc khởi động
 *  firmware vẫn gửi 0x11 với chu kỳ 0 để tắt chắc chắn (chưa rõ driver có lưu cấu hình qua tắt nguồn không).
 *  CAN_CFG vẫn bật lại được để thử nghiệm, KHÔNG dùng khi vận hành.                                               */
#define ZDT_AUTO_POS_MS         0
#define ZDT_AUTO_POS_MIN_MS     5
#define ZDT_AUTO_POS_MAX_MS     100
#define ZDT_AUTO_STALE_MS       60      /* > 5 chu kỳ báo cáo: coi như driver đã ngừng tự gửi */
#define ZDT_AUTO_RETRY_MS       1000
#define ZDT_AUTO_RETRY_MAX      5
#define ZDT_AUTO_RETRY_SLOW_MS  10000

/* v0.25: đo độ trễ của cả LÔ lệnh mỗi nhịp quỹ đạo: từ lúc task traj thức dậy tới khi khung FF (đồng bộ) cuối lô
 * đã vào FIFO phát. Lô trễ hơn mức này được đếm (LINK_DIAG trang 2). */
/* v0.25.1: 2500 (v0.25: 1500). Một lô = 6 khung FC (6 byte) + 1 khung FF (3 byte), ID mở rộng: ≈ 780 bit
 * ≈ 1.56 ms truyền ở 500 kbit/s, chưa kể bit stuffing; đo trên robot: max 1.64 ms. Ngưỡng 1.5 ms đếm gần như mọi lô
 * nên vô nghĩa; 2500 µs chỉ đếm lô bị kẹt thật (hàng đợi, phân xử, phát lại do lỗi). */
#define ZDT_BATCH_LATE_US       2500u

/* v0.26: MCU là bên khởi xướng duy nhất trên bus CAN (xem App/Inc/can_sched.h).
 * ZDT_REPLY_LOCK_MS: sau khi gửi một lệnh tới driver k, chờ tối đa chừng này để k trả lời trước khi gửi lệnh kế
 *   tới k (nhận được khung từ k thì mở khoá ngay). Lệnh broadcast khoá cả 6 driver. Thực tế chờ 3..4 ms (tick 1 ms).
 * ZDT_PB_*: đọc theo lịch ngay sau mỗi lô lệnh quỹ đạo (FF), trễ ZDT_PB_DELAY_MS để mọi phản hồi của lô đã xong;
 *   số khớp đọc vị trí mỗi nhịp = ceil(6 / floor(ZDT_PB_POS_GAP_MS / dt)) (pb_reads_per_cycle): dt 10 ms -> 3
 *   khớp/nhịp (mỗi khớp 20 ms), dt 11..100 ms -> cả 6 (mỗi khớp mỗi nhịp). Thêm 1 khớp đọc cờ 0x3C sao cho mỗi khớp có cờ mới sau ~ZDT_PB_FLAGS_MS.
 *   Tải thêm ở dt 10 ms: 3 x (lệnh đọc ~0.19 ms + trả lời ~0.27 ms) ≈ 1.4 ms / 10 ms. Trong lúc quỹ đạo chạy
 *   (có lô trong 2 nhịp + 5 ms gần nhất, pb_window_ms) PollTask không đọc gì để khỏi chen vào giữa các lô. Khi
 *   phiên quỹ đạo kết thúc, MCU đọc ngay vị trí cả 6 khớp rồi trả việc đọc cho PollTask (Zdt_PostCycleEnd). */
#define ZDT_REPLY_LOCK_MS       3u
#define ZDT_PB_DELAY_MS         3u
#define ZDT_PB_POS_GAP_MS       20u
#define ZDT_PB_FLAGS_MS         120u
/* Bảo vệ: driver trả lời bằng ĐÚNG ID mà MCU dùng để gửi lệnh tới nó, nên báo cáo tự gửi và lệnh của MCU có thể
 * va chạm cùng ID. v0.25.1: tự TẮT chế độ tự gửi khi có lỗi giao thức CAN trong ZDT_AUTO_TRIP_WINDOWS cửa sổ
 * ZDT_AUTO_TRIP_WINDOW_MS liên tiếp (xem autotrip_step trong autorep.h), giữ tắt tới khi PC bật lại bằng CAN_CFG. */
#define ZDT_AUTO_TRIP_WINDOW_MS 1000u
#define ZDT_AUTO_TRIP_WINDOWS   3u

/* ---------------- Quỹ đạo có bộ đệm trên MCU (traj.c, lệnh TRAJ_*) ---------------- */
#define TRAJ_BUF_LEN            64      /* số điểm đệm (64 x 20 ms = 1.28 s) */
#define TRAJ_DT_MIN_MS          10
#define TRAJ_DT_MAX_MS          100
#define TRAJ_VEL_GAIN_X100      110     /* CHỈ chế độ 0 (v0.14): tốc độ FB = quãng đường / dt x 1.10 */
#define TRAJ_VMIN_X10           5       /* CHỈ chế độ 0: tốc độ FB tối thiểu 0.5 RPM trục motor */

/* Chế độ phát (v0.15). 1 là mặc định, 0 và 2 để so sánh trên robot thật.
 *  0 = FB v0.14: đích = điểm kế tiếp, tốc độ = quãng đường/dt x gain -> motor tới đích sớm,
 *      vòng vị trí của driver hãm lại rồi phanh ở MỖI điểm (rung 50 Hz) và chỉ dư 10% tốc độ
 *      để đuổi theo khi bị chậm (trễ tích luỹ).
 *  1 = FB nhìn trước: đích = điểm xa nhất theo chiều chuyển động trong cửa sổ LOOKAHEAD điểm,
 *      tốc độ = tích phân chính xác (có mang phần dư) để motor tới đúng điểm kế tiếp đúng lúc dt.
 *      Motor không bao giờ "tới đích" giữa chừng -> chạy liền mạch, chỉ đổi tốc độ từng chút.
 *  2 = FD hình thang nhìn trước: như 1 nhưng có dốc tăng/giảm tốc của driver (thử nghiệm).
 *  3 = F1 + FC y như v0.13 (PC gửi STREAM_SETUP trước), chỉ khác: MCU canh nhịp thay cho Windows.
 *      Trên robot thật, 0/1/2 (dùng FB) giật và trễ hơn hẳn -> 3 là mặc định từ v0.16. */
#define TRAJ_MODE_DEFAULT       3       /* v0.16: mặc định = F1/FC như v0.13 (đã kiểm chứng mượt trên robot) */
#define TRAJ_LOOKAHEAD_DEFAULT  0       /* số điểm nhìn trước (1 = không nhìn trước); 0 = tự tính theo TRAJ_LOOK_MS */
#define TRAJ_LOOK_MS            100     /* nhìn trước 100 ms: dài hơn hằng số thời gian vòng vị trí của driver,
                                           nên driver luôn chạy đúng bằng tốc độ đặt (không "hãm gần đích").
                                           Đích luôn là một điểm CÓ THẬT trên quỹ đạo -> không bao giờ ra ngoài đường đã lập */
#define TRAJ_LOOKAHEAD_MAX      16
#define TRAJ_J7_SETTLE_MS       100     /* v0.31.1: J7 về đúng điểm cuối trong ngần này ms */
#define TRAJ_LEAD_MAX_PCT       120     /* v0.31: trần hệ số gửi đích trước (100 = đúng quãng hãm v²/2a) */
#define TRAJ_SHAPE_DEV_MAX      100     /* v0.31: điểm đã làm mượt không lệch điểm gốc quá 0.1° (0.001°) */
#define TRAJ_FB_PCT_DEFAULT     60      /* bù vòng kín theo vị trí đọc (0x36): % sai lệch được bù mỗi lần đọc (0 = tắt) */
#ifndef TRAJ_FB_SPREAD
#define TRAJ_FB_SPREAD          4       /* rải phần bù ra 4 nhịp (tránh giật) */
#endif
#define TRAJ_FB_DEADBAND_CDEG   3       /* sai lệch khớp < 0.03° thì bỏ qua */
#define TRAJ_FB_MAX_CDEG        500     /* sai lệch > 5° khớp: coi là đọc sai, không bù */
#define TRAJ_FB_MAX_AGE_MS      150     /* chỉ dùng số đọc vị trí mới hơn 150 ms */
#define TRAJ_HIST_LEN           12      /* lịch sử các đoạn đã phát (để nội suy vị trí kỳ vọng lúc đọc) */
#define TRAJ_SETTLE_X10DPS      100     /* sau điểm cuối: FB về đúng đích với >= 10°/s khớp */
#define TRAJ_FD_ACC_MULT        8       /* chế độ 2: gia tốc driver = 8 x gia tốc mặc định của khớp */
#define TRAJ_VEL_CHECK_X100     150     /* từ chối điểm nhảy xa hơn 1.5 x vmax x dt so với điểm trước */
#define TRAJ_START_TOL_CDEG     300     /* điểm đầu phải cách vị trí hiện tại <= 3° (bước) */
#define TRAJ_START_TOL_J7_CDEG  500     /*                                     <= 5° (J7) */
#define TRAJ_J7_TIME_PCT        150     /* lệnh servo J7 mỗi điểm: T = 1.5 x dt -> chuyển động liền mạch */
#define TRAJ_GRIP_TIME_MS       400     /* thời gian đóng/mở gripper khi điểm có lệnh gripper */

/* ---------------- v0.21 (giai đoạn 3): an toàn cho điều khiển trực tuyến (lệnh SAFETY_CFG 0x28) ----------------
 * Mỗi TRAJ_BEGIN đặt lại về mặc định (tắt) để quỹ đạo cũ (bộ đệm ~1.1 s) chạy y như trước; PC bật sau TRAJ_BEGIN.
 *  - Watchdog liên lạc: đang phát quỹ đạo mà quá wd_ms không nhận được khung nào từ PC -> DỪNG CÓ ĐIỀU KHIỂN
 *    (bỏ các điểm còn chờ, giữ đích = điểm vừa phát; driver giảm tốc theo gia tốc F1) — dừng loại 2 theo IEC 60204-1,
 *    độc lập với máy tính. Không phụ thuộc bộ đệm còn bao nhiêu điểm.
 *  - Giới hạn tốc độ an toàn (SLS): vlim_pct < 100 -> mỗi nhịp mỗi khớp chỉ được đi tối đa vlim% x vmax x dt;
 *    điểm nhanh hơn bị kéo chậm lại (robot tụt sau quỹ đạo, không nhảy). Dùng khi tầng SSM giảm tốc.            */
#define TRAJ_WD_MIN_MS          50      /* watchdog ngắn nhất cho phép (> 4 x chu kỳ 10 ms + dao động USB) */
#define TRAJ_WD_MAX_MS          2000
#define TRAJ_SCALE_RAMP_MAX_MS  10000   /* v0.23 TRAJ_SCALE: dốc dài nhất cho cả quãng 0 <-> 1000 ‰ */
#define TRAJ_VLIM_MIN_PCT       5

/* ============================== Servo bus ================================ */
#define SERVO_US_MIN            500
#define SERVO_US_MAX            2500
#define SERVO_POLL_PERIOD_MS    50      /* chu kỳ đọc vị trí (#iiiPRAD!) mỗi servo */
#define SERVO_REPLY_TIMEOUT_MS  20      /* chờ phản hồi của servo */
/* v0.28: kỷ luật bus 1 dây. Trước đây MCU phát khung kế tiếp ~0.15 ms sau byte cuối của servo (đo bằng mô phỏng
 * tests/test_servo_bus_sim.c), lúc servo có thể chưa kịp chuyển từ phát sang nhận, và có lúc phát đè lên câu trả lời.
 * SERVO_BUS_GAP_MS: bus phải yên ít nhất chừng này trước MỌI khung MCU phát. 3 ms cũng dài hơn xung PWM lớn nhất
 * (2.5 ms): servo ZP nhận cả PWM lẫn UART trên cùng dây (manual, chương 6), nên tránh tạo khoảng mức cao 0.5-2.5 ms. */
#define SERVO_BUS_GAP_MS        3
#define SERVO_LOST_MISSES       5       /* chừng này lần đọc liền không trả lời: coi như servo đã CHẾT */
/* v0.28.1: PRAD gửi ngay sau lệnh di chuyển thì servo vừa nhận lệnh không trả lời (robot 22/12: J7 chạy đúng từ 1486 tới
 * 1658 nhưng không trả lời câu nào suốt 3.9 s quỹ đạo; PRAD khi đó cách lệnh < 1 ms). Chờ chừng này rồi mới đọc. */
#define SERVO_READ_AFTER_MOVE_MS 20
/* v0.28.2: gripper đang chạy thì KHÔNG phát gì khác lên bus servo (không đọc vị trí, không bù J7), tới T + chừng này ms.
 * Cả 3 lần treo có log (22/12) đều xảy ra khi gripper chạy trong lúc MCU vẫn đọc hai servo mỗi ~40 ms. 0 = tắt. */
#define SERVO_GRIP_QUIET_MS     100
#define SERVO_MOVE_RESEND       2       /* servo không nhúc nhích sau lệnh: gửi lại tối đa chừng này lần */
#define SERVO_NOMOVE_US         15      /* dịch chưa tới mức này = không nhúc nhích (nhiễu PRAD ±7 us) */
#define SERVO_LOST_POLL_MS      500     /* servo đã chết: chỉ thăm dò thưa, để bus yên cho servo có dịp tự hồi phục */
#define SERVO_BUS_FAIL_N        3       /* chừng này khung liền không thấy echo của chính MCU: khởi tạo lại USART2 */
#define SERVO_REINIT_MIN_MS     500     /* giãn cách tối thiểu giữa 2 lần khởi tạo lại (gấp đôi sau mỗi lần, tối đa 8 s) */
#define SERVO_RESTORE_MAX_MS    3000    /* servo sống lại sau khi mất lâu hơn mức này: KHÔNG tự chạy về lệnh cũ */
#define TRAJ_REQUIRE_J7         1       /* 1: J7 đã chết (không trả lời khi RẢNH) thì từ chối quỹ đạo mới */
#define SERVO_ONLINE_TIMEOUT_MS 300

/* Gripper (servo ID 1): 3 trạng thái. Đóng = TĂNG xung (1500 -> 2300). */
#define GRIPPER_OPEN_US         1500    /* mở hoàn toàn */
#define GRIPPER_CLOSE_US        2300    /* đóng hoàn toàn (khi không có vật) */
#define GRIPPER_NORMAL_US       1800    /* bình thường (servo tự về đây khi được cấp nguồn; MCU không ra lệnh lúc khởi động) */
#define GRIPPER_MIN_US          GRIPPER_OPEN_US     /* lệnh gripper ngoài khoảng này bị từ chối */
#define GRIPPER_MAX_US          GRIPPER_CLOSE_US
#define GRIPPER_MOVE_MS         400     /* thời gian chuyển trạng thái của lệnh GRIPPER (0x25) mặc định */
/* Nhận biết trạng thái gripper từ vị trí đọc về (PRAD) */
#define GRIPPER_TOL_US          25      /* lệch <= 25 us so với lệnh: đã tới vị trí */
#define GRIPPER_GRASP_US        40      /* lệnh ĐÓNG mà đứng yên cách đích > 40 us: đang kẹp vật */
#define GRIPPER_SETTLE_MS       250     /* hết thời gian chạy + 250 ms mới kết luận */
/* Khi chạy quỹ đạo: đọc gripper ở "khe trống" ngay sau mỗi lệnh J7 (lệnh J7 kế tiếp còn cách
 * SERVO_STREAM_PERIOD_MS), không bao giờ chen vào lúc J7 sắp nhận lệnh */
#define GRIPPER_POLL_STREAM_MS  300     /* bình thường */
#define GRIPPER_POLL_FAST_MS    1500    /* trong 1.5 s sau lệnh gripper: đọc ở mọi khe (phát hiện kẹp nhanh) */

/* Vị trí đọc về (PRAD) của servo nhiễu khoảng ±4..7 us (±0.5..1°) ngay cả khi servo đứng yên.
 * Firmware lấy TRUNG VỊ của SERVO_FB_MEDIAN lần đọc gần nhất để báo góc (telemetry) cho ổn định. */
#define SERVO_FB_MEDIAN         5

/* Xung tương ứng góc 0 của J7.
 * v0.20: 1485 us = vị trí khởi động của servo J7 = góc 0 thật của khớp (đo trên robot). Firmware dùng
 * thẳng giá trị này, KHÔNG ghi gì vào servo (không cần PSCK). Giới hạn ±125° -> 559..2411 us.
 * Nếu sau này hiệu chỉnh gốc bằng PSCK (vị trí 0 thật đọc về 1500) thì đổi lại thành 1500.          */
#define J7_CENTER_US            1485

/* Khi được cấp nguồn, servo tự chạy về "vị trí khởi động" lưu trong servo (PCSD, 设置初始), có thể khác J7_CENTER_US vài us.
 * v0.29: MCU KHÔNG ra lệnh cho J7 lúc khởi động nữa. Bước đầu của homing đưa J7 về đúng góc 0 (J7_CENTER_US), vòng hiệu
 * chỉnh (trung vị 7 lần đọc) bù phần lệch còn lại.                                                                        */
#define HOME_J7_FIRST           1       /* 1: homing bắt đầu bằng J7 về 0°, trước các khớp bước */
#define HOME_J7_MIN_MS          1000    /* không nhanh hơn chừng này (như lúc khởi động trước v0.29) */

/* Hiệu chỉnh vòng ngoài (manual servo KHÔNG có lệnh này - do firmware tự làm):
 * sau khi servo chạy xong, đọc lại vị trí (trung vị của SERVO_TRIM_READS lần đọc để lọc nhiễu);
 * nếu lệch > TOL thì gửi lại lệnh đã cộng thêm sai lệch, tối đa MAX_ITER lần, bù không quá MAX_US. */
#define SERVO_TRIM_MASK         0x03    /* bit0 = J7 (ID 0), bit1 = gripper (ID 1). v0.19: bật cả gripper,
                                           tự bỏ qua khi gripper đang kẹp vật (xem SERVO_TRIM_BLOCK_US) */
#define SERVO_TRIM_READS        7       /* số lần đọc lấy trung vị trước mỗi lần quyết định bù */
#define SERVO_TRIM_TOL_US       3       /* sai lệch chấp nhận (deadband servo = 3 us) */
#define SERVO_TRIM_MAX_ITER     4
#define SERVO_TRIM_MAX_US       15      /* bù tối đa so với setpoint (2°; v0.13 là 40 = 5.4°, quá lớn) */
#define SERVO_TRIM_SETTLE_MS    250     /* chờ servo ổn định sau khi hết thời gian chạy */
/* Lệch lớn hơn mức này sau khi chạy xong = servo bị chặn (gripper kẹp vật, J7 vướng): KHÔNG bù,
 * để không ép servo thêm. Gripper kẹp vật lệch >= GRIPPER_GRASP_US nên tự động được bỏ qua. */
#define SERVO_TRIM_BLOCK_US     GRIPPER_GRASP_US
/* Học phần bù theo chiều chạy: servo thường dừng thiếu đích theo cùng một chiều (ma sát, vùng chết).
 * Mỗi lần bù xong, firmware nhớ phần bù cho chiều đó (trung bình trượt 1/2) và cộng sẵn vào lệnh
 * kế tiếp cùng chiều -> lần đầu đã gần đích, ít phải bù lại. Không ghi gì vào servo.          */
#define SERVO_TRIM_LEARN        1
#define SERVO_TRIM_LEARN_STEP   8       /* chỉ tính là "có chiều" khi lệnh mới cách lệnh cũ >= 8 us */

/* v0.19: kiểm tra echo. Bus servo 1 dây trả lại mọi byte MCU phát. Sau mỗi lệnh di chuyển / dừng /
 * nhả-giữ lực, firmware chờ echo và so với lệnh vừa gửi; lệnh bị nhiễu hoặc va chạm (echo sai/mất)
 * được gửi lại ngay, tối đa SERVO_TX_RETRY lần. Servo không có checksum, nên đây là cách duy nhất
 * để phát hiện lệnh hỏng (vd. "P1500" thành "P1900") trước khi servo chạy sai xa.
 * Mạch không có echo: sau SERVO_ECHO_AUTO_OFF lần không thấy echo nào, tự tắt kiểm tra.       */
/* v0.28.1: TẮT. Sơ đồ mạch 1 dây đang dùng: cổng nhận (S2) bị khoá khi TX = 0, nên MCU KHÔNG BAO GIỜ thấy echo (robot
 * 22/12: echo đúng 0 / 8). Khi còn bật, mỗi lệnh sau khởi động bị hiểu là hỏng và gửi lại 3 lần liền. Thay bằng kiểm tra
 * vị trí đọc về: lệnh mà servo không nhúc nhích thì gửi lại (SERVO_MOVE_RESEND). */
#define SERVO_ECHO_VERIFY       0
#define SERVO_ECHO_WAIT_MS      3       /* chờ thêm sau thời gian phát khung */
#define SERVO_TX_RETRY          2
#define SERVO_ECHO_AUTO_OFF     8

/* v0.20: theo dõi servo bị "treo".
 *  - Trong quỹ đạo, J7 cũng được đọc ở khe trống sau lệnh J7 (như gripper), mỗi SERVO_J7_SLOT_POLL_MS.
 *    Vị trí đọc lệch khỏi vị trí lệnh (nội suy) quá SERVO_FOLLOW_ERR_US ở 2 lần đọc liền -> ghi sự kiện.
 *  - Không trả lời SERVO_OFFLINE_MISSES lần đọc liền -> ghi "mất liên lạc"; trả lời lại -> ghi thời gian mất.
 *  - Servo trả lời lại sau khi mất liên lạc mà đứng xa vị trí lệnh (vd. servo tự reset vì sụt áp và
 *    chạy về vị trí khởi động) -> tự gửi lại lệnh cuối (SERVO_RESTORE_MS) và ghi sự kiện.
 *  Nhật ký 32 sự kiện gần nhất: pc_tool.py COMx servo-log                                           */
#define SERVO_J7_SLOT_POLL_MS   400
#define SERVO_FOLLOW_ERR_US     80      /* ~11° với J7 */
#define SERVO_OFFLINE_MISSES    2
#define SERVO_RESTORE_MS        600
#define SERVO_LOG_LEN           32

/* Khi chạy quỹ đạo, servo nhận điểm qua "hộp thư" (chỉ giữ điểm MỚI NHẤT, gửi ngay, không xếp hàng,
 * không hiệu chỉnh). Hết điểm quá SERVO_STREAM_HOLD_MS thì coi là dừng -> hiệu chỉnh 1 lần ở đích. */
#define SERVO_STREAM_HOLD_MS    200     /* v0.19: thực tế dùng max(giá trị này, 2 x PERIOD + 50) */
#define SERVO_POLL_PERIOD_STREAM_MS 200 /* (không còn dùng từ v0.17: khi đang nhận điểm quỹ đạo KHÔNG đọc vị trí) */
/* v0.17: trong quỹ đạo, J7 nhận lệnh mỗi SERVO_STREAM_PERIOD_MS với đích = điểm quỹ đạo ở trước đúng bằng
 * khoảng đó và T = khoảng đó -> servo tự nội suy, tới đích đúng lúc. Mỗi lệnh dịch đủ xa (vượt deadband
 * 3 us của servo) nên không còn khựng ở góc nhỏ; bus servo thưa hơn 5 lần. */
/* v0.19: J7 "bám đuổi": mỗi SERVO_STREAM_PERIOD_MS gửi đích = điểm quỹ đạo ở trước SERVO_STREAM_LEAD_MS,
 * thời gian T = SERVO_STREAM_T_MS (0 = bằng LEAD). Vì LEAD > PERIOD, lệnh mới luôn tới khi servo còn đang
 * chạy giữa đoạn (chưa giảm tốc về đích) -> chuyển động liền, không khựng theo nhịp lệnh. Đích ở xa
 * (= vận tốc x LEAD) nên mỗi lệnh luôn vượt vùng chết 3 us dù PERIOD ngắn.
 * T < LEAD: J7 đi sớm hơn quỹ đạo (bù độ trễ riêng của servo); T > LEAD: đi muộn hơn.
 * Ba giá trị này đổi được khi đang chạy bằng lệnh SERVO_CFG (pc_tool.py COMx servo-cfg ...). */
#define SERVO_STREAM_PERIOD_MS  100
#define SERVO_STREAM_LEAD_MS    200
#define SERVO_STREAM_T_MS       0
#define SERVO_TRIM_STEP_MS      80      /* thời gian T của lệnh bù */

/* ============================== Máy tính ================================= */
/* v0.24: baud USART1 (PC <-> MCU qua WCH-LinkE). Đây là giá trị DUY NHẤT firmware dùng: nếu file sinh
 * bởi CubeMX (usart.c / .ioc) khác, PcLink_Init tự cấu hình lại USART1 theo giá trị này.
 * 460800: mỗi bit dài gấp đôi 921600 -> ít nhạy với sườn xung xấu / nhiễu, bộ chuyển USB-UART đỡ tải.
 * Băng thông cần ở 100 Hz ~15 kB/s mỗi chiều, 460800 cho ~46 kB/s. Phía PC: pc_tool.DEFAULT_BAUD.     */
#define PC_UART_BAUD            460800u

/* v0.32: khung PC gửi lại (trùng hệt) không được thực thi lần hai, MCU gửi lại câu trả lời cũ (pc_frame.h). PC phải gửi lại
 * trong PC_DUP_WINDOW_MS và trước khi gửi thêm 32 khung khác (pc_tool.RobotLink: RETRY_WINDOW_S, RETRY_FRAMES).
 * v0.24: bỏ khung lệnh thay đổi trạng thái trùng hệt (cmd, seq, nội dung) một khung đã nhận trong 32 khung
 * và PC_DUP_WINDOW_MS gần nhất (phòng vệ thứ hai cho lỗi phát lại bộ đệm UART; xem pc_frame.h).
 * Lệnh đọc, PING, STOP không bao giờ bị lọc. PING xoá lịch sử (PC mở kết nối mới). 0 = tắt.          */
#define PC_DUP_GUARD            1
#define PC_DUP_WINDOW_MS        1000u

#define PC_TELEMETRY_DEFAULT_MS 50      /* 0 = tắt gửi telemetry định kỳ */
#define PC_WATCHDOG_MS          0       /* >0: mất liên lạc PC quá thời gian này -> dừng tất cả */

/* v0.30: đo và ghi việc thực hiện lệnh (monitor.h). Không giá trị nào ở đây làm robot dừng.
 * Hộp đen: MON_REC_LEN bản ghi 46 byte = 11.8 KB RAM, 256 x 20 ms = 5.1 s. */
#define MON_REC_MS              20
#define MON_REC_LEN             256u
#define MON_POST_MS             1000    /* ghi thêm chừng này sau sự cố rồi mới đóng băng */
#define MON_TAIL_MS             300     /* phát hết điểm rồi còn theo dõi chừng này (robot đi nốt phần trễ) */

/* ---------------- Chạy lâu dài ổn định ----------------
 * IWDG (watchdog độc lập, ~2 s): defaultTask chỉ "cho ăn" khi MỌI task được theo dõi (servo, poll,
 * tlm, home, traj) còn chạy trong APP_HB_TIMEOUT_MS gần nhất. Task nào bị treo -> chip tự reset,
 * nguyên nhân + task bị treo xem bằng lệnh GET_DIAG. Watchdog tự đứng khi dừng chương trình để debug. */
#define APP_WATCHDOG_ENABLE     1
#define APP_WATCHDOG_START_MS   3000    /* bật sau khi khởi động xong */
#define APP_HB_TIMEOUT_MS       1000

/* ============================== Công tắc Start + homing + park ============ */
/* Công tắc tự giữ NO, tiếp điểm khô, nối giữa chân START_BTN và GND.
 * BẬT liên tục START_HOLD_MS -> chờ HOME_START_DELAY_MS -> homing lần lượt theo HOME_ORDER
 *   (mỗi khớp: về home, chờ HOME_SETTLE_MS, chạy bù lệch, chờ HOME_ZERO_DELAY_MS, đặt lại vị trí 0).
 * TẮT liên tục START_RELEASE_MS -> các khớp lần lượt về góc 0 (park).          */
#define START_HOLD_MS           1000    /* công tắc phải đóng bao lâu mới tính là BẬT */
#define START_RELEASE_MS        500     /* công tắc phải mở bao lâu mới tính là TẮT */
#define HOME_ORDER              { 3, 5, 1, 0, 2, 4 }   /* thứ tự homing: J4, J6, J2 (trục ngang) rồi J1, J3, J5 */
#define PARK_SPEED_PCT          30      /* tốc độ về 0: % của vmax / acc trong bảng khớp */
#define PARK_ORDER              { 0, 1, 2, 3, 4, 5 }   /* thứ tự về 0: J1..J6 (chỉ số 0..5) */
#define PARK_J7                 1       /* 1: sau J6, đưa J7 về 0°. Gripper không bị điều khiển */
/* v0.29: chỉ mở quỹ đạo khi vị trí của cả 6 khớp được đọc trong chừng này gần nhất. ZDT_ONLINE_TIMEOUT_MS (1 s) quá dài cho
 * việc này: driver vừa mất điện vẫn được coi là "còn đó" suốt 1 s. Lúc rảnh mỗi khớp được đọc mỗi 50 ms, stream kiểu cũ 200 ms. */
#define MOTION_POS_FRESH_MS     500u
/* v0.29: khớp CHƯA homing vẫn chạy được bằng MOVE_JOINTS / MOVE_SYNC (để đưa tay ra khỏi chỗ vướng trước khi homing),
 * nhưng chỉ ở chừng này % của vmax và gia tốc trong bảng khớp: J1/J2 6 °/s = tốc độ mặc định của homing_tool. */
#define UNHOMED_JOG_PCT         15
#define PARK_TOL_CDEG           10      /* khớp lệch <= 0.10° coi như đã ở 0 */
#define HOME_START_DELAY_MS     2000    /* chờ thêm trước khi chạy (người vận hành lùi ra) */
#define HOME_OFFSET_RPM_X10     10      /* tốc độ khi chạy bù lệch sau homing: 1.0 RPM (đơn vị 0.1 RPM) */
#define HOME_OFFSET_RPM_AT_JOINT 1      /* 1: 1 RPM ở KHỚP -> trục motor = 1 RPM x tỉ số truyền
                                              (J1-J3: 50 RPM, J4: 30 RPM, J5-J6: 15 RPM)
                                           0: 1 RPM ở TRỤC MOTOR (rất chậm, khớp gần như đứng yên) */
#define HOME_ZERO_ACK_MS        500     /* chờ driver xác nhận lệnh đặt 0 (0A) */
#define HOME_SETTLE_MS          3000    /* sau khi driver báo home xong, chờ thêm trước khi chạy bù lệch */
#define HOME_ZERO_DELAY_MS      2000    /* sau khi bù lệch xong (FD 9F), chờ thêm trước khi đặt 0 (0A) */

/* ============================== Task phụ ================================= */
#define APP_LED_PERIOD_MS       500     /* nháy LED (nếu CubeMX có chân User Label = LED) */

/* ============================== Bảng khớp ================================ */
typedef struct {
    uint8_t  addr;              /* ID CAN của driver */
    uint16_t gear;              /* tỉ số truyền: góc motor = góc khớp * gear */
    int8_t   dir;               /* +1 / -1: đảo chiều khớp. Firmware tự nhân thêm -1 nếu driver đặt Dir = CCW (đọc lệnh 1A) */
    int32_t  min_cdeg;          /* giới hạn khớp, đơn vị 0.01° */
    int32_t  max_cdeg;
    uint16_t vmax_x10dps;       /* vận tốc khớp tối đa, đơn vị 0.1 °/s */
    uint16_t acc_default_dps2;  /* gia tốc khớp mặc định, °/s^2 */
    uint16_t imax_ma;           /* dòng tối đa cho lệnh F1 (fast mode), mA */
    int32_t  zero_offset_cdeg;  /* góc khớp tại vị trí motor = 0 (sau khi set zero) */
    uint8_t  home_mode;         /* chế độ lệnh 9A: 0 gần nhất, 1 theo hướng, 2 va chạm, 3 công tắc, 4 về gốc */
    int32_t  home_offset_motor_cdeg; /* bù lệch sau home, góc TRỤC MOTOR (trước hộp số), 0.01°;
                                        dấu theo lệnh driver: + = CW (byte hướng 00), - = CCW (01) */
    uint16_t home_timeout_s;    /* thời gian chờ tối đa cho 1 khớp về home */
} JointCfg;

typedef struct {
    uint8_t  id;
    int8_t   dir;
    uint16_t center_us;         /* xung tương ứng góc khớp = 0 */
    int32_t  min_cdeg;
    int32_t  max_cdeg;
    uint16_t vmax_x10dps;       /* vận tốc mặc định/tối đa, đơn vị 0.1 °/s */
} ServoJointCfg;

extern const JointCfg      g_joint_cfg[NUM_STEPPERS];
extern const ServoJointCfg g_j7_cfg;

#endif /* APP_CONFIG_H */
