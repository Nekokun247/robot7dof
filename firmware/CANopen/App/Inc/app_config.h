#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

#define FW_VERSION_MAJOR        0
#define FW_VERSION_MINOR        4
#define FW_VERSION_PATCH        12
#define FW_VERSION_SUFFIX       ""

/* ============================== Số lượng ================================= */
#define NUM_STEPPERS            6       /* J1..J6, driver ZDT_X42S, ID CAN 1..6 */
#define NUM_SERVOS              2       /* servo bus ZL: ID 0 = J7, ID 1 = gripper */
#define SERVO_ID_J7             0
#define SERVO_ID_GRIPPER        1
/* ============================== Servo bus ================================ */
#define SERVO_US_MIN            500
#define SERVO_US_MAX            2500
#define SERVO_POLL_PERIOD_MS    50      /* chu kỳ đọc vị trí (#iiiPRAD!) mỗi servo */
#define SERVO_REPLY_TIMEOUT_MS  20      /* chờ phản hồi của servo */
#define SERVO_ONLINE_TIMEOUT_MS 300

/* Gripper (servo ID 1): 3 trạng thái. Đóng = TĂNG xung (1500 -> 2300). */
#define GRIPPER_OPEN_US         1500    /* mở hoàn toàn */
#define GRIPPER_CLOSE_US        2300    /* đóng hoàn toàn (khi không có vật) */
#define GRIPPER_NORMAL_US       1800    /* bình thường (vị trí khởi động) */
#define GRIPPER_MIN_US          GRIPPER_OPEN_US     /* lệnh gripper ngoài khoảng này bị từ chối */
#define GRIPPER_MAX_US          GRIPPER_CLOSE_US
#define GRIPPER_INIT_US 0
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

/* Khi khởi động, servo tự chạy về "vị trí khởi động" lưu trong servo (PCSD, 设置初始), có thể khác
 * J7_CENTER_US vài us. Bật mục này để firmware chủ động đưa J7 về đúng góc 0 (J7_CENTER_US) sau khi
 * khởi động; vòng hiệu chỉnh (trung vị 7 lần đọc) sẽ bù phần lệch còn lại.                        */
#define J7_INIT_AT_BOOT 0
#define J7_INIT_TIME_MS         1000    /* chạy chậm về 0 trong 1 s */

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
#define SERVO_ECHO_VERIFY       1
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
#define APP_WATCHDOG_ENABLE     1
#define APP_WATCHDOG_START_MS   3000    /* bật sau khi khởi động xong */
#define APP_HB_TIMEOUT_MS       1000
#define APP_LED_PERIOD_MS       500     /* nháy LED (nếu CubeMX có chân User Label = LED) */

#endif
