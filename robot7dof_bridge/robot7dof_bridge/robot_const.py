"""SINH TỰ ĐỘNG bởi firmware/tools/gen_config.py từ robot.c, app_config.h, pc_link.h. KHÔNG sửa tay:
sửa trong firmware rồi chạy lại  python3 firmware/tools/gen_config.py"""
FW_VERSION = "0.34.0"  # phiên bản firmware của mã nguồn này
GEAR = [50, 50, 50, 30, 15, 15]  # J1..J6: tỉ số truyền
DIR = [1, 1, 1, 1, 1, 1]  # J1..J6: chiều khớp so với chiều dương của motor
QMIN_DEG = [-90, -20, -40, -120, -120, -180, -125]  # J1..J7: giới hạn khớp (°)
QMAX_DEG = [90, 115, 120, 65, 120, 65, 125]
VMAX_DPS = [40, 40, 50, 60, 90, 90, 90]  # J1..J7: tốc độ khớp tối đa (°/s)
ACC_DPS2 = [60, 60, 90, 120, 180, 180]  # J1..J6: gia tốc khớp mặc định (°/s²)
HOME_MODE = [3, 3, 3, 3, 3, 3]  # J1..J6: chế độ lệnh 9A
HOME_OFFSET_MOTOR_CDEG = [-15000, 33000, 28000, -23850, 8925, -8775]  # J1..J6: bù lệch sau home, 0.01° trục motor
HOME_ORDER = [3, 5, 1, 0, 2, 4]  # thứ tự homing, chỉ số 0..5
J7_CENTER_US = 1485  # xung ứng với góc 0 của J7
GRIP_OPEN_US = 1500  # mở hoàn toàn
GRIP_CLOSE_US = 2300  # đóng hoàn toàn
GRIP_NORMAL_US = 1800  # bình thường
GRIP_MIN_US = 1500  # lệnh gripper ngoài MIN..MAX bị firmware từ chối
GRIP_MAX_US = 2300
GRIP_MOVE_MS = 400  # thời gian mặc định của lệnh GRIPPER
PC_UART_BAUD = 460800  # USART1
TRAJ_BUF_LEN = 64  # số điểm bộ đệm quỹ đạo của MCU
TRAJ_DT_MIN_MS = 10
TRAJ_DT_MAX_MS = 100
CMD = {  # mã lệnh PC -> MCU; trả lời = mã | 0x80
    "PING": 0x01,
    "GET_STATE": 0x02,
    "SET_TELEMETRY": 0x03,
    "ENABLE": 0x10,
    "MOVE_JOINTS": 0x11,
    "STOP": 0x12,
    "HOME": 0x13,
    "SET_ZERO": 0x14,
    "CLEAR_PROTECT": 0x15,
    "STREAM_SETUP": 0x16,
    "SERVO_MOVE": 0x18,
    "SERVO_TORQUE": 0x19,
    "ZDT_RAW": 0x20,
    "SERVO_RAW": 0x21,
    "SET_FORWARD": 0x22,
    "HOME_SEQ": 0x23,
    "GRIPPER": 0x25,
    "SERVO_CFG": 0x26,
    "SERVO_LOG": 0x27,
    "SAFETY_CFG": 0x28,
    "TRAJ_TRIM": 0x29,
    "TRAJ_SCALE": 0x2A,
    "LINK_DIAG": 0x2B,
    "MOTION_STATUS": 0x2D,
    "TRAJ_REPORT": 0x2E,
    "REC": 0x2F,
    "MOVE_SYNC": 0x24,
    "BOOTLOADER": 0x30,
    "GET_DIAG": 0x31,
    "GET_TASKS": 0x32,
    "TRAJ_BEGIN": 0x34,
    "TRAJ_POINTS": 0x35,
    "TRAJ_END": 0x36,
    "TRAJ_STATUS": 0x37,
}
EVT = {  # gói MCU tự gửi
    "TELEMETRY": 0xC0,
    "ZDT_RESP": 0xC1,
    "SERVO_RESP": 0xC2,
    "ZDT_STATUS": 0xC3,
    "HOME_SEQ": 0xC4,
}
