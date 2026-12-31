"""Mã lý do dừng / chưa sẵn sàng cho màn hình giám sát (không phụ thuộc ROS).

Câu gốc (`why`) viết cho người đứng ở terminal: có tên lệnh, mã MoveIt, cách gọi dịch vụ. Màn hình vận hành không dùng câu đó mà nhận
thêm `code`, rồi tự đặt câu của mình (Unity: HmiText.cs, bảng Reasons). Mỗi mã mới phải thêm vào CODES và vào bảng bên Unity.

Có số lý do từ firmware thì dùng thẳng (block_code). Các lỗi của pick_place là câu chữ nên phân loại theo cụm từ (code_of);
test_hmi_reason.py đọc mã nguồn và báo lỗi nếu có câu Fail mới chưa được phân loại.
"""

CODES = ("STOPPED", "CANCELLED", "PROCESS_LOST", "NO_TELEMETRY", "NO_DRIVER", "NOT_HOMED", "J7_OFFLINE", "POWER_LOST", "BUSY", "STOPPING",
         "VISION_LOST", "TARGET_MISSING", "TARGET_SHAPE", "TARGET_SIZE", "PLACE_TILT", "PLACE_BLOCKED", "NO_IK", "PATH_BLOCKED",
         "START_COLLISION", "GOAL_COLLISION", "PLAN_FAILED", "PLAN_TIMEOUT", "EXEC_FAILED", "JOINT_LIMIT", "SOFTWARE", "CONFIG",
         "ESTOP", "EXTERNAL", "CYCLE", "MODE", "NO_CYCLE", "UNSUPPORTED", "PICK_EXPIRED", "GRIP_FAILED",       # hmi_gateway
         "REC_ACTIVE", "REC_IDLE", "REC_DISK", "REC_NOT_FOUND", "REPLAY_LIVE", "REPLAY_ON", "REPLAY_OFF",       # twin_recorder
         "OTHER")

# Cùng thứ tự với MOTION_REASON trong pc_tool.py (= MgReason của firmware)
BLOCK_CODES = ("", "BUSY", "BUSY", "NO_DRIVER", "NO_DRIVER", "NOT_HOMED", "J7_OFFLINE", "POWER_LOST", "STOPPING", "ESTOP")

# Xét từ trên xuống, khớp cụm đầu tiên thì dừng: cụm cụ thể đứng trước cụm chung.
_RULES = (
    ("ESTOP", ("nút e-stop đang nhả",)),
    ("STOPPED", ("đã nhận lệnh stop", "nút e-stop")),
    ("CANCELLED", ("người dùng huỷ",)),
    ("PROCESS_LOST", ("kết thúc giữa chừng",)),
    ("NO_TELEMETRY", ("telemetry",)),
    ("NOT_HOMED", ("chưa homing",)),
    ("J7_OFFLINE", ("servo j7",)),
    ("POWER_LOST", ("mất nguồn",)),
    ("STOPPING", ("đang hãm sau stop",)),
    ("BUSY", ("đang chạy chuỗi", "đang chạy quỹ đạo")),
    ("NO_DRIVER", ("driver",)),
    ("VISION_LOST", ("thị giác không sẵn sàng",)),
    ("TARGET_MISSING", ("không có vật '", "hết thời gian chờ (")),
    ("TARGET_SHAPE", ("hình hộp hoặc hình trụ",)),
    ("TARGET_SIZE", ("quá rộng so với khe",)),
    ("PLACE_TILT", ("làm vật nghiêng",)),
    ("PLACE_BLOCKED", ("ô thả dự kiến",)),
    ("CONFIG", ("pick.grasp", "--place-rpy", "j1_takeup", "robot7dof_elbow")),
    ("NO_IK", ("không có nghiệm ik", "có nghiệm ik tại", "no_ik_solution")),
    ("PATH_BLOCKED", ("vật cản mới chắn đường", "vật cản động tới", "né ra khỏi đường hạ", "không có tư thế nào đi thẳng", "va chạm sau", "bị chặn: ràng buộc an toàn")),
    ("PLAN_FAILED", ("không đưa được tay tới điểm chờ",)),
    ("JOINT_LIMIT", ("chạm giới hạn khớp",)),
    ("START_COLLISION", ("start_state_in_collision",)),
    ("GOAL_COLLISION", ("goal_in_collision",)),
    ("PLAN_TIMEOUT", ("timed_out", "không hội tụ về đích")),
    ("EXEC_FAILED", ("control_failed", "motion_plan_invalidated_by_environment_change", "preempted", "unable_to_aquire_sensor_data")),
    ("PLAN_FAILED", ("planning_failed", "invalid_motion_plan", "start_state_", "goal_", "invalid_", "failure")),
    ("SOFTWARE", ("move_group", "joint_states", "scene_tools", "robot_state_publisher", "robot_bridge", "dịch vụ")),
)


def block_code(block: int) -> str:
    """Mã từ số lý do của firmware (motion_block)."""
    return BLOCK_CODES[block] if 0 <= block < len(BLOCK_CODES) else "OTHER"


def code_of(why) -> str:
    """Mã của một câu lý do. Rỗng -> rỗng; câu lạ -> OTHER (màn hình vẫn hiện được, chỉ là không nói rõ)."""
    s = str(why or "").strip().lower()
    if not s:
        return ""
    for code, keys in _RULES:
        if any(k in s for k in keys):
            return code
    return "OTHER"
