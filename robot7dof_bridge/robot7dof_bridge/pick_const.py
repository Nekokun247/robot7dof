"""Hằng số dùng chung của các file pick_place, pick_access, grasp_candidates."""
FRAME = "world"
FINGER = "right_joint"
FINGER_MIMIC = "left_joint"
FINGER_MIN_MM, FINGER_MAX_MM = 5.0, 30.0
FINGER_V = 0.02          # m/s: tốc độ đỉnh mỗi ngón khi gửi thẳng quỹ đạo kẹp
PLACE_CLEARANCE_MM = 2.0
GHOST_ABOVE_MM = 25.0                # khối bóng cao hơn mặt trên vật quá mức này: có thể là tay người phía trên vật
J1 = 0                               # chỉ số khớp J1 trong vector q
