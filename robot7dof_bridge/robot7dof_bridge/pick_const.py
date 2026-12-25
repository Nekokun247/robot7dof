"""Hằng số dùng chung của các file pick_place, pick_access, grasp_candidates."""
FRAME = "world"
FINGER = "right_joint"
FINGER_MIMIC = "left_joint"
FINGER_MIN_MM, FINGER_MAX_MM = 5.0, 30.0
PLACE_CLEARANCE_MM = 2.0
J1 = 0                               # chỉ số khớp J1 trong vector q
