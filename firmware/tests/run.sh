#!/usr/bin/env bash
# Chạy toàn bộ test trên máy tính (không cần STM32): gcc + AddressSanitizer + UndefinedBehaviorSanitizer,
# cảnh báo là lỗi. Từ thư mục firmware:  bash tests/run.sh
set -euo pipefail
cd "$(dirname "$0")/.."
CC=${CC:-gcc}
FLAGS="-std=c11 -O1 -g -Wall -Wextra -Wpedantic -Wconversion -Wno-sign-conversion -Werror \
       -fsanitize=address,undefined -fno-sanitize-recover=all -I App/Inc -I tests"
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT

run() {               # run <tên> <file...>
    local name=$1; shift
    $CC $FLAGS "$@" -o "$OUT/$name"
    "$OUT/$name"
}

run test_uart_rx_span  tests/test_uart_rx_span.c
run test_pc_frame      tests/test_pc_frame.c App/Src/pc_frame.c
run test_cycle_stats   tests/test_cycle_stats.c
run test_auto_off      tests/test_auto_off.c
run test_motion_watch  tests/test_motion_watch.c
run test_can_sched     tests/test_can_sched.c
run test_done_detect   tests/test_done_detect.c
run test_motion_gate   tests/test_motion_gate.c
run test_track         tests/test_track.c -lm
run test_traj_shape    tests/test_traj_shape.c -lm
run test_stop_plan     tests/test_stop_plan.c -lm
# Chạy nguyên zdt_can.c với FreeRTOS / HAL giả và bus CAN mô phỏng. Không dùng -Wconversion/-Wpedantic (mã HAL);
# -ftrivial-auto-var-init=pattern (gcc >= 12): biến chưa gán mang rác cố định -> lỗi quên gán trường lộ ra.
FLAGS="-std=c11 -O1 -g -Wall -Wextra -Werror -Wno-int-to-pointer-cast -Wno-unused-function \
       -ftrivial-auto-var-init=pattern -fsanitize=address,undefined -fno-sanitize-recover=all \
       -I tests/stubs -I App/Inc -I tests"
run test_cpu_load      tests/test_cpu_load.c
run test_servo_bus_sim tests/test_servo_bus_sim.c
run test_can_bus_sim   tests/test_can_bus_sim.c
run test_home_seq_sim  -Wno-unused-variable tests/test_home_seq_sim.c App/Src/home_seq.c -pthread -lm
# v0.29: nguyên lớp robot + quỹ đạo + homing + CAN cùng chạy. Tham số: hạt ngẫu nhiên, số lệnh (vd. 7 300)
run test_motion_sim    -Wno-unused-variable -Wno-misleading-indentation -DSTART_BTN_Pin=8 -DSTART_BTN_GPIO_Port=GPIOA \
                       tests/test_motion_sim.c App/Src/motion.c App/Src/monitor.c App/Src/robot.c App/Src/traj.c App/Src/home_seq.c -pthread -lm
"$OUT/test_motion_sim" 1 cho; "$OUT/test_motion_sim" 2 cho          # v0.35.1: cấp nguồn với nút đang nhả
# v0.32: STM32 ảo cho robot7dof_bridge/test/test_lossy_link.py: ở đây chỉ kiểm là còn biên dịch được
$CC $FLAGS -std=gnu11 -Wno-unused-variable -Wno-misleading-indentation -DSTART_BTN_Pin=8 -DSTART_BTN_GPIO_Port=GPIOA tests/sim_mcu.c \
    App/Src/pc_frame.c App/Src/motion.c App/Src/monitor.c App/Src/robot.c App/Src/traj.c App/Src/home_seq.c -pthread -lm -o "$OUT/sim_mcu"
# v0.33: chuỗi lệnh gửi xuống robot phải trùng từng byte với bản đã chạy tốt trên robot (cần lịch sử git)
# v1.0: mốc = v0.35.1 (robot đạt 24/12/2026), so cả các đoạn STOP; và v0.32 cho phần còn lại
if git cat-file -e f84d57f 2>/dev/null; then STOP=1 bash tests/compare_can.sh f84d57f; bash tests/compare_can.sh d3894c3; fi
python3 tests/check_config_sync.py
echo "TẤT CẢ TEST ĐẠT"
