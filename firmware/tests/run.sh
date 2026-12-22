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
run test_autorep       tests/test_autorep.c
run test_motion_watch  tests/test_motion_watch.c
run test_can_sched     tests/test_can_sched.c
run test_done_detect   tests/test_done_detect.c
# Chạy nguyên zdt_can.c với FreeRTOS / HAL giả và bus CAN mô phỏng. Không dùng -Wconversion/-Wpedantic (mã HAL);
# -ftrivial-auto-var-init=pattern (gcc >= 12): biến chưa gán mang rác cố định -> lỗi quên gán trường lộ ra.
FLAGS="-std=c11 -O1 -g -Wall -Wextra -Werror -Wno-int-to-pointer-cast -Wno-unused-function \
       -ftrivial-auto-var-init=pattern -fsanitize=address,undefined -fno-sanitize-recover=all \
       -I tests/stubs -I App/Inc -I tests"
run test_servo_bus_sim tests/test_servo_bus_sim.c
run test_can_bus_sim   tests/test_can_bus_sim.c
run test_home_seq_sim  -Wno-unused-variable tests/test_home_seq_sim.c App/Src/home_seq.c -pthread
echo "TẤT CẢ TEST ĐẠT"
