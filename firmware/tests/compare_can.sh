#!/usr/bin/env bash
# v0.33: chứng minh mã đang có trong thư mục này gửi CÙNG chuỗi lệnh với một bản cũ (mặc định: v0.32, commit d3894c3).
#   bash tests/compare_can.sh [commit]        (~10 giây, cần git)
# v0.34 cố ý đổi cách dừng (hãm êm), nên các đoạn có STOP không so với bản cũ nữa mà do test_motion_sim (s_soft_*) kiểm.
# So cả STOP với một bản từ v0.34 trở đi: STOP=1 bash tests/compare_can.sh <commit>
# So từng byte và từng µs: khung CAN mà MCU phát, lệnh servo, trạng thái. Câu trả lời TRAJ_STATUS được che 2 byte "nhìn trước" và "bù %"
# (tham số của các chế độ phát đã bỏ ở v0.33, chưa bao giờ có tác dụng ở chế độ 3), và 2 byte phiên bản của MOTION_STATUS.
set -euo pipefail
cd "$(dirname "$0")/.."
OLD=${1:-d3894c3}; OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
build() {   # build <thư mục firmware> <file ra>
    (cd "$1" && gcc -std=gnu11 -O2 -w -ftrivial-auto-var-init=pattern -I tests/stubs -I App/Inc -I tests -DSTART_BTN_Pin=8 -DSTART_BTN_GPIO_Port=GPIOA \
        tests/can_trace.c App/Src/pc_frame.c App/Src/motion.c App/Src/monitor.c App/Src/robot.c App/Src/traj.c App/Src/home_seq.c -pthread -lm -o "$2")
}
mask() { awk '$1=="R" && $3=="B7" {$27="xx"; $28="xx"} $1=="R" && $3=="AD" {$6="xx"; $7="xx"} {print}' "$1"; }
mkdir "$OUT/old"; git archive "$OLD" . | tar -x -C "$OUT/old"
cp tests/can_trace.c "$OUT/old/tests/"
sed -i "s/ -23850, / -21000, /" "$OUT/old/App/Src/robot.c"      # v1.0.1: bù lệch J4 là số hiệu chỉnh, không phải logic -> cho bản cũ dùng số mới
sed -i "s/ -8775, / -9525, /" "$OUT/old/App/Src/robot.c"       # v1.0.2: bù lệch J6
build "$OUT/old" "$OUT/a.out"; build . "$OUT/b.out"
ARG=khong-stop; [ -n "${STOP:-}" ] && ARG=co-stop
(cd "$OUT"; ./a.out $ARG > a.txt & A=$!; ./b.out $ARG > b.txt & B=$!; wait $A; wait $B)
[ -n "${KEEP:-}" ] && cp "$OUT/a.txt" "$OUT/b.txt" "$KEEP/"
mask "$OUT/a.txt" > "$OUT/am.txt"; mask "$OUT/b.txt" > "$OUT/bm.txt"
echo "khung CAN: $(grep -c '^C' "$OUT/a.txt") / $(grep -c '^C' "$OUT/b.txt"), lệnh servo: $(grep -c '^S' "$OUT/a.txt") / $(grep -c '^S' "$OUT/b.txt"), trả lời PC: $(grep -c '^R' "$OUT/a.txt") / $(grep -c '^R' "$OUT/b.txt")"
if cmp -s "$OUT/am.txt" "$OUT/bm.txt"; then echo "compare_can: TRÙNG từng byte với $OLD"; else echo "compare_can: KHÁC $OLD"; diff "$OUT/am.txt" "$OUT/bm.txt" | head -20 || true; exit 1; fi
