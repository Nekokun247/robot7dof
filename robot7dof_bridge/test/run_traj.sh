#!/bin/bash
# Chạy pick_place bằng thuật toán chính (--line cbf --global ompl+cbf) trên các kịch bản, ghi quỹ đạo khớp để vẽ.
#   bash test/run_traj.sh                       # các kịch bản tĩnh giữ lại: S01 S02 S03 S06 S07 S08 A01 A02
#   bash test/run_traj.sh S01_tuong_chan S07_vat_tru_tron
#   OUT=/tmp/traj bash test/run_traj.sh         # thư mục kết quả (mặc định /tmp/traj)
# Mỗi kịch bản: $OUT/<tên>.log (nhật ký pick_place) và $OUT/<tên>.csv (t, q1..q7).
# Vẽ: python3 test/plot_traj.py $OUT
# RUN_DIR=<thư mục lib của gói> để gọi thẳng file chạy (không qua ros2 run)
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-/tmp/traj}; mkdir -p "$OUT"
SCENES=${*:-"S01_tuong_chan S02_tru_tron S03_tru_vuong_xoay S06_nhieu_vat_can S07_vat_tru_tron S08_gap_nghieng A01_khe_hai_cot A02_khe_hep_hai_cot"}
printf "%-22s | %-6s | %s\n" "kịch bản" "kết quả" "thời gian"
for s in $SCENES; do
  timeout 60 $(bin scene) clear >/dev/null 2>&1
  timeout 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
  STOP=/tmp/stop_rec_$$; rm -f $STOP
  python3 "$HERE/record_traj.py" "$OUT/$s.csv" $STOP > /dev/null 2>&1 &
  RPID=$!; sleep 2
  PYTHONUNBUFFERED=1 timeout 900 $(bin pick_place) --scene "$s" --line cbf --global ompl+cbf > "$OUT/$s.log" 2>&1
  sleep 1; touch $STOP; wait $RPID
  res=$(grep -E "^XONG|^DỪNG" "$OUT/$s.log" | head -1 | cut -c1-5)
  printf "%-22s | %-6s | %s\n" "$s" "${res:-LỖI}" "$(grep 'thời gian toàn bộ' "$OUT/$s.log" | grep -oE '[0-9.]+ s' | head -1)"
done
echo "kết quả: $OUT  ->  python3 $HERE/plot_traj.py $OUT"
