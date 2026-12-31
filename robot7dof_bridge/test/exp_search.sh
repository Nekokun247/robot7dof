#!/bin/bash
# Robot đang ĐỨNG YÊN để máy tính tìm tư thế gắp (bước [1], [2]) mà vật động lao vào cổ tay: robot phải tự né. Chỉ dùng với robot ảo.
#   bash test/exp_search.sh [phai|trai] [tốc_độ_m/s]        DELAY: giây từ "[1] mở gripper" tới lúc vật xuất hiện cách cổ tay DIST mm
# Vật dừng cách tâm cổ tay STOP_AT mm (robot không né thì chắc chắn chạm), giữ 2 s rồi rút ra. ĐẠT: khoảng cách nhỏ nhất > 0 và chu trình XONG.
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
SIDE=${1:-phai}; V=${2:-0.2}; [ "$SIDE" = trai ] && FROM=90 || FROM=270
OUT=${OUT:-/tmp/search}; mkdir -p "$OUT"; TAG="$OUT/${SIDE}_$V"; HERE=$(cd "$(dirname "$0")" && pwd)
TRIG=/tmp/go_search_$$; RSTOP=/tmp/stop_search_$$; rm -f $TRIG $RSTOP "$TAG".*
timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
timeout -k 5 120 $(bin move_pose) go ${START:-272 0 197 180 0 0} >/dev/null 2>&1
$(bin dyn_obstacle_sim) --scenario charge --target wrist --dir $FROM --dist ${DIST:-300} --stop-at ${STOP_AT:-30} --size 50 50 50 --hold 2.0 --speed $V --trigger $TRIG \
  --log "${TAG}.obs.csv" > "${TAG}.sim.log" 2>&1 &
SPID=$!
python3 "$HERE/record_traj.py" "${TAG}.q.csv" $RSTOP > /dev/null 2>&1 &
RPID=$!
sleep 1
PYTHONUNBUFFERED=1 $(bin pick_place) --scene D01_ban_tinh --vision-gate off --online ${ARGS:-} 2>&1 | python3 -uc 'import sys, time
for l in sys.stdin: print(f"{time.time():.3f} {l}", end="")' > "${TAG}.log" &
PID=$!
while kill -0 $PID 2>/dev/null; do
  grep -q " \[1\] " "${TAG}.log" 2>/dev/null && { sleep ${DELAY:-0.4}; touch $TRIG; break; }; sleep 0.02
done
wait $PID; sleep 0.5; touch $RSTOP; wait $RPID; kill $SPID 2>/dev/null; sleep 0.5
python3 "$HERE/eval_dynamic.py" "${TAG}.q.csv" "${TAG}.obs.csv" --json "${TAG}.json"
sed -n '/ \[1\]/,/ \[3\]/p' "${TAG}.log" | grep -E "né tại chỗ|chạy nốt|lập trước|\[1\]|\[2\]|\[3\]" | cut -c1-200
grep -E "XONG|DỪNG:|lỗi:" "${TAG}.log" | cut -c1-200
rm -f $TRIG $RSTOP
