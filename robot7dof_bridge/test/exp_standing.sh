#!/bin/bash
# Robot đang ĐỨNG YÊN (chờ MoveIt đang treo) mà vật động lao vào cổ tay: robot phải tự né. Chỉ dùng với robot ảo (robot.launch.py sim:=true).
#   bash test/exp_standing.sh [phai|trai] [tốc_độ_m/s]          DELAY=0.9 DIST=300 STOP_AT=90 bash ... : vật tới ĐÚNG LÚC MoveIt vừa treo, tay còn đang chạy
# MoveIt bị đóng băng 12 s từ giây 0.8 của bước [7]; 2.5 s sau, khi tay đã đứng yên, khối 50x50x50 mm xuất hiện cách cổ tay 450 mm, lao tới, dừng cách tâm
# cổ tay 30 mm (robot không né thì chắc chắn chạm), giữ 2 s rồi rút ra. ĐẠT: khoảng cách nhỏ nhất > 0 và chu trình XONG.
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
SIDE=${1:-phai}; V=${2:-0.2}; [ "$SIDE" = trai ] && FROM=90 || FROM=270
OUT=${OUT:-/tmp/standing}; mkdir -p "$OUT"; TAG="$OUT/${SIDE}_$V"; HERE=$(cd "$(dirname "$0")" && pwd)
TRIG=/tmp/go_stand_$$; RSTOP=/tmp/stop_stand_$$; rm -f $TRIG $RSTOP "$TAG".*
timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
timeout -k 5 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
$(bin dyn_obstacle_sim) --scenario charge --target wrist --dir $FROM --dist ${DIST:-450} --stop-at ${STOP_AT:-30} --size 50 50 50 --hold 2.0 --speed $V --trigger $TRIG \
  --log "${TAG}.obs.csv" > "${TAG}.sim.log" 2>&1 &
SPID=$!
python3 "$HERE/record_traj.py" "${TAG}.q.csv" $RSTOP > /dev/null 2>&1 &
RPID=$!
python3 "$HERE/exp_fault.py" --online --hang 12 --log "${TAG}.log" > /dev/null 2>&1 &
PID=$!
while kill -0 $PID 2>/dev/null; do
  sed -n '/ \[7\]/,$p' "${TAG}.log" 2>/dev/null | grep -q "có giám sát" && { sleep ${DELAY:-3.3}; touch $TRIG; break; }; sleep 0.05
done
wait $PID; sleep 0.5; touch $RSTOP; wait $RPID; kill $SPID 2>/dev/null; sleep 0.5
python3 "$HERE/eval_dynamic.py" "${TAG}.q.csv" "${TAG}.obs.csv" --json "${TAG}.json"
sed -n '/ \[7\]/,$p' "${TAG}.log" | grep -E "né tại chỗ|chạy nốt bằng|tiến trình|không canh được|trả lời lại|lập lại|XONG|DỪNG:" | cut -c1-240
rm -f $TRIG $RSTOP
