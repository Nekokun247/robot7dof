#!/bin/bash
# Giai đoạn 3 — thử VẬT CẢN ĐỘNG (dyn_obstacle_sim) xuất hiện trong lúc robot đang chạy (cảnh nền D01_ban_tinh).
#   bash test/exp_dynamic.sh <ca> [online|offline] [tốc_độ_m/s]
# Ca (toạ độ world mm, đế robot ở (70, 250)):
#   cross    khối 60×60×150 đi ngang (+x, từ phía đế ra ngoài) qua đường mang vật tại (450, 250), 0.6 s sau bước [7]
#   stopmid  như cross nhưng DỪNG 2.5 s ngay trên đường mang vật rồi đi tiếp
#   charge   khối 50 mm lao NGANG vào khuỷu tay (từ phía −y, ngược chiều tay đang quét) lúc robot mang vật, dừng cách
#            tâm khuỷu 90 mm, giữ 2 s, rút ra
#   hand     tay người thò vào từ mép ảnh (motion=entering) tới (520, 250), giữ 2 s, rút ra: tầng SSM coi là NGƯỜI
#            (K = 2 m/s, ISO 13855) ⇒ dừng bảo vệ loại 2, tự chạy lại khi tay đã rút
#   static   khối 60×60×200 bất ngờ xuất hiện và ĐỨNG YÊN trên cuối đường mang vật, (430, 160) (đối chứng: bán tĩnh)
# online  = pick_place --online (CBF-QP trực tuyến 100 Hz + SSM)                         [giai đoạn 3]
# offline = vision_scene_sync -> Planning Scene + tầng giám sát bán tĩnh (dừng rồi lập lại) [giai đoạn 5, đối chứng]
# Kết quả: $OUT/<ca>_<chế độ>_<v>.{log,json}; khoảng cách THẬT trên mesh: test/eval_dynamic.py.
# RUN_DIR=<thư mục lib của gói> để gọi thẳng file chạy (khi ros2 CLI thiếu).
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
CASE=${1:-cross}; M=${2:-online}; V=${3:-0.2}
STEP="\[7\]"; DELAY=${DELAY:-0.6}
case $CASE in
  cross)   SIM="--scenario cross --via 450 250 --dir 0 --dist 160 --size 60 60 150" ;;
  stopmid) SIM="--scenario stopmid --via 450 250 --dir 0 --dist 160 --size 60 60 150 --hold 2.5" ;;
  charge)  SIM="--scenario charge --target elbow --dir 270 --dist 300 --stop-at 90 --size 50 50 50 --hold 2.0" ;;
  hand)    SIM="--scenario hand --via 520 250 --dir 180 --dist 230 --size 80 80 120 --hold 2.0" ;;
  static)  SIM="--scenario stopmid --via 430 160 --dir 180 --dist 1 --size 60 60 200 --hold 8" ;;
  *) echo "cross | stopmid | charge | hand | static"; exit 2 ;;
esac
SIM="$SIM $SIMX"                                       # SIMX: tham số thêm cho dyn_obstacle_sim (ghi đè)
if [ "$M" = online ]; then ARGS="--online"; else ARGS=""; fi
ARGS="$ARGS $EXTRA"
OUT=${OUT:-/tmp/dynamic}; mkdir -p "$OUT"; TAG="${CASE}_${M}_${V}"; LOG="$OUT/$TAG.log"
HERE=$(cd "$(dirname "$0")" && pwd)
timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
timeout -k 5 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
TRIG=/tmp/go_dyn_$$; rm -f $TRIG
$(bin dyn_obstacle_sim) $SIM --speed $V --trigger $TRIG --log "$OUT/${TAG}_obs.csv" > "$OUT/${TAG}_sim.log" 2>&1 &
SPID=$!
VPID=
if [ "$M" = offline ] || [ "${SYNC:-1}" = 1 ]; then     # đưa vật cản camera (mô phỏng) vào Planning Scene (như hệ thật)
  $(bin vision_scene_sync) > "$OUT/${TAG}_sync.log" 2>&1 &
  VPID=$!
fi
RSTOP=/tmp/stop_rec_$$; rm -f $RSTOP
python3 "$HERE/record_traj.py" "$OUT/${TAG}_q.csv" $RSTOP > /dev/null 2>&1 &
RPID=$!
for i in $(seq 1 100); do grep -q "sẵn sàng" "$OUT/${TAG}_sim.log" 2>/dev/null && break; sleep 0.1; done
sleep 1
VG=""; [ -n "$VPID" ] && VG="--vision-gate off"
PYTHONUNBUFFERED=1 ROBOT7DOF_ONLINE_DUMP="$OUT/${TAG}_online.jsonl" $(bin pick_place) --scene D01_ban_tinh $ARGS $VG \
  > "$LOG" 2>&1 &
PID=$!
for i in $(seq 1 3000); do grep -q "^$STEP" "$LOG" && break; sleep 0.1; done
N0=$(grep -n "^$STEP" "$LOG" | head -1 | cut -d: -f1)
sleep 0.3
sleep $DELAY
touch $TRIG
echo "kích hoạt vật cản $CASE (${V} m/s) $DELAY s sau bước $STEP"
wait $PID
sleep 1; touch $RSTOP; wait $RPID
kill $SPID 2>/dev/null; [ -n "$VPID" ] && kill -INT $VPID 2>/dev/null; sleep 1
python3 "$HERE/eval_dynamic.py" "$OUT/${TAG}_q.csv" "$OUT/${TAG}_obs.csv" --json "$OUT/$TAG.json"
grep -E "^\[|!!|lập lại|trực tuyến|^XONG|^DỪNG|cả quá trình" "$LOG" | cut -c1-220
echo "log: $LOG"
