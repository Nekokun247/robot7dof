#!/bin/bash
# Giai đoạn 3 — thử VẬT CẢN ĐỘNG (dyn_obstacle_sim) xuất hiện trong lúc robot đang chạy (cảnh nền D01_ban_tinh).
#   bash test/exp_dynamic.sh <ca>_<phía> [online|offline] [tốc_độ_m/s]        ví dụ: cross_phai online 0.1
# Vật chỉ vào từ hai bên, như mô hình thật: phai = từ y < 0, trai = từ y > 500 (nhìn từ đế robot ra); trước là cột nhôm, sau là đế.
#   phai: vật vào ở bước [7], tay đang mang vật sang phải, tức là hai bên đi ngược chiều nhau
#   trai: vật vào ở bước [2], tay đang sang trái để gắp (ở bước [7] tay đi ra xa bên trái nên vật không đuổi kịp)
# Ca (toạ độ world mm, đế robot ở (70, 250)); mọi vật bắt đầu ngoài mép ván:
#   cross    khối 60×60×200 đi ngang qua đường tay rồi ra ở phía bên kia
#   stopmid  khối vào tới giữa đường tay, đứng 2.5 s rồi rút lại phía đã vào (như người đẩy khối xốp bằng que)
#   hand     cẳng tay người 80×300×120 thò vào từ mép ảnh (motion=entering), giữ 2 s, rút ra: tầng SSM coi là NGƯỜI
#            (K = 2 m/s, ISO 13855) ⇒ dừng bảo vệ loại 2, tự chạy lại khi tay đã rút
#   charge   khối 50 mm lao thẳng vào khuỷu tay, dừng cách tâm khuỷu 90 mm, giữ 2 s, rút ra
#            charge_phai nằm sát giới hạn của tay: ở dáng gắp thường gặp, khuỷu cách trục đế ~150 mm, chỗ đó khâu 2-3 chỉ lùi được ~0.1 m/s. 31/12/2026, robot ảo
#            0.2 m/s: chạm 9/20 lượt (1424a6a), 11/20 (lượt 3); vật hiện ra xa hơn (SIMX="--dist 420") chạm 8/8, và ở đó cả 162 cách né một hướng cố định đã thử
#            đều chạm (chưa thử né hai giai đoạn). Dùng để đo mức độ, không để xét đạt / hỏng
#   pick     khối 60×60×200 tới sát chỗ gắp (470, 400) lúc tay đang cúi, đứng 2.5 s rồi rút ra: STEP="[3]" (mặc định) hạ xuống, "[5]" đang kẹp, "[6]" nhấc lên
#   place_phai   như pick_phai nhưng ở chỗ thả (175, 25): STEP="[8]" (mặc định) hạ, "[9]" nhả, "[11]" rút lên
#   static   khối 60×60×200 bất ngờ xuất hiện và ĐỨNG YÊN trên cuối đường mang vật, (430, 160) (đối chứng: bán tĩnh; không có phía)
# online  = pick_place --online (CBF-QP trực tuyến 100 Hz + SSM)                         [giai đoạn 3]
# offline = vision_scene_sync -> Planning Scene + tầng giám sát bán tĩnh (dừng rồi lập lại) [giai đoạn 5, đối chứng]
# Kết quả: $OUT/<ca>_<chế độ>_<v>.{log,json}; khoảng cách THẬT trên mesh: test/eval_dynamic.py.
# RUN_DIR=<thư mục lib của gói> để gọi thẳng file chạy (khi ros2 CLI thiếu).
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
CASE=${1:-cross_phai}; M=${2:-online}; V=${3:-0.2}
case $CASE in *_trai) STEP=${STEP:-"[2]"}; DIR=-90; FROM=90;  X=420; Y=330; HY=480; DELAY=${DELAY:-0} ;;
              *)      STEP=${STEP:-"[7]"}; DIR=90;  FROM=270; X=410; Y=170; HY=20;  DELAY=${DELAY:-0} ;; esac
case $CASE in pick_*) [ "$STEP" = "[7]" ] || [ "$STEP" = "[2]" ] && STEP="[3]" ;; esac
case $CASE in place_*) [ "$STEP" = "[7]" ] && STEP="[8]" ;; esac
NOW=; case $STEP in "[5]"|"[9]") NOW=now ;; esac                     # đang đóng kẹp: tay đứng yên, không chờ khớp chạy
D=230                                                  # mm: từ ngoài mép ván tới điểm giữa đường tay
case $CASE in
  cross_phai|cross_trai)     SIM="--scenario cross --via $X $Y --dir $DIR --dist $D --size 60 60 200" ;;
  stopmid_phai|stopmid_trai) SIM="--scenario stopmid --back --via $X $Y --dir $DIR --dist $D --size 60 60 200 --hold 2.5" ;;
  hand_phai|hand_trai)       SIM="--scenario hand --via $X $HY --dir $DIR --dist 180 --size 80 300 120 --hold 2.0" ;;
  charge_phai|charge_trai)   SIM="--scenario charge --target elbow --dir $FROM --dist 340 --stop-at 90 --size 50 50 50 --hold 2.0" ;;
  pick_phai|pick_trai)       SIM="--scenario stopmid --back --via 470 $((400 - DIR * 5 / 9)) --dir $DIR --dist ${DIST:-110} --size 60 60 200 --hold 2.5" ;;
  place_phai)                SIM="--scenario stopmid --back --via 175 -25 --dir 90 --dist ${DIST:-110} --size 60 60 200 --hold 2.5" ;;
  static)  SIM="--scenario stopmid --via 430 160 --dir 180 --dist 1 --size 60 60 200 --hold 8"; DELAY=0.6 ;;
  *) echo "cross | stopmid | hand | charge, kèm _phai hoặc _trai (ví dụ cross_phai); hoặc static"; exit 2 ;;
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
rm -f "$LOG"; python3 "$HERE/trigger_on_motion.py" "$LOG" "$STEP" $DELAY $TRIG $NOW > /dev/null 2>&1 &
TPID=$!
sleep 1.5
VG=""; [ -n "$VPID" ] && VG="--vision-gate off"
PYTHONUNBUFFERED=1 ROBOT7DOF_ONLINE_DUMP="$OUT/${TAG}_online.jsonl" $(bin pick_place) --scene D01_ban_tinh $ARGS $VG \
  > "$LOG" 2>&1 &
PID=$!
wait $PID
echo "vật cản $CASE (${V} m/s) kích hoạt $DELAY s sau khi tay bắt đầu chạy ở bước $STEP"
kill $TPID 2>/dev/null
sleep 1; touch $RSTOP; wait $RPID
kill $SPID 2>/dev/null; [ -n "$VPID" ] && { pkill -TERM -P $VPID; kill $VPID; } 2>/dev/null; sleep 1   # INT bị tiến trình nền bỏ qua: trước 01/01/2027 mỗi ca offline để sót một vision_scene_sync
python3 "$HERE/eval_dynamic.py" "$OUT/${TAG}_q.csv" "$OUT/${TAG}_obs.csv" --json "$OUT/$TAG.json"
grep -E "^\[|!!|lập lại|trực tuyến|^XONG|^DỪNG|cả quá trình" "$LOG" | cut -c1-220
echo "log: $LOG"
