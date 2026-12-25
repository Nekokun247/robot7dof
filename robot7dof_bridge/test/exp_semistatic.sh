#!/bin/bash
# Thử vật cản bán tĩnh XUẤT HIỆN trong lúc robot đang chạy (kịch bản nền D01_ban_tinh).
# Tọa độ vật cản chen vào (ADD) theo hệ WORLD: đế robot tại world (70, 250, 0) mm.
#   bash test/exp_semistatic.sh carry    [cbf|cbfplan|moveit]   # tường xuất hiện chắn đường mang vật (bước [7])
#   bash test/exp_semistatic.sh lower    [cbf|cbfplan|moveit]   # hộp thấp bị đặt ĐÚNG chỗ thả lúc đang hạ vật (bước [8])
#   bash test/exp_semistatic.sh approach [cbf|cbfplan|moveit]   # hộp xuất hiện chắn ngang đường tới điểm chờ gắp (bước [2])
#   bash test/exp_semistatic.sh elbow    [cbf|cbfplan|moveit]   # cột Ø30 cao 300 xuất hiện sát khuỷu tay lúc nhấc vật (bước [6]):
#                                                       # đường đi của đầu tay không bị chắn, chỉ khuỷu tay -> dùng bậc dư
# cbf    = --line cbf --global ompl+cbf (đề xuất, có giám sát + dừng + lập lại)
# cbfplan = --line cbf --global cbf+plan (bộ lập đường tự viết, không OMPL)
# moveit = --line moveit --global ompl  (MoveIt thuần; đoạn xa có replan của move_action)
# REC=1: ghi thêm quỹ đạo khớp ($OUT/<case>_<m>.csv) để vẽ bằng test/plot_traj.py --semi $OUT
# EXTRA="--e-track 4 --alpha 2": thêm tham số cho pick_place (robot thật, lấy từ measure_tau)
# CUE=1 (robot thật): in "ĐẶT KHỐI XỐP NGAY" và kêu bíp đúng lúc vật cản được thêm vào Planning Scene
# RUN_DIR=<thư mục lib của gói> để gọi thẳng file chạy (không qua ros2 run), vd. khi ros2 CLI thiếu
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
CASE=${1:-carry}; M=${2:-cbf}; DLY=$3      # $3: trễ (s) sau khi bước bắt đầu, ghi đè mặc định
case $CASE in
  carry)    STEP="\[7\]"; DELAY=0.6; ADD="box 150 30 250 460 210 125" ;;
  lower)    STEP="\[8\]"; DELAY=0.5; ADD="box 50 50 40 400 90 20" ;;
  approach) STEP="\[2\]"; DELAY=0.3; ADD="ahead 40 40 30 0.6" ;;
  elbow)    STEP="\[6\]"; DELAY=0.4; ADD="elbow 300 15 -14 73" ;;   # B3: cột cạnh KHUỶU TAY lúc nhấc vật (đặt theo khuỷu)
  *) echo "carry | lower | approach | elbow"; exit 2 ;;
esac
DELAY=${DLY:-$DELAY}
case $M in
  cbf)     ARGS="--line cbf --global ompl+cbf" ;;
  cbfplan) ARGS="--line cbf --global cbf+plan" ;;
  moveit)  ARGS="--line moveit --global ompl" ;;
  *) echo "cbf | cbfplan | moveit"; exit 2 ;;
esac
ARGS="$ARGS $EXTRA"
OUT=${OUT:-/tmp/semistatic}; mkdir -p "$OUT"; LOG="$OUT/${CASE}_${M}.log"
timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
timeout -k 5 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
TRIG=/tmp/go_intruder_$$; rm -f $TRIG
HERE=$(cd "$(dirname "$0")" && pwd)
# MoveIt thuần không in mốc bắt đầu chạy: inject_obstacle tự chờ khớp nhúc nhích rồi đếm DELAY (trước 26/12: chờ cố định 1 s, vật
# hiện ra đúng lúc tay đã ở trong nó nên lượt chạy không so được)
[ "$M" = moveit ] && export INTRUDER_AFTER_MOVE=$DELAY
python3 "$HERE/inject_obstacle.py" $TRIG $ADD > "$OUT/${CASE}_${M}_inject.log" 2>&1 &
IPID=$!
for i in $(seq 1 200); do grep -q "sẵn sàng" "$OUT/${CASE}_${M}_inject.log" 2>/dev/null && break; sleep 0.1; done
echo "$ADD" > "$OUT/${CASE}_${M}_add.txt"
if [ "$REC" = 1 ]; then
  RSTOP=/tmp/stop_rec_$$; rm -f $RSTOP
  python3 "$HERE/record_traj.py" "$OUT/${CASE}_${M}.csv" $RSTOP > /dev/null 2>&1 &
  RPID=$!; sleep 2
fi
PYTHONUNBUFFERED=1 $(bin pick_place) --scene D01_ban_tinh $ARGS > "$LOG" 2>&1 &
PID=$!
for i in $(seq 1 3000); do grep -q "^$STEP" "$LOG" && break; sleep 0.1; done
# chờ tới khi robot BẮT ĐẦU CHẠY đoạn của bước đó (dòng "có giám sát" / "đường thẳng" đầu tiên sau dòng bước)
N0=$(grep -n "^$STEP" "$LOG" | head -1 | cut -d: -f1)
if [ "$M" != moveit ]; then
  for i in $(seq 1 3000); do tail -n +$N0 "$LOG" | grep -q "có giám sát" && break; sleep 0.05; done
fi
T_STEP=$(date +%s.%N)
[ "$M" = moveit ] || sleep $DELAY
touch $TRIG
[ "$CUE" = 1 ] && printf '\a\n>>>>>>>>>> ĐẶT KHỐI XỐP NGAY: %s <<<<<<<<<<\n\a' "$ADD"
for i in $(seq 1 300); do grep -q "đã thêm" "$OUT/${CASE}_${M}_inject.log" && break; sleep 0.05; done
echo "$(grep 'đã thêm' "$OUT/${CASE}_${M}_inject.log"): $ADD, ${DELAY} s sau khi robot bắt đầu chạy bước $STEP"
wait $PID
grep -q "^intruder thật:" "$OUT/${CASE}_${M}_inject.log" && \
  grep "^intruder thật:" "$OUT/${CASE}_${M}_inject.log" | sed 's/^intruder thật: //' > "$OUT/${CASE}_${M}_add.txt"
[ "$REC" = 1 ] && { sleep 1; touch $RSTOP; wait $RPID; }
touch $TRIG.end
wait $IPID
grep "SAU KHI" "$OUT/${CASE}_${M}_inject.log"
grep -E "^\[|!!|lập lại|lùi về|có giám sát|^XONG|^DỪNG|vật cản mới|cả quá trình" "$LOG" | cut -c1-200
echo "log: $LOG"
