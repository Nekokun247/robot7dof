#!/bin/bash
# Bài trình diễn trên robot thật, vật cản tĩnh: so CBF-QP (đề xuất) với MoveIt thuần trên cùng bố trí.
#   bash test/run_demo.sh T1 cbf 3        # T1 = A02 khe 70 mm, T2 = A01 khe 80 mm, T3 = S01 tường chắn
#   bash test/run_demo.sh T1 moveit 3
#   EXTRA="--e-track 4 --alpha 2" bash test/run_demo.sh T2 cbf 3   # tham số đo được ở Phần I1
# Trước MỖI lần chạy, script dừng chờ Enter để bạn đặt vật về chỗ gắp và dọn chỗ thả (AUTO=1: không chờ, dùng cho sim).
# Kết quả: $OUT/<bài>_<cách>_<lần>.log + .csv (góc khớp, vẽ bằng plot_traj.py) và bảng tổng hợp $OUT/summary.txt.
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
HERE=$(cd "$(dirname "$0")" && pwd)
T=${1:-T1}; M=${2:-cbf}; N=${3:-3}
case $T in
  T1) SCENE=A02_khe_hep_hai_cot; WHAT="khe 70 mm: hai cột r 20 cao 250 tại (470, 345) và (470, 455)" ;;
  T2) SCENE=A01_khe_hai_cot;     WHAT="khe 80 mm: hai cột r 20 cao 250 tại (470, 340) và (470, 460)" ;;
  T3) SCENE=S01_tuong_chan;      WHAT="tường 220×40×180 tâm (450, 260)" ;;
  *) echo "T1 | T2 | T3"; exit 2 ;;
esac
if [ "$M" = cbf ]; then ARGS="--line cbf --global ompl+cbf"; else ARGS="--line moveit --global ompl"; fi
ARGS="$ARGS $EXTRA"
OUT=${OUT:-$HOME/demo_robot}; mkdir -p "$OUT"
YML="$HERE/../config/scenes/$SCENE.yaml"
OBJ=$(grep -A4 "^objects" "$YML" 2>/dev/null | grep position | sed 's/.*position: *//')
echo "== $T ($SCENE), $M, $N lần. Vật cản: $WHAT. Vật: hộp thật 28×28×92 dựng đứng, tâm $OBJ (hệ world, mm)"
for i in $(seq 1 "$N"); do
  if [ "$AUTO" != 1 ]; then
    read -r -p "Lần $i: đặt hộp về chỗ gắp, dọn chỗ thả (390, 80), tay người ra khỏi ván, rồi Enter... " _
  fi
  $(bin scene) clear >/dev/null 2>&1
  $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
  B="$OUT/${T}_${M}_$i"; STOP=/tmp/stop_rec_$$; rm -f $STOP
  python3 "$HERE/record_traj.py" "$B.csv" $STOP > /dev/null 2>&1 &
  RPID=$!; sleep 2
  PYTHONUNBUFFERED=1 timeout 900 $(bin pick_place) --scene "$SCENE" $ARGS > "$B.log" 2>&1
  sleep 1; touch $STOP; wait $RPID
  res=$(grep -E "^XONG|^DỪNG" "$B.log" | head -1 | sed "s/^XONG.*/XONG/" | cut -c1-60)
  d=$(grep "^cả quá trình" "$B.log" | grep -oE "thân tay cách vật cản ≥ [0-9]+ mm" | grep -oE "[0-9]+ mm")
  j=$(grep "^cả quá trình" "$B.log" | grep -oE "khớp gần giới hạn nhất ≥ [0-9]+°" | grep -oE "[0-9]+°")
  t=$(grep -oE "thời gian toàn bộ: [0-9.]+ s" "$B.log" | grep -oE "[0-9.]+ s")
  line=$(printf "%-3s | %-6s | lần %d | %-40s | vật cản ≥ %-6s | khớp ≥ %-4s | %s" "$T" "$M" "$i" "${res:-LỖI}" "${d:--}" "${j:--}" "${t:--}")
  echo "$line"; echo "$line" >> "$OUT/summary.txt"
done
echo "bảng: $OUT/summary.txt   vẽ: mkdir -p /tmp/v && cp $OUT/${T}_${M}_1.* /tmp/v/ && python3 $HERE/plot_traj.py /tmp/v --scene $SCENE --out $OUT/hinh"
