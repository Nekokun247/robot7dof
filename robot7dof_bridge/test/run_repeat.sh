#!/bin/bash
# Chạy LẶP các kịch bản để có số liệu thống kê (OMPL và TRAC-IK gieo ngẫu nhiên: một lần chạy chưa đủ kết luận).
#   bash test/run_repeat.sh scenes  [N]   # A01 A02 S02 S06 × {cbf, moveit} × N lần (mặc định 5)
#   bash test/run_repeat.sh semi    [N]   # vật cản bán tĩnh: carry lower approach × {cbf, moveit} × N lần
#   METHODS="cbfplan cbf moveit" bash test/run_repeat.sh scenes 3                  # chọn phương pháp (mặc định: cả ba)
#   METHODS="cbfplan cbfplan-null cbfplan-smooth" ...                              # bỏ từng phần: null-space, làm mượt đường đi xa
#   SCENES="A01_khe_hai_cot S06_nhieu_vat_can" bash test/run_repeat.sh scenes 3
# Kết quả: $OUT/results.csv (mỗi dòng một lần chạy) và bảng tổng hợp in ra cuối (test/summarize_repeat.py).
# cbfplan = --line cbf --global cbf+plan (đề xuất, mặc định)   cbf = --line cbf --global ompl+cbf
# moveit  = --line moveit --global ompl (MoveIt thuần)
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
KIND=${1:-scenes}; N=${2:-5}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-/tmp/repeat_${KIND}_$(date +%m%d_%H%M)}; mkdir -p "$OUT"
CSV="$OUT/results.csv"
[ -f "$CSV" ] || echo "kind,case,method,rep,result,time_s,d_body_mm,margin_deg,stop_ms,d_after_mm,collided,replans" > "$CSV"
METHODS=${METHODS:-"cbfplan cbf moveit"}
args() {
  case $1 in
    cbfplan)        echo "--line cbf --global cbf+plan" ;;
    cbfplan-null)   echo "--line cbf --global cbf+plan --null off" ;;
    cbfplan-smooth) echo "--line cbf --global cbf+plan --no-smooth" ;;
    cbf)            echo "--line cbf --global ompl+cbf" ;;
    moveit)         echo "--line moveit --global ompl" ;;
    *) echo "METHODS không có '$1'" >&2; exit 2 ;;
  esac
}
for m in $METHODS; do args "$m" >/dev/null || exit 2; done
num() { grep -oE "$1" "$2" | head -1 | grep -oE "[-0-9.]+" | head -1; }

reset_robot() {
  timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
  timeout -k 5 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
}

if [ "$KIND" = scenes ]; then
  SCENES=${SCENES:-"A01_khe_hai_cot A02_khe_hep_hai_cot S02_tru_tron S06_nhieu_vat_can"}
  for r in $(seq 1 "$N"); do
    for s in $SCENES; do
      for m in $METHODS; do
        reset_robot
        log="$OUT/${s}_${m}_${r}.log"
        PYTHONUNBUFFERED=1 timeout -k 5 900 $(bin pick_place) --scene "$s" $(args $m) > "$log" 2>&1
        res=$(grep -qE "^XONG" "$log" && echo XONG || echo DUNG)
        t=$(num "thời gian toàn bộ: [0-9.]+" "$log")
        d=$(grep "cả quá trình" "$log" | grep -oE "thân tay cách vật cản ≥ -?[0-9]+" | grep -oE "[-0-9]+$")
        mg=$(grep "cả quá trình" "$log" | grep -oE "khớp gần giới hạn nhất ≥ -?[0-9]+" | grep -oE "[-0-9]+$")
        echo "scenes,$s,$m,$r,$res,${t},${d},${mg},,,," >> "$CSV"
        echo "[$r/$N] $s $m: $res ${t} s, thân tay ≥ ${d} mm, khớp ≥ ${mg}°"
      done
    done
  done
else
  CASES=${CASES:-"carry lower approach"}
  for r in $(seq 1 "$N"); do
    for c in $CASES; do
      for m in $METHODS; do
        reset_robot
        sub="$OUT/${c}_${m}_${r}"; mkdir -p "$sub"
        OUT="$sub" bash "$HERE/exp_semistatic.sh" "$c" "$m" > "$sub/run.txt" 2>&1
        log="$sub/${c}_${m}.log"; inj="$sub/${c}_${m}_inject.log"
        res=$(grep -qE "^XONG" "$log" && echo XONG || echo DUNG)
        t=$(num "thời gian toàn bộ: [0-9.]+" "$log")
        stop=$(grep -oE "DỪNG [0-9]+ ms sau khi cảnh đổi" "$log" | head -1 | grep -oE "[0-9]+")
        coll=$(grep -q "VA CHẠM intruder" "$inj" && echo 1 || echo 0)
        dA=$(grep "SAU KHI" "$inj" | grep -oE "gần intruder nhất -?[0-9]+" | grep -oE "[-0-9]+$")
        rp=$(grep -c "lập lại" "$log")
        echo "semi,$c,$m,$r,$res,${t},,,${stop},${dA},${coll},${rp}" >> "$CSV"
        echo "[$r/$N] $c $m: $res, dừng ${stop:--} ms, sau khi chen vào: va chạm=$coll, gần nhất ${dA} mm, lập lại $rp"
      done
    done
  done
fi
python3 "$HERE/summarize_repeat.py" "$CSV"
echo "csv: $CSV"
