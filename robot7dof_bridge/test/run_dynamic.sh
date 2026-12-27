#!/bin/bash
# So các cách xử lý vật cản ĐỘNG trên robot ảo, lặp N lần. Kết quả: $OUT/<cách>_<lần>/, bảng: python3 test/summarize_dynamic.py $OUT
#   bash test/run_dynamic.sh 2
#   METHODS="online offline" CASES="cross_phai cross_trai" SPEEDS="0.1 0.2" bash test/run_dynamic.sh 3
# online  = cbf+plan, --online (né trực tuyến)              noesc  = như online, bỏ chọn hướng né trước
# offline = cbf+plan, mặc định (dừng rồi lập lại)           moveit = MoveIt thuần
N=${1:-2}; METHODS=${METHODS:-"online noesc offline moveit"}; CASES=${CASES:-"cross_phai cross_trai stopmid_phai stopmid_trai charge_phai charge_trai"}; SPEEDS=${SPEEDS:-"0.1 0.2"}
OUT=${OUT:-/tmp/run_dyn}; HERE=$(cd "$(dirname "$0")" && pwd); export SIMX=${SIMX:-"--rate 9.4"}
for k in $(seq 1 $N); do for c in $CASES; do for v in $SPEEDS; do for m in $METHODS; do
  case $m in
    online)  M=online;  E="" ;;
    noesc)   M=online;  E="--no-escape" ;;
    offline) M=offline; E="" ;;
    moveit)  M=offline; E="--line moveit --global ompl" ;;
    *) echo "METHODS không có '$m'"; exit 2 ;;
  esac
  D=$OUT/${m}_$k; mkdir -p $D
  EXTRA="$E" OUT=$D timeout -k 5 180 bash "$HERE/exp_dynamic.sh" $c $M $v > $D/${c}_${v}.txt 2>&1 || {
    pkill -f "[d]yn_obstacle_sim"; pkill -f "[v]ision_scene_sync"; pkill -f "[r]ecord_traj.py"; pkill -f "[l]ib/robot7dof_bridge/pick_place"; }
  L=$D/${c}_${M}_${v}
  echo "[$k/$N] $c $v m/s $m: $(grep -oE '^(XONG|DỪNG)' $L.log | tail -1) $(grep -o '"d_min_mm": [-0-9.]*' $L.json 2>/dev/null)"
done; done; done; done
python3 "$HERE/summarize_dynamic.py" $OUT
