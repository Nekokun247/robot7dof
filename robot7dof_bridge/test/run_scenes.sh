#!/bin/bash
# Chạy pick_place trên mọi kịch bản trong config/scenes, in bảng kết quả.
#   bash test/run_scenes.sh                                   # mọi kịch bản, --line cbf, đoạn đi xa cbf+plan
#   bash test/run_scenes.sh "own cbf" S02_tru_tron S07_vat_tru_tron
#   GLOBAL=ompl+cbf bash test/run_scenes.sh cbf               # đoạn đi xa: cbf+plan (mặc định) | ompl+cbf | ompl | cbf
#   GRASP=auto bash test/run_scenes.sh cbf                    # kiểu gắp: top | side | auto (bỏ trống: theo kịch bản)
# RUN_DIR=<thư mục lib của gói> để gọi thẳng file chạy (không qua ros2 run), vd. khi ros2 CLI thiếu
bin() { if [ -n "$RUN_DIR" ]; then echo "$RUN_DIR/$1"; else echo "ros2 run robot7dof_bridge $1"; fi; }
GLOBAL=${GLOBAL:-cbf+plan}
LINES=${1:-cbf}; shift
SCENES=${*:-$($(bin pick_place) --scene list 2>/dev/null | cut -d: -f1)}
OUT=${OUT:-/tmp/scenes_$(date +%H%M%S)}; mkdir -p "$OUT"
# bắt đầu từ cảnh trống và tay ở home (tránh START_STATE_IN_COLLISION khi kịch bản đầu có vật cản sát tay)
timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
timeout -k 5 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
printf "%-22s | %-6s | %-8s | %-6s | %-8s | %s\n" "kịch bản" "line" "đi xa" "kết quả" "thời gian" "cả quá trình"
for s in $SCENES; do
  for L in $LINES; do
    log="$OUT/${s}_${L}_${GLOBAL}.log"
    timeout -k 5 900 $(bin pick_place) --scene "$s" --line "$L" --global "$GLOBAL" ${GRASP:+--grasp $GRASP} > "$log" 2>&1
    res=$(grep -E "^XONG|^DỪNG" "$log" | head -1 | cut -c1-5)
    t=$(grep "thời gian toàn bộ" "$log" | grep -oE "[0-9.]+ s")
    st=$(grep "cả quá trình" "$log" | sed 's/.*cả quá trình[^:]*: //' | cut -c1-150)
    printf "%-22s | %-6s | %-8s | %-6s | %-8s | %s\n" "$s" "$L" "$GLOBAL" "${res:-LỖI}" "$t" "$st"
    if [ "${res:0:4}" != "XONG" ]; then   # hỏng giữa chừng: dọn cảnh, đưa tay về home
      grep -E "^DỪNG" "$log" | head -1 | cut -c1-200 | sed 's/^/    /'
      timeout -k 5 60 $(bin scene) clear >/dev/null 2>&1
      timeout -k 5 120 $(bin move_pose) go 272 0 197 180 0 0 >/dev/null 2>&1
    fi
  done
done
echo "log: $OUT"
