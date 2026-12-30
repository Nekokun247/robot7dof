# Vision v0.4.9 — T16 trên ROS 2 Jazzy / WSL2

Mục tiêu là tìm và giảm mất khung giữa SDK và callback, giảm tải ảnh Unity,
giữ Fast đúng hạn và tăng số cặp RGB-D dùng được cho Target. T15-C ghi
nhận SDK xấp xỉ 30 Hz, callback 24,56 và 26,15 Hz. Hai lần chạy cũng khác
tải dịch vụ. Chưa thể quy toàn bộ chênh lệch cho Unity hoặc DDS.

Giữ robot khóa chuyển động, một vật gắp cố định, camera, TF, engine,
nền, cấu hình dịch vụ và kênh xem Unity như T15. Không thêm subscriber ảnh.
Không dùng --images. Không nạp firmware hoặc thay đổi bridge điều khiển.

## Build

Dừng launch cũ. Trong terminal mới ngoài venv, chạy

~~~bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main && git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision robot7dof_bridge --symlink-install
source install/setup.bash
python3 -c 'from robot7dof_vision import _projection, _spatial; print(_projection.__file__, _spatial.min2, _spatial.temporal)'
ros2 run robot7dof_vision vision_engine --version
~~~

Phải thấy cả hai hàm mới và phiên bản 0.4.9. Nếu thiếu, kiểm tra g++,
python3-dev và log build trước khi đo. Dùng cùng RMW và ROS_DOMAIN_ID
trong tất cả terminal. Với Cyclone DDS như T15, mỗi terminal chạy

~~~bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
printenv CYCLONEDDS_URI
~~~

Nếu đã có CYCLONEDDS_URI, launch giữ cấu hình đó và báo bỏ qua profile mới.
Không xóa cấu hình mạng đang dùng. Muốn đối chiếu trong trường hợp này,
tạo bản sao XML hiện hành và chỉ sửa Internal/SocketReceiveBufferSize
thành `<SocketReceiveBufferSize max="16MiB"/>` trong bản sao cho Vision.
Với các lượt DDS=true, thêm đối số `vision_dds_rx_xml:="$HOME/vision_rx.xml"`
vào lệnh start_vision nếu đó là đường dẫn tới bản sao. Chỉ các tiến trình
xử lý ảnh dùng bản sao. Với DDS=false, bỏ đối số này.
Không so sánh như hai cấu hình khác nhau nếu log báo skipped.

## T16-C — chẩn đoán trước khi nghiệm thu

Dùng cùng tải dịch vụ và giữ nguyên trạng thái kết nối Unity. Chạy lần lượt
các cấu hình dưới đây để tách nguyên nhân. Nếu cần kiểm tra nhanh toàn bộ
bản mới trước, chạy C3 trước. Dừng camera và kết thúc lượt trước khi đổi cấu hình.

| Lượt | vision_dds_rx | vision_v049 | vision_preview_hz của Unity |
|---|---|---|---|
| C0, đối chứng v0.4.8 | false | false | 0.0 |
| C1, chỉ DDS | true | false | 0.0 |
| C2, thêm giới hạn tại endpoint | true | false | 5.0 |
| C3, toàn bộ | true | true | 5.0 |

**Unity**. Chỉ chạy một endpoint. Nếu hệ thống đã khởi chạy endpoint,
thay tham số của tiến trình đó khi khởi động lại. Giữ nguyên IP và cổng cũ.
Ví dụ cho C2/C3 và A/B

~~~bash
ros2 run robot7dof_bridge unity_endpoint --ros-args -p vision_preview_hz:=5.0
~~~

Đọc log mỗi 10 s, mỗi topic có cặp số khung chuyển tiếp và khung bỏ trước
khi tuần tự hóa. Nếu bảng rỗng thì không có ảnh thuộc danh sách được giới
hạn trong khoảng đó. Giới hạn này không giảm chi phí nhận DDS tại endpoint.
Các lệnh, dịch vụ, trạng thái khớp, JSON và E-Stop không qua bộ giới hạn.

**Camera**. Chọn đúng dòng trong bảng, ví dụ C3. Đặt tên lượt mới khi lặp lại
vì công cụ từ chối ghi đè. C0/C1/C2 phải đổi cả biến bên dưới theo bảng.

~~~bash
export YOLO_VENV="$HOME/venvs/yolo"
RUN=T16_C3
DDS=true
V49=true
start_vision() {
  ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true \
    yolo_backend:=trt hd_threads:=3 fast_threads:=2 dynamic_obstacles:=true \
    vision_v048:=true vision_v049:="$V49" vision_dds_rx:="$DDS" \
    align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default \
    color_rate:=0 "$@"
}
start_vision camera_timestamp_csv:="$HOME/${RUN}_depth.csv"
~~~

**Benchmark**. Chờ hệ thống ổn định. Trong terminal khác chọn cùng RUN.

~~~bash
RUN=T16_C3
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 10 \
  --out "$HOME/vision_bench/$RUN" --label "$RUN" --gpu --processes \
  --expect-yolo --expect-obstacles
~~~

Dừng camera để đóng CSV, sau đó chạy tại terminal benchmark

~~~bash
ros2 run robot7dof_vision vision_driver_report "$HOME/${RUN}_depth.csv" \
  --events "$HOME/vision_bench/$RUN/events.jsonl" --out "$HOME/${RUN}_depth.json"
~~~

C chỉ chẩn đoán, không đạt tiêu chí thời lượng 300 s. Đối chiếu

- Trong summary.json, đọc node_metadata của /depth_pipeline và trường
  dds_rx_profile. bundled là XML đi kèm, custom là bản sao do người dùng
  chỉ định, inherited là môi trường ban đầu. skipped_existing và skipped_rmw
  nghĩa là profile mới bị bỏ qua. Đây là lựa chọn lúc launch, cần kiểm tra
  receive_limit_bytes để xác nhận dung lượng socket thực tế.
- Trong events.jsonl, nguồn udp_sockets ghi các khoảng lấy mẫu theo
  sample_elapsed_s tính từ lúc bắt đầu đo. So sánh drops_delta với khoảng
  cách callback của /depth_pipeline trong cùng thời gian. Bỏ qua delta null.
  Sự trùng hợp về thời gian chưa đủ để kết luận nguyên nhân.
- matched_depth_window trong báo cáo driver với depth_rates và ingress_health.
- network.udp_sockets.sockets trong summary.json. So sánh drops_delta/observed_s
  của depth_pipeline, color_enhance, camera_container và các tiến trình khác.
  Mỗi dòng theo PID, thời điểm tạo tiến trình và inode. Không cộng trùng socket
  dùng chung. null là thiếu dữ liệu. discontinuities báo gián đoạn hoặc reset.
  Số gói UDP rơi không tương đương số ảnh mất và không chỉ ra topic cụ thể.
- receive_limit_bytes lấy từ ss khi có quyền, là giá trị kernel báo, có thể
  khác kích thước yêu cầu. rx_queue_peak_bytes chỉ là đỉnh lấy mẫu thưa.
  network.udp_delta là toàn hệ thống. Không kết luận từ một số đếm riêng lẻ.
- Nếu drops giảm nhưng raw vẫn thấp, đối chiếu tuổi callback, khoảng cách stamp,
  KEEP_LAST, slot_overwrite, queue_ms và CPU từng tiến trình. Nếu tuổi tăng,
  thử lại với vision_dds_rx:=false. Không tăng hàng đợi hoặc bỏ capture_guard.
- Xem tốc độ ảnh thực vào Unity, CPU endpoint, pair_relaxed_skew, số cặp,
  độ lệch timestamp và tuổi Target. Nếu khác biệt nhỏ, lặp lại theo thứ tự đảo.

## T16-A/B — nghiệm thu

Tại terminal camera giữ hàm start_vision đã khai báo. Không ghi CSV.

~~~bash
V49=true
DDS=true
start_vision
~~~

Kiểm tra node_metadata có vision_v049, native_temporal, native_spatial,
native_projection và windowed_budget trên hai làn depth. native_min2 chỉ
bật ở Fast khi giảm mẫu 2 lần. Đợi TF, cảnh và phát hiện ổn định.

A giữ cảnh tĩnh. B di chuyển một vật cản trong vùng quan sát, dừng và đổi
chiều, không che vật gắp. Ghi mốc che khuất hoặc ra khỏi khung. Chạy riêng
từng lệnh trong terminal benchmark, giữ nguyên camera giữa hai lượt.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --label T16_A_v049 --gpu --processes --expect-yolo --expect-obstacles

ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --label T16_B_dynamic_v049 --gpu --processes --expect-yolo --expect-obstacles \
  --dynamic-obstacles
~~~

Giữ toàn bộ integration_checks T15, gồm Obstacle ≥25 Hz và P95 ≤100 ms,
Target ≥12 Hz và P95 ≤250 ms, scene OK 100%, tuổi đỉnh B ≤200 ms.
Đối chiếu sai số vật mẫu dưới 5 mm, biên và vật nhỏ. Lưu summary.json,
events.jsonl, log endpoint mỗi lượt, thêm CSV và báo cáo driver cho C.
Kết quả không xác nhận thời gian phanh, vòng STM32 hay khả năng tránh
vật động trên robot thật.

## Phạm vi thay đổi và đối chứng

- P0. vision_dds_rx yêu cầu 16 MiB cho bốn tiến trình Vision khi dùng
  Cyclone DDS. Không thay sysctl, driver, QoS hoặc biến môi trường toàn hệ thống.
  vision_v049 giảm sao chép khi xuất Image và giới hạn ảnh debug Target.
- P1. Giữ trần HD 12/8 Hz khi Fast chịu tải. Khi cửa sổ Fast đạt ≥24 Hz,
  ghi đè dưới 10%, trễ dưới 15% và không có đầu vào lỗi, cho phép 14/13 Hz,
  vẫn tôn trọng trần người dùng. Mất nguồn giữ 4 Hz. Màu theo mức 20/16/8 Hz.
  Khi đổi trần HD hoặc màu, bộ giới hạn giữ phần chu kỳ chưa dùng để
  tránh nhận thêm khung chỉ vì đổi trần.
  Nếu có màu cũ hợp lệ lệch tối đa 1/30 s, đợi tối đa 15 ms để tìm ảnh tốt
  hơn. Khi thiếu màu giữ thời gian chờ cũ. Không nới giới hạn lệch tối đa.
- P2. C++ xử lý min 2×2 và chọn giá trị theo thời gian. Giữ phép trộn của
  OpenCV, rút gọn mặt nạ median và dùng kernel lấp lỗ cho ảnh dưới 20% lỗ.
  Giảm mẫu 2×2 dùng SSE2 khi trình biên dịch hỗ trợ, giữ đường xử lý
  từng điểm cho phần dư và các kiến trúc khác. Đo preprocess_ms để kiểm
  tra bước giảm mẫu, sau đó đối chiếu filter_ms ở Fast và HD riêng. Cải thiện từng bước không bảo đảm giảm
  độ trễ toàn chuỗi.
- Trở về cấu hình C0 bằng ba tham số trong bảng. Không cần đổi engine,
  calibration hoặc firmware.
