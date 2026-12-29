# Vision v0.4.7 — T14 trên ROS 2 Jazzy / WSL2

T13-B có metadata v0.4.6. Dùng cùng dây USB, TF, cấu hình Unity,
Bridge, các dịch vụ và cảnh của T13-B. Giữ robot đứng yên, khóa chuyển
động trong cả hai bài đo. Không thêm subscriber ảnh hay --images.

## Chuẩn bị

Dừng launch cũ, mở terminal mới ngoài venv. Cần g++ và python3-dev
cho Python hệ thống. Build từ đúng workspace gpt/main.

~~~bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
python3 -c 'from robot7dof_vision._projection import project; print(project)'
ros2 run robot7dof_vision vision_engine --version
export YOLO_VENV="$HOME/venvs/yolo"
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true \
  yolo_backend:=trt hd_threads:=3 fast_threads:=2 dynamic_obstacles:=true \
  align:=sw capture_guard:=true yolo_overlap:=true camera_image_qos:=default color_rate:=0
~~~

Chỉ chạy tiếp nếu import thành công và phiên bản là 0.4.7.
Nếu thiếu compiler hoặc Python.h, cài build-essential và python3-dev rồi build lại.
Không cần export lại engine. Đối chứng v0.4.6 bằng cách thay dynamic_obstacles:=true
bằng depth_isolated:=true. Các chế độ cũ vẫn chạy NumPy khi thiếu extension.

## T14-A và T14-B

Mở terminal khác sau khi toàn bộ dịch vụ ổn định. Giữ một mục tiêu gắp cố định.

~~~bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --label T14_A_v047 --gpu --processes --expect-yolo --expect-obstacles
~~~

T14-A dùng cảnh tĩnh. Kiểm tra summary.json, 21 điều kiện cũ, đặc biệt
obstacle >=25 Hz, P95 <=100 ms, scene_ok_fraction = 1, target >=12 Hz.
Đối chiếu raw ingress, stale_filter_output_skip, slot_overwrite, effective_hd_hz,
native_projection=true và hd_nice_registration, hd_nice_filter ở HD.
Nếu thiếu TF, mất luồng hoặc scene lỗi, xử lý trước khi thử chuyển động robot.

T14-B giữ nguyên tải, di chuyển một vật cản riêng biệt qua lại trong trường
nhìn theo nhiều hướng, có dừng và đổi chiều, tránh che mục tiêu.
Giữ cơ cấu chấp hành bất động. Ghi mốc đổi chiều để đối chiếu JSONL.

~~~bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 10 \
  --label T14_B_dynamic_v047 --gpu --processes --expect-yolo --expect-obstacles \
  --dynamic-obstacles
~~~

T14-B giữ các điều kiện cũ, thêm 4 điều kiện thử nghiệm. Tuổi đỉnh <=200 ms
(tuổi lúc nhận cộng khoảng chờ đến mẫu kế hoặc cuối bài, kể cả thời gian
đợi mẫu đầu), 0 lỗi timestamp, ít nhất 30 khung có vật chuyển động nhìn thấy,
0 khung chuyển động nhìn thấy thiếu vận tốc world hữu hạn khác 0.
Không có mẫu trước cửa sổ nên khoảng đầu chỉ đo thời gian chờ.
Đây là bằng chứng có tín hiệu, chưa đo recall, độ đúng vận tốc, độ trễ
phản ứng CBF-QP hay quãng phanh. Không dùng PASS để cấp phép chuyển động.

## Các thay đổi có thể ảnh hưởng vận hành

* Căn ảnh Fast và HD dùng C++ nhả GIL, cùng LUT, bias, offset và cách xử lý
  va chạm pixel theo dải như trước. Các bước lọc vẫn dùng OpenCV.
* Linux giảm ưu tiên hai luồng HD xuống nice tối thiểu 4 nếu được phép.
  Fast, driver camera, Unity và Bridge giữ chính sách lập lịch hiện tại.
* Khi Fast tiếp tục quá tải sau mức 2, mức 3 giới hạn HD 4 Hz và màu 8 Hz.
  Phục hồi từng mức sau 60 mẫu tốt. Có thể trượt chỉ tiêu target khi giảm tải.
  Không đổi timestamp, giới hạn tuổi, giao thức UART/CAN hay bộ điều khiển.
* Bridge còn kiểm tra tuổi scene riêng. Tín hiệu scene hợp lệ không thay thế
  kiểm tra tuổi dữ liệu tại vòng điều khiển cục bộ.

## Kiểm tra bổ sung sau bản sửa P0/P1

* Build lại extension C++ sau khi cập nhật. Cả C++ và NumPy đều loại
  mẫu 0, 65535 và độ sâu sau làm tròn ngoài 1–65534 mm trước khi ghi
  pixel. Kiểm tra với hai điểm chiếu cùng pixel, một điểm thật ở 800 mm
  và một mẫu 65535 có hệ số 1,01. Kết quả phải là 800 mm.
* Trong chế độ dynamic, trước mẫu Fast đầu tiên hoặc khi Fast ngừng
  cập nhật quá 0,5 s, HD bị giới hạn tối đa 4 Hz. Sau gián đoạn,
  kiểm tra HD duy trì giới hạn và tăng lên tối đa 8 Hz sau 60 mẫu tốt.
  Giới hạn áp dụng khi luồng HD vẫn nhận được dữ liệu. Không ngắt
  camera trong cửa sổ đo T14-A/B để thử tình huống này.
