# Vision v0.4.0a — sửa lỗi báo cáo và đo CPU theo tiến trình

Bản vá của v0.4.0, không thay đổi thuật toán camera, YOLO, depth, robot mask,
ngưỡng, firmware hay cấu hình hiệu chuẩn. Phiên bản package ROS vẫn là 0.4.0;
v0.4.0a là tên bản vá. Kiểm tra --help có --processes để xác nhận đã cập nhật.

- Các topic status và system dùng Stream.event() với thời gian nhận monotonic,
  không tạo timestamp thu ảnh giả. Summary xử lý cả stream rỗng, chỉ có một mẫu,
  thiếu mốc nhận và các mẫu trùng thời gian.
- --processes đọc /proc định kỳ trong worker tài nguyên, không đăng ký ảnh.
  CPU tính từ chênh lệch user+system ticks của cùng PID và starttime;
  100% là một logical CPU, có thể vượt 100% khi nhiều luồng chạy đồng thời.
  RSS là bộ nhớ resident, không cộng RSS để suy ra RAM toàn hệ vì shared memory.
  Chỉ ghi comm, PID, starttime và tên node remap hợp lệ nếu có, không ghi toàn bộ argv.
- GPU/CPU toàn hệ là chỉ số Linux/WSL hoặc GPU, không phải tải toàn Windows.
  Mẫu GPU có thể không có nếu nvidia-smi không hỗ trợ. Mỗi mẫu tài nguyên
  được dùng tối đa một lần, không lặp dữ liệu cũ khi lệnh GPU chạy chậm.
- summary.json có danh sách processes xếp theo CPU trung bình trên các khoảng
  lấy mẫu hợp lệ, không giả định process chưa tồn tại có CPU bằng 0.
  events.jsonl có các mẫu process riêng, cùng dữ liệu benchmark hiện tại.

## Chạy trên workspace chính (gpt/main)

```bash
cd ~/ros2_ws/src/robot7dof
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
ros2 run robot7dof_vision vision_benchmark --help
```

Dùng terminal mới, không source vision040_overlay. Khởi động camera theo lệnh
hiện tại, giữ nguyên tham số, và chạy benchmark ở terminal riêng:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 \
  --label T01_static --gpu --processes --expect-yolo --expect-obstacles
```

Nếu chưa mở robot/vision_scene_sync, missing_expected có thể báo thiếu
/vision_scene_sync/status; hai luồng camera vẫn đo được. Chạy camera đứng yên,
giữ nguyên ánh sáng/cảnh; không bật --images để tránh tăng tải DDS.

Gửi summary.json. Nếu báo cáo cũ lỗi tại bước tổng hợp, events.jsonl cũ
vẫn có thể đã được ghi đầy đủ; lưu lại và gửi nếu cần phân tích.
Kiểm thử thuần Python: 9 test PASS. Chưa kiểm thử ROS 2 và camera thật.
