# Kiểm sai số camera - robot bằng động tác gắp (v0.3.3, 25/12/2026)

`verify_calib` có thêm `mode:=grip`. Camera đo tâm marker, robot tự tới đúng tọa độ đó và kẹp vật bạn đặt ở tâm marker. Vật bị ngón kẹp đẩy
đi bao nhiêu thì camera và robot lệch nhau bấy nhiêu. Mới chạy trên robot ảo với camera giả, chưa chạy trên robot thật.

## Cập nhật

```bash
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd ~/ros2_ws && colcon build --packages-select robot7dof_vision robot7dof_bridge --symlink-install && source install/setup.bash
```

Mở lại các launch sau khi cập nhật.

## Chuẩn bị

- Vật thử: hộp vuông hoặc trụ đứng, đáy phẳng, cứng. Rộng 18-36 mm, tốt nhất khoảng 30 mm (hẹp hơn marker 37.5 mm để còn thấy viền). Cao 20-200 mm.
- Marker 40-43 nằm phẳng, cạnh song song mép ván. Marker 41 ở (525, 445) nằm ngoài tầm với khi tay thẳng đứng: dời vào gần đế robot.
- Trên ván chỉ có marker, chưa đặt vật. Robot ở home. Tay để sẵn ở nút E-stop.

## Chạy

```bash
# cửa sổ 1
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0
# cửa sổ 2 (cần obstacles:=true: với robot thật, robot chỉ chạy khi luồng vật cản camera còn tươi)
ros2 launch robot7dof_vision camera.launch.py obstacles:=true
# cửa sổ 3
mkdir -p ~/v033_test
PYTHONUNBUFFERED=1 ros2 run robot7dof_vision verify_calib --ros-args -p mode:=grip 2>&1 | tee -i ~/v033_test/grip.txt
```

1. Nhập chiều cao vật, rồi bề rộng vật (mm).
2. Với từng marker: đặt vật đúng tâm marker (viền marker hở đều bốn phía), cạnh vật song song mép ván, **rút tay ra**, Enter.
3. Robot kẹp hai lần, dọc trục y rồi dọc trục x, nhả vật và về home.
4. Đo vật lệch khỏi tâm marker, nhập `dx dy` (mm). Dấu theo thước trên ván: vật dời về phía số lớn hơn là dương.
   Cách đo: lệch theo một trục = (viền hở phía số nhỏ − viền hở phía số lớn) / 2.
5. Gõ `s` để bỏ qua một marker. Ctrl+C: robot dừng tại chỗ.

TCP kẹp sâu 25 mm dưới mặt trên vật; vật thấp hơn 35 mm thì đầu ngón dừng ở 10 mm trên mặt ván.

## Đọc kết quả

`robot − camera` là tâm marker theo robot trừ tâm marker theo camera.

| Kết quả | Nghĩa |
|---|---|
| Từng marker ≤ 5 mm | Đạt cho gắp với khe hở hiện có (kẹp mở 50 mm) |
| Các marker lệch gần giống nhau, "trừ lệch chung" còn nhỏ | Lệch gốc giữa camera và robot, bù bằng một phép dời |
| Mỗi marker lệch một kiểu | Sai động học robot, home khớp, hoặc marker đặt không phẳng; không bù bằng phép dời được |

Độ chính xác của phép đo là độ chính xác đặt vật và đọc thước, khoảng 0.5-1 mm. Số đo gồm cả độ lệch tâm của kẹp, đúng như lúc gắp thật.
Hiệu chuẩn không tự đổi. Gửi lại `~/v033_test/grip.txt` để quyết định có bù hay không.
