# Kiểm sai số camera - robot bằng động tác tiếp cận (v0.3.4, 25/12/2026)

`verify_calib mode:=approach`: camera đo tâm marker, robot hạ kẹp **mở** xuống quanh vật đặt ở tâm marker rồi đứng yên, **không kẹp**. Bạn đo khe hở
hai bên vật; khe lệch bao nhiêu thì camera và robot lệch nhau bấy nhiêu. Thay cho `mode:=grip` của v0.3.3 (có đóng ngón, dễ làm móp hộp giấy);
gõ `mode:=grip` nay cũng chạy chế độ không kẹp này. Mới chạy trên robot ảo với camera giả, chưa chạy trên robot thật.

## Cập nhật

```bash
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main
cd ~/ros2_ws && colcon build --packages-select robot7dof_vision robot7dof_bridge --symlink-install && source install/setup.bash
```

Mở lại các launch sau khi cập nhật.

## Chuẩn bị

- Vật thử: hộp vuông hoặc trụ đứng, đáy phẳng, rộng 18-36 mm (28 mm là hợp: còn thấy viền marker 37.5 mm, khe hở mỗi bên khoảng 11 mm). Lần đầu dùng khối xốp hoặc hộp bỏ đi. Cao 20-200 mm.
- Marker 40-43 nằm phẳng, cạnh song song mép ván. Marker 41 ở (525, 445) nằm ngoài tầm với khi tay thẳng đứng: dời vào gần đế robot.
- Trên ván chỉ có marker, chưa đặt vật. Robot ở home. Tay để sẵn ở nút E-stop.

## Chạy

```bash
# cửa sổ 1
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0
# cửa sổ 2 (cần obstacles:=true: với robot thật, robot chỉ chạy khi luồng vật cản camera còn tươi)
ros2 launch robot7dof_vision camera.launch.py obstacles:=true
# cửa sổ 3
mkdir -p ~/v034_test
PYTHONUNBUFFERED=1 ros2 run robot7dof_vision verify_calib --ros-args -p mode:=approach 2>&1 | tee -i ~/v034_test/approach.txt
```

1. Nhập chiều cao vật, rồi bề rộng vật (mm, Enter = 28).
2. Với từng marker: đặt vật đúng tâm marker (viền marker hở đều bốn phía), cạnh vật song song mép ván, **rút tay ra**, Enter.
3. Robot dừng khi đầu ngón còn cao hơn mặt trên vật 10 mm. Nhìn từ hai phía: hai ngón nằm hẳn ra ngoài hai bên vật thì Enter để hạ tiếp;
   không thì gõ `s`, robot rút lên.
4. Robot hạ xuống quanh vật và đứng yên. Đo khe từ mặt trong ngón tới vật ở hai bên, nhập `khe_phía_số_nhỏ khe_phía_số_lớn` (mm, theo thước trên ván).
   Đừng đẩy vật khi đo. Rút tay ra rồi mới Enter: robot rút thẳng lên ngay.
5. Robot xoay 90° và làm lại cho trục kia, rồi về home.
6. `s` = bỏ qua. Ctrl+C: robot dừng tại chỗ.

Đầu ngón dừng sâu 25 mm dưới mặt trên vật; vật thấp hơn 35 mm thì dừng ở 10 mm trên mặt ván. Công cụ báo khi hai khe cộng bề rộng vật
không ra khoảng 50 mm (đo hoặc nhập nhầm), và bỏ số đo khi ngón đã chạm vật.

## Đọc kết quả

`robot − camera` là tâm marker theo robot trừ tâm marker theo camera.

| Kết quả | Nghĩa |
|---|---|
| Từng marker ≤ 5 mm | Đạt cho gắp với khe hở hiện có (kẹp mở 50 mm) |
| Các marker lệch gần giống nhau, "trừ lệch chung" còn nhỏ | Lệch gốc giữa camera và robot, bù bằng một phép dời |
| Mỗi marker lệch một kiểu | Sai động học robot, home khớp, hoặc marker đặt không phẳng; không bù bằng phép dời được |

Độ chính xác của phép đo là độ chính xác đặt vật và đọc thước, khoảng 0.5-1 mm. Số đo gồm cả độ lệch tâm của kẹp.
Hiệu chuẩn không tự đổi. Gửi lại `~/v034_test/approach.txt` để quyết định có bù hay không.
