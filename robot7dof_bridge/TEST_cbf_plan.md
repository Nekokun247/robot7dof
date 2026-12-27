# Thử bộ lập đường CBF-QP bản 2: uốn đường + hãm ở chỗ cong (25/12/2026)

**Không nạp lại firmware.** Khoảng 25 phút. Đã thử trên robot 25/12: 14/14 lượt đạt; từ đó `cbf+plan` là mặc định, muốn bộ cũ thì thêm `--global ompl+cbf`.

Lần thử trước (S01, 5 + 5 lượt) đều đạt, nhưng log bám quỹ đạo cho thấy đường `ompl+cbf` có 4/15 đoạn đi xa làm đầu công cụ lệch 8–25 mm.

| Thay đổi | Áp dụng cho | Mục đích |
|---|---|---|
| Hãm lại ở chỗ cong để không vượt gia tốc driver | **cả hai chế độ** | hết lệch 8–25 mm |
| Uốn cả đường thành một đường cong trơn, chọn đường chạy nhanh nhất | `cbf+plan` | ngắn hơn, xa vật cản hơn |

Để trống quanh tay máy, tay ở gần nút E-STOP.

## 1. Cập nhật (launch đang tắt)

```bash
mkdir -p ~/plan2_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

✓ Không có dòng `Failed`.

## 2. Robot ảo, xem đường mới

```bash
ros2 launch robot7dof_bridge robot.launch.py sim:=true
```

Terminal 2 (đã `source`):

```bash
ros2 run robot7dof_bridge pick_place --scene S01_tuong_chan --global cbf+plan 2>&1 | tee ~/plan2_test/2_sim_S01.txt
ros2 run robot7dof_bridge pick_place --scene S02_tru_tron --global cbf+plan 2>&1 | tee ~/plan2_test/2_sim_S02.txt
```

✓ Có dòng `uốn đường: dài ...`, cả hai kết thúc bằng `XONG`, đường trong RViz là một vòng cung liền. Xong thì tắt launch.

## 3. Robot thật, một lượt chậm (chưa dựng vật cản)

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/plan2_test/3_launch.txt
```

Terminal 2. Dựng đứng vật thật (hộp 28x28x92 mm) tại (470, 430):

```bash
ros2 run robot7dof_bridge pick_place --scene S01_tuong_chan --global cbf+plan --speed 0.3 2>&1 | tee ~/plan2_test/3_cham.txt
```

✓ `XONG`.

## 4. So hai chế độ, mỗi chế độ 5 lượt

Dùng `--speed 0.7` để so được với lần trước. Sau mỗi lượt đặt vật về chỗ cũ rồi Enter.

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --confirm --log-dir ~/plan2_test/moi --scene S01_tuong_chan --vision-gate off --speed 0.7 --global cbf+plan
ros2 run robot7dof_bridge pick_loop -n 5 --confirm --log-dir ~/plan2_test/cu  --scene S01_tuong_chan --vision-gate off --speed 0.7 --global ompl+cbf
```

✓ 5/5 ở cả hai, và lệnh dưới đây không in dòng nào có `đầu công cụ` từ 2 mm trở lên:

```bash
grep -oE "J[1-6] [0-9.]+° \(điểm [0-9]+\), đầu công cụ [0-9.]+ mm" ~/plan2_test/3_launch.txt | awk '{for(i=1;i<=NF;i++) if($i=="mm" && $(i-1)>=2) print}'
```

## 5. Kịch bản khó hơn: trụ tròn, 3 lượt

Vật thật dựng đứng tại (470, 420), xoay 30°. Trụ (chỉ trong phần mềm): bán kính 20, cao 200, tâm (420, 360).

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --log-dir ~/plan2_test/S02 --scene S02_tru_tron --vision-gate off --speed 0.7 --global cbf+plan
```

✓ 3/3.

## 6. Có tường xốp thật (chỉ khi bước 4 đạt)

Dựng tường 220 x 40 x 180 mm, tâm tại (450, 260). Chạy lại lệnh đầu của bước 4 với `-n 3 --log-dir ~/plan2_test/tuong`.

✓ 3/3, tay và vật không chạm tường.

## 7. Mất camera lúc đang chạy (bộ điều khiển từ 25/12-1)

Không dựng vật cản. Camera đang chạy ở terminal riêng (`camera.launch.py` có `obstacles:=true`), tay để sẵn ở nút dừng.

```bash
ros2 run robot7dof_bridge pick_place --scene S01_tuong_chan --global cbf+plan --speed 0.3 --vision-gate on 2>&1 | tee ~/plan2_test/7_mat_camera.txt
```

Khi tay đang mang vật đi (bước [7]), nhấn Ctrl+C ở terminal camera.

✓ Khoảng 1–2 s sau robot dừng, có dòng `!! mất luồng camera (...) ở .. % đường -> DỪNG, chờ camera rồi lập lại`. Chờ thêm 3 s không có camera thì chương trình kết thúc bằng `DỪNG`, robot đứng yên.

## Gửi lại cho tôi

```bash
cp ~/robot7dof_logs/track.jsonl ~/plan2_test/; cd ~ && tar czf plan2_test.tar.gz plan2_test
```
