# Thử bộ lập đường CBF-QP ba tầng, không OMPL (25/12/2026)

**Không nạp lại firmware.** Khoảng 25 phút. Mặc định vẫn là `ompl+cbf`; chế độ mới chỉ chạy khi có `--global cbf+plan`.

| Tầng | Khi nào | Cách làm |
|---|---|---|
| 1 | luôn thử trước | CBF-QP đi thẳng tới đích |
| 2 | tầng 1 kẹt ở tường | CBF-QP đi qua một điểm vòng: qua trên, vòng bên hoặc thu tay |
| 3 | tầng 2 cũng kẹt | cây tìm kiếm hai đầu, mỗi nhánh do CBF-QP lái |

Để trống quanh tay máy, tay ở gần nút E-STOP.

## 1. Cập nhật (launch đang tắt)

```bash
mkdir -p ~/cbfplan_test
cd ~/ros2_ws/src/robot7dof && git switch claude/main && git pull origin claude/main 2>&1 | tail -2
cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -2 && source install/setup.bash
```

✓ Không có dòng `Failed`.

## 2. Robot ảo

```bash
ros2 launch robot7dof_bridge robot.launch.py sim:=true
```

Terminal 2 (đã `source`):

```bash
ros2 run robot7dof_bridge pick_place --scene S01_tuong_chan --global cbf+plan 2>&1 | tee ~/cbfplan_test/2_sim.txt
```

✓ Có dòng `lập đường CBF-QP, không OMPL: thẳng bị chặn -> tầng 2, ...` ở bước [7], và kết thúc bằng `XONG`.
Xem đường đi trong RViz: tay phải vòng qua hẳn tường. Thấy lạ thì dừng ở đây, gửi log. Xong thì tắt launch.

## 3. Robot thật, CHƯA đặt tường

Bàn trống, chỉ đặt khối 30x30x50 mm tại (470, 430). Tường chỉ có trong phần mềm.

```bash
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/cbfplan_test/3_launch.txt
```

Terminal 2, chạy chậm một lượt trước:

```bash
ros2 run robot7dof_bridge pick_place --scene S01_tuong_chan --global cbf+plan --speed 0.3 2>&1 | tee ~/cbfplan_test/3_cham.txt
```

✓ `XONG`, tay vòng qua chỗ tường ảo.

## 4. So hai chế độ, mỗi chế độ 5 lượt

Sau mỗi lượt, đặt khối về (470, 430) rồi Enter.

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --confirm --log-dir ~/cbfplan_test/moi --scene S01_tuong_chan --vision-gate off --global cbf+plan
ros2 run robot7dof_bridge pick_loop -n 5 --confirm --log-dir ~/cbfplan_test/cu  --scene S01_tuong_chan --vision-gate off --global ompl+cbf
```

✓ 5/5 ở cả hai. Trên robot ảo mỗi chu trình khoảng 30 s ở cả hai chế độ.

## 5. Có tường thật (chỉ khi bước 4 đạt)

Dựng tường xốp 220 x 40 x 180 mm, tâm tại (450, 260). Chạy lại lệnh đầu của bước 4 với `--log-dir ~/cbfplan_test/tuong`, `-n 3`.

✓ 3/3, tay không chạm tường.

## Gửi lại cho tôi

```bash
cp ~/robot7dof_logs/track.jsonl ~/cbfplan_test/; cd ~ && tar czf cbfplan_test.tar.gz cbfplan_test
```

Kèm một câu nhận xét: đường của chế độ mới có mượt và hợp lý bằng chế độ cũ không.
