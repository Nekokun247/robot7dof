# Đo với vật cản thật: số liệu cho luận văn (26/12/2026)

Khoảng 60–70 phút, không nạp lại firmware. Có thể dừng sau bất kỳ bước nào.

Kết quả là một bảng gồm tỉ lệ thành công, số lần chạm, khe hở nhỏ nhất, thời gian dừng. Ngoài ra đo hai thông số mà tầng an toàn đang dùng giá trị ước lượng: `a_dừng` và `T_r`.

**Chuẩn bị:** tường xốp 220 x 40 x 180 mm, gắn vào một que dài ít nhất 50 cm. Thước. Vật thật 28x28x92 mm. Tay kia luôn ở nút E-STOP; **chỉ đưa que vào vùng robot, không đưa tay**.

## 1. Cập nhật (launch đang tắt)

```bash
mkdir -p ~/ketqua
cd ~/ros2_ws/src/robot7dof && git pull origin claude/main
cd ~/ros2_ws && colcon build --symlink-install --packages-select robot7dof_bridge robot7dof_vision && source install/setup.bash
```

✓ Không có dòng `Failed`.

## 2. Vì sao camera chỉ còn 9 Hz (5 phút, robot chưa cần bật)

Lần A, chỉ có camera:

```bash
ros2 launch robot7dof_vision camera.launch.py filter:=false enhance:=false tf:=false
# terminal 2
ros2 run robot7dof_vision camera_rate 2>&1 | tee ~/ketqua/camera_A.txt
```

Tắt launch camera. Lần B, đủ mọi thứ; **để nguyên hai launch này cho các bước sau**:

```bash
# terminal 1
ros2 launch robot7dof_bridge robot.launch.py port:=/dev/ttyACM0 2>&1 | tee ~/ketqua/launch.txt
# terminal 3
ros2 launch robot7dof_vision camera.launch.py obstacles:=true
# terminal 2
ros2 run robot7dof_vision camera_rate 2>&1 | tee ~/ketqua/camera_B.txt
```

✓ Cuối mỗi lần có mục `KẾT LUẬN`. Lần B có thêm dòng `T_r = ... ms`.

| Kết luận | Làm gì |
|---|---|
| A đã tụt ở driver / USB | cắm thẳng vào cổng USB 3 của máy, bỏ bộ chia; thử `usbipd detach` rồi `attach` lại, đo lại A |
| A đủ nhịp, B tụt | máy quá tải khi chạy đủ node: gửi tôi cả hai tệp |

## 3. Gia tốc dừng (3 phút)

Trên bàn không có gì. Đế quay 40° rồi quay về, bị lệnh dừng giữa đường.

```bash
ros2 run robot7dof_bridge stop_test --joint 1 --deg 40 --dur 2.5 --repeat 6 2>&1 | tee ~/ketqua/stop_J1.txt
```

✓ Dòng cuối `a_dừng nhỏ nhất ... m/s²`. Đang dùng 0.5: đo ra **nhỏ hơn** 0.5 thì dừng ở đây và báo tôi.

## 4. Vật cản tĩnh, tường khai báo trong kịch bản (10 lượt)

Dựng tường tại tâm (450, 260), cạnh 220 theo trục x. Vật tại (470, 430).

```bash
ros2 run robot7dof_bridge pick_loop -n 10 --confirm --note --log-dir ~/ketqua/tinh_khai_bao --scene S01_tuong_chan --speed 0.7
```

Sau mỗi lượt chương trình hỏi có chạm không và khe hở nhỏ nhất (ước bằng mắt so với thước; không đo thì Enter).

✓ 10/10, chạm 0/10.

## 5. Vật cản tĩnh, chỉ camera thấy (10 lượt)

Tường để nguyên chỗ cũ, nhưng chương trình không được báo trước.

```bash
ros2 run robot7dof_bridge pick_loop -n 10 --confirm --note --log-dir ~/ketqua/tinh_camera --scene R01_ban_trong --vision-gate on --speed 0.7
```

✓ 10/10, chạm 0/10. Trước lượt đầu, xem RViz phải có khối `cam_obs_*` trùng với tường; không có thì đừng chạy.

## 6. Vật cản bán tĩnh (10 lượt)

Bỏ tường ra. Khi màn hình hiện `[7] mang vật ...`, dùng que đặt tường vào (450, 260) rồi rút que. Lượt đầu chạy chậm:

```bash
ros2 run robot7dof_bridge pick_loop -n 1 --note --log-dir ~/ketqua/ban_tinh_cham --scene R01_ban_trong --vision-gate on --speed 0.3
ros2 run robot7dof_bridge pick_loop -n 10 --confirm --note --log-dir ~/ketqua/ban_tinh --scene R01_ban_trong --vision-gate on --speed 0.5
```

✓ Có dòng `!! Planning Scene đổi ... -> DỪNG`, robot đi vòng rồi `XONG`. Không có dòng đó nghĩa là đặt muộn quá, robot đã đi qua: ghi lại số lượt.

## 7. Vật cản chắn hẳn rồi rời đi (3 lượt, tính năng mới)

Như bước 6, nhưng dựng tường **sát phía trên chỗ thả** (390, 80), giữ khoảng 8 giây rồi nhấc ra.

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --note --log-dir ~/ketqua/cho_vat_di --scene R01_ban_trong --vision-gate on --speed 0.5
```

✓ Robot đứng yên, in `có vật cản mới` và `đứng yên chờ`, sau khi nhấc tường ra thì tự đi tiếp tới `XONG`. Chờ quá 45 giây thì chương trình kết thúc bằng `DỪNG`, đó là chủ ý.

## 8. Lập bảng và gửi lại

```bash
ros2 run robot7dof_bridge results_table ~/ketqua/*/ --csv ~/ketqua/bang.csv
cp ~/robot7dof_logs/track.jsonl ~/ketqua/; cd ~ && tar czf ketqua.tar.gz ketqua
```

✓ Mỗi thư mục một dòng. Gửi tôi `ketqua.tar.gz`.
