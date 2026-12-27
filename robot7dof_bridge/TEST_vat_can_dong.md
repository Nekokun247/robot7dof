# Thử né vật cản động trên robot thật (28/12/2026)

Khoảng 50 phút, không nạp lại firmware. Dừng lại ngay ở bước nào không đạt và gửi log.

Chế độ `--online`: robot chạy bình thường; khi camera thấy vật **đang di chuyển** tới gần thì chuyển sang né trực tuyến. Không có `--online` thì robot chỉ dừng rồi lập lại đường, vật lao vào vẫn chạm được. Phần chọn hướng né là mã mới, **mới chạy trên robot ảo**.

**Chuẩn bị:** khối xốp nhẹ khoảng 60 x 60 x 200 mm (cao 150 mm thì tay lướt ngay phía trên) trên que dài ít nhất 50 cm. Tay kia luôn ở nút E-STOP. Chỉ đưa que vào vùng robot, không đưa tay. Làm xong `TEST_vat_can_that.md` bước 1–3 trước (cập nhật, nhịp camera, gia tốc dừng).

## 1. Chuyển giao khi không có vật cản (5 phút)

Ép robot chuyển sang điều khiển trực tuyến giữa đường, bàn trống.

```bash
mkdir -p ~/ketqua_dong
ROBOT7DOF_FORCE_HANDOFF_S=1.0 ros2 run robot7dof_bridge pick_place --scene R01_ban_trong --online --speed 0.3 --vision-gate off 2>&1 | tee ~/ketqua_dong/chuyen_giao.txt
```

✓ Có dòng `>> vật cản động tới gần`, robot dừng êm rồi đi tiếp tới `XONG`, không giật. Không có chữ `LỆNH GIẬT`.

## 1b. Robot thật né vật cản ẢO (10 phút)

Chưa có vật thật nào nên không thể đâm: chỉ kiểm robot thật có né êm không. **Tắt camera.launch.py** (hai nguồn vật cản sẽ lẫn nhau). Bàn trống, vật gắp ở **(470, 400)**, đặt lại sau mỗi lệnh. Script tự đưa tay về home rồi chạy ngay, không hỏi trước.

```bash
cd ~/ros2_ws/src/robot7dof/robot7dof_bridge
export OUT=~/ketqua_dong/vat_ao SYNC=0 SIMX="--rate 9.4" EXTRA="--speed 0.3 --vision-gate off"
bash test/exp_dynamic.sh cross_phai online 0.1
bash test/exp_dynamic.sh cross_trai online 0.1
bash test/exp_dynamic.sh stopmid_phai online 0.1
unset OUT SYNC SIMX EXTRA
```

✓ Cả ba: có dòng `>> vật cản động tới gần`, `"collision": false`, kết thúc `XONG`, tay không giật. Dòng `lệnh [28/12-1 ...]` ghi gia tốc lớn nhất khoảng 40-60 °/s², không có `LỆNH GIẬT` (bản trước 28/12: 114). Robot ảo cách vật 84-153 mm ở cùng các lệnh này.

### Thêm: vật tới lúc tay đang cúi gắp

Chạy sau khi ba lệnh trên đạt, cùng cách chuẩn bị (camera tắt, vật ở (470, 400)). Tay phải rút **thẳng lên** khỏi vật rồi mới né, không quệt đổ vật.

```bash
export OUT=~/ketqua_dong/luc_gap SYNC=0 SIMX="--rate 9.4" EXTRA="--speed 0.3 --vision-gate off" DIST=410
STEP="[3]" DELAY=1 bash test/exp_dynamic.sh pick_phai online 0.1      # đang hạ
mkdir -p $OUT/nhac; STEP="[6]" OUT=$OUT/nhac bash test/exp_dynamic.sh pick_phai online 0.1      # đang nhấc
unset OUT SYNC SIMX EXTRA DIST
```

✓ Vật thật không đổ, `"collision": false`, kết thúc `XONG`.

## 2. Tạm coi vật vào từ mép ảnh là đồ vật

Mặc định vật đi vào từ mép ảnh bị coi là **người**: robot đứng yên chứ không né. Muốn thấy né thì trong `robot7dof_bridge/config/bridge.yaml` sửa:

```yaml
    ssm_entering_is_human: false
```

Tắt rồi chạy lại `robot.launch.py`. **Thử xong phải sửa lại thành `true`.**

## 3. Vật cắt ngang, chậm (3 lượt)

Bật `camera.launch.py obstacles:=true` như bước 2 của `TEST_vat_can_that.md`. Chỉ đẩy khối từ hai bên (trước là cột nhôm, sau là đế robot), khoảng 10 cm mỗi giây:

- **từ bên phải** (phía y = 0): đẩy khi màn hình hiện `[7] mang vật`, qua khoảng x = 410;
- **từ bên trái** (phía y = 500): đẩy khi hiện `[2] tới điểm chờ`, qua khoảng x = 420.

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --note --log-dir ~/ketqua_dong/ngang --scene R01_ban_trong --vision-gate on --online --speed 0.3
```

✓ Có dòng `chủ động né ... s`, không chạm, cuối cùng `XONG`.

## 4. Vật đứng lại giữa đường (3 lượt)

Như bước 3 nhưng giữ khối xốp đứng yên giữa đường khoảng 3 giây rồi rút ra.

```bash
ros2 run robot7dof_bridge pick_loop -n 3 --confirm --note --log-dir ~/ketqua_dong/dung_lai --scene R01_ban_trong --vision-gate on --online --speed 0.3
```

✓ Robot tránh ra, chờ hoặc đi vòng, rồi `XONG`.

## 5. Tốc độ thường (5 lượt)

Chỉ làm khi bước 3 và 4 không chạm lần nào.

```bash
ros2 run robot7dof_bridge pick_loop -n 5 --confirm --note --log-dir ~/ketqua_dong/ngang_05 --scene R01_ban_trong --vision-gate on --online --speed 0.5
```

✓ 0/5 chạm.

**Không thử** vật lao thẳng vào tay ở 0.2 m/s trở lên: trên robot ảo ca đó còn chạm được, vì khớp không quay kịp.

## 6. Gửi lại

```bash
ros2 run robot7dof_bridge results_table ~/ketqua_dong/*/ --csv ~/ketqua_dong/bang.csv
cd ~ && tar czf ketqua_dong.tar.gz ketqua_dong
```

Đạt cả năm bước thì tôi sẽ đề nghị bật `--online` làm mặc định.
