# Độ rơ J1: đo riêng và khử bằng phần mềm (25/12/2026)

## Kết quả trên robot thật tới giờ

Quy sai số ở các marker về góc xoay J1 (TCP thật so với TCP tính):

| Lần đo | Marker | J1 vào đích | Xoay J1 khớp nhất | Phần dư |
|---|---|---|---|---|
| v0.3.4 | 42 (J1 khoảng +48°) | chiều dương | 0.00° | ≤ 0.2 mm |
| v0.3.4 | 43 (J1 khoảng -28°) | chiều âm | +0.27° | ≤ 0.6 mm |
| v0.3.5 | 42, chỉ đo y | chiều dương | 0.00° | |
| v0.3.5 | 40 (J1 khoảng -44°) | chiều dương | +0.57° | ≤ 0.1 mm |
| v0.3.5 | 43 | chiều dương | +0.71° | ≤ 0.5 mm |

Sai số là xoay thuần quanh J1, nhưng vào đích theo chiều dương KHÔNG làm nó về 0 ở phía J1 âm. Vì vậy `pick.j1_takeup` mặc định là **0 (tắt)**
cho tới khi có số đo của chế độ `j1` dưới đây.

## Đo riêng J1 (`mode:=j1`)

Một vật dán chặt trên ván, robot vào cùng một đích 4 lần: dương, âm, dương, âm. Chỉ so các lần với nhau, nên sai số camera và chỗ đặt vật
không ảnh hưởng.

```bash
mkdir -p ~/v036_test
PYTHONUNBUFFERED=1 ros2 run robot7dof_vision verify_calib --ros-args -p mode:=j1 2>&1 | tee -i ~/v036_test/j1.txt
```

1. Trên ván chỉ có marker. Gõ `s` ở marker 40 và 41, đo ở 42 và 43.
2. Đặt vật gần tâm marker, cạnh song song mép ván, **dán băng keo hai mặt**. Vật xê dịch thì cả lượt đo hỏng.
3. Lần 1 robot dừng phía trên cho bạn nhìn, Enter mới hạ. Ba lần sau hạ thẳng, vì cùng đích.
4. Mỗi lần đo hai khe theo trục được hỏi, chính xác 0.5 mm. Rút tay ra rồi Enter.

| Kết quả | Nghĩa | Làm gì |
|---|---|---|
| cùng chiều lệch ≤ 0.5 mm, chênh âm, giống nhau ở hai marker | rơ kéo theo, lặp lại tốt | bật `j1_takeup`, chọn dấu theo gốc 0 |
| cùng chiều lệch ≤ 0.5 mm, chênh gần 0 | không phải rơ theo chiều quay: có lực kéo J1 về một phía (dây cáp, đế nghiêng) | bù góc theo J1, hoặc xử lý dây |
| cùng chiều lệch > 1 mm | trục trôi tự do trong khe, hoặc mặt bích / vít lỏng | cơ khí trước, phần mềm không sửa được |

## Khử rơ bằng phần mềm (đang tắt)

`--j1-takeup 1` của `pick_place`, `pick.j1_takeup` trong file kịch bản, hoặc `-p j1_takeup_deg:=1.0` của `verify_calib mode:=approach`: J1 quay
chậm 1° theo một chiều phía trên vật, rồi đứng yên khi hạ. Dấu là chiều vào đích.
