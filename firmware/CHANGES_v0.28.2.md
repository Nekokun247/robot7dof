# Firmware v0.28.2 — bus servo im lặng khi gripper chạy

## Dữ kiện (v0.28.1 + gripper 800 ms, 22/12/2026)

- Chạy hơn 20 lượt gắp thả, treo ở 2281 s (lần trước, 400 ms: 604 s). Mỗi cấu hình mới có 1 lần treo: chưa đủ để nói 800 ms tốt hơn.
- Lại đúng lúc NHẢ vật (lệnh 1952). Lần này đọc được gripper ở 2100 (từ ~2146) trước khi chết: nó đã chạy khoảng 0.2-0.3 s.
  → "treo ngay lúc khởi động" ghi ở CHANGES_v0.28.1.md mục 5 là chưa đúng; đúng hơn là "trong lúc gripper đang chạy".
- J7 đứng yên chết trước. UART servo của MCU có ne = 6 (lỗi nhiễu).
- Trong lúc gripper chạy, MCU v0.28.1 vẫn đọc hai servo, mỗi servo khoảng 50 ms một lần.

## Giả thuyết đang thử (chưa chứng minh)

Nhiễu lúc motor gripper chạy làm hỏng byte trên dây DAT; bộ thu UART trong hai servo kẹt ở trạng thái lỗi. Cả hai nghe chung dây nên cùng điếc.

## Thay đổi

- `SERVO_GRIP_QUIET_MS 100`: từ lúc gửi lệnh gripper tới T + 100 ms, MCU không đọc vị trí và không bù J7. Chỉ còn điểm quỹ đạo J7 và lệnh PC.
- Trong cửa sổ đó trạng thái online giữ như lúc bắt đầu; servo chết giữa chừng được báo ngay sau cửa sổ.
- Trạng thái gripper vẫn được kết luận bằng vị trí đọc về sau khi chạy xong.

Kiểm trên máy tính: 0 khung phát trong 20 lần gripper chạy, 60 hạt ngẫu nhiên đạt, build 0 cảnh báo. **Chưa chạy trên robot.**
Nếu vẫn treo: giả thuyết này sai hoặc chưa đủ, còn lại là nguồn / GND; khi đó cần tụ và dây EN để tự tắt / bật nguồn servo.

## Kết quả trên robot (22/12/2026): VẪN TREO

- Treo ở 580 s, bước 9 của pick_place (nhả vật), lệnh 1952, lần đọc cuối 2147. Người dùng xác nhận: luôn treo ở bước 9.
- Giữ bus im lặng khi gripper chạy không ngăn được. Giả thuyết "đọc vị trí lúc có nhiễu làm kẹt UART" không đủ; ba lần đoán về
  phía giao tiếp đều không đúng.
- Bước 9 khác bài `servo_stress` (80 lần gripper chạy, không treo) ở: tư thế tay (chỗ thả), J7 ~1640-1694, gripper đã giữ lâu ở 2148.
- Phép thử tiếp theo: chạy cùng chuyển động gripper 1952 <-> 2148 ở tư thế chỗ thả và ở tư thế home. Chỉ treo ở chỗ thả -> nghi dây / giắc
  servo bị kéo ở tư thế đó.

## Nguyên nhân đã tìm ra (22/12/2026)

Dây / giắc nối servo bị lỏng khi robot xoay, di chuyển nhiều; người dùng đã khắc phục. Không phải lỗi firmware. Các đề xuất về tụ, dây EN
và hạ điện áp không còn cần. Lần sau thấy treo luôn ở cùng một tư thế: kiểm tra giắc trước.
