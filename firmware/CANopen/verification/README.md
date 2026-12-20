# Kiểm chứng v0.3.7 ngày 20/12/2026

Lệnh chạy trên Linux là `bash tests/run.sh`. Mã thoát 0. Có 74 dòng PASS, bao gồm đủ 71 dòng PASS từ v0.3.6a. Đây là số dòng báo cáo, nhiều dòng gộp nhiều ca và một số bài chạy lặp trong các cấu hình khác nhau. Log gồm các lỗi được chủ động mô phỏng, ví dụ CRC và T13 fault. Xem native_tests.log.

Đã kiểm tra cú pháp toàn bộ App/Src bằng GCC của máy host với header STM32G474xx/HAL/FreeRTOS cho cấu hình mặc định, T16 và T13. Chưa biên dịch và liên kết bằng GNU Arm Embedded, đo flash, RAM, stack, kiểm tra timing trên STM32 hoặc chạy T16 trên CAN thật. Không có tệp ELF trong gói.
