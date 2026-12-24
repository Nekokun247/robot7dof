# Thị giác v0.3.2 (25/12/2026)

Sửa sau lần thử máy v0.3.1. Chỉ đổi gói `robot7dof_vision`; ảnh nền cũ dùng tiếp được. Kiểm thử: `TEST_v0.3.2.md`.

## 1. Khối bao phình theo tay rồi kẹt cạnh robot (`obstacles.py`, `obstacle_detector.py`)

Log 25/12, vật 22: khối 179x60x107 thành 175x85x150 lúc có tay, kẹt đúng 60 s, rồi về 116x45x110.

- **Nguyên nhân:** v0.3.1 bỏ khối giữ sai bằng cách so số điểm "thấy ván trống" với mốc lúc thấy rõ. Mốc lại bị ghi đè mỗi khung: đúng khung tay vừa rút ra,
  khối còn phình mà bên trong đã trống, nên mốc rất lớn và các khung sau không bao giờ vượt nổi.
- **Sửa:** (a) mốc là giá trị nhỏ nhất trong 1 s thấy rõ gần nhất; (b) nếu phần dư của khối giữ, so với vật đang thấy, chủ yếu là ván trống thì tin vật đang thấy;
  (c) đã bỏ giữ thì để khối co hẳn về cỡ thật rồi mới được giữ lại.
- **Mô phỏng theo hình học trong ảnh:** 300 lần kéo hộp bằng tay, kẹt 59 lần → 0 lần. 300 lần robot che vật thật (hộp, chữ L): kết quả như bản cũ.

## 2. Rơi khung ảnh HD (`launch/camera.launch.py`)

Máy thật chỉ nhận 8.4 Hz từ `/camera/depth/image_raw` dù mỗi khung chỉ xử lý ~22 ms, và RMW là CycloneDDS. Với CycloneDDS và bộ đệm nhận UDP mặc định
của Linux (208 KB), máy thử nhận 15–17 Hz ảnh màu HD phát ở 30 Hz; nâng `net.core.rmem_max` lên 32 MB thì nhận đủ 30.
Launch nay cảnh báo khi bộ đệm dưới 8 MB. Đây là nguyên nhân khả dĩ nhất trên máy thật, chưa được xác nhận.

`config/fastdds_large_image.xml` chỉ dành cho Fast DDS, không có tác dụng với CycloneDDS.
