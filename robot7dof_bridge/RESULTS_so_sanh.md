# So sánh trên robot ảo (26/12/2026)

Robot ảo không có quán tính, độ rơ hay nhiễu camera: các số này so các **bộ lập đường** với nhau, không thay cho số đo trên robot thật (`TEST_vat_can_that.md`). Mỗi ô 3 lượt, nên "3/3" chỉ cho biết tỉ lệ thành công thật ít nhất khoảng 44 % (Wilson 95 %).

| Tên | Lệnh |
|---|---|
| đề xuất | `--line cbf --global cbf+plan` (mặc định, không dùng OMPL) |
| OMPL + CBF | `--line cbf --global ompl+cbf` |
| MoveIt thuần | `--line moveit --global ompl` |

## 1. Vật cản tĩnh

Các số ở mục 1 và 2 đo với chỗ thả CŨ của từng kịch bản (tới 26/12/2026). Từ 27/12 mọi kịch bản thả ở (175, 25): muốn dùng chỗ thả mới trong luận văn thì phải đo lại.

Khoảng cách: thân tay tới vật cản gần nhất trong cả chu trình, nhỏ nhất của 3 lượt. Khớp: góc còn lại tới giới hạn khớp, nhỏ nhất của 3 lượt.

| Kịch bản | Đề xuất: xong / mm / khớp ° / s | OMPL + CBF | MoveIt thuần |
|---|---|---|---|
| S01 tường chắn | 3/3 / 55 / 20 / 32 | 3/3 / 60 / 20 / 33 | 3/3 / 21 / **0** / 31 |
| S02 trụ tròn | 3/3 / 25 / 17 / 36 | 3/3 / 25 / 14 / 38 | 3/3 / **1** / 10 / 34 |
| S03 trụ vuông xoay | 3/3 / 12 / 8 / 45 | 3/3 / 12 / 8 / 44 | **0/3** |
| S06 nhiều vật cản | 3/3 / 61 / 20 / 29 | 3/3 / 61 / 20 / 31 | 3/3 / 57 / 20 / 28 |
| S07 vật trụ tròn | 3/3 / 23 / 19 / 35 | 3/3 / 23 / 20 / 36 | 3/3 / 12 / 3 / 29 |
| S08 gắp nghiêng | 3/3 / 36 / 16 / 41 | 3/3 / 36 / 10 / 46 | 3/3 / 18 / **0** / 29 |
| G01 dưới kệ | 3/3 / 10 / 13 / 43 | 3/3 / 10 / 13 / 44 | 3/3 / **0** / 9 / 34 |
| D01 bán tĩnh | 3/3 / 89 / 20 / 28 | 3/3 / 89 / 20 / 31 | 3/3 / 104 / 20 / 28 |
| A01 khe hai cột | 3/3 / 19 / 20 / 40 | 3/3 / 15 / 20 / 42 | **0/3** |
| A02 khe hẹp hai cột | 3/3 / 16 / 6 / 60 | 3/3 / 16 / 6 / 54 | **0/3** |
| **Tổng** | **30/30** | **30/30** | **21/30** |

- MoveIt thuần hỏng ở S03, A01, A02 vì không lập được đoạn đi thẳng 80 mm.
- MoveIt thuần **nhanh bằng hoặc hơn** ở 7 cảnh nó làm được (S08 nhanh hơn 12 s, G01 9 s), đổi lại đi sát vật cản 0–1 mm (S02, G01) hoặc sát giới hạn khớp 0° (S01, S08). Trên robot thật, độ rơ và sai số camera lớn hơn mức đó.
- Đề xuất và OMPL + CBF **ngang nhau** về tỉ lệ xong và khoảng cách. Khoảng cách do CBF giữ, không phải do bộ lập đường xa.

### Tường chắn ngẫu nhiên, chỉ đoạn đi xa (40 ca, seed 5)

40 tường có kích thước và vị trí ngẫu nhiên, chọn những ca mà CBF-QP đi thẳng bị kẹt.

| Phương pháp | Đạt | Tính, trung vị / lớn nhất s | Dài ° | Chạy s | Cách vật cản nhỏ nhất mm |
|---|---|---|---|---|---|
| đề xuất | 40/40 | 1.41 / 4.89 | **90** | **4.6** | 9.9 |
| OMPL + CBF | 40/40 | 0.72 / 1.30 | 122 | 5.1 | 9.9 |
| MoveIt thuần | 38/40 | **0.14** / 0.40 | 136 | 5.8 | 0.0 |

- Đề xuất cho đường ngắn hơn OMPL + CBF khoảng 26 %, nhưng lập **chậm hơn** khoảng 2 lần. Ưu điểm của nó là đường ngắn, không phải lập nhanh.
- 2 ca hỏng của MoveIt là vật đang cầm chạm tường 0.1–0.2 mm ở đúng một điểm giữa hai mốc kiểm. Không phải không tìm được đường.
- Lần đo đầu MoveIt chỉ đạt 23/40. Nguyên nhân là SRDF làm MoveIt không kiểm vật đang cầm với khung camera, tức là so sánh **không công bằng**. Đã sửa trong `scene.py` rồi đo lại; dùng số 38/40.

## 2. Vật cản bán tĩnh: xuất hiện lúc robot đang chạy

| Trường hợp | Phương pháp | Va chạm | Kết thúc | Dừng sau ms | Gần nhất mm |
|---|---|---|---|---|---|
| tường chen vào lúc mang vật | đề xuất | 0/3 | xong 3/3 | 14–23 | 11 |
| | OMPL + CBF | 0/3 | xong 3/3 | 16–33 | 10 |
| | MoveIt thuần | 0/3 | xong 3/3 (MoveIt tự lập lại) | không ghi | **0** |
| hộp chắn đường tới chỗ gắp | đề xuất | 0/3 | xong 3/3 | 9–22 | 4 |
| | OMPL + CBF | 0/3 | xong 3/3 | 17–19 | 5 |
| hộp đặt đúng chỗ thả | đề xuất | 0/3 | dừng an toàn 3/3 | 16, 19, **203** | 104 |
| | OMPL + CBF | 0/3 | dừng an toàn 3/3 | 19–23 | 104 |
| | MoveIt thuần | **vật đang cầm đâm vào hộp 3/3** | báo lỗi lúc nhả 3/3 | không dừng | 29 (thân tay) |

- Trường hợp cuối không thể "xong" vì chỗ thả bị chiếm vĩnh viễn: dừng, giữ vật là kết quả đúng.
- "Hộp chắn đường tới chỗ gắp" không có dòng MoveIt thuần: chế độ đó không phát đường dự tính nên script không chèn được hộp vào đúng đường, lượt chạy không hợp lệ.
- Cột "Gần nhất" không tính vật đang cầm.
- MoveIt thuần có lập lại ở đoạn đi xa nên không va chạm khi tường chen vào, nhưng khoảng cách nhỏ nhất làm tròn là 0 mm. Đoạn đi thẳng của nó không được giám sát, nên tay cứ hạ vật xuống hộp.
- "Dừng sau" tính từ lúc Planning Scene đổi tới lúc gửi lệnh dừng, **chưa** gồm trễ camera (tuổi tin và chu kỳ khung).
- Hộp chắn sát vật gắp: robot phải chọn lại tư thế gắp. Trước 26/12 nó đứng yên 11–65 s, nay 16–23 s (6 lượt mỗi bên).

## 3. Bỏ từng phần của phương pháp đề xuất

| Kịch bản | Đủ | Bỏ null-space | Bỏ làm mượt |
|---|---|---|---|
| S01: khớp ° / thời gian s | 20 / 31 | 20 / 30 | **9** / 33 |
| S02 | 17 / 34 | **9** / 35 | 18 / 37 |
| A01 | 20 / 37 | **12** / 38 | 20 / 41 |

Cả ba biến thể đều xong 3/3 ở từng kịch bản, khoảng cách tới vật cản gần như nhau. Null-space giữ khớp xa giới hạn hơn ở S02 và A01; làm mượt rút ngắn 2–4 s mỗi chu trình. Khác biệt lớn nhất với MoveIt thuần không nằm ở hai phần này mà ở đoạn đi thẳng được giữ biên và được giám sát lúc chạy (mục 1, 2).

## 4. Vật cản động, robot ảo chạy qua ROS (mỗi ô 3 lượt)

Camera 9.4 Hz, trễ như camera thật. Hộp chạy với tốc độ không đổi: cắt ngang đường tay, dừng lại giữa đường, hoặc lao thẳng vào tay. Số trong ngoặc là khoảng cách nhỏ nhất (mm), âm là lún vào nhau.

| Ca, tốc độ m/s | `--online` (có chọn hướng né) | `--online --no-escape` | mặc định (chỉ dừng) | MoveIt thuần |
|---|---|---|---|---|
| cắt ngang 0.1 | **0/3** (57) | 0/3 (46) | 3/3 (−4) | 0/3 (24) |
| cắt ngang 0.2 | **0/3** (39) | 0/3 (50) | 1/3 (−2) | 1/3 (0) |
| dừng giữa đường 0.1 | **0/3** (57) | 0/3 (31) | 3/3 (−4) | 0/3 (26) |
| dừng giữa đường 0.2 | **0/3** (48) | 0/3 (29) | 3/3 (−4) | 1/3 (0), không xong lượt nào |
| lao vào tay 0.1 | **0/3** (19) | 1/3 (−30) | 3/3 (−66) | 3/3 (−60), không xong lượt nào |
| lao vào tay 0.2 | **3/3** (−41) | 3/3 (−42) | 3/3 (−66) | 3/3 (−65), không xong lượt nào |

- Từ lúc phát hiện tới lệnh né đầu tiên: 198–414 ms, đa số 210–230 ms.
- **Lao vào tay ở 0.2 m/s: không cách nào tránh được.** Thử mọi chuyển động có thể trong giới hạn khớp thì nhiều nhất cũng chỉ còn cách khoảng 8 mm, dù phản ứng từ lúc vật còn cách 250 mm.
- Ba nhóm `--online`, `--no-escape`, mặc định đều gắp thả xong 3/3 ở mọi ca, vì robot ảo không bị vật đẩy lệch.
- Đo trước ba bản sửa cuối ngày 26/12 (J7 ở giới hạn, vật cầm với khung camera, chọn lại tư thế gắp). Ba bản sửa đó không đụng tới vòng né.

## 5. Bỏ từng phần của bộ né vật cản động (100 ca ngẫu nhiên, seed 11)

Mô hình nhanh không qua ROS (`test/dyn_bench.py`): cùng 100 ca cho mọi biến thể. Bộ ca này không dùng lúc chỉnh thuật toán. Ô ghi số ca chạm trên 100 ca, trong ngoặc là khoảng tin cậy Wilson 95 %.

| Biến thể | 0.1 m/s | 0.2 m/s | 0.3 m/s |
|---|---|---|---|
| không phản ứng gì | 84 (76–90) | 89 (81–94) | 89 (81–94) |
| chỉ dừng (cách mặc định) | 53 (43–62) | 75 (66–82) | 74 (65–82) |
| **đủ (`--online`)** | **0** (0–4) | **1** (0–5) | **4** (2–10) |
| bỏ chọn hướng né | 6 (3–12) | 13 (8–21) | 18 (12–27) |
| bỏ vận tốc vật cản | 39 (30–49) | 58 (48–67) | 71 (61–79) |
| bỏ giới hạn tốc độ theo khoảng cách (SSM) | 0 (0–4) | 1 (0–5) | 4 (2–10) |
| chuyển giao chậm như trước (0.43 s) | 0 (0–4) | 3 (1–8) | 7 (3–14) |
| camera 30 Hz | 0 (0–4) | 1 (0–5) | 1 (0–5) |

- **Dự đoán vận tốc vật cản quan trọng nhất**, sau đó tới chọn hướng né. Cả hai có ý nghĩa thống kê ở cả ba tốc độ (McNemar ghép cặp, p ≤ 0.031).
- **SSM không giảm được ca chạm nào** trong bài này. Đừng viết trong luận văn là nó góp phần né vật; vai trò của nó là hạn chế tốc độ gần người.
- Chuyển giao nhanh và camera 30 Hz có xu hướng tốt hơn nhưng **chưa đủ ý nghĩa thống kê** (p = 0.25–1).
- Camera 30 Hz làm 33/100 ca ở 0.1 m/s chưa tới đích trong 16 s: trong mô hình, sai số vận tốc tăng theo nhịp khung nên robot giữ khoảng cách lớn hơn. Tăng nhịp camera thì phải lọc vận tốc lại.
- Vẫn còn chạm 5/300 ca, nên không được viết là "luôn tránh được".

## Giới hạn của các số trên

- Tất cả là robot ảo. Phần né vật cản động **chưa chạy lần nào trên robot thật** (`TEST_vat_can_dong.md`).
- Kịch bản do chính dự án đặt ra, không phải bộ đo chuẩn bên ngoài.
- Mục 1–4 chỉ có 3 lượt mỗi ô: đủ thấy khác biệt lớn (0/3 so với 3/3), không đủ để so 3/3 với nhau.

Số thô từng lượt: `test/results/`.

Chạy lại: `bash test/run_repeat.sh scenes 3`, `bash test/run_repeat.sh semi 3`, thêm `METHODS="cbfplan cbfplan-null cbfplan-smooth"` cho mục 3.

Mục 4: `bash test/run_dynamic.sh 3`. Mục 5: `python3 test/dyn_bench.py -n 100 --seed 11 --speeds 0.1 0.2 0.3 --modes none stop online online-noesc online-nopred online-nossm online-slowho online-30hz --csv /tmp/dong.csv` (khoảng 1 giờ 40 phút trên một nhân, không cần ROS). Tường ngẫu nhiên: `python3 test/wall_bench.py -n 40 --seed 5 --csv /tmp/tuong.csv` lúc đang chạy robot ảo.
