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

## 4. Vật cản động, robot ảo chạy qua ROS (đo lại 27/12/2026)

Vật chỉ vào từ bên phải (y < 0) hoặc bên trái (y > 500), như mô hình thật: trước là cột nhôm ở (590, 250), sau là đế robot. Bảng 26/12 có vật đi từ đế ra và từ phía cột vào nên đã bỏ. Camera 9.4 Hz. Lệnh: `test/exp_dynamic.sh`. Ô ghi số lượt chạm / số lượt, trong ngoặc là khoảng cách nhỏ nhất (mm), âm là lún vào nhau.

| Ca | robot mù, 0.1 m/s | chỉ dừng (mặc định), 0.1 | `--online`, 0.1 | `--online`, 0.2 |
|---|---|---|---|---|
| cắt ngang, từ phải | 1/1 (−33) | 0/1 (5) | **0/3** (114) | **0/2** (128) |
| cắt ngang, từ trái | 1/1 (−30) | 0/1 (1) | **0/3** (118) | **0/2** (29) |
| vào, đứng 2.5 s, rút ra, từ phải | – | 0/1 (77) | **0/3** (124) | **0/2** (126) |
| vào, đứng 2.5 s, rút ra, từ trái | – | 0/1 (8) | **0/3** (57) | **0/2** (87) |
| tay người thò vào, từ phải | – | – | **0/2** (117) | – |
| tay người thò vào, từ trái | – | – | **0/2** (83) | – |
| lao vào khuỷu tay, từ phải | – | 1/1 (−55) | 2/2 (−5) | – |
| lao vào khuỷu tay, từ trái | – | 0/1 (1) | **0/2** (54) | – |

- **Lao vào khuỷu tay từ bên phải vẫn chạm nhẹ (1–5 mm):** robot xoay J1 ra xa tới hết giới hạn 90° mà vật vẫn tới, dừng cách trục đế khoảng 150 mm.
- **Lỗi đã sửa 27/12:** khung ảnh đầu tiên chưa có vận tốc nên vật bị coi là đứng yên; robot đứng lập lại đường 10–15 s và không né (lún 54 mm ở ca trên). Giờ robot dừng rồi chờ tối đa 0.6 s để biết vật có chuyển động không.
- Từ lúc phát hiện tới lệnh né đầu tiên: đa số 170–300 ms; có hai lượt vào từ trái ghi 1.6 và 2.1 s, chưa rõ nguyên nhân, không chạm.
- Chưa đo lại MoveIt thuần và `--no-escape` với hướng mới: `METHODS="noesc moveit" bash test/run_dynamic.sh 3`.

## 5. Bỏ từng phần của bộ né vật cản động (100 ca ngẫu nhiên, seed 11, đo lại 27/12/2026)

Mô hình nhanh không qua ROS (`test/dyn_bench.py`): cùng 100 ca cho mọi biến thể, vật vào từ trái hoặc phải, lệch tối đa 15° so với trục y. Ở 0.1 m/s cả 100 ca đều từ phải (tay đang đi sang phải nên vật chậm từ trái không đuổi kịp); ở 0.2 và 0.3 m/s hai phía gần bằng nhau. Ô ghi số ca chạm trên 100 ca, trong ngoặc là khoảng tin cậy Wilson 95 %.

| Biến thể | 0.1 m/s | 0.2 m/s | 0.3 m/s |
|---|---|---|---|
| không phản ứng gì | 90 (83–94) | 86 (78–91) | 86 (78–91) |
| chỉ dừng (cách mặc định) | 66 (56–75) | 84 (76–90) | 83 (74–89) |
| **đủ (`--online`)** | **0** (0–4) | **1** (0–5) | **1** (0–5) |
| bỏ chọn hướng né | 21 (14–30) | 17 (11–26) | 17 (11–26) |
| bỏ vận tốc vật cản | 62 (52–71) | 65 (55–74) | 83 (74–89) |
| bỏ giới hạn tốc độ theo khoảng cách (SSM) | 0 (0–4) | 1 (0–5) | 1 (0–5) |
| chuyển giao chậm như trước (0.43 s) | 0 (0–4) | 4 (2–10) | 4 (2–10) |
| camera 30 Hz | 0 (0–4) | 0 (0–4) | 0 (0–4) |

- **Dự đoán vận tốc vật cản quan trọng nhất**, sau đó tới chọn hướng né. Cả hai có ý nghĩa thống kê ở cả ba tốc độ (McNemar ghép cặp, p < 0.001).
- **SSM không giảm được ca chạm nào** trong bài này. Đừng viết trong luận văn là nó góp phần né vật; vai trò của nó là hạn chế tốc độ gần người.
- Chuyển giao nhanh và camera 30 Hz có xu hướng tốt hơn nhưng **chưa đủ ý nghĩa thống kê** (p = 0.25–1).
- Ở 0.1 m/s, 7/100 ca chưa tới đích trong 16 s; với camera 30 Hz là 51/100, vì trong mô hình sai số vận tốc tăng theo nhịp khung nên robot giữ khoảng cách lớn hơn. Tăng nhịp camera thì phải lọc vận tốc lại.
- Vẫn còn chạm 2/300 ca (cả hai từ bên trái), nên không được viết là "luôn tránh được".

## 5b. Né êm (28/12/2026)

Robot thật (01:13-01:16, 28/12) né được vật ảo nhưng giật mạnh: vận tốc khớp vọt lên 31-46 °/s rồi phanh ở trần 114 °/s², đổi hướng sau mỗi 0.4-0.6 s. Đã sửa bộ chọn hướng né, giới hạn độ giật và một lỗi hội tụ của bộ giải QP. So trên cùng 100 ca của mục 5 (seed 11), chỉ biến thể đủ `--online`; độ êm là trung vị, đo trên 40 ca seed 5:

| | 0.1 m/s cũ | mới | 0.2 cũ | mới | 0.3 cũ | mới |
|---|---|---|---|---|---|---|
| số ca chạm / 100 | 0 | **0** | 1 | **1** | 1 | **2** |
| gia tốc lớn nhất, °/s² | 114 | **59** | 114 | 114 | 114 | 114 |
| độ giật lớn nhất, °/s³ | 22 800 | **456** | 22 800 | **1 270** | 22 800 | **3 840** |
| số lần khớp đổi chiều | 18 | **2** | 12 | **3** | 14 | **6** |

- Độ êm cột "mới" của 0.2 và 0.3 m/s đo trên seed 11. Trên seed 7 (60 ca) hai bản chạm bằng nhau: 2 và 3 ca.
- Đổi lại, né chậm hơn: ở 0.1 m/s có 77/100 ca tới đích trong 16 s (trước: 93).
- Các biến thể khác ở mục 4 và 5 **chưa đo lại** với bộ điều khiển mới.

## 5c. Vật cản động lúc tay đang cúi gắp / thả (28/12/2026, mỗi ca 1 lượt, robot ảo, 0.1 m/s)

Lúc ngón kẹp còn quanh vật, robot chỉ rút dọc đường vừa đi; lên khỏi vật mới né ngang. Lệnh: `STEP="[3]" DIST=410 bash test/exp_dynamic.sh pick_phai online 0.1`.

| Vật cản | Lúc | Cách gần nhất, mm | Kết thúc |
|---|---|---|---|
| đi từ ngoài mép phải vào chỗ gắp (thấy trước ~4 s) | hạ xuống | 157 | XONG |
| như trên | đóng kẹp | 122 | XONG |
| như trên | nhấc lên | 82 | XONG |
| hiện ra cách tay ~80 mm (thấy trước ~0.8 s), chỗ gắp, bên trái | bắt đầu hạ | 8 | XONG |
| như trên, chỗ thả | bắt đầu hạ | 7 | XONG |
| như trên, chỗ thả | nhả vật | **-32 (chạm, robot đứng yên)** | XONG |

- Thấy vật dưới khoảng 1 s thì không kịp: riêng từ lúc thấy tới lúc bắt đầu rút đã mất khoảng 0.7 s. Chỗ thả (175, 25) sát mép ván nên dễ gặp nhất.

## Giới hạn của các số trên

- Tất cả là robot ảo. Phần né vật cản động **chưa chạy lần nào trên robot thật** (`TEST_vat_can_dong.md`).
- Kịch bản do chính dự án đặt ra, không phải bộ đo chuẩn bên ngoài.
- Mục 1–4 chỉ có 1–3 lượt mỗi ô: đủ thấy khác biệt lớn (0/3 so với 3/3), không đủ để so 3/3 với nhau.

Số thô từng lượt: `test/results/`.

Chạy lại: `bash test/run_repeat.sh scenes 3`, `bash test/run_repeat.sh semi 3`, thêm `METHODS="cbfplan cbfplan-null cbfplan-smooth"` cho mục 3.

Mục 4: `bash test/run_dynamic.sh 3`. Mục 5: `python3 test/dyn_bench.py -n 100 --seed 11 --speeds 0.1 0.2 0.3 --modes none stop online online-noesc online-nopred online-nossm online-slowho online-30hz --csv /tmp/dong.csv` (khoảng 1 giờ 40 phút trên một nhân, không cần ROS). Tường ngẫu nhiên: `python3 test/wall_bench.py -n 40 --seed 5 --csv /tmp/tuong.csv` lúc đang chạy robot ảo.
