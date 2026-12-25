# So sánh trên robot ảo (26/12/2026)

Robot ảo không có quán tính, độ rơ hay nhiễu camera: các số này so các **bộ lập đường** với nhau, không thay cho số đo trên robot thật (`TEST_vat_can_that.md`). Mỗi ô 3 lượt, nên "3/3" chỉ cho biết tỉ lệ thành công thật ít nhất khoảng 44 % (Wilson 95 %).

| Tên | Lệnh |
|---|---|
| đề xuất | `--line cbf --global cbf+plan` (mặc định, không dùng OMPL) |
| OMPL + CBF | `--line cbf --global ompl+cbf` |
| MoveIt thuần | `--line moveit --global ompl` |

## 1. Vật cản tĩnh

Khoảng cách: thân tay tới vật cản gần nhất trong cả chu trình, nhỏ nhất của 3 lượt. Khớp: góc còn lại tới giới hạn khớp, nhỏ nhất của 3 lượt.

| Kịch bản | Phương pháp | Xong | Khoảng cách mm | Khớp ° | Thời gian tb s |
|---|---|---|---|---|---|
| S01 tường chắn | đề xuất | 3/3 | 52 | 20 | 31 |
| | OMPL + CBF | 3/3 | 36 | 20 | 32 |
| | MoveIt thuần | 3/3 | 25 | 3 | 31 |
| S02 trụ tròn | đề xuất | 3/3 | 25 | 17 | 34 |
| | OMPL + CBF | 3/3 | 25 | 18 | 36 |
| | MoveIt thuần | 3/3 | 2 | 7 | 33 |
| S06 nhiều vật cản | đề xuất | 3/3 | 61 | 20 | 30 |
| | OMPL + CBF | 3/3 | 61 | 20 | 30 |
| | MoveIt thuần | 3/3 | 35 | 20 | 27 |
| A01 khe hai cột | đề xuất | 3/3 | 19 | 20 | 37 |
| | OMPL + CBF | 3/3 | 13 | 20 | 43 |
| | MoveIt thuần | 0/3 | – | – | – |
| A02 khe hẹp hai cột | đề xuất | 3/3 | 16 | 6 | 71 |
| | OMPL + CBF | 3/3 | 16 | 6 | 95 |
| | MoveIt thuần | 0/3 | – | – | – |

MoveIt thuần hỏng ở A01, A02 vì không lập được đoạn đi thẳng 80 mm.

## 2. Vật cản bán tĩnh: xuất hiện lúc robot đang chạy

| Trường hợp | Phương pháp | Va chạm | Kết thúc | Dừng sau ms | Gần nhất mm |
|---|---|---|---|---|---|
| tường chen vào lúc mang vật | đề xuất | 0/3 | xong 3/3 | 14–28 | 11 |
| | OMPL + CBF | 0/3 | xong 3/3 | 19–40 | 11 |
| | MoveIt thuần | 0/3 | xong 3/3 (MoveIt tự lập lại) | không ghi | 2 |
| hộp chắn đường tới chỗ gắp | đề xuất | 0/3 | xong 3/3 | 18–27 | 7 |
| | OMPL + CBF | 0/3 | xong 3/3 | 12–15 | 7 |
| hộp đặt đúng chỗ thả | đề xuất | 0/3 | dừng an toàn 3/3 | 17–23 | 105 |
| | OMPL + CBF | 0/3 | dừng an toàn 3/3 | 22–102 | 106 |
| | MoveIt thuần | **vật đang cầm đâm vào hộp 3/3** | báo lỗi lúc nhả 3/3 | không dừng | 29 (thân tay) |

- Trường hợp cuối không thể "xong" vì chỗ thả bị chiếm vĩnh viễn: dừng, giữ vật là kết quả đúng.
- "Hộp chắn đường tới chỗ gắp" không có dòng MoveIt thuần: chế độ đó không phát đường dự tính nên script không chèn được hộp vào đúng đường, lượt chạy không hợp lệ.
- Cột "Gần nhất" chỉ tính thân tay, không tính vật đang cầm.
- MoveIt thuần có lập lại ở đoạn đi xa nên không va chạm khi tường chen vào, nhưng chỉ cách 2–5 mm. Đoạn đi thẳng của nó không được giám sát, nên tay cứ hạ vật xuống hộp.
- "Dừng sau" tính từ lúc Planning Scene đổi tới lúc gửi lệnh dừng, **chưa** gồm trễ camera (tuổi tin và chu kỳ khung).

## 3. Bỏ từng phần của phương pháp đề xuất

| Kịch bản | Đủ | Bỏ null-space | Bỏ làm mượt |
|---|---|---|---|
| S01: khớp ° / thời gian s | 20 / 31 | 20 / 30 | **9** / 33 |
| S02 | 17 / 34 | **9** / 35 | 18 / 37 |
| A01 | 20 / 37 | **12** / 38 | 20 / 41 |

Cả ba biến thể đều xong 3/3 ở từng kịch bản, khoảng cách tới vật cản gần như nhau. Null-space giữ khớp xa giới hạn hơn ở S02 và A01; làm mượt rút ngắn 2–4 s mỗi chu trình. Khác biệt lớn nhất với MoveIt thuần không nằm ở hai phần này mà ở đoạn đi thẳng được giữ biên và được giám sát lúc chạy (mục 1, 2).

Chạy lại: `bash test/run_repeat.sh scenes 3`, `bash test/run_repeat.sh semi 3`, thêm `METHODS="cbfplan cbfplan-null cbfplan-smooth"` cho mục 3.
