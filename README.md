# robot7dof

## Chạy lặp lại kịch bản gắp thả

```
ros2 run robot7dof_bridge pick_loop -n 50 --scene D01_ban_tinh --vision-gate off
```

Mọi tham số khác được chuyển cho `pick_place`. Dừng ở lượt lỗi đầu tiên; log từng lượt và `summary.csv` nằm trong `~/pick_loop_logs/`.
Dùng `--confirm` để chờ Enter đặt lại vật thật trước mỗi lượt.

## Sai số bám và hộp đen (firmware >= v0.30)

Bridge tự ghi sai số bám của mỗi quỹ đạo vào `~/robot7dof_logs/track.jsonl` và tự tải hộp đen của MCU khi có sự cố.

```
ros2 run robot7dof_bridge track_report --last 500
```
