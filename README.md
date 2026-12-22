# robot7dof

## Chạy lặp lại kịch bản gắp thả

```
ros2 run robot7dof_bridge pick_loop -n 50 --scene D01_ban_tinh --vision-gate off
```

Mọi tham số khác được chuyển cho `pick_place`. Dừng ở lượt lỗi đầu tiên; log từng lượt và `summary.csv` nằm trong `~/pick_loop_logs/`.
Dùng `--confirm` để chờ Enter đặt lại vật thật trước mỗi lượt.
