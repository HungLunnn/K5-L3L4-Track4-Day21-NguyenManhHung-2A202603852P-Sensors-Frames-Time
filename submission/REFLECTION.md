# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (AI assistant) | Hướng dẫn từng bước theo README/CHECKPOINTS, hỗ trợ viết và giải thích các hàm TODO ở CP1–CP5, tìm 4 lỗi cài sẵn B1–B4, và tổng hợp số liệu từ `results/` vào báo cáo | Chưa gặp đoạn mã bị sai test; tuy nhiên vẫn kiểm tra lại dấu của góc xoay $\theta$ và độ dịch $d$ trong `refine_extrinsics` cũng như chiều biến đổi $R^\top(p_W - t)$ trong `deskew_scan` và `project_center_at_camera_time` bằng công thức hình học và các ca test độc lập |

**Kết quả tự kiểm chứng và cách kiểm tra:**
- Tự kiểm chứng toàn bộ chuỗi biến đổi và ước lượng bằng cách chạy lần lượt `python run.py check CP0` đến `CP5`, chạy `python run.py all` trên log riêng `2A202603852P`, và chạy `python evaluate.py` trên 2 bộ dữ liệu công khai `P1, P2` (đạt `70.0/70.0`).
- Đối chiếu chéo kết quả trên log cá nhân: sau khi sửa extrinsics (`θ = -1,034°`, `d = 4,58 cm`), RMS trên S0 giảm từ `12,36 px` xuống `0,086 px`; ước lượng $\tau = 92{,}5\text{ ms}$ từ `estimate_tau` khớp với ước lượng độc lập từ `world_shift` (`tau_S1 = 92,71 ms`, `tau_S2 = 94,56 ms`), và sau khi bù $\tau$ độ dời cọc ở S1/S2 giảm từ `0,139 m / 0,071 m` xuống `0,0006 m / 0,0018 m`, đồng thời RMS tường trên S3 sau deskew giảm từ `0,140 m` xuống `0,017 m`.

## Việc tốn nhiều thời gian nhất

Hiểu rõ quy ước hệ tọa độ (`{W}`, `{B}`, `{L}`, `{C}` optical vs body), thứ tự nhân chuỗi ma trận `T_a_b`, và chuỗi đồng bộ thời gian hai mốc (`t_point` → `{W}` → `t_cam`) ở CP3–CP5 để đảm bảo không nhầm dấu khi tính `refine_extrinsics`, `world_shift` và `deskew_scan`.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra **nguồn gắn timestamp** của từng driver cảm biến (LiDAR, camera, IMU, odom) xem có dùng chung một đồng hồ phần cứng (PTP/PPS hoặc thời điểm đo thật thay vì thời điểm nhận gói tin trên CPU) hay không, kết hợp chạy một bài test đứng yên (kiểm extrinsics ở nhiều khoảng cách) và quay tại chỗ (kiểm độ trễ $\tau$ và deskew) trước khi đưa vào chạy thực tế.
