# Bài làm thêm (Stretch): ST2 & ST3

## ST2 · Ước lượng τ bằng cross-correlation không dùng camera (+5)

- **Mã nguồn:** `stretch/xcorr_offset.py`
- **Số liệu & hình minh chứng:** `results/stretch_ST2.json`, `results/fig_stretch_ST2.png`

### Phương pháp
1. Từ từng vòng quét LiDAR, lấy tập điểm tường (`label == 0`), dùng SVD tìm hướng đường thẳng tường trong hệ `{L}` rồi `unwrap` theo chu kỳ $\pi$. Vì tường đứng yên trong `{W}`, góc quay robot ước lượng từ LiDAR là $\psi_{\text{LiDAR}} = -\phi_{\text{wall}}$, gắn với timestamp thô trung bình của các điểm tường $t_{\text{raw}} = \text{scan\_stamp} + \overline{t_{\text{rel}}}$.
2. Tính tốc độ quay giữa hai vòng quét liên tiếp: $\omega_{\text{LiDAR}} = \Delta\psi_{\text{LiDAR}} / \Delta t$ trên cửa sổ $[15{,}5;\; 20{,}9]\text{ s}$ (bao gồm đoạn quay S3 và hai biên tăng/giảm tốc quay, gồm 54 khoảng).
3. Với mỗi ứng viên $\tau \in [-50;\; 250]\text{ ms}$ (bước 0,5 ms), tính tốc độ quay trung bình của odometry trên đúng khoảng $[t_0 - \tau,\; t_1 - \tau]$ bằng `timing.interp_pose` rồi tính hệ số tương quan chuẩn hóa Pearson $r(\tau)$ và RMSE tốc độ quay.

### Kết quả trên log `2A202603852P`
| Đại lượng | Giá trị |
|---|---|
| $\tau$ từ ST2 cross-correlation (`tau_xcorr_ms`) | **101,5 ms** (đỉnh tương quan $r = 0{,}9957$) |
| $\tau$ từ tối thiểu RMSE tốc độ quay (`tau_rmse_ms`) | **101,5 ms** (RMSE = 0,0665 rad/s) |
| $\tau$ từ CP5 `estimate_tau` (dùng camera) | **92,5 ms** |
| Chênh lệch `ST2 - CP5` | **+9,0 ms** (nằm trong ngưỡng 10 ms) |
| Độ lệch chuẩn $\omega_{\text{LiDAR}}$ khi quay (`[15,5; 20,9] s`) | **0,717 rad/s** |
| Độ lệch chuẩn $\omega_{\text{LiDAR}}$ khi đứng yên/chạy thẳng (`[0,5; 15,0] s`) | **0,00090 rad/s** |

### So sánh và giải thích
- **So với `estimate_tau`:** Cách không dùng camera cho $\tau = 101{,}5\text{ ms}$, sát với kết quả `92,5 ms` của CP5 (lệch +9,0 ms). Phần chênh nhỏ ~9 ms xuất phát từ việc các điểm trên tường trong một vòng quét 100 ms chưa được deskew (các điểm ở hai đầu tường có $t_{\text{rel}}$ khác nhau) và bước lấy mẫu LiDAR chỉ 10 Hz (100 ms/vòng), nên góc fit tường bị lệch pha nhẹ so với trung bình số học $\overline{t_{\text{rel}}}$.
- **Vì sao cách này chỉ dùng được khi robot quay:** Cross-correlation của tốc độ quay cần tín hiệu $\omega(t)$ biến thiên rõ theo thời gian (có sườn lên/xuống). Khi robot đứng yên hoặc chạy thẳng (S0–S2), $\omega_{\text{odom}} \approx 0$ và $\omega_{\text{LiDAR}}$ chỉ là nhiễu quanh 0 ($\text{std} = 0{,}00090\text{ rad/s}$, nhỏ hơn ~800 lần so với lúc quay `0,717 rad/s`), nên mẫu số tương quan suy biến và dịch chuyển theo $\tau$ không tạo ra đỉnh cực đại.

---

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng (+3)

- **Mã nguồn:** `stretch/calib_coverage.py`
- **Số liệu & hình minh chứng:** `results/stretch_ST3.json`, `results/fig_stretch_ST3.png`

### Thiết lập mô phỏng
- Camera pinhole $1280 \times 720$, tiêu cự thật $f_{\text{true}} = 800{,}0\text{ px}$, $(c_x, c_y) = (640, 360)$, bàn cờ $8 \times 6$ ô (cạnh 5 cm), nhiễu phát hiện góc $\sigma = 0{,}5\text{ px}$.
- Chạy 12 lượt Monte Carlo (mỗi lượt 10 ảnh), ước lượng đồng thời $f$ và 6-DoF pose của từng ảnh bằng Levenberg-Marquardt theo hai cách chụp:
  1. **`center_only`**: bàn cờ ở xa hơn ($Z \in [1{,}8;\; 2{,}2]\text{ m}$), nằm gần tâm ảnh và ít nghiêng (phủ trung bình 4,16% diện tích ảnh).
  2. **`full_coverage`**: bàn cờ phủ đều từ tâm ra các góc ảnh ($Z \in [0{,}65;\; 1{,}9]\text{ m}$, nhiều góc nghiêng, phủ trung bình 67,74% diện tích ảnh).

### Kết quả so sánh
| Chế độ chụp | Diện tích phủ trung bình | RMS tái chiếu trung bình (px) | $\hat{f}$ trung bình ± std (px) | Sai số $|\Delta f|$ trung bình | Sai số $|\Delta f|$ lớn nhất |
|---|---|---|---|---|---|
| `center_only` (giữa ảnh) | 4,16% | **0,680 ± 0,014 px** | 846,21 ± 156,22 px | **132,23 px (16,53%)** | 323,83 px |
| `full_coverage` (phủ đều) | 67,74% | **0,678 ± 0,018 px** | 799,81 ± 6,28 px | **5,44 px (0,68%)** | 11,20 px |

### Kết luận
- Hai cách chụp đều đạt **RMS tái chiếu gần như giống hệt nhau (~0,68 px)** (chỉ phản ánh mức nhiễu phát hiện góc $\sqrt{2}\sigma \approx 0{,}71\text{ px}$), nhưng sai số tiêu cự $|\Delta f|$ của `center_only` lớn gấp **24,3 lần** so với `full_coverage` (132,2 px so với 5,4 px).
- Nguyên nhân là **nhập nhằng giữa tiêu cự $f$ và độ sâu $Z$** ($f/Z$): khi bàn cờ chỉ ở vùng giữa ảnh và ít nghiêng, phép chiếu gần như trực giao nên cùng tăng $f$ và $Z$ theo cùng một tỉ lệ vẫn giữ nguyên vị trí pixel tái chiếu (RMS vẫn rất thấp dù $f$ sai hơn 16%). Khi chụp bàn cờ nghiêng và phủ đều ra các góc ảnh, hiệu ứng phối cảnh phá vỡ sự nhập nhằng $f/Z$, giúp ước lượng $f$ chính xác và ổn định hơn nhiều.
