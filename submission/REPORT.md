# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số hiệu chuẩn ngoại tham số (extrinsics) giữa LiDAR và camera (lệch góc xoay θ và/hoặc dịch tịnh tiến d), vì khi robot đứng yên thì lệch thời gian không gây sai lệch vị trí. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do lệch đồng bộ thời gian (timestamp offset τ) giữa LiDAR và camera khiến hai cảm biến đo ở hai thời điểm (và vị trí robot) khác nhau, kết hợp với méo vòng quét khi robot di chuyển. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Sai số tịnh tiến (d) gây lệch pixel Δu tỉ lệ nghịch với khoảng cách (Δu ∝ 1/Z, vật càng xa lệch pixel càng nhỏ); còn sai số xoay (θ) gây lệch pixel gần như không đổi theo khoảng cách Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Sai số do lệch thời gian (τ) tăng tuyến tính theo vận tốc (Δp ≈ v·τ): robot chạy càng nhanh thì độ lệch càng lớn, vận tốc giảm một nửa thì độ lệch cũng giảm một nửa. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 (quay tại chỗ 90°/s), vì tốc độ quay lớn làm vị trí chiếu theo phương ngang (pixel u) thay đổi mạnh theo τ, tạo đáy hàm lỗi nhọn và dễ ước lượng nhất (S0 đứng yên thì không đo được). |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry) đáng tin nhất, vì IMU tích phân hai lần gia tốc có bias nên sai số vị trí tăng rất nhanh theo t², còn giữ nguyên mẫu GNSS cuối sẽ sai đúng bằng quãng đường robot đã di chuyển. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 Hz | 2 khoảng: t = 6,940 s (0,067 s) và t = 7,640 s (0,067 s) | — |
| LiDAR | 10,00 Hz | Không có (0) | 68,31 ms |
| odom | 100,00 Hz | Không có (0) | 9,85 ms |
| GNSS | 10,00 Hz | 1 khoảng: t = 11,95 s (3,10 s) | 2051,98 ms |

Sai số vị trí sau 30 s mất GNSS (m): IMU 23,27 m, encoder 0,52 m, giữ mẫu GNSS cuối 45,00 m.

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế luôn có sai số lệch không (bias $b_a$). Khi tích phân lần 1 để tìm vận tốc, sai số vận tốc tăng tuyến tính $\Delta v(t) = b_a t$; khi tích phân lần 2 để tìm vị trí, sai số vị trí tăng theo bình phương thời gian $\Delta p(t) = \frac{1}{2} b_a t^2$ (thời gian gấp đôi thì sai số gấp bốn).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 12,36 px (RMS trên S0; Δu từ −9,17 px ở Z = 5,72 m đến −13,52 px ở Z = 34,68 m) | Sai số lắp đặt ngoại tham số (extrinsics) gồm cả lệch xoay quanh trục đứng ($\theta$) và lệch tịnh tiến ngang ($d$) giữa LiDAR và camera (`kind = both`) | Đo Δu trên đoạn đứng yên S0 (loại bỏ ảnh hưởng của τ) theo khoảng cách Z của 6 cọc từ 5,72 m đến 34,68 m và hồi quy $\Delta u = a + b/Z$ (`fig_cp4_du_vs_Z.png`): phần hằng số $a = -14{,}40$ px cho biết lệch xoay, phần $b/Z$ ($b = 29{,}79$ px·m) làm Δu thay đổi rõ ở cọc gần cho biết lệch tịnh tiến | θ = −1,034°, d = 4,58 cm (0,0458 m); RMS tái chiếu trước/sau khi sửa: 12,36 px / 0,086 px | Hiệu chuẩn lại ngoại tham số theo quy ước giữ nguyên ${}^B T_C$ và cập nhật ${}^B T_L \leftarrow \text{make\_T}(\text{rot\_z}(\theta)\,R_{\text{cũ}},\; t_{\text{cũ}} + (0, d, 0))$ | Tệp hiệu chuẩn ngoại tham số (`results/calib_corrected.json`, quy trình hiệu chuẩn ${}^B T_L$ trong cấu hình robot); kiểm lại bằng đoạn đứng yên S0 sau va chạm |
| Khi chạy: lệch 0,139 m ở S1 (1,5 m/s) và 0,071 m ở S2 (0,75 m/s) | Độ lệch đồng bộ thời gian $\tau$ do driver LiDAR gắn `scan_stamp` lúc nhận gói tin thay vì thời điểm đo thật, cộng thêm méo vòng quét khi robot chuyển động | So sánh độ dời cọc theo hệ thế giới giữa S1 (1,50 m/s) và S2 (0,75 m/s) khi $\tau = 0$: tỉ số `dx_S1/dx_S2` = 1,96 ≈ 2 (tỉ lệ thuận với vận tốc); đồng thời quét hàm cost theo τ (`fig_cp5_cost.png`): đường S0 phẳng (0,91–1,04 px) còn S3 có đáy nhọn rõ rệt tại 92,5 ms (từ 152,48 px khi τ = 0 xuống 1,28 px khi τ = 92,5 ms) | τ = 92,5 ms; độ dịch ở S1/S2 = 0,139 m / 0,071 m (tỉ số 1,96; sau khi bù τ giảm còn 0,0006 m / 0,0018 m); RMS S1/S2/S3 giảm từ 9,17 / 1,19 / 152,48 px xuống 0,97 / 0,88 / 1,28 px | Bù trễ thời gian $t_{\text{point}} = \text{scan\_stamp} - \tau + t_{\text{rel}}$, dùng `t_meas` của camera, nội suy pose theo timestamp để đưa điểm về cùng mốc thời gian và deskew từng vòng quét | (1) Driver LiDAR: gắn timestamp phần cứng/lúc bắt đầu quét thay vì lúc nhận (hoặc cấu hình offset τ); (2) Driver camera: gắn `t_meas` giữa phơi sáng; (3) Pipeline đồng bộ & fusion (`starter/timing.py`): nội suy pose (tf2/odometry) và deskew vòng quét |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu điểm LiDAR lên ảnh chỉ phụ thuộc vào phép biến đổi tương đối ${}^C T_L = ({}^B T_C)^{-1}\,{}^B T_L$. Nếu cùng xoay/tịnh tiến cả hai cảm biến bởi một phép biến đổi $E$ (${}^B T_C' = E\,{}^B T_C$, ${}^B T_L' = E\,{}^B T_L$) thì $({}^B T_C')^{-1}\,{}^B T_L' = {}^C T_L$ không đổi, nên dữ liệu camera–LiDAR đứng yên không tách riêng được lỗi của ${}^B T_L$ với ${}^B T_C$ (cần quy ước cố định một cảm biến, ở đây giữ ${}^B T_C$ và sửa ${}^B T_L$).
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Trong `results/cp5_time.json` và `results/fig_cp5_cost.png` (trên lưới −50…250 ms):
   - `curves.S0` gần như phẳng quanh 0,91–1,04 px vì robot đứng yên ($v = 0, \omega = 0$), pose không đổi theo thời gian nên mọi giá trị τ cho cùng một sai số chiếu.
   - `curves.S2` (chạy thẳng chậm 0,75 m/s) có đáy rất thoải, RMS chỉ biến thiên trong khoảng 0,86–1,50 px vì chạy thẳng theo trục quang $z_C$ làm thay đổi độ sâu $Z$ là chính, kéo theo thay đổi tọa độ ngang $u$ rất nhỏ (chủ yếu ở các cọc lệch tâm). `curves.S1` (1,50 m/s) dốc hơn rõ rệt (từ 0,97 px tại 92 ms lên 19,47 px tại 250 ms) do vận tốc gấp đôi.
   - `curves.S3` (quay tại chỗ 90°/s) có đáy nhọn nhất: RMS giảm từ 237,95 px (tại −50 ms) xuống cực tiểu 1,54 px (tại 92 ms) rồi tăng vọt lên 274,61 px (tại 250 ms), vì vận tốc góc $\omega = 90^\circ/\text{s}$ tạo dịch chuyển ngang trực tiếp $\Delta u \approx f\,\omega\,\Delta\tau \approx 1{,}26$ px cho mỗi 1 ms lệch τ, bất kể khoảng cách cọc.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Với log đứng yên (S0), ta **tìm được** sai số hình học tĩnh ${}^C T_L$ (góc xoay $\theta$ và độ dịch $d$ khi có các vật mốc ở nhiều khoảng cách $Z$ khác nhau) và gyro bias, nhưng **không tìm được** độ lệch thời gian $\tau$ (do hàm cost phẳng). Để hiệu chuẩn lại đầy đủ sau va chạm, log cần gồm: (a) đoạn **đứng yên** nhìn thấy nhiều mốc ở cả khoảng cách gần và xa để tách và sửa $\theta, d$; (b) đoạn **quay tại chỗ** (như S3) để đo $\tau$ với độ nhạy cao và kiểm tra deskew; (c) nên có thêm đoạn **chạy thẳng ở 2 tốc độ** (như S1, S2) để kiểm chứng chéo tỉ lệ $\Delta x \propto v$ và xác nhận sai số chiếu sau sửa < 1 px ở mọi chế độ vận hành.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 98,5 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 6,0 ms. Giải thích kết quả: Calib ban đầu có sai số góc xoay $\theta = -1{,}034^\circ$ làm điểm chiếu bị lệch ngang một lượng cố định. Trong đoạn quay S3 ($\omega = 90^\circ/\text{s}$), một sai lệch thời gian $\Delta\tau$ cũng tạo ra lệch góc ngang tương đương $\omega\,\Delta\tau$, nên bộ ước lượng $\tau$ đã "hấp thụ" một phần sai số góc $\theta$ vào $\tau$ (lệch thêm +6,0 ms, gần đúng với $|\theta|/\omega \approx 1{,}03^\circ / 90^\circ\text{/s}$ nhưng bị giảm bớt do kết hợp với S1, S2 và hướng quay). Điều này cho thấy phải hiệu chuẩn hình học tĩnh (CP4) trước khi ước lượng độ trễ thời gian (CP5).

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` thất bại: `normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K` (trả sai `x, y` cho ảnh không vuông) | Đổi nhầm chỉ số `cx` (`K[0, 2]`) và `cy` (`K[1, 2]`): viết `u - K[1, 2]` và `v - K[0, 2]` | Sửa thành `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | `test_chain_order_b2` thất bại: `chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước` | Vòng lặp nhân ngược thứ tự `out = T @ out`, khiến `chain(A, B)` tính thành `B @ A` | Sửa thành `out = out @ np.asarray(T, float)` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` thất bại: `(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}` và `det(R) = -1` thay vì `+1` | Hàng thứ 2 của ma trận xoay bị sai dấu (`[1.0, 0.0, 0.0]` cho $y_B = +x_C$ thay vì $y_B = -x_C$) | Đổi hàng thứ 2 thành `[-1.0, 0.0, 0.0]` để đúng quy ước $y_B = -x_C$ và $\det(R) = 1$ |
| B4 `timing.camera_time` | `test_camera_time_b4` thất bại: `ghép theo thời điểm đo, không theo lúc nhận` (lệch thêm 30 ms) | Hàm trả về `cam["t_recv"]` (thời điểm nhận ảnh sau xử lý/truyền) thay vì thời điểm chụp | Sửa thành `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo):
1. **Dự đoán 1 (Đúng):** Khi robot đứng yên (S0), điểm LiDAR vẫn lệch RMS 12,36 px do sai số extrinsics gồm $\theta = -1{,}034^\circ$ và $d = 4{,}58\text{ cm}$. Sau khi hiệu chuẩn lại ${}^B T_L$, RMS giảm xuống 0,086 px.
2. **Dự đoán 2 (Đúng):** Khi robot chạy, điểm LiDAR lệch thêm do độ trễ timestamp $\tau = 92{,}5\text{ ms}$ (gây độ dời 0,139 m ở S1 và RMS 152,48 px ở S3 khi chưa bù τ) kèm méo vòng quét tường (RMS tường 0,140 m khi chưa deskew).
3. **Dự đoán 3 (Đúng):** Trên đoạn S0 (`results/cp4_extrinsics.json`), Δu thay đổi từ −9,17 px ở cọc gần nhất ($Z = 5{,}72\text{ m}$) tới −13,52 px ở cọc xa nhất ($Z = 34{,}68\text{ m}$), khớp mô hình $\Delta u = -14{,}40 + 29{,}79/Z$: thành phần tịnh tiến $d$ giảm theo $1/Z$ còn thành phần xoay $\theta$ không đổi theo $Z$.
4. **Dự đoán 4 (Đúng):** Khi $\tau = 0$, ở S1 ($v = 1{,}50\text{ m/s}$) độ dời cọc là 0,139 m, còn ở S2 ($v = 0{,}75\text{ m/s}$) độ dời là 0,071 m; tỉ số `ratio = 1,96` gần đúng bằng 2, khẳng định độ lệch do τ tỉ lệ tuyến tính với vận tốc ($\Delta x \approx v\cdot\tau$).
5. **Dự đoán 5 (Đúng):** Đường cost trên S3 (quay 90°/s) có đáy nhọn nhất (từ 237,95 px xuống 1,54 px tại 92 ms rồi lên 274,61 px), vượt trội so với S2 (0,86–1,50 px) và S0 (phẳng 0,91–1,04 px).
6. **Dự đoán 6 (Đúng):** Sau 30 s mất GNSS (quãng đường thật 45,0 m), sai số của encoder chỉ là **0,52 m**, nhỏ hơn rất nhiều so với IMU (**23,27 m**, trôi theo $t^2$) và giữ mẫu GNSS cuối (**45,00 m**).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,140 / 0,017 m (`results/cp5_deskew.json`, chính xác 0,1398 / 0,0166 m trên 32 vòng quét đoạn S3).

Deskew sửa được gì, không sửa được gì: Deskew **sửa được** hiện tượng méo hình học bên trong từng vòng quét LiDAR do robot di chuyển/quay trong suốt thời gian quét 100 ms ($t_{\text{rel}} \in [0, 0{,}1]\text{ s}$), giúp tường thẳng lại (RMS giảm từ 14,0 cm xuống 1,7 cm). Deskew **không sửa được** sai số ngoại tham số tĩnh (${}^B T_L$), không tự tìm hay tự loại bỏ độ lệch đồng bộ tổng thể $\tau$ giữa LiDAR và camera/odom (nếu $\tau$ sai thì toàn bộ vòng quét sau deskew vẫn bị đặt lệch sang một mốc thời gian sai), và cũng không bù được chuyển động của các vật thể động (như người đi bộ) hoặc sai số của bản thân odometry.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- **Vật mốc tĩnh & đã phân đoạn sẵn:** Trong mô phỏng, các cọc đứng yên, hình trụ đều, có nhãn sẵn; trên robot thật người đi bộ tự di chuyển, hình dạng phức tạp và detector/segmentation có nhiễu và ngoại lai (outliers), khiến việc tách lỗi cảm biến với chuyển động của người khó hơn.
- **Odometry coi là chuẩn tuyệt đối & mặt đất phẳng:** Robot thật có trượt bánh, sai số odometry, rung lắc 6-DoF (roll/pitch, không chỉ xoay 2D quanh $z$); khi đường gồ ghề, giả định mặt đất phẳng (`depth_from_ground`) và phép biến đổi chỉ theo `(x, y, yaw)` sẽ phát sinh sai số lớn hơn.
- **Không có biến dạng thấu kính & rolling shutter:** Mô phỏng dùng `dist = [0, 0, 0, 0, 0]` và global shutter với độ trễ $\tau$ hằng số; camera thật có méo xuyên tâm/tiếp tuyến, rolling shutter và trễ truyền/phơi sáng có jitter, còn đồng hồ các cảm biến có thể trôi (clock drift) theo thời gian chứ không chỉ lệch một hằng số $\tau$ cố định.
- **Ảnh hưởng tới kết luận:** Quy trình chẩn đoán từng bước (tách tĩnh/động → hiệu chuẩn ${}^C T_L$ → tìm $\tau$ → deskew) vẫn hoàn toàn đúng về nguyên lý trên robot thật, nhưng các ngưỡng sai số (như RMS < 1 px hay tường < 3 cm) sẽ khó đạt tuyệt đối như mô phỏng và cần thêm bước khử méo ảnh (undistort), lọc ngoại lai (RANSAC/Huber), đồng bộ đồng hồ phần cứng (PTP/PPS) và ước lượng pose 6-DoF.
