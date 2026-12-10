# Báo cáo Day 24 · Robot · Bản tham khảo

Đặng Long Nhật · MSSV `2A202603483` · Python 3.12.16, NumPy 2.3.5 · mô phỏng 2D.

Codex thực hiện bảy nhóm TODO, ghi ba dự đoán, chạy thí nghiệm và soạn báo cáo tham khảo. Các dự đoán và nhận xét dưới đây do Codex viết. Phạm vi AI được phép trong bài nộp cá nhân do Key Coach công bố theo [quy tắc Day 24](../../RULES.md#dùng-ai-và-trao-đổi).

Hồ sơ máy sinh gồm trạng thái thí nghiệm, bảng kết quả theo từng lượt và nhật ký theo thứ tự thực thi. [Kết quả JSON](../../src/robot/results.json) · [A.csv](../../src/robot/results/A.csv) · [B.csv](../../src/robot/results/B.csv) · [C.csv](../../src/robot/results/C.csv) · [runs.csv](../../src/robot/results/runs.csv)

## A · Offset thời gian

**Dự đoán** · 10/12/2026, 23:50:20.823 ICT

> Codex dự đoán compensated dùng gyro giảm ATE trung bình trên tuning so với nearest ở offset 0,15–0,20 s, vì trừ trễ đặt cập nhật beacon gần thời điểm đo và gyro giữ góc quay giữa các lần quét.

Mỗi hàng lấy trung bình bốn seed qua năm mức offset 0–0,20 s. ATE đo RMSE vị trí trên toàn quỹ đạo. NIS dùng innovation beacon hai chiều, NEES dùng sai số pose ba chiều. Hai cột trong dải ghi tỷ phần mẫu nằm trong khoảng χ² hai phía 95% tương ứng.

| Tập | Chế độ | Gyro | Số lượt | ATE (m) | NIS TB | NIS trong dải | NEES trong dải |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| tuning | compensated | Không | 20 | 0.0273 | 2.073 | 0.945 | 0.798 |
| tuning | compensated | Có | 20 | 0.0340 | 3.954 | 0.869 | 0.642 |
| tuning | interpolated | Không | 20 | 0.0626 | 2.347 | 0.935 | 0.336 |
| tuning | interpolated | Có | 20 | 0.0696 | 7.650 | 0.824 | 0.235 |
| tuning | nearest | Không | 20 | 0.0618 | 2.350 | 0.935 | 0.341 |
| tuning | nearest | Có | 20 | 0.0689 | 7.565 | 0.824 | 0.237 |
| eval | compensated | Không | 20 | 0.0344 | 2.074 | 0.947 | 0.709 |

Ở offset 0,15–0,20 s, ATE tuning của compensated có gyro là 0,0344 m, so với 0,1011 m của nearest có gyro. Mức giảm này phù hợp với dự đoán về bù trễ. Compensated dùng odometry bánh xe đạt 0,0275 m trên cùng nhóm offset và ATE trung bình thấp nhất trên toàn tuning, nên runner chọn cấu hình này cho eval. Kết quả chưa cho thấy ưu thế ATE của gyro trong điều kiện nhiễu và lỗi của mô phỏng.

Lượt eval seed `7425759430161904333` có `offset=0.15`, `estimated_offset=0.15` s, ATE 0,0146 m và không bỏ lượt quét. Dùng offset 0,15 s và giả định v = 0,5 m/s, ω = 0,4 rad/s và beacon cách r = 3 m. Lệch tịnh tiến v·Δt = 0,075 m, còn lệch ngang do quay xấp xỉ ω·Δt·r = 0,180 m. Phép tính minh họa độ nhạy khi quay tăng theo khoảng cách. ATE ở bảng trên tổng hợp sai số trên toàn quỹ đạo. [Dòng nguồn trong A.csv](../../src/robot/results/A.csv)

## B · Quỹ đạo và quyết định dừng

**Dự đoán** · 10/12/2026, 23:50:21.031 ICT

> Codex dự đoán trên eval, CV có FDE thấp ở người đi đều tại horizon 1 s, CTRV giảm FDE ở người quay đều tại horizon 3 s nhờ tốc độ góc, còn static có lợi khi người dừng đủ lâu.

FDE trung bình của CV trên tuning lần lượt là 1,674 m, 1,561 m, 1,516 m và 1,577 m tại σₐ = 0,5, 1, 2 và 4 m/s². Runner chọn σₐ = 2 m/s² theo FDE tuning. Trên bốn seed eval, FDE CV trung bình theo cách gộp nhóm của runner là 1,630 m, HOTA trung bình là 0,398 và IDF1 trung bình là 0,505.

Ba giá trị trong mỗi ô lần lượt là ADE (m), FDE (m) và tỷ lệ miss khi FDE vượt 0,5 m. Bảng eval gộp theo số mẫu có track khớp, ký hiệu là n. [Bảng từng seed](../../src/robot/results/B.csv)

| Kiểu | Horizon (s) | n | CV | CTRV | Static |
| --- | --- | --- | --- | --- | --- |
| ctrv | 1 | 437 | 0.348 / 0.650 / 73.7% | 0.244 / 0.353 / 18.5% | 0.733 / 1.270 / 100.0% |
| ctrv | 2 | 437 | 0.822 / 1.920 / 100.0% | 0.367 / 0.600 / 52.4% | 1.310 / 2.362 / 100.0% |
| ctrv | 3 | 437 | 1.507 / 3.724 / 100.0% | 0.485 / 0.812 / 68.9% | 1.825 / 3.215 / 100.0% |
| cv | 1 | 325 | 0.264 / 0.422 / 27.4% | 0.277 / 0.459 / 34.2% | 0.705 / 1.205 / 100.0% |
| cv | 2 | 325 | 0.482 / 0.957 / 62.5% | 0.540 / 1.126 / 80.3% | 1.252 / 2.272 / 100.0% |
| cv | 3 | 325 | 0.770 / 1.696 / 81.2% | 0.891 / 1.993 / 93.8% | 1.777 / 3.274 / 100.0% |
| random_walk | 1 | 391 | 0.452 / 0.842 / 73.4% | 0.462 / 0.871 / 72.9% | 0.715 / 1.205 / 100.0% |
| random_walk | 2 | 391 | 0.963 / 2.017 / 91.8% | 0.999 / 2.093 / 92.8% | 1.214 / 2.087 / 100.0% |
| random_walk | 3 | 391 | 1.550 / 3.319 / 98.2% | 1.590 / 3.323 / 97.4% | 1.624 / 2.695 / 100.0% |
| walk_stop | 1 | 337 | 0.310 / 0.526 / 41.8% | 0.346 / 0.627 / 51.3% | 0.497 / 0.848 / 64.1% |
| walk_stop | 2 | 337 | 0.613 / 1.282 / 79.8% | 0.730 / 1.545 / 90.8% | 0.886 / 1.618 / 77.4% |
| walk_stop | 3 | 337 | 1.009 / 2.238 / 94.7% | 1.180 / 2.503 / 97.9% | 1.262 / 2.337 / 88.7% |

- Với người đi đều tại 1 s, CV có FDE 0,422 m, thấp hơn CTRV 0,459 m và static 1,205 m. Với người quay đều tại 3 s, CTRV đạt 0,812 m so với 3,724 m của CV. Ước lượng tốc độ góc từ lịch sử track có ích khi tốc độ quay duy trì được, còn sai số góc có thể tích lũy với horizon và làm giảm lợi thế ở nhóm đi thẳng.
- Trong nhóm walk_stop, CV có FDE thấp nhất ở cả ba horizon. Static có tỷ lệ miss thấp hơn CV tại 3 s (88,7% so với 94,7%), dù FDE trung bình cao hơn (2,337 m so với 2,238 m). Kết quả gộp đi–dừng chưa cô lập các khoảng đứng yên đủ lâu để kiểm trực tiếp phần dự đoán đó. Trong random_walk tại 3 s, static có FDE thấp nhất nhưng miss 100% và ADE cao hơn cả CV lẫn CTRV.
- Schöller và cộng sự dùng vị trí từ video ETH/UCY, lấy vận tốc từ hai mẫu cuối rồi dự đoán đến 4,8 s. Robot dùng vận tốc ước lượng từ track LiDAR và kiểm các nhóm chuyển động mô phỏng ở 1–3 s. Hai phép thử đều cho thấy giá trị của baseline CV, với mức sai số phụ thuộc dữ liệu, loại chuyển động và horizon. [Schöller và cộng sự, 2020](https://arxiv.org/abs/1903.07933)

Mỗi mẫu dừng là một cặp người–thời điểm. Nhãn nguy hiểm là khoảng cách thật dưới 0,5 m trong cửa sổ 2 s. C là phần bù khoảng cách theo mét. Cả hai luật ra lệnh dừng khi thiếu track và vẫn tính những mẫu đó trong mẫu số. Luật predictive dùng vận tốc tiếp cận ước lượng và 3σ dọc theo đường nối người–robot.

| C | Luật | n | Nguy hiểm | Dừng sót | Dừng thừa | Thiếu track |
| --- | --- | --- | --- | --- | --- | --- |
| 0.1 | predictive | 1792 | 30 | 11 | 354 | 302 |
| 0.1 | worst_case | 1792 | 30 | 11 | 382 | 302 |
| 1.2 | predictive | 1792 | 30 | 5 | 495 | 302 |
| 1.2 | worst_case | 1792 | 30 | 4 | 537 | 302 |

Tại C = 0,1 m, predictive bớt 28 lượt dừng thừa và giữ 11 lượt dừng sót. Tại C = 1,2 m, predictive bớt 42 lượt dừng thừa và tăng từ 4 lên 5 lượt dừng sót. Tăng C giảm dừng sót ở cả hai luật và làm tăng dừng thừa. Luật worst_case giả định mức tiếp cận cố định. Luật predictive nhạy với sai số vận tốc, hướng tiếp cận và hiệp phương sai track.

Độ phủ thực nghiệm một phía 3σ tại horizon 0,65 s là 99,08% trên 325 mẫu đúng mô hình CV và 97,42% trên 1.165 mẫu thuộc ba nhóm còn lại. Cả hai thấp hơn mốc 99,87% của phân bố chuẩn một phía. Mẫu liên tiếp trên cùng quỹ đạo có tương quan. Các đếm trên phản ánh quyết định trong mô phỏng 2D.

## C · Chẩn đoán

**Dự đoán** · 10/12/2026, 23:50:21.216 ICT

> Codex dự đoán ở tuning, CUSUM báo trôi gyro sớm hơn NIS cửa sổ ở cùng h vì tích lũy residual nhỏ kéo dài; cú nhảy timestamp LiDAR tạo xung rõ hơn lỗi trượt bánh.

NIS cửa sổ lấy trung bình 20 mẫu và phân loại kênh bằng residual khi NIS vượt ngưỡng. CUSUM tích lũy biên độ residual từng kênh. Bảng đối chiếu tuning giữ nguyên seed và h. Dấu † chỉ thời gian từ lúc lỗi đến cuối lượt mà phương pháp chưa phát hiện đúng loại. Seed sạch lấy trễ quy ước 0 s. Tần suất báo giả tính trên khoảng trước lỗi hoặc toàn lượt nếu sạch.

| Seed tuning | h | NIS trễ (s) | NIS báo giả/phút | CUSUM trễ (s) | CUSUM báo giả/phút |
| --- | --- | --- | --- | --- | --- |
| 6831932428419279914 · sạch | 4 | 0.000 | 0.000 | 0.000 | 8.000 |
| 6831932428419279914 · sạch | 5 | 0.000 | 0.000 | 0.000 | 8.000 |
| 9466318735573090756 · lidar_jump | 4 | 2.750 | 0.000 | 0.150 | 7.200 |
| 9466318735573090756 · lidar_jump | 5 | 2.750 | 0.000 | 0.150 | 7.200 |
| 15218611241880707239 · wheel_slip | 4 | 35.000† | 0.000 | 2.804 | 0.000 |
| 15218611241880707239 · wheel_slip | 5 | 35.000† | 0.000 | 2.904 | 0.000 |
| 15460850097338087575 · gyro_drift | 4 | 10.005 | 0.000 | 0.805 | 9.600 |
| 15460850097338087575 · gyro_drift | 5 | 13.305 | 0.000 | 0.905 | 12.000 |

NIS bỏ lỡ một seed có lỗi ở mỗi mức h, tổng cộng hai lượt trong tám lượt NIS trên tuning. CUSUM bắt đủ ba seed lỗi ở cả hai mức h, đổi lại báo giả trên seed sạch, LiDAR và gyro. Ở seed gyro, CUSUM phát hiện sau 0,805–0,905 s so với 10,005–13,305 s của NIS, phù hợp dự đoán. Ở seed LiDAR, CUSUM mất 0,150 s, so với 2,804–2,904 s cho trượt bánh. So sánh độ trễ phù hợp với cơ chế xung timestamp, trong điều kiện nhiễu của hai lượt đó.

Runner chọn NIS cửa sổ với h = 4 theo loss trung bình trên tuning. Loss gồm trễ, phạt 30 khi báo đầu sai và phạt 10 theo số báo giả. Giá trị là 19,439 cho NIS h = 4, 27,764 cho NIS h = 5, 60,940 cho CUSUM h = 4 và 63,490 cho CUSUM h = 5.

**Đối chiếu eval** · Chẩn đoán ghi lúc 23:54:45.641 ICT ngày 10/12/2026. Commit [7748f1b](https://github.com/Nhatlong2/K5-L3-Track4-DAY24-DangLongNhat-2A202603483-ROBOT/commit/7748f1b8f490cbbb8e822556d4896b95be1c1577) lưu lời giải `b56a91f637ee` và chẩn đoán trước khi mở nhãn lúc 23:56:25.066 ICT. Nhật ký `reveal` ghi đầy đủ SHA của commit này.

| Seed eval | Nhãn | Mốc lỗi (s) | Báo đầu | Mốc báo (s) | Trễ chấm (s) | Báo giả/phút | Báo đầu đúng |
| --- | --- | ---: | --- | ---: | ---: | ---: | --- |
| 7425759430161904333 | gyro_drift | 28,701 | lidar_jump | 37,507 | 9,706 | 0 | Không |
| 11291853567061549197 | gyro_drift | 30,811 | gyro_drift | 40,999 | 10,188 | 0 | Có |
| 13713735838716432195 | lidar_jump | 29,763 | lidar_jump | 42,645 | 12,882 | 0 | Có |
| 17893904898111481746 | lidar_jump | 28,747 | lidar_jump | 42,652 | 13,905 | 0 | Có |

Báo đầu đúng trên 3/4 seed eval. Ở seed đầu, nhãn báo đầu là `lidar_jump` sau mốc lỗi. Runner tính trễ tới lần báo đúng `gyro_drift` tiếp theo, còn tần suất báo giả đếm sự kiện trước mốc lỗi. Vì vậy seed này có báo đầu sai, trễ 9,706 s và tần suất báo giả bằng 0 theo định nghĩa của thí nghiệm. [Kết quả C](../../src/robot/results/C.csv) · [Nhật ký](../../src/robot/results/runs.csv)

## Tái lập và giới hạn

Chạy từ gốc repo với Python và các gói trong `src/robot/requirements.txt`.

```bash
cd src/robot
python -m pip install -r requirements.txt
python verify.py --mssv 2A202603483 --rerun
```

Bộ test có 53 bài đạt và 4 bài bỏ qua, gồm ba mục bonus và phép đối chiếu tuỳ chọn cần `TRACK4_SIM`. Verifier đã xác nhận khớp JSON/CSV, fingerprint lời giải, thứ tự dự đoán và commit chẩn đoán. Cả chín ngưỡng hiệu năng eval đều đạt ở pha kiểm hồ sơ.

| Metric eval theo cách gộp của verifier | Thực đo | Ngưỡng |
| --- | ---: | ---: |
| ATE lớn nhất (m) | 0,05726 | ≤ 0,093 |
| Tỷ phần NEES trong dải thấp nhất | 0,46318 | ≥ 0,211 |
| Tỷ phần NIS trong dải thấp nhất | 0,93744 | ≥ 0,743 |
| FDE CV lớn nhất (m) | 1,80751 | ≤ 2,248 |
| HOTA thấp nhất | 0,36512 | ≥ 0,204 |
| IDF1 thấp nhất | 0,43353 | ≥ 0,207 |
| Tỷ lệ chẩn đoán đúng | 0,75000 | ≥ 0,400 |
| Trễ phát hiện lớn nhất (s) | 13,90532 | ≤ 19,477 |
| Báo giả lớn nhất (lần/phút) | 0,00000 | ≤ 4,006 |

Kết quả mô tả bốn seed eval với cấu hình nhiễu của lab. B ước lượng quỹ đạo từ track khớp và xử lý thiếu track trong bài toán dừng riêng. C giả định có đoạn nền ban đầu để ước lượng residual. Các chỉ số này chỉ đánh giá dữ liệu mô phỏng 2D.
