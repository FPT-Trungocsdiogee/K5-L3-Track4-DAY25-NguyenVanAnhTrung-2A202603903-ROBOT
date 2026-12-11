# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Văn Anh Trung
- MSSV: 2A202603903
- Repo: https://github.com/FPT-Trungocsdiogee/K5-L3-Track4-DAY25-NguyenVanAnhTrung-2A202603903-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Mình đoán A* + làm mượt sẽ về đích trước vì RRT* sử dụng tree ngẫu nhiên nên nó có thể mất nhiều thời gian để hoàn thành hơn A* và A* hoạt động cùng cơ chế với dầu loang nên có thể tìm tới đích nhanh hơn | Ở `l_d` 0,3 m, cả bốn planner đều 5/5; A* + làm mượt nhanh nhất (14,68 s), kế đến RRT* + làm mượt (14,78 s), RRT* (14,85 s), A* (15,15 s). Va chạm xuất hiện từ `l_d` 0,6 m: A* 1 lượt, A* + làm mượt 2 lượt (ở 0,6 m), và 1–3 lượt mỗi planner ở 1,0 m | Đúng một phần | Đúng là A* + làm mượt cho thời gian tới đích thấp nhất ở `l_d` 0,3 m, và RRT* chậm hơn hẳn khi lập kế hoạch (334,8–343,2 ms so với 5,2–8,0 ms). Nhưng chênh lệch thời gian lái chỉ khoảng 0,1–0,5 s, gần mức dao động giữa các seed. Thời gian lập kế hoạch không quyết định thời gian tới đích. Phần "dầu loang" không được kiểm chứng bằng số đo. |
| B | Mình đoán ranh giới nằm ở mốc 1m-1.2m vì ở đó khoảng cách có thể nhỏ nhất | Ranh giới dịch theo `W`, xấp xỉ `l_d` ≈ W − 0,2 m. Ví dụ: W = 0,6 m đậu 5/5 đến `l_d` 0,4 m, 0/5 từ 0,6 m; W = 1,2 m đậu 5/5 đến 1,0 m, 1/5 ở 1,2 m; W = 1,4 m đậu 5/5 đến 1,2 m, 3/5 ở 1,4 m; W = 1,6 m vẫn 5/5 tới 1,4 m (ngoài lưới) | Sai (chỉ đúng ở W = 1,2 m) | Dự đoán coi ranh giới là một mốc `l_d` cố định ở 1–1,2 m. Số đo cho thấy ranh giới phụ thuộc W: hành lang hẹp cần `l_d` nhỏ hơn. Ý "khoảng cách nhỏ nhất" đúng ở chỗ `l_d` phải nhỏ hơn khoảng trống, nhưng dự đoán không nói theo W. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3,8·10⁻¹⁶ m (bằng 0 trong phạm vi làm tròn số thực). Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (l1 = 0,4 m, l2 = 0,3 m, tức 0,1 ≤ r ≤ 0,7 m) là 117, khớp với `arm_check`.
- Điểm `(0,5; 0,2)`: có 2 nghiệm. r² = 0,29, cos q2 = (0,29 − 0,4² − 0,3²) / (2 · 0,4 · 0,3) = 0,04 / 0,24 = 0,167, nên q2 = ±1,403 rad. Hai cặp: `(q1, q2)` = (−0,20; 1,403) và (0,962; −1,403). Kiểm tra nghiệm đầu: q1 = atan2(0,2; 0,5) − atan2(0,3 sin q2; 0,4 + 0,3 cos q2) = 0,381 − 0,581 ≈ −0,20. `ik_2link` với `elbow_up=True` chọn cặp có q2 ≤ 0, tức (0,962; −1,403).
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m chiếm 81 ô: bán kính 0,25 / 0,05 = 5 ô, và số ô nguyên (i, j) thỏa i² + j² ≤ 25 là 81.

## 2. Planner × controller (TN A)

Ghi ít nhất hai chỉ số eval trong số thời gian tới đích trung bình, CTE rms trung vị và khoảng hở nhỏ nhất từ `matrix.summary_eval`. Chép số gốc hoặc làm tròn đến 2 hay 3 chữ số thập phân. Nếu có ít hơn hai chỉ số, ghi tất cả số đo hiện có và số lượt tới đích dạng `X/5`. Điền “không có số đo” cùng lý do ở các mục không đo được, chẳng hạn `0/5` lượt tới đích vì cả 5 lượt đều `no_path`.

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 · 0 va chạm · 15,15 s | 4/5 · 1 va chạm · 15,25 s | 2/5 · 3 va chạm · 14,05 s | 5,2 | 14,86 |
| A* + làm mượt | 5/5 · 0 va chạm · 14,68 s | 3/5 · 2 va chạm · 15,75 s | 2/5 · 3 va chạm · 13,75 s | 8,0 | 4,91 |
| RRT* | 5/5 · 0 va chạm · 14,85 s | 4/5 · 1 va chạm · 15,96 s | 3/5 · 2 va chạm · 15,02 s | 334,8 | 6,27 |
| RRT* + làm mượt | 5/5 · 0 va chạm · 14,78 s | 4/5 · 1 va chạm · 15,91 s | 4/5 · 1 va chạm · 16,99 s | 343,2 | 5,81 |

- Cặp được chọn trên seed tuning: A* + làm mượt, `l_d` = 0,3 m. Trên 5 seed eval: tới đích 5/5, thời gian TB 12,35 s, CTE rms trung vị 0,030 m, khoảng hở nhỏ nhất 0,051 m.
- Thời gian lập kế hoạch: A* 5,2 ms (A* + làm mượt 8,0 ms) so với RRT* 334,8 ms (RRT* + làm mượt 343,2 ms), tức chậm hơn khoảng 42–66 lần. Số `n_expanded` / `n_nodes` không có trong dữ liệu đã dán nên chưa ghi.
- Cơ chế của các lượt va chạm (giả thuyết, dựa trên số đo): với cùng planner A*, tăng `l_d` từ 0,3 lên 1,0 m làm khoảng hở nhỏ nhất giảm từ 0,047 m xuống −0,017 m, và CTE rms tăng từ 0,025 m lên 0,197 m (gấp khoảng 8 lần). Nhìn trước xa khiến robot cắt góc và chạm tường ở chỗ hẹp. Ở `l_d` 1,0 m, cả bốn planner đều có 1–3 lượt va chạm, nên lỗi do `l_d` chứ không do planner. Làm mượt giảm độ cong trung vị của A* từ 14,86 xuống 4,91 (khoảng 3 lần), nhưng ở `l_d` 0,6 m nó không giúp tới đích (3/5 so với 4/5 của A*).

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 3 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

- Quan hệ gần đúng của ranh giới: `l_d` tới đích 5/5 khi `l_d` ≤ W − 0,2 m, và bắt đầu hỏng quanh `l_d` ≈ W. Ví dụ: W = 0,6 m đạt 5/5 ở `l_d` 0,4 m nhưng 0/5 ở 0,6 m (hàng 0,6); W = 1,2 m đạt 5/5 ở 1,0 m, 1/5 ở 1,2 m (hàng 1,2). Với W = 1,6 m, bảng vẫn 5/5 đến `l_d` 1,4 m nên ranh giới nằm ngoài lưới.
- Giải thích hình học (giả thuyết, chưa tính đầy đủ): pure pursuit lái về điểm cách robot `l_d` dọc theo đường tâm hành lang. Robot bán kính 0,2 m nên khoảng trống mỗi bên đường tâm chỉ là W/2 − 0,2: 0,1 m với W = 0,6 m, 0,3 m với W = 1,0 m, 0,6 m với W = 1,6 m. Khi `l_d` vượt quá W − 0,2 m, đoạn nhìn trước sang tới phía bên kia khúc quanh và robot cắt góc vào tường trong. Số đo khớp với giả thuyết này: ở W = 0,6 m, `l_d` 0,4 m, khoảng hở nhỏ nhất trên seed eval chỉ 0,009 m, tức robot gần chạm tường.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: hành lang sinh ra cố định (4 khúc, đoạn 2–3 m, góc 60–110°), nên ranh giới W − 0,2 m chỉ đo trên họ này. Một trường hợp dễ sai là khúc gấp hơn hoặc đoạn ngắn hơn, khi đó điểm nhìn trước sẽ cắt góc sớm hơn. Thí nghiệm thêm: đổi `turn_deg` trong `corridor_world` (ví dụ 90–150°) rồi chạy lại lưới W × `l_d`, đồng thời tăng số seed từ 5 lên 20 để xem ô 1/5 và 3/5 có ổn định không. Chưa chạy thí nghiệm này.
- `l_d` chọn tăng theo `W` (0,4 → 0,6 → 0,8 → 1,0 → 1,2 → 1,2 m). Hành lang rộng cho phép nhìn trước xa hơn mà không chạm tường. Quy tắc `choose` ưu tiên số lượt tới đích, rồi thời gian. Trong các `l_d` đạt 5/5, `l_d` lớn hơn thường đi nhanh hơn (W = 1,2 m: 21,07 s ở 0,2 m, 19,07 s ở 1,0 m), nên lựa chọn thường rơi vào `l_d` lớn nhất vẫn 5/5. Ở W = 1,6 m, bảng chọn 1,2 m chứ không phải 1,4 m vì 1,4 m chậm hơn (19,07 s so với 18,97 s).

## 4. Giới hạn

1. Đây là mô phỏng numpy 2D: robot tròn bán kính 0,2 m, mô hình unicycle với giới hạn gia tốc, không có trượt bánh, trễ cảm biến hay sai số đo odometry. Số liệu không suy ra cho robot thật.
2. Cỡ mẫu nhỏ: 5 seed tuning và 5 seed eval. Trong TN A, chênh lệch thời gian tới đích giữa các cặp chỉ 0,1–0,5 s (ví dụ ở `l_d` 0,3 m, A* + làm mượt 14,68 s so với A* 15,15 s), nằm trong dao động giữa các seed. Ô 1/5 hay 3/5 ở TN B cũng có thể đổi với seed khác.
3. Họ hành lang cố định và sát tường: ở W = 0,6 m, `l_d` 0,4 m (cấu hình được chọn), khoảng hở nhỏ nhất trên seed eval chỉ 0,009 m. Với seed khác, cấu hình này có thể va chạm, nên kết quả 5/5 không đảm bảo an toàn.

Thảo luận diffusion planner: diffusion planner chỉ thay khâu tạo đường; pure pursuit vẫn bám đường đó với cùng `l_d` và cùng hình học cắt góc. Vì vậy tôi kỳ vọng ranh giới TN B (phụ thuộc W và `l_d`) không đổi. Ở TN A, một planner tạo đường ít cong hơn có thể giảm va chạm ở `l_d` 0,6–1,0 m (A* + làm mượt đã giảm độ cong trung vị từ 14,86 xuống 4,91 nhưng chưa đổi kết quả ở 0,6 m), nên đây là giả thuyết cần thử, chưa phải kết quả.


## Ghi nhận hỗ trợ

Claude Cowork, Claude Code: Gợi ý code hoàn thành TODO 2-7 và tổng hợp số liệu cho báo cáo
Github Copilot: Gợi ý hàm tính inverse kinematics cho TODO 1
