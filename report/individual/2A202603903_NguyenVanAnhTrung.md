# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Văn Anh Trung
- MSSV: 2A202603903
- Repo: https://github.com/FPT-Trungocsdiogee/K5-L3-Track4-DAY25-NguyenVanAnhTrung-2A202603903-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Mình đoán A* + làm mượt sẽ về đích trước vì RRT* sử dụng tree ngẫu nhiên nên nó có thể mất nhiều thời gian để hoàn thành hơn A* và A* hoạt động cùng cơ chế với dầu loang nên có thể tìm tới đích nhanh hơn | Ở `l_d` 0,3 m, cả bốn planner đều 5/5; A* + làm mượt nhanh nhất (14,68 s), kế đến RRT* + làm mượt (14,78 s), RRT* (14,85 s), A* (15,15 s). Va chạm xuất hiện từ `l_d` 0,6 m: A* 1 lượt, A* + làm mượt 2 lượt (ở 0,6 m), và 1–3 lượt mỗi planner ở 1,0 m | Đúng một phần | Đúng là A* + làm mượt cho thời gian tới đích thấp nhất ở `l_d` 0,3 m, và RRT* chậm hơn hẳn khi lập kế hoạch (334,8–343,2 ms so với 5,2–8,0 ms). Nhưng chênh lệch thời gian lái chỉ khoảng 0,1–0,5 s, gần mức dao động giữa các seed. Thời gian lập kế hoạch không quyết định thời gian tới đích. Phần "dầu loang" không được kiểm chứng bằng số đo. |
| B | <điền dự đoán B> | <điền hình dạng ranh giới theo `W × l_d`> | <điền> | <điền> |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: <điền số điểm với tới được>/200 điểm với tới được, sai số FK lớn nhất <điền> m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`: <điền>.
- Điểm `(0,5; 0,2)`: <điền số nghiệm IK và hai cặp `(q1, q2)`>.
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m chiếm <điền phép tính và số ô> ô.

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
| 0,6 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 0,8 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,0 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,2 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,4 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |
| 1,6 | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền> | <điền>/5 |

- Quan hệ gần đúng của ranh giới: <điền, ví dụ dạng `l_d ≲ f(W)`, dẫn ô cụ thể trong bảng>.
- Giải thích hình học: <điền: pure pursuit nhắm tới điểm cách `l_d`, ở góc hành lang đường thẳng tới điểm đó đi cách tường bao xa? Có ít nhất một phép tính với bán kính robot 0,2 m>.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: <điền một trường hợp và một thí nghiệm thêm>.
- `l_d` chọn tăng hay giảm theo `W`, vì sao quy tắc `choose` (tới đích trước, rồi nhanh) cho kết quả đó: <điền>.

## 4. Giới hạn

1. <điền giới hạn 1, cụ thể, có số nếu được>
2. <điền giới hạn 2>
3. <điền giới hạn 3>

Thảo luận diffusion planner: <điền 2–4 câu: planner học từ dữ liệu vẫn đưa đường cho controller bám, vậy kết quả TN A và TN B có thay đổi không?>

## 5. Bonus

Chỉ giữ và điền các dòng bonus bạn đã làm. Xóa cả mục này nếu bỏ qua bonus.

- Bản đồ tự dựng + lập lại kế hoạch: <điền tỉ lệ tới đích ở nhiễu 0 / 0,02 / 0,05 / 0,1 m, so với TN A ở cùng `l_d` 0,6 m và `v_ref` 0,6 m/s>.
- Phân tích một lượt hỏng: <điền seed, mức nhiễu, `status`, khoảng hở nhỏ nhất, `n_replans`, và giả thuyết nguyên nhân>.
- Ranh giới với đường A*: <điền so với mục 3 ở cùng `v_ref`>.

## Ghi nhận hỗ trợ

Claude Cowork, Claude Code: Gợi ý code hoàn thành TODO 2-7
Github Copilot: Gợi ý hàm tính inverse kinematics cho TODO 1
