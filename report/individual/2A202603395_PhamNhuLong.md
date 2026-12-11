# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Pham Nhu Long
- MSSV: 2A202603395
- Repo: https://github.com/Long1806T/K5--Level--Track4-DAY25-PhamNhuLong-2A202603395-ROBOT.

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

Thứ tự chạy (xem `src/robot/results/runs.csv`): `arm` → `predict A` → `matrix` → `predict B` → `phase --astar` → `noise`. Mỗi thí nghiệm chạy đúng một lần, không chạy lại sau khi xem kết quả eval.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | "Mình đoán ở v_ref 0,6 m/s cặp thắng (theo tỉ lệ tới đích rồi thời gian TB) là A* + làm mượt với l_d 0,6 m. l_d 1,0 m sẽ có nhiều va chạm nhất với mọi planner, vì pure pursuit cắt góc vào phía trong khúc rẽ: độ lệch vào trong cỡ (l_d/2)·sin(θ/2), với θ = 45° và l_d = 1,0 m là khoảng 0,19 m, lớn hơn biên làm phồng 0,05 m mà đường A* (đi sát mép vùng làm phồng) để lại, nên robot chạm vật cản ở phía trong khúc rẽ. l_d 0,3 m bám sát nhất (CTE rms nhỏ nhất) nhưng với A* thô và RRT* thô sẽ lắc ở các góc 45°/90° nên chậm hơn. RRT* thô có đường dài và gấp khúc nhất nên thời gian tới đích lớn nhất. Thời gian lập kế hoạch RRT* (1500 vòng, kiểm va chạm cho mỗi hàng xóm) sẽ lớn hơn A* ít nhất 5 lần; làm mượt giảm độ cong lớn nhất của A* nhưng không làm tăng khoảng hở nhỏ nhất." | Ở `v_ref` 0,6 m/s cặp thắng là A* + làm mượt với `l_d` 0,3 m (5/5 tới đích, TB 12,36 s). `l_d` 1,0 m có nhiều va chạm nhất ở cả 4 planner (2–3/5 va chạm). RRT* chậm hơn A* 149 lần khi lập kế hoạch (1079,9 ms so với 7,2 ms, trung vị). | Đúng một phần | Đúng planner thắng, đúng `l_d` 1,0 m tệ nhất, đúng RRT* lập kế hoạch chậm hơn nhiều. Sai `l_d` thắng (0,3 m chứ không phải 0,6 m): ở `l_d` 0,3 m robot không lắc mà còn nhanh hơn (A* + làm mượt 12,36 s so với 12,79 s ở 0,6 m). Sai cơ chế va chạm: cả 11 lượt va chạm đều xảy ra trong 5,85 s đầu, gần điểm xuất phát, không phải ở khúc rẽ giữa đường (mục 2). Câu "RRT* thô chậm nhất" chỉ đúng ở `l_d` 0,3 m (RRT* thô 12,93 s, chậm nhất trong 4 planner ở `l_d` này); ở `l_d` 0,6 m RRT* thô (12,33 s) nhanh hơn A* thô (12,93 s). Làm mượt A* tăng khoảng hở nhỏ nhất ở `l_d` 0,3 m (0,045 → 0,060 m) nhưng giảm ở `l_d` 0,6 m (0,017 → 0,008 m), nên câu cuối cũng chỉ đúng một nửa. |
| B | "Mình đoán ranh giới giữa tới đích và va chạm là một đường l_d_max tăng gần tuyến tính theo W: l_d < l_d_max(W), và va chạm xảy ra ở tường phía trong góc. Cơ chế: ở góc rẽ θ, pure pursuit cắt góc vào trong cỡ (l_d/2)·sin(θ/2), còn tâm robot cách góc trong của hành lang W/(2·cos(θ/2)) theo đường phân giác, phải giữ cách tường ít nhất 0,2 m. Với góc gắt nhất θ = 110°: (l_d/2)·0,82 < W/(2·0,57) − 0,2 cho l_d_max ≈ 2,1·W − 0,5, tức khoảng 0,8 m ở W 0,6 m, 1,2 m ở W 0,8 m và lớn hơn 1,4 m khi W ≥ 1,0 m. Ở W 0,6 m (chỉ còn 0,1 m mỗi bên) mình đoán l_d nhỏ 0,2 m cũng hỏng vì robot lắc và văng ra tường ngoài ở góc (ω tối đa 2 rad/s, bán kính quay nhỏ nhất 0,3 m ở 0,6 m/s), nên vùng tới đích ở W hẹp là một dải l_d ở giữa. Với v_ref 0,6 m/s, l_d chọn bởi choose sẽ tăng theo W vì l_d lớn đi thẳng hơn nên nhanh hơn khi không va chạm." | Ranh giới là đường thẳng `l_d_max ≈ W − 0,2` m (0,4 m ở W 0,6 m; 0,6 m ở W 0,8 m; ... 1,2 m ở W 1,4 m). Cả 68 lượt va chạm đều ở tường phía trong góc. Ở W 0,6 m, `l_d` 0,2 m tới đích 5/5. `l_d` chọn tăng theo W. | Đúng dạng, sai hệ số | Đúng: ranh giới tuyến tính theo W, va chạm ở tường trong, `l_d` chọn tăng theo W. Sai: hệ số dốc và hằng số (đoán 2,1·W − 0,5, đo được ≈ W − 0,2) và sai "dải ở giữa" (không có va chạm tường ngoài ở `l_d` nhỏ). Lỗi hình học trong dự đoán: mình so độ lệch với khoảng cách tới **điểm góc trong** theo đường phân giác `W/(2cos(θ/2))`, trong khi tường trong cách tâm hành lang **theo phương vuông góc** chỉ `W/2`. Với θ = 110° điều đó phóng đại khoảng trống lên `1/cos 55° = 1,74` lần. Làm lại phép tính ở mục 3. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3,78e-16 m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (0,1 m ≤ r ≤ 0,7 m): 117.
- Điểm `(0,5; 0,2)`: r² = 0,29 nằm trong [0,01; 0,49] nên có **2 nghiệm**. `cos q2 = (r² − l1² − l2²)/(2 l1 l2) = (0,29 − 0,16 − 0,09)/0,24 = 0,1667`, `q2 = ±80,41°`. Khuỷu trên (`q2 ≤ 0`): `(q1, q2) = (0,962; −1,403)` rad = (55,12°; −80,41°). Khuỷu dưới: `(−0,201; 1,403)` rad = (−11,52°; 80,41°). Hai nghiệm đối xứng qua đường thẳng gốc → đích (`atan2(0,2; 0,5) = 21,8°`, đúng là trung bình của 55,12° và −11,52°), `q2` trái dấu vì khuỷu nằm ở hai phía của đường đó.
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m: bán kính 0,25/0,05 = 5 ô, đếm các ô `di² + dj² ≤ 25`: `di = 0` có 11 ô, `|di| = 1` có 2×9, `|di| = 2` có 2×9, `|di| = 3` có 2×9, `|di| = 4` có 2×7, `|di| = 5` có 2×1, tổng **81 ô** (kiểm bằng `inflate_grid`: 81). Diện tích 81 × 0,0025 = 0,2025 m², gần πr² = 0,196 m². Làm phồng bằng bán kính robot (cộng biên 0,05 m) biến bài toán "đĩa bán kính 0,2 m không chạm vật cản" thành "điểm tâm không vào vùng làm phồng" (tổng Minkowski), nên planner coi robot là một điểm.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/0, 12,65 s | 5/0, 12,93 s | 3/2, 14,67 s | 7,2 | 14,99 |
| A* + làm mượt | **5/0, 12,36 s** | 5/0, 12,79 s | 3/2, 14,58 s | 10,9 | 8,77 |
| RRT* | 5/0, 12,93 s | 4/1, 12,33 s | 3/2, 14,00 s | 1079,9 | 7,99 |
| RRT* + làm mượt | 5/0, 12,83 s | 4/1, 12,25 s | 2/3, 12,95 s | 1104,6 | 9,04 |

- Cặp được chọn trên seed tuning: A* + làm mượt, `l_d` 0,3 m (5/5 tới đích như 5 cặp khác, nhưng thời gian TB nhỏ nhất 12,36 s). Trên 5 seed eval: tới đích 5/5, thời gian TB 12.68 s, CTE rms trung vị 0.029 m, khoảng hở nhỏ nhất 0.056 m, không va chạm.
- Thời gian lập kế hoạch: ở 5 phòng tuning, A* lấy ra 290–1899 ô (`n_expanded`) trong 2,0–25,7 ms (trung vị 7,2 ms); RRT* luôn chạy đủ 1500 vòng, giữ 920–1042 nút (`n_nodes`) trong 184–1094 ms (trung vị 1079,9 ms), tức chậm hơn A* khoảng 1079,9/7,2 ≈ 150 lần. Làm mượt cộng thêm ít: A* 7,2 → 10,9 ms, RRT* 1079,9 → 1104,6 ms. Chất lượng đường gần nhau: ví dụ phòng tuning thứ 4, A* + làm mượt dài 9,36 m, RRT* + làm mượt 9,50 m.
- Độ cong lớn nhất phản ánh góc gãy của đường, không phải độ mượt thật: sau khi lấy mẫu lại 0,05 m, một góc gãy φ cho độ cong Menger ≈ `2 sin(φ/2)/0,05`. Góc 45° của A* thô cho `2 · 0,383 / 0,05 = 15,3` 1/m, khớp trung vị 14,99 1/m. Cắt tắt bỏ bớt góc (trung vị còn 8,77 1/m) nhưng vẫn để lại đường gấp khúc, nên không về 0.
- **Cơ chế của các lượt va chạm** (11 lượt, đều trên seed tuning): tất cả xảy ra sớm, từ 1,9 s đến 5,85 s sau khi xuất phát (cột `time` trong `matrix.csv`), và `cte_max` của các lượt này lớn: 0,39–0,58 m ở `l_d` 1,0 m, 0,237 m ở `l_d` 0,6 m, trong khi CTE rms trung vị chỉ 0,03–0,17 m. Mình chạy lại 5 lượt va chạm (`navigate` với đúng planner và seed, thí nghiệm thêm ngoài `run_all.py`): robot dừng ở cách điểm xuất phát 0,55–1,22 m, và hướng ban đầu `world.start` lệch hướng đường 98°–172°. Cơ chế (suy luận từ số đo trên): pure pursuit chỉ quay tại chỗ khi `|α| > 90°`. Khi `|α|` vừa xuống dưới 90°, robot bắt đầu chạy trên cung tròn bán kính `R = L / (2 sin α)`. Với `α ≈ 90°`, `R ≈ l_d / 2`, nên cung phình ra khỏi đường khoảng `R`: 0,5 m ở `l_d` 1,0 m, 0,3 m ở `l_d` 0,6 m, 0,15 m ở `l_d` 0,3 m. Điểm xuất phát được sinh với `sdf > 0,55` m, tức khoảng hở mép robot ≥ 0,35 m. Phình 0,15 m (`l_d` 0,3 m) nằm trong khoảng đó, nên `l_d` 0,3 m không va chạm lượt nào ở cả 4 planner; phình 0,5 m (`l_d` 1,0 m) thì vượt, nên va chạm 2–3/5. Khoảng hở nhỏ nhất xấu nhất cũng giảm dần theo `l_d` ở A* + làm mượt: 0,060 m (0,3 m) → 0,008 m (0,6 m) → −0,011 m (1,0 m).

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5. Biểu đồ: `src/robot/figures/phase_heatmap.png`.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 1 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 1 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 3 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Eval (`v_ref` 0,6 m/s, `l_d` đã chọn): 5/5 tới đích ở mọi bề rộng, thời gian TB 19,60 / 19,29 / 19,09 / 18,84 / 18,78 / 18,78 s cho W 0,6 → 1,6 m. Mọi lượt hỏng trên tuning (68/210) là `collision`, không có `timeout`.

- **Quan hệ gần đúng của ranh giới:** `l_d` lớn nhất còn 5/5 tới đích là `l_d_max ≈ W − 0,2` m: 0,4 m ở W 0,6 m; 0,6 m ở W 0,8 m; 0,8 m ở W 1,0 m; 1,0 m ở W 1,2 m; 1,2 m ở W 1,4 m; ở W 1,6 m cả 1,4 m vẫn 5/5. Vượt ranh giới một bậc (0,2 m) thì tỉ lệ tới đích rơi về 0–1/5 (W 0,6–1,2 m) hoặc 3/5 (W 1,4 m), nên ranh giới khá sắc. Không có biên dưới: `l_d` 0,2 m tới đích 5/5 ở mọi W.
- **Giải thích hình học.** Khi robot qua một góc rẽ θ, pure pursuit nhắm vào điểm đã ở trên nhánh sau, nên robot đi gần theo dây cung độ dài ≈ `l_d` nối hai điểm trên hai nhánh. Với hai điểm cách đỉnh `a` trên mỗi nhánh (góc trong `π − θ`), dây cung dài `2a·cos(θ/2)`; trung điểm cách mỗi nhánh `a·sin(θ/2)·cos(θ/2)`. Đặt dây cung = `l_d` thì độ lệch ngang khỏi tâm hành lang về phía trong là `e = (l_d/2)·sin(θ/2)`. Tường trong cách tâm hành lang `W/2`, robot bán kính 0,2 m, nên va chạm khi `W/2 − (l_d/2)·sin(θ/2) < 0,2`, tức `l_d > (W − 0,4) / sin(θ/2)`. Góc gắt nhất trong 5 hành lang tuning là 108,2° (`sin 54,1° = 0,810`), cho `l_d_max = (W − 0,4)/0,81`: 0,25 / 0,49 / 0,74 / 0,99 / 1,23 / 1,48 m cho W 0,6 → 1,6 m. Mô hình đúng dạng (tuyến tính theo W, va chạm ở tường trong: cả 68 lượt va chạm đều nằm ở phía trong góc, kiểm bằng dấu của tích có hướng giữa vị trí va chạm và nhánh hành lang) nhưng bảo thủ khoảng 0,1–0,15 m so với bảng. Kiểm ở W 1,6 m (`figures/clearance_vs_lookahead.png`): khoảng hở nhỏ nhất đo được 0,533 / 0,51 / 0,446 / 0,362 / 0,258 / 0,174 / 0,075 m cho `l_d` 0,2 → 1,4 m, còn mô hình cho `0,6 − 0,405·l_d` = 0,52 / 0,44 / 0,36 / 0,28 / 0,20 / 0,11 / 0,03 m. Độ dốc đo được ≈ (0,446 − 0,075)/0,8 = 0,46 m/m gần 0,405 m/m của mô hình, nhưng robot luôn ở ngoài dây cung một chút vì quỹ đạo pure pursuit là cung tròn và điểm đích trượt dần trên nhánh sau.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào:** (1) **Đường A* thay cho tâm hành lang** (đã đo, bonus `--astar`): A* trên lưới làm phồng 0,25 m đi sát góc trong, nên ở góc khoảng hở mép robot chỉ còn ≈ 0,05 m bất kể W. Ranh giới khi đó gần như **không phụ thuộc W**: `l_d` 0,2 m tới đích 5/5 ở mọi W, `l_d` 0,4 m chỉ 0–4/5, `l_d` ≥ 0,8 m 0/5 ở mọi W (bảng trong mục 5). Quan hệ `W − 0,2` chỉ đúng khi đường tham chiếu nằm giữa hành lang. (2) **Tốc độ cao hơn** (chưa đo): ở `v_ref` 0,8 m/s, bán kính quay nhỏ nhất khi `ω` bão hoà là 0,8/2 = 0,4 m, và giới hạn gia tốc `ω` 6 rad/s² làm robot trễ vào cua; có thể xuất hiện va chạm tường **ngoài** ở `l_d` nhỏ và W hẹp, tức ranh giới có thêm biên dưới. Cách kiểm: gọi `experiments.phase_map(seeds_tuning, v_ref=0.8)` trong script riêng, so bảng và đếm va chạm tường trong / ngoài. (3) **Góc gắt hơn** 110°: theo mô hình `l_d_max` giảm theo `1/sin(θ/2)`; kiểm bằng `corridor_world(seed, W, turn_deg=(120, 150))` với `navigate`.
- **`l_d` chọn tăng theo W** (0,4 → 1,2 m). Quy tắc `choose` xếp tỉ lệ tới đích trước, rồi thời gian TB. Trong vùng an toàn, thời gian giảm khi `l_d` tăng (W 1,6 m: 21,60 s ở 0,2 m, 19,81 s ở 0,8 m, 19,46 s ở 1,2 m) vì `l_d` lớn cắt góc, quãng đường ngắn hơn, và độ cong lệnh `2 sin α / l_d` nhỏ hơn nên `ω` ít bị kẹp và `v` ít bị giảm. Vì vậy `choose` chọn `l_d` lớn nhất còn 5/5, tức `l_d` nằm ngay sát ranh giới. Ở W 1,6 m nó chọn 1,2 m (19,46 s) thay vì 1,4 m (19,48 s) vì nhanh hơn 0,02 s. Hệ quả: cấu hình được chọn có biên an toàn mỏng, ví dụ W 1,2 m eval khoảng hở nhỏ nhất chỉ 0,0026 m dù 5/5 tới đích.

## 4. Giới hạn

1. **Chỉ là mô phỏng numpy 2D:** robot tròn, unicycle 20 Hz có giới hạn gia tốc nhưng không trượt bánh, không có động lực học, vị trí lấy đúng tuyệt đối (không có sai số định vị). Khoảng hở 0,0026 m (W 1,2 m eval) hay 0,056 m (TN A eval) vẫn tính là thành công ở đây; trên robot thật sai số định vị vài cm đủ biến chúng thành va chạm. Không suy ra cho robot thật.
2. **Chỉ một tốc độ `v_ref` 0,6 m/s** và chỉ 5 seed tuning + 5 seed eval mỗi ô. Ranh giới `W − 0,2` và cặp thắng (A* + làm mượt, `l_d` 0,3 m) chỉ đúng ở tốc độ này; mỗi ô 5 lượt nên một lượt chênh là 20 điểm phần trăm (ví dụ RRT* `l_d` 0,6 m 4/5 so với A* 5/5 không đủ để kết luận RRT* kém hơn).
3. **Kết quả TN A bị chi phối bởi hướng xuất phát ngẫu nhiên**, không phải bởi chất lượng planner: mọi va chạm xảy ra trong 5,85 s đầu do hướng ban đầu lệch 98°–172° (mục 2). Nếu controller quay tại chỗ tới khi `|α|` nhỏ (ví dụ < 30°) trước khi chạy, xếp hạng `l_d` có thể khác. Thời gian lập kế hoạch đo bằng đồng hồ máy, phụ thuộc máy và cách cài (A* viết bằng Python thuần), nên chỉ so tỉ lệ (≈ 150 lần), không so số tuyệt đối.

Thảo luận diffusion planner: planner học từ dữ liệu vẫn đưa ra một chuỗi waypoint cho pure pursuit bám, nên cơ chế của TN B không đổi: va chạm phụ thuộc độ lệch dây cung `(l_d/2)·sin(θ/2)` so với khoảng trống còn lại giữa đường tham chiếu và tường. Thứ đổi là **vị trí** đường trong hành lang. Nếu đường học được đi giữa hành lang như dữ liệu người lái thì ranh giới gần `W − 0,2`; nếu nó đi sát góc như A* thì ranh giới co về `l_d` ≈ 0,2 m như bonus `--astar`. Ở TN A, diffusion planner không có bảo đảm không va chạm như A* trên lưới làm phồng, nên cần thêm bước kiểm va chạm hoặc safety filter; số thời gian lập kế hoạch cũng khác hẳn (nhiều bước khử nhiễu so với 7,2 ms của A*).

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch** (`noise`, 5 seed tuning, `l_d` 0,6 m, `v_ref` 0,6 m/s, lập lại kế hoạch mỗi 1 s): tới đích 4/5, 4/5, 5/5, 5/5 ở nhiễu 0 / 0,02 / 0,05 / 0,1 m, thời gian TB 13,49 / 13,48 / 12,84 / 12,86 s. So với TN A ở cùng `l_d` 0,6 m và `v_ref` 0,6 m/s, A* thô có bản đồ trước tới đích 5/5, thời gian TB 12,93 s. Số lượt quét (`n_replans`) 8–17 mỗi lượt; số ô trúng (`map_hits`) tăng theo nhiễu, ví dụ seed tuning đầu 418 → 801 ô từ nhiễu 0 đến 0,1 m, vì nhiễu làm điểm trúng rơi vào nhiều ô khác nhau.
- **Phân tích một lượt hỏng:** seed tuning 7248926143766426431, nhiễu 0 m: `status` `collision` lúc 7,25 s, khoảng hở nhỏ nhất −0,0164 m, `n_replans` 8, `map_hits` 376. Chạy lại có ghi lại bản đồ (thí nghiệm thêm): robot chạm ở (3,32; 8,25), tức góc trên bên phải của hộp tâm (2,73; 7,44), nửa cạnh (0,41; 0,75), góc hộp ở (3,14; 8,19), cách tâm robot `√(0,18² + 0,06²) ≈ 0,19 m` < 0,2 m. Tại đó ô của robot **đã** nằm trong vùng làm phồng của bản đồ tự dựng, nên bản đồ không thiếu vật cản; robot vào vùng đó vì pure pursuit `l_d` 0,6 m cắt góc khi đường A* vòng quanh góc hộp, đúng cơ chế dây cung ở mục 3 (đường A* sát vùng làm phồng chỉ chừa 0,05 m). Ở nhiễu 0,05 m cùng seed robot tới đích, nhưng khoảng hở nhỏ nhất chỉ 0,0039 m ở gần cùng chỗ (3,26; 8,35), nên mình không cho rằng nhiễu làm tốt hơn: đường A* lệch đi vài cm vì bản đồ khác, và robot lọt qua với biên 4 mm. Tỉ lệ 5/5 ở nhiễu cao hơn là may, không phải cải thiện; với 5 seed, chênh 4/5 so với 5/5 không có ý nghĩa thống kê.
- **Ranh giới với đường A*** (`phase --astar`, seed tuning, `v_ref` 0,6 m/s, số lượt tới đích / 5):

  | `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | ≥ 0,8 |
  |---|---|---|---|---|
  | 0,6 | 5 | 0 | 0 | 0 |
  | 0,8 | 5 | 2 | 0 | 0 |
  | 1,0 | 5 | 2 | 0 | 0 |
  | 1,2 | 5 | 3 | 0 | 0 |
  | 1,4 | 5 | 3 | 0 | 0 |
  | 1,6 | 5 | 4 | 2 | 0 |

  So với tâm hành lang ở cùng `v_ref` 0,6 m/s: `l_d_max` (5/5) là 0,2 m ở **mọi** W thay vì `W − 0,2` m (0,4–1,4 m). Ví dụ W 1,6 m, `l_d` 0,8 m: tâm hành lang 5/5, đường A* 0/5. Cơ chế: A* trên lưới làm phồng 0,25 m lấy đường ngắn nhất ôm sát góc trong, nên khoảng trống còn lại ở góc là 0,25 − 0,2 = 0,05 m, không phụ thuộc W. Mô hình dây cung cho va chạm khi `(l_d/2)·0,81 > 0,05`, tức `l_d > 0,12` m; đo được 0,2 m vẫn 5/5, 0,4 m còn 0–4/5, tức mô hình lại bảo thủ khoảng 0,1–0,2 m như ở mục 3. W rộng chỉ giúp chút ít ở `l_d` 0,4–0,6 m (W 1,6 m: 4/5 và 2/5); giả thuyết (chưa kiểm): hành lang rộng cho đường A* thêm chỗ để đi chéo cắt góc nên các góc gãy trên đường A* bớt gắt.
- **Trình bày:** `src/robot/figures/phase_heatmap.png` (heatmap tới đích theo W × `l_d`, hai bảng: tâm hành lang và A*) và `src/robot/figures/clearance_vs_lookahead.png` (khoảng hở nhỏ nhất đo được và theo mô hình dây cung ở W 1,6 m), vẽ bằng `src/robot/figures/plot.py` từ `results/phase.csv`.

## Ghi nhận hỗ trợ

Dùng một trợ lý AI để viết code TODO 1–7 và bonus trong `solution.py`, viết dự đoán trước khi chạy, chạy các thí nghiệm, viết script vẽ biểu đồ và soạn báo cáo này từ số đo trong `results.json` / `results/*.csv` và các lần chạy lại có ghi ở trên. Mình đã đọc và có thể giải thích từng dòng code đã nộp. Tài liệu: README, RUBRIC và docstring của lab.
