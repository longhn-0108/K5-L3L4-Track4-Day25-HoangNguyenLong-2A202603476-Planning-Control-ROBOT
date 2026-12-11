# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Hoàng Nguyên Long
- MSSV: `2A202603476`
- Repo: https://github.com/longhn-0108/K5-L3L4-Track4-Day25-HoangNguyenLong-2A202603476-Planning-Control-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv` (nhánh chính Robot), cùng `src/av/results.json` và `src/av/results/*.csv` (nhánh phụ AV). Với phép tính tay, ghi rõ công thức và tham số đã dùng. Mọi kết quả đều là **mô phỏng** (numpy 2D cho Robot và AI20K-AV-SIM cho AV), không suy ra cho robot hay xe thật.

---

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép nguyên văn từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Ở v_ref=0.6 m/s trên phòng ngẫu nhiên (lề phình 5 cm), mình đoán astar_smooth với l_d=0.6 m (hoặc 0.3 m) sẽ đạt tỷ lệ tới đích cao nhất và thời gian ngắn nhất vì shortcut rút ngắn đường đi và giảm gấp khúc lưới 8 hướng. Ngược lại, l_d=1.0 m dễ va chạm do pure pursuit cắt góc vượt quá lề phình 5 cm quanh vật cản, còn astar/rrtstar chưa làm mượt dài hơn và có độ cong cục bộ lớn làm kẹp w_max giảm vận tốc. | Ở `v_ref = 0.6 m/s`, trên 5 phòng tuning: `astar_smooth` với `l_d = 0.3 m` thắng (5/5 tới đích, 0 va chạm, thời gian TB `12.59 s`, nhanh nhất trong các cặp đạt 5/5). Tuy nhiên ở `l_d = 0.6 m`, `astar_smooth` chỉ đạt 3/5 (2 va chạm), còn `rrtstar` và `rrtstar_smooth` đạt 5/5. Ở `l_d = 1.0 m`, cả 4 planner đều va chạm nặng (2/5–3/5 tới đích). | Đúng một phần | Đúng ở việc `astar_smooth` (`l_d = 0.3 m`) thắng tổng thể về tốc độ trong nhóm 5/5 và ở `l_d = 1.0 m` cả 4 planner đều va chạm do cắt góc vượt lề 5 cm. Sai ở chỗ dự đoán `astar_smooth` tại `l_d = 0.6 m` vẫn giữ được 5/5: thực tế đường A* bám sát biên vật cản đã làm phồng (cách vật cản thật đúng 5 cm), nên sau khi `shortcut` các đỉnh góc của `astar_smooth` nằm rất sát mép lề 5 cm, khiến `l_d = 0.6 m` cắt góc vượt quá 5 cm và va chạm 2/5 phòng. |
| B | Trong không gian (W, l_d) ở v_ref=0.6 m/s (bán kính robot R=0.2 m, khoảng hở hai bên tâm hành lang là W/2 - 0.2), mình đoán vùng thành công có dạng hình nêm mở rộng khi W tăng: biên trên l_d tăng gần tuyến tính theo W vì pure pursuit cắt góc trong tỷ lệ với l_d và sẽ va tường trong khi độ cắt góc vượt quá W/2 - 0.2; còn ở l_d rất nhỏ (0.2 m), giới hạn gia tốc góc A_W=6 rad/s^2 và độ trễ điều khiển có thể gây dao động hoặc vọt lố ra tường ngoài trong hành lang hẹp W=0.6 m. | Ở `v_ref = 0.6 m/s` trên 5 hành lang tuning (đường tâm): vùng thành công 5/5 có biên trên tuyến tính rất sắc nét `l_d <= W - 0.2 m` (`W = 0.6 m` đạt 5/5 đến `l_d = 0.4 m`; `W = 0.8 m` đến `0.6 m`; `W = 1.0 m` đến `0.8 m`; `W = 1.2 m` đến `1.0 m` và tụt còn 3/5 tại `1.2 m`; `W = 1.4 m` và `1.6 m` đạt 5/5 toàn bộ tới `1.4 m`). Tại `l_d = 0.2 m`, robot vẫn đạt 5/5 ở mọi bề rộng kể cả `W = 0.6 m`. | Đúng một phần | Đúng về dạng hình nêm và biên trên tăng tuyến tính theo `W` do cơ chế cắt góc trong của pure pursuit. Sai ở biên dưới `l_d = 0.2 m`: ở `v_ref = 0.6 m/s`, luật `pure_pursuit` tự giảm vận tốc dài `v` theo tỉ lệ khi `|omega|` bị kẹp tại `w_max = 2 rad/s`, nên robot đi chậm lại quanh góc (`20.00 s` thay vì `18.57 s`) và không bị vọt lố vào tường ngoài ngay cả ở `W = 0.6 m`. |

---

## 1. Tay máy và lưới chiếm chỗ

- `arm`: `117/200` điểm với tới được, sai số FK lớn nhất `3.78e-16 m` (`3.775e-16 m`). Số điểm kỳ vọng theo vành khuyên `|l1 - l2| <= r <= l1 + l2` với `l1 = 0.4 m`, `l2 = 0.3 m` (tức `0.1 m <= r <= 0.7 m`): `117/200` (khớp tuyệt đối).
- Điểm `(x, y) = (0.5, 0.2)` m: khoảng cách tới gốc là $r = \sqrt{0.5^2 + 0.2^2} = \sqrt{0.29} \approx 0.5385\text{ m}$, nằm chặt trong khoảng $(0.1, 0.7)\text{ m}$ nên có **2 nghiệm IK** phân biệt (khuỷu trên `elbow_up = True` và khuỷu dưới `elbow_up = False`):
  - Dùng luật cos: $\cos q_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2} = \frac{0.29 - 0.16 - 0.09}{2 \cdot 0.4 \cdot 0.3} = \frac{0.04}{0.24} = \frac{1}{6} \approx 0.1667 \Rightarrow |q_2| = \arccos(1/6) \approx 1.4033\text{ rad}$ ($\approx 80.41^\circ$).
  - Nghiệm khuỷu trên (`elbow_up = True`, $q_2 \le 0$): `(q1, q2) = (0.9620 rad, -1.4033 rad)`.
  - Nghiệm khuỷu dưới (`elbow_up = False`, $q_2 \ge 0$): `(q1, q2) = (-0.2010 rad, +1.4033 rad)`.
  - Hai nghiệm đối xứng qua đường nối gốc tới đích `(0.5, 0.2)`: có cùng độ lớn góc khuỷu $|q_2|$ nhưng ngược dấu, dẫn tới khớp vai $q_1$ lệch tương ứng.
- Một vật cản dạng điểm sau khi làm phồng bán kính $R_{\text{inf}} = 0.25\text{ m}$ (bán kính robot $0.20\text{ m}$ + biên an toàn $0.05\text{ m}$) trên lưới độ phân giải $\Delta = 0.05\text{ m}$ có bán kính theo số ô là $r_{\text{cells}} = R_{\text{inf}} / \Delta = 0.25 / 0.05 = 5$ ô. Số ô bị chiếm là số điểm nguyên $(\Delta i, \Delta j)$ thỏa $\Delta i^2 + \Delta j^2 \le 5^2 = 25$:
  - Đếm theo từng hàng $|\Delta i| \in \{0, 1, 2, 3, 4, 5\}$: số ô trên mỗi hàng là $11, 9, 9, 9, 7, 1$, tổng bằng $11 + 2(9 + 9 + 9 + 7 + 1) = 11 + 70 = \mathbf{81}$ ô (xấp xỉ $\pi r_{\text{cells}}^2 = 25\pi \approx 78.54$ ô).
  - Việc làm phồng vật cản theo tổng Minkowski với đĩa bán kính robot giúp biến bài toán kiểm tra va chạm thân tròn thành kiểm tra một điểm (tâm robot) nằm trong không gian cấu hình tự do $\mathcal{C}_{\text{free}}$, cho phép A* và RRT* lập kế hoạch trực tiếp trên tâm robot.

---

## 2. Planner × controller (TN A)

Seed tuning (5 phòng ngẫu nhiên 10 × 10 m, 10 vật cản), `v_ref = 0.6 m/s`. Mỗi ô: `tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s)`.

| Planner | `l_d = 0.3 m` | `l_d = 0.6 m` | `l_d = 1.0 m` | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* (`astar`) | 5/5 · 0 col · `13.15 s` | 4/5 · 1 col · `12.16 s` | 2/5 · 3 col · `12.30 s` | `15.45 ms` | `14.49` |
| A* + làm mượt (`astar_smooth`) | 5/5 · 0 col · `12.59 s` | 3/5 · 2 col · `12.30 s` | 2/5 · 3 col · `12.18 s` | `37.32 ms` | `9.79` |
| RRT* (`rrtstar`) | 5/5 · 0 col · `12.71 s` | 5/5 · 0 col · `13.12 s` | 3/5 · 2 col · `13.03 s` | `464.38 ms` | `11.77` |
| RRT* + làm mượt (`rrtstar_smooth`) | 5/5 · 0 col · `12.63 s` | 5/5 · 0 col · `13.09 s` | 2/5 · 3 col · `13.35 s` | `468.95 ms` | `9.90` |

- **Cặp được chọn trên seed tuning** (theo quy tắc `choose`: tỉ lệ tới đích cao nhất, rồi thời gian TB nhỏ nhất, tại `v_ref = 0.6 m/s`): **`astar_smooth` với `l_d = 0.3 m`** (5/5 tới đích, thời gian TB `12.59 s`, nhanh hơn `rrtstar_smooth` `12.63 s`, `rrtstar` `12.71 s` và `astar` `13.15 s` ở cùng `l_d = 0.3 m`).
- **Kết quả trên 5 seed eval** (`v_ref = 0.6 m/s`, `astar_smooth`, `l_d = 0.3 m`):
  - Tới đích: **`5/5`** (0 va chạm)
  - Thời gian tới đích TB (`time_mean_ok`): **`11.59 s`**
  - CTE rms trung vị (`cte_rms_med`): **`0.028 m`** (`0.0278 m`)
  - Khoảng hở nhỏ nhất (`min_clearance_min`): **`0.062 m`** (`0.0624 m`)
- **Thời gian lập kế hoạch**: Ở cùng điều kiện phòng 10 × 10 m, `astar` nhanh hơn `rrtstar` khoảng **30 lần** theo trung vị (`15.45 ms` so với `464.38 ms`), với số ô mở rộng của A* là `n_expanded` có các giá trị `[800, 1133, 1417, 3867, 7888]` (trung vị `1417` ô), trong khi RRT* phải duyệt cố định vòng lặp lấy mẫu và nối lại sinh `n_nodes` trong `[879, 897, 927, 941, 998]` (trung vị `927` nút) kèm kiểm tra đoạn thẳng liên tục trên lưới. Bước `shortcut` cộng thêm khoảng `21.9 ms` cho `astar_smooth` (`37.32 ms`) và giảm độ cong trung vị từ `14.49` xuống `9.79 1/m` (và giảm độ dài đường trung vị từ `7.210 m` xuống `6.787 m`).
- **Cơ chế của các lượt va chạm**: Khi tăng `l_d` từ `0.3 m` lên `0.6 m` và `1.0 m` ở `v_ref = 0.6 m/s`, CTE rms trung vị tăng mạnh (ví dụ với `astar_smooth`: từ `0.029 m` tại `l_d = 0.3 m` lên `0.073 m` tại `0.6 m` và `0.146 m` tại `1.0 m`), còn khoảng hở nhỏ nhất rơi từ `+0.047 m` xuống âm (`-0.011 m` và `-0.003 m`, tức chạm vật cản). Về hình học, khi đường đi rẽ một góc $\theta$ (chẳng hạn góc vuông $\theta = 90^\circ$) quanh đỉnh vật cản đã làm phồng, pure pursuit nhắm điểm cách `l_d` sẽ đi theo dây cung/cung tròn cắt qua bên trong góc với độ lệch lớn nhất xấp xỉ:
  $$\Delta_{\text{cut}} \approx l_d \cdot \left(\frac{1}{2\sqrt{2}}\right) \approx 0.35\,l_d \quad \text{(xấp xỉ với cung góc vuông)}$$
  Tại `l_d = 0.3 m`, $\Delta_{\text{cut}} \approx 0.105\text{ m}$ (và thực tế trên góc tù $45^\circ$ chỉ khoảng $0.03\text{ m} < 0.05\text{ m}$ biên phồng), nên vẫn giữ khoảng hở dương (`0.047 m`). Nhưng tại `l_d = 0.6 m` và `1.0 m`, $\Delta_{\text{cut}}$ lần lượt vượt xa biên an toàn $0.05\text{ m}$ của lưới phồng. Đáng chú ý, `rrtstar` và `rrtstar_smooth` vẫn đạt 5/5 ở `l_d = 0.6 m` (khoảng hở nhỏ nhất `0.021 m` và `0.009 m`) vì mẫu ngẫu nhiên của RRT* có xu hướng nằm cách xa biên vật cản hơn so với A* vốn bám sát mép lưới phồng (`min_clearance_min` tại `l_d = 0.3 m` là `0.076 m` cho RRT* so với `0.041–0.047 m` cho A*).

---

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref = 0.6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn (m) | Eval (tới đích · thời gian TB · CTE rms) |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5/5 | 5/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | `0.4` | `5/5` · `19.60 s` · `0.032 m` |
| 0,8 | 5/5 | 5/5 | 5/5 | 0/5 | 0/5 | 0/5 | 0/5 | `0.6` | `5/5` · `19.17 s` · `0.055 m` |
| 1,0 | 5/5 | 5/5 | 5/5 | 5/5 | 0/5 | 0/5 | 0/5 | `0.8` | `5/5` · `18.89 s` · `0.092 m` |
| 1,2 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | 3/5 | 0/5 | `1.0` | `5/5` · `18.46 s` · `0.134 m` |
| 1,4 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | `1.2` | `5/5` · `18.12 s` · `0.167 m` |
| 1,6 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | `1.2` | `5/5` · `18.12 s` · `0.167 m` |

Biểu đồ nhiệt trực quan bản đồ pha `W × l_d` (5 seed tuning, tâm hành lang, `v_ref = 0.6 m/s`, `■` = 5/5, `▒` = 3/5, `·` = 0/5):

```text
W (m) \ l_d | 0.2  0.4  0.6  0.8  1.0  1.2  1.4
------------+-----------------------------------
    0.6     |  ■    ■    ·    ·    ·    ·    ·
    0.8     |  ■    ■    ■    ·    ·    ·    ·
    1.0     |  ■    ■    ■    ■    ·    ·    ·
    1.2     |  ■    ■    ■    ■    ■    ▒    ·
    1.4     |  ■    ■    ■    ■    ■    ■    ■
    1.6     |  ■    ■    ■    ■    ■    ■    ■
```

- **Quan hệ gần đúng của ranh giới**: Từ bảng đo ở `v_ref = 0.6 m/s`, ranh giới giữa vùng đạt 5/5 và vùng va chạm 0/5 tuân theo quan hệ tuyến tính sắc nét:
  $$l_{d,\max}(W) \approx W - 0.2\text{ m} \quad \text{(hay } l_d \lesssim 1.0 \cdot (W - 2R) + 0.2\text{ m)}$$
  Cụ thể: `W = 0.6 m` đạt 5/5 tại `l_d = 0.4 m` và rơi ngay xuống 0/5 tại `0.6 m`; `W = 0.8 m` chuyển từ 5/5 sang 0/5 giữa `0.6` và `0.8 m`; `W = 1.0 m` giữa `0.8` và `1.0 m`; `W = 1.2 m` đạt 5/5 tại `1.0 m`, còn 3/5 tại `1.2 m` và 0/5 tại `1.4 m`. Trên 5 seed eval, toàn bộ 6 bề rộng đều đạt **5/5 (30/30 lượt)**.
- **Giải thích hình học**: Với đường tham chiếu là tâm hành lang rộng $W$ và robot bán kính $R = 0.2\text{ m}$, khoảng hở từ tâm hành lang tới tường trong là $c_{\max} = \frac{W}{2} - R = \frac{W}{2} - 0.2\text{ m}$. Khi gặp góc vuông $90^\circ$ của hành lang zig-zag, ở thời điểm robot tiến gần góc một khoảng $x$ và điểm nhìn trước cách góc một đoạn $y$ sao cho $x^2 + y^2 = l_d^2$, khoảng cách từ đỉnh góc tâm tới dây cung nối robot với điểm nhìn trước đạt cực đại khi $x = y = l_d / \sqrt{2}$, cho độ lệch cắt góc của dây cung là $d_{\text{chord}} = l_d / (2\sqrt{2}) \approx 0.354\,l_d$ (và quỹ đạo tròn thực tế của pure pursuit lấn vào trong góc khoảng $0.35\text{–}0.45\,l_d$ tùy mức kẹp $\omega_{\max}$). Để không chạm tường trong, cần $c_{\text{cut}} < \frac{W}{2} - 0.2\text{ m}$:
  - Ví dụ tại `W = 0.8 m`: khoảng hở tường là $\frac{0.8}{2} - 0.2 = 0.20\text{ m}$. Với `l_d = 0.6 m`, $0.354 \times 0.6 \approx 0.21\text{ m}$ nhưng robot bám cung tròn ngoài dây cung nhẹ nên vẫn lọt (5/5, CTE rms `0.051 m`); còn với `l_d = 0.8 m`, độ cắt góc tăng lên $\sim 0.28\text{ m} > 0.20\text{ m}$, khiến tâm robot cắt sát tường trong hơn $0.20\text{ m}$ và va chạm cả 5/5 lượt.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào**:
  - Quan hệ $l_d \lesssim W - 0.2\text{ m}$ phụ thuộc mạnh vào (i) đường tham chiếu phải nằm chính giữa hành lang (xem mục Bonus `--astar` bên dưới: nếu đổi sang đường A* bám góc trong, ranh giới sụp hẳn về $l_d \le 0.2\text{ m}$ bất kể `W`), (ii) góc rẽ (góc gắt hơn $90^\circ$, ví dụ chữ U $135^\circ\text{–}180^\circ$, sẽ tăng độ cắt góc và đẩy biên xuống thấp hơn), và (iii) vận tốc `v_ref` cao hơn (tăng bán kính quay tối thiểu $R_{\min} = v / \omega_{\max}$).
  - Cách kiểm: chạy lại lưới `phase` với góc zig-zag thay đổi (ví dụ $120^\circ$) hoặc nâng `v_ref` từ `0.6 m/s` lên `0.8 m/s` (hay dùng `--astar` như đã kiểm ở mục 5) để đo độ dịch chuyển của đường biên $l_{d,\max}(W)$.
- **`l_d` chọn tăng hay giảm theo `W`, vì sao `choose` cho kết quả đó**: `l_d` chọn **tăng đơn điệu theo `W`** từ `0.4 m` (`W = 0.6 m`) lên `0.6, 0.8, 1.0, 1.2 m` (`W = 1.4, 1.6 m`). Lý do: quy tắc `choose` ưu tiên tỉ lệ tới đích 5/5 trước, sau đó chọn cấu hình có thời gian tới đích TB nhỏ nhất. Trong vùng an toàn 5/5, tăng `l_d` giúp robot cắt bớt quãng đường quanh góc và ít bị kẹp $\omega_{\max}$ (giảm tốc ít hơn), làm thời gian TB trên tuning giảm đều từ `20.00 s` (`l_d = 0.2 m`) xuống `18.57 s` (`0.4 m`), `18.38 s` (`0.6 m`), `18.24 s` (`0.8 m`), `18.12 s` (`1.0 m`) và đạt cực tiểu `18.08 s` tại `l_d = 1.2 m` (trước khi tăng nhẹ lại `18.22 s` ở `1.4 m` do đánh lái muộn hơn). Vì vậy tại mỗi bề rộng `W`, `choose` luôn đẩy `l_d` lên sát biên an toàn trên (tối đa tới `1.2 m` ở `W = 1.4, 1.6 m`).

---

## 4. Giới hạn

1. **Chỉ là mô phỏng 2D lý tưởng hóa (`robot_lab/world.py`)**: Robot được mô hình hóa bằng đĩa tròn cứng bán kính `0.2 m` và động học unicycle 20 Hz không có trượt bánh, không có động lực học khối lượng/ma sát mặt sàn, không có trễ cơ cấu chấp hành và biết chính xác tư thế `(x, y, theta)` (localization hoàn hảo). Mọi con số đo được chỉ có giá trị trong mô phỏng này, không suy ra trực tiếp cho robot thật.
2. **Chỉ khảo sát ở một mức tốc độ tham chiếu `v_ref = 0.6 m/s` và một kiểu hình học môi trường**: Cả TN A và TN B đều cố định `v_ref = 0.6 m/s`, vật cản tĩnh (không có vật cản động) và góc hành lang zig-zag cố định. Khi tăng tốc độ lên sát `0.8 m/s` hoặc thay đổi giới hạn gia tốc/độ rộng biên phồng, vị trí ranh giới `l_d(W)` và cặp planner thắng sẽ dịch chuyển.
3. **Số lượng seed nhỏ (5 tuning / 5 eval) và một cấu hình tham số planner cố định**: Đánh giá trên 5 seed ngẫu nhiên có độ nhạy thống kê nhất định (ví dụ chênh lệch 1 lượt va chạm tương đương 20% tỉ lệ thành công). Đồng thời, thời gian lập kế hoạch phụ thuộc phần cứng CPU và chỉ số `rrtstar` phụ thuộc số vòng lặp cố định.

**Thảo luận diffusion planner**: Một diffusion planner (như Diffuser hay Diffusion Policy) học phân bố quỹ đạo từ dữ liệu, nhưng đầu ra của nó vẫn là một đường đi hoặc chuỗi waypoint/trạng thái gửi xuống bộ điều khiển bám đường (như pure pursuit). Do đó, **kết quả TN B không thay đổi về bản chất** vì TN B đo trực tiếp đặc tính cắt góc hình học của pure pursuit quanh góc hành lang (trừ khi diffusion planner chủ động sinh quỹ đạo ôm cua mượt sẵn và tránh sát tường như A*). Với TN A, diffusion planner có thể sinh đường mượt hơn A* thô (giảm gấp khúc và cải thiện `min_clearance`), nhưng vì mô hình sinh theo xác suất không tự đảm bảo ràng buộc cứng (không va chạm, độ cong hữu hạn), trước khi gửi cho robot vẫn bắt buộc phải có bộ kiểm tra tính hợp lệ (kiểm va chạm trên lưới phồng, giới hạn độ cong/động học) hoặc tầng safety filter/backup planner dự phòng.

---

## 5. Bonus

### 5.1. Bản đồ tự dựng từ LiDAR + lập lại kế hoạch (`navigate_replan`, lệnh `noise`)

Chạy trên 5 phòng tuning ở `l_d = 0.6 m`, `v_ref = 0.6 m/s` (không biết bản đồ trước, lập lại kế hoạch mỗi `1.0 s` bằng `scan_to_grid` + `astar`):

| Mức nhiễu LiDAR `noise_std` (m) | Tới đích | Va chạm | Hết đường (`no_path`) | Thời gian TB lượt tới đích (s) | Khoảng hở nhỏ nhất (m) |
|---|---|---|---|---|---|
| `0.00` | `3/5` | `2` | `0` | `12.50` | `-0.008` |
| `0.02` | `4/5` | `1` | `0` | `13.83` | `-0.013` |
| `0.05` | `4/5` | `1` | `0` | `13.88` | `-0.008` |
| `0.10` | `3/5` | `1` | `1` | `14.80` | `-0.001` |

- **So sánh với TN A ở cùng `l_d = 0.6 m` và `v_ref = 0.6 m/s`**: Khi có bản đồ sẵn, `astar` đạt `4/5` (1 va chạm, thời gian TB `12.16 s`). Khi tự dựng bản đồ không nhiễu (`noise_std = 0.00 m`), tỉ lệ tới đích giảm còn `3/5` (thời gian TB `12.50 s`) vì robot chỉ thấy vật cản khi tới gần và phải đổi đường đột ngột khi tái lập kế hoạch mỗi 1 giây. Điều thú vị là ở nhiễu nhẹ `0.02–0.05 m`, tỉ lệ tới đích lại tăng lên `4/5` (dù thời gian tăng lên `13.83–13.88 s`), vì nhiễu làm bản đồ phồng "dày" hơn một chút, vô tình đẩy đường A* tránh xa mép vật cản thật hơn khỏi vùng cắt góc của `l_d = 0.6 m`. Tuy nhiên khi nhiễu lên `0.10 m`, bản đồ bị phồng quá mức làm bít kín khe hẹp và xuất hiện lỗi `no_path`.
- **Phân tích một lượt hỏng**:
  - `seed = 8603671938129862129`, `noise_std = 0.10 m`, `l_d = 0.6 m`, `v_ref = 0.6 m/s`: kết quả `status = no_path` tại `t = 4.00 s` (`n_replans = 5`, `map_hits = 429`, `min_clearance = 0.057 m`, `driven_length = 1.55 m`).
  - **Giả thuyết nguyên nhân**: Do lưới chiếm chỗ chỉ cộng dồn (`occ = occ | new_hits`, không có cập nhật xác suất giải phóng ô trống như log-odds Bayes), sau 5 chu kỳ quét với độ lệch chuẩn nhiễu tia `0.10 m`, các điểm nhiễu dương/âm rải rác quanh hai bên khe đi hẹp cộng với bán kính làm phồng `0.25 m` đã phủ kín toàn bộ lối đi trên lưới nhị phân, khiến `astar` không còn tìm thấy đường dù thực tế robot vẫn còn cách vật cản `0.057 m`. (Ngoài ra ở `seed = 6289684257666053374`, `noise_std = 0.00 m`, robot gặp `status = collision` tại `t = 3.40 s`, `n_replans = 4`, `min_clearance = -0.008 m` do cắt góc với `l_d = 0.6 m` trên góc A* gắt.)

### 5.2. Ranh giới bản đồ pha với đường A* (`phase --astar`)

So sánh số lượt tới đích / 5 trên 5 hành lang tuning ở cùng `v_ref = 0.6 m/s` khi thay đường tâm hành lang bằng đường `astar`:

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
|---|---|---|---|---|---|---|---|
| 0,6 | 5/5 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 0,8 | 5/5 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 1,0 | 5/5 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 1,2 | 5/5 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 1,4 | 5/5 | 3/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 1,6 | 5/5 | 5/5 | 1/5 | 0/5 | 0/5 | 0/5 | 0/5 |

- **Nhận xét so với mục 3 (cùng `v_ref = 0.6 m/s`)**: Khi bám tâm hành lang, vùng thành công mở rộng tuyến tính theo `W` (`l_d <= W - 0.2 m`, đạt 5/5 ngay cả tại `l_d = 1.4 m` khi `W >= 1.4 m`). Ngược lại, khi bám đường `astar`, **ranh giới sụp đổ hoàn toàn và gần như độc lập với `W`**: chỉ `l_d = 0.2 m` đạt 5/5 ở mọi bề rộng, còn `l_d >= 0.6 m` thất bại `0/5` ở mọi bề rộng từ `0.6` đến `1.4 m` (chỉ `1/5` tại `W = 1.6 m, l_d = 0.6 m`). Cơ chế: A* tối ưu độ dài đường đi nên luôn ôm sát đỉnh góc trong của tường đã làm phồng (chỉ giữ khoảng hở đúng `0.05 m` thay vì `W/2 - 0.2 m`). Do đó, bề rộng hành lang thừa ra không còn tạo thêm khoảng trống an toàn cho pure pursuit cắt góc.

---

# Nhánh phụ: AV

Lấy số đo từ `src/av/results.json` và `src/av/results/*.csv` (MSSV `2A202603476`). Mọi kết quả là mô phỏng trong AI20K-AV-SIM có bọc hàng đợi trễ actuator (`av_lab/delay.py`).

## 0. Dự đoán so với kết quả (AV)

| TN | Dự đoán (chép nguyên văn từ `src/av/results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Mình đoán plan_parking sẽ đỗ thành công 3/3 seed với đường đi hợp lệ, không va chạm và độ cong tối đa <= 0.40 1/m, vì việc phồng chướng ngại vật (inflate) tạo khoảng hở an toàn cho thân xe qua khe hẹp, cắt tắt có kiểm tra pose_free kèm biên 0.3 m giúp bỏ nút thừa, còn bo góc fillet bán kính 3.0 m giữ độ cong nhỏ hơn giới hạn quay vòng của xe. | Thành công `1/3` seed (`seed 4388731937895591548`: hợp lệ, tới đích, `kappa_max = 0.334 1/m <= 0.40`). Hai seed còn lại có đảo xe ngẫu nhiên chắn sát khe vào khiến phồng `r = 2` ô bị bít đường, buộc lùi về `r = 1` và sinh góc gấp có `kappa_max = 0.581` và `0.687 1/m > 0.40`, dẫn tới va chạm khi bám đường ở `1.5 m/s`. | Sai | Dự đoán bỏ qua trường hợp khe hẹp giữa các đảo xe bị bít khi làm phồng đủ rộng (`r = 2`), làm đường đi phải luồn sát chướng ngại vật với bán kính bo bị thu nhỏ hơn bán kính quay tối thiểu của xe. |
| A | Mình đoán khi tăng trễ cơ cấu chấp hành (0.1–0.3 s) và tăng tốc độ (23–30 m/s), Stanley sẽ mất ổn định và văng khỏi đường (off_road) sớm hơn Pure Pursuit theo chỉ số completed và cte_rms, vì Stanley dùng sai số ngang tức thời tại trục trước kết hợp góc lệch đầu xe nên dễ bị trễ pha gây dao động quá lố, còn Pure Pursuit có khoảng nhìn trước tỉ lệ với vận tốc (ld_gain * v) đóng vai trò như bộ lọc làm mượt. | Đúng hoàn toàn: trên đường trống (24 lượt), `stanley` hỏng trước tại `v = 23 m/s` và `30 m/s` ngay ở trễ `0.2 s` (`completed = False`, `cte_rms = 0.324 m` và `0.360 m`), trong khi `pure_pursuit` vẫn hoàn thành 100% ở `0.2 s` trên cả 3 tốc độ (`cte_rms = 0.015–0.027 m`) và chỉ hỏng ở trễ `0.3 s`. | Đúng | Đúng cơ chế trễ pha: Stanley đo sai số tức thời ngay trục trước nên ở `v = 23–30 m/s` và `tau = 0.2 s`, quãng trễ `v * tau = 4.6–6.0 m` làm phản hồi trễ pha thành dao động lớn dần, trong khi pure pursuit dùng `l_d = 0.5 v = 11.5–15.0 m > v * tau` nên giữ được độ dự trữ pha ở `0.2 s`. |
| B | Mình đoán bộ tham số (k_lat, k_soft) được chọn trên seed tuning ở trễ 0.1 s sẽ giữ hoàn thành 4/4 và đạt ngưỡng chất lượng ở trễ 0.0–0.1 s trên seed eval, nhưng khi tăng trễ lên 0.2 s và 0.3 s thì cte_rms và jerk_max_settled sẽ tăng mạnh hoặc xảy ra lỗi hoàn thành do độ lợi phản hồi ngang không được thiết kế để bù trễ pha lớn hơn mức đã chỉnh. | Với `(k_lat, k_soft) = (2.5, 1.0)` chọn trên tuning ở `0.1 s`: trên 4 seed eval, ở trễ `0.0 s` và `0.1 s` hoàn thành `4/4` (tại `0.0 s`: `cte_rms = 0.243 m`, `jerk_max_settled = 6.12 m/s^3`, `lat_acc_max = 1.07 m/s^2`, đạt cả 3 ngưỡng); sang trễ `0.2 s` và `0.3 s` rơi xuống `0/4` hoàn thành (`cte_rms = 1.032` và `1.002 m`, `jerk_max_settled = 462.03` và `501.67 m/s^3`). | Đúng | Độ lợi `k_lat = 2.5` cao và `k_soft = 1.0` nhỏ tối ưu CTE ở trễ `0.1 s`, nhưng làm tăng độ lợi vòng hở ở tần số dao động ngang nên mất ổn định rất nhanh khi trễ tăng lên `0.2–0.3 s`. |

---

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tối thiểu tính tay ở góc lái tối đa $\delta_{\max} = 0.55\text{ rad}$ và chiều dài cơ sở $L = 2.8\text{ m}$:
  $$R_{\min} = \frac{L}{\tan \delta_{\max}} = \frac{2.8}{\tan(0.55)} \approx \frac{2.8}{0.6131} \approx \mathbf{4.567\text{ m}}$$
  tương ứng độ cong cực đại vật lý của xe là $\kappa_{\max,\text{xe}} = 1 / R_{\min} \approx \mathbf{0.219\text{ 1/m}}$.
- So với bán kính fillet `3.0 m` của `plan_parking` ($\kappa = 1/3 \approx 0.333\text{ 1/m}$) và giới hạn độ cong `0.40 1/m` ($R = 2.5\text{ m}$) của `check_path`: cả hai đều **nhỏ hơn bán kính quay tối thiểu `4.567 m`** của xe, nghĩa là trên lý thuyết ở các cung bo bán kính `3.0 m`, xe vẫn không thể bám chính xác tuyệt đối mà sẽ có sai số bám đường nhẹ (`max_cte ~ 0.35 m` ở `1.5 m/s`), nhưng nếu hành lang đủ thoáng thì vẫn tới đích an toàn mà không va chạm.

| Seed | Hợp lệ (`valid`) | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích (`reached` / `ok`) |
|---|---|---|---|---|
| `15162498927573493272` | `True` | `0.581` | `41.86` | `False` (va chạm · `ok = False`) |
| `4388731937895591548` | `True` | `0.334` | `31.05` | `True` (không va chạm · `ok = True`) |
| `12086439901993549225` | `False` | `0.687` | `37.25` | `False` (va chạm · `ok = False`) |

- **Nhận xét**: Có `1/3` bãi đỗ thành công (`seed 4388731937895591548`, độ dài `31.05 m`, độ cong lớn nhất `0.334 1/m <= 0.40`, `max_cte = 0.348 m` ở `1.5 m/s`). Ở hai seed còn lại (`15162498927573493272` và `12086439901993549225`), vị trí đảo xe ngẫu nhiên làm hẹp khe vào ô đích khiến lớp phồng `r = 2` bít kín lối đi; khi hạ biên phồng về `r = 1` để tìm đường, các góc gấp sát vật cản tạo độ cong lớn (`0.581` và `0.687 1/m`, vượt xa giới hạn `0.40 1/m` và giới hạn vật lý `0.219 1/m` của xe), làm xe chạm vật cản trong lượt bám đường.

---

## 2. Trễ actuator (TN A)

Bảng `completed` / `CTE rms (m)` trên đường trống, seed tuning đầu tiên (`8603671938129862129`), 24 lượt chạy:

| Luật | Tốc độ (m/s) | $\tau = 0\text{ s}$ | $\tau = 0.1\text{ s}$ | $\tau = 0.2\text{ s}$ | $\tau = 0.3\text{ s}$ |
|---|---|---|---|---|---|
| pure pursuit | 15 | True / `0.015` | True / `0.015` | True / `0.015` | False / `0.378` |
| pure pursuit | 23 | True / `0.023` | True / `0.023` | True / `0.023` | False / `0.443` |
| pure pursuit | 30 | True / `0.029` | True / `0.027` | True / `0.027` | False / `0.518` |
| Stanley | 15 | True / `0.057` | True / `0.057` | True / `0.058` | False / `0.391` |
| Stanley | 23 | True / `0.083` | True / `0.083` | False / `0.324` | False / `0.326` |
| Stanley | 30 | True / `0.098` | True / `0.098` | False / `0.360` | False / `0.351` |

- **Luật hỏng trước**: **Stanley** hỏng trước theo metric `completed` và `CTE rms` ở tốc độ `23 m/s` và `30 m/s` tại mức trễ `0.2 s` (`completed = False`, `CTE rms = 0.324 m` và `0.360 m`, `jerk_max_settled = 476.27` và `509.61 m/s^3`). Ở cùng mức trễ `0.2 s` và tốc độ `23–30 m/s`, `pure pursuit` vẫn hoàn thành (`completed = True`) với `CTE rms` chỉ `0.023–0.027 m` và chỉ hỏng khi trễ tăng lên `0.3 s`.
- **Cơ chế**: Trong thời gian trễ $\tau$, quãng đường xe đi được trước khi lệnh lái có tác dụng là $v \cdot \tau$: ví dụ tại $v = 23\text{ m/s}$, $\tau = 0.2\text{ s}$ thì $v \cdot \tau = 4.6\text{ m}$; tại $v = 30\text{ m/s}$, $\tau = 0.2\text{ s}$ thì $v \cdot \tau = 6.0\text{ m}$ (và tại $\tau = 0.3\text{ s}$, $v \cdot \tau = 9.0\text{ m}$). Trong khi đó:
  - Pure pursuit dùng khoảng nhìn trước $l_d = \max(4.0,\; 0.5 v)$: ở `23 m/s` là `11.5 m`, ở `30 m/s` là `15.0 m` — lớn hơn hẳn quãng trễ $v \cdot \tau$ tại $\tau = 0.2\text{ s}$ (`4.6–6.0 m`), nên góc lái tính theo điểm phía trước tự tạo độ dự trữ pha (phase lead) và làm giảm độ lợi ở tần số cao.
  - Ngược lại, Stanley đo sai số ngang $e$ và sai số hướng $e_\psi$ tức thời tại **trục trước** (cách trọng tâm chỉ $l_f = 1.4\text{ m}$, không có khoảng nhìn trước tỉ lệ theo $v$). Khi $v \cdot \tau \gg l_f$ (như `4.6–6.0 m` ở `0.2 s`), lệnh lái phản ứng với trạng thái quá khứ trở nên lệch pha gần $180^\circ$ so với dao động ngang hiện tại, biến phản hồi âm thành phản hồi dương và khuếch đại dao động dẫn tới `off_road`.
- **Độ êm (`jerk_max_settled` vs `jerk_max`)**: Phải so bằng `jerk_max_settled` (bỏ 1 giây đầu) thay vì `jerk_max`, vì khi có trễ $\tau > 0$, hàng đợi FIFO rỗng ở $n = \text{round}(\tau / 0.05)$ bước đầu nên xe đi thẳng không lái/không ga rồi nhận lệnh đầu tiên như một bước nhảy (step), khiến `jerk_max` luôn nhảy vọt lên `36.15–60.25 m/s^3` ngay ở giây đầu cho **mọi** luật lái (ví dụ `pure pursuit` ở `23 m/s, 0.1 s` có `jerk_max = 36.15 m/s^3` nhưng `jerk_max_settled = 1.18 m/s^3`).

---

## 3. Controller cao tốc (TN B)

- **Tham số chọn trên 4 seed tuning ở trễ `0.1 s`**: **`k_lat = 2.5`**, **`k_soft = 1.0`**. Lý do (theo `src/av/results/tune.csv`): cả 9 cặp `(k_lat, k_soft)` đều hoàn thành `4/4` lượt với tiến độ trung bình `1.000`, nên tiêu chí tiếp theo chọn cặp có `CTE rms` trung vị nhỏ nhất — `(2.5, 1.0)` đạt `0.2422 m` (thấp hơn `(2.5, 2.0)` là `0.2425 m`, `(1.5, 1.0)` là `0.2459 m`, và `(0.8, 4.0)` là `0.2650 m`). Không cần chạy lại `tune` sau khi `eval`.
- **Kết quả trên 4 seed eval ở trễ `0 s`** (trung vị 4 seed, trích từ `eval.quality.medians` trong `src/av/results.json`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | `4/4` | `4/4` | Đạt |
| CTE rms (m) | `0.243` | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | `6.12` | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | `1.07` | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | `51.725` | | |

- **Diễn biến ở các mức trễ `0.1 / 0.2 / 0.3 s`** (trên 4 seed eval, cùng tham số `k_lat = 2.5`, `k_soft = 1.0`, có xe khác):
  - Trễ `0.1 s`: hoàn thành `4/4`, tiến độ TB `1.000`, `CTE rms` trung vị `0.242 m`, `jerk_max_settled` trung vị `6.25 m/s^3`, gia tốc ngang `1.12 m/s^2`.
  - Trễ `0.2 s`: hoàn thành `0/4`, tiến độ TB chỉ còn `0.078`, `CTE rms` trung vị vọt lên `1.032 m`, `jerk_max_settled = 462.03 m/s^3`, gia tốc ngang `99.10 m/s^2`.
  - Trễ `0.3 s`: hoàn thành `0/4`, tiến độ TB `0.057`, `CTE rms` trung vị `1.002 m`, `jerk_max_settled = 501.67 m/s^3`, gia tốc ngang `105.57 m/s^2`.
  - **Cơ chế**: Đúng như cơ chế ở mục 2, `Controller` bám làn bằng luật Stanley trên trục trước, và việc tuning tại `0.1 s` đã chọn độ lợi ngang lớn nhất trong lưới (`k_lat = 2.5`, `k_soft = 1.0`) để ép `CTE rms` xuống nhỏ nhất. Khi trễ nhảy lên `0.2 s` và `0.3 s` ở tốc độ cao tốc (`~20–23 m/s`), quãng trễ $v \cdot \tau \approx 4\text{–}7\text{ m}$ kết hợp với độ lợi `k_lat` cao làm vòng phản hồi mất dự trữ pha và dao động phân kỳ ngay trong 10% đầu quãng đường.

---

## 4. Giới hạn (AV)

1. **Chỉ là mô phỏng trong AI20K-AV-SIM với mô hình xe đạp động học**: Không mô phỏng động lực học lốp (slip angle, độ bám mặt đường ướt/khô), hệ thống treo hay nhiễu cảm biến thực tế; trễ actuator được mô hình hóa đơn giản bằng hàng đợi FIFO cố định theo bội số `0.05 s`. Kết quả không suy ra cho xe thật.
2. **TN A chỉ chạy trên một seed đường trống duy nhất (`8603671938129862129`)**: Các ngưỡng hỏng theo `(v, tau)` phụ thuộc biên dạng độ cong của đoạn đường thử đó và chưa xét tương tác tránh xe khác (chỉ được kiểm ở TN B trên 4 seed eval).
3. **Chỉ tuning ở một mức trễ `0.1 s` với lưới 9 điểm cố định và không có tầng bù trễ (delay compensation)**: Nếu controller dự đoán trạng thái xe tiến trước $\tau$ giây bằng mô hình xe đạp (như Smith predictor hoặc MPC bù trễ) thì giới hạn chịu trễ sẽ cao hơn đáng kể.

**Thảo luận diffusion planner (AV)**: Ngay cả khi thay bộ lập kế hoạch đổi làn bậc 5 bằng một diffusion planner học từ dữ liệu, quỹ đạo đầu ra vẫn phải đi qua controller bám đường (Stanley/pure pursuit) và cơ cấu chấp hành có trễ $\tau$. Vì mất ổn định ở `0.2–0.3 s` là bài toán trễ pha của vòng kín điều khiển ngang ở tốc độ cao, **kết quả TN A hầu như không đổi** nếu chỉ đổi planner mà giữ nguyên controller không bù trễ; đồng thời vẫn cần tầng kiểm tra độ cong/va chạm trước khi gửi quỹ đạo diffusion cho xe.

---

# So sánh hai nhánh (Robot và AV)

Cả hai nhánh cùng cho thấy một quy luật cốt lõi của điều khiển bám đường vòng kín: **sai số bám đường (`CTE rms`) và độ ổn định luôn là sự đánh đổi giữa khoảng nhìn trước hình học, độ rộng vùng tự do và độ trễ phản hồi**, nhưng biểu hiện theo hai chiều đối nghịch tùy điều kiện chạy:

- **Ở nhánh Robot** (`v_ref = 0.6 m/s`, không trễ actuator, mô phỏng 2D): Tăng khoảng nhìn trước `l_d` làm **tăng trực tiếp `CTE rms` do cắt góc hình học**. Trên 5 seed eval của TN B (tâm hành lang), khi bề rộng hành lang `W` mở rộng từ `0.6 m` lên `1.4 m` và `l_d` chọn tăng từ `0.4 m` lên `1.2 m`, `CTE rms` trung vị tăng hơn 5 lần từ **`0.032 m`** lên **`0.167 m`** (đổi lại thời gian giảm từ `19.60 s` xuống `18.12 s`). Ở TN A (`astar_smooth`, tuning), tăng `l_d` từ `0.3 m` lên `1.0 m` đẩy `CTE rms` trung vị từ **`0.029 m`** lên **`0.146 m`** và làm tỉ lệ tới đích rơi từ `5/5` xuống `2/5` vì độ cắt góc vượt biên phồng `0.05 m`.
- **Ở nhánh AV** (cao tốc `15–30 m/s`, có trễ actuator $\tau \in [0, 0.3]\text{ s}$, AI20K-AV-SIM): Khi có trễ cơ cấu chấp hành, khoảng nhìn trước lớn lại đóng vai trò **ổn định hóa** thay vì gây hại. Ở `v = 23 m/s` đường trống (TN A), `pure pursuit` (`l_d = 11.5 m`) giữ `CTE rms = 0.023 m` ổn định từ trễ `0.0 s` tới `0.2 s` (`completed = True`), trong khi `stanley` (không có khoảng nhìn trước, đo tại trục trước) có `CTE rms = 0.083 m` ở `0.0–0.1 s` rồi vọt lên **`0.324 m`** và văng khỏi đường ngay ở `0.2 s`. Tương tự ở TN B (có xe khác, 4 seed eval), bộ điều khiển Stanley giữ `CTE rms = 0.243 m` (trễ `0.0 s`) và `0.242 m` (trễ `0.1 s`, hoàn thành `4/4`), nhưng khi trễ tăng lên `0.2 s`, `CTE rms` tăng vọt hơn 4 lần lên **`1.032 m`** (`0/4` hoàn thành).

Tóm lại: ở tốc độ thấp không trễ trong không gian hẹp (Robot), **khoảng nhìn trước nhỏ** (`l_d = 0.3–0.4 m`) giúp giữ `CTE rms` thấp và tránh cắt góc vào vật cản; còn ở tốc độ cao có trễ actuator trên đường thoáng hơn (AV), **khoảng nhìn trước đủ lớn hơn quãng trễ $v \cdot \tau$** là điều kiện then chốt để ngăn `CTE rms` bùng nổ do dao động trễ pha.

---

## Ghi nhận hỗ trợ

- Công cụ AI: Sử dụng trợ lý lập trình AI (Antigravity / Gemini) hỗ trợ kiểm tra công thức động học, hoàn thiện và gỡ lỗi mã nguồn trong `src/robot/robot_lab/solution.py` và `src/av/av_lab/solution.py`, chạy tự động chuỗi thí nghiệm và tổng hợp số liệu từ `results.json` vào báo cáo. Toàn bộ mã nguồn và kết quả đã được kiểm chứng lại bằng `pytest` và `verify.py --rerun`.
- Tài liệu tham khảo: Tài liệu hướng dẫn Day 25 (`README.md`, `docs/READING.md`) cùng các bài báo gốc liệt kê trong `READING.md` (Coulter 1992, Thrun et al. 2006, Werling et al. 2010, Hart et al. 1968, Karaman & Frazzoli 2011).
