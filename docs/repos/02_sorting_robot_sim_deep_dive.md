# Repo 2. Đội AGV phân loại hàng (`sorting-robot-sim`)

!!! abstract "Bước 18/21 · Tầng 5: Ba robot thật"
    - **Cần có trước**: A\* ([mục 05.2](../book/05_planning_control.md#graph-search)), động học vi sai ([Bước 4](../book/01_diff_drive_odometry.md)).
    - **Học xong làm được**: lập đường cho nhiều robot theo thời gian, tìm nút thắt của cả đội.
    - **Nối sang bước sau**: Bước 19 rời mặt sàn: cùng cách mổ xẻ, nhưng cho một cánh tay.

Bốn mươi AGV hai bánh, sàn lưới 62 × 26 ô, 15 băng tải, robot nghiêng khay đổ kiện xuống lỗ. **Không có cánh tay**, không có camera nhận dạng, không có behavior tree. Cái khó của repo này nằm ở chỗ khác: cho 40 robot chạy chung một mặt sàn mà không đâm nhau. Trang này tìm ra nguyên nhân gốc của lần chạm khay đã ghi ở bản kiểm kê, và một giới hạn tải mà bản thiết kế chưa thấy.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mã gốc của repo, không sửa file nào, qua [`repo_b_fleet_lab.py`](../scripts/repo_b_fleet_lab.py). Mọi biến thể là bản vá trong bộ nhớ. Mỗi cấu hình đội xe chạy 10 phút mô phỏng với 5 seed.
    - **Chỉ đọc code**: cầu nối ROS 2 (chưa chạy với ROS 2 thật).
    - **Lời tác giả repo**: 760 đến 800 kiện/giờ và khoảng cách nhỏ nhất 0.74 m (`_references/sorting-robot-sim/README.md:68`). Đo lại 10 phút, 5 seed: năng suất 736 ± 81, khớp một phần; khoảng cách nhỏ nhất 0.63, 0.64, 0.68, 0.76, 0.76 m, tức 3/5 lần thấp hơn con số của tác giả, xem [R2.5](#roadmap).
    - **Chưa có**: robot thật. Mọi thứ, kể cả "cảm biến", đọc từ trạng thái MuJoCo.

```bash
python3 docs/scripts/repo_b_fleet_lab.py --quick                     # hình học, thời gian, khay, A*: khoảng 6 giây
python3 docs/scripts/repo_b_fleet_lab.py --head-on                   # hai robot qua logic cầu nối ROS: 5 giây
python3 docs/scripts/repo_b_fleet_lab.py --minutes 10 --variant base # 6 đến 8 phút máy; biến thể: reverse, waits, turns
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [Bản kiểm kê, mục 3](../00_audit_inventory.md#b-weak) | B-01 đến B-09, số đo 8 phút | Nguyên nhân gốc của B-05, định lượng B-02, B-04, B-07 |
| [Mục 05.2](../book/05_planning_control.md#graph-search) | A*, heuristic chấp nhận được | A* theo thời gian, bảng giữ chỗ, luật một chiều |
| [Động học vi sai](../book/01_diff_drive_odometry.md) | $(v,\omega)\leftrightarrow(\omega_L,\omega_R)$ | Luật bám đoạn thẳng của `AgvController` |
| [MuJoCo 02](../mujoco/02_physics_contacts_solvers.md#friction) | Khay nghiêng, ma sát lấy giá trị lớn hơn | Mô-men xi lanh, tải tối đa |

**Ký hiệu chung**: $c=0.8$ m cạnh ô, $\Delta=0.8$ s một bước kế hoạch (`_references/sorting-robot-sim/sim/traffic.py:19`), $s=0.52$ m cạnh khay, $r=0.085$ m, $b=0.511$ m bán kính bánh và khoảng cách bánh, $\theta$ (rad) góc nghiêng khay.

## R2.1. Kiến trúc hệ thống thực tế {#architecture}

**Tại sao cần.** Có hai cách chạy repo này và chúng dùng **hai bộ điều phối khác nhau**. Không phân biệt thì sẽ tưởng cầu nối ROS 2 an toàn như bản chạy độc lập.

**Hình dung.** Ba tầng giống một thành phố: luật giao thông (đường một chiều), người lập lịch (ai đi qua ngã tư lúc nào), và đèn đỏ tại chỗ (không vào ô chưa khóa được). Cầu nối ROS 2 chỉ có xe và bản đồ, không có cả ba.

```mermaid
flowchart TB
    subgraph CORE["Bản độc lập: tools/run_fleet.py"]
      direction TB
      O["Orders<br/>đơn hàng ngẫu nhiên"] --> F["Feeder<br/>đặt kiện lên băng"]
      F --> D["Dispatcher, mỗi 40 ms<br/>giao việc, máy trạng thái"]
      D --> P["Traffic.plan<br/>A* theo (ô, hướng, thời điểm)"]
      P --> R["bảng giữ chỗ + khóa ô"]
      R --> D
    end
    subgraph ROSB["Cầu nối: sim_bridge.py, 50 Hz"]
      direction TB
      G["/Rxx/goal_cell<br/>geometry_msgs/Point"] --> BFS["Agv.route_to<br/>BFS, không giữ chỗ"]
    end
    D -->|"goto, face, tilt"| C["40 × AgvController, mỗi 4 ms"]
    BFS -->|goto| C
    C -->|"tốc độ bánh,<br/>áp suất xi lanh"| MJ["MuJoCo 4 ms:<br/>40 robot, 100 kiện, 15 cửa máng"]
    MJ -->|"xpos, xmat thật"| C
    MJ -->|"TF map → Rxx/base_link<br/>/map, /sim/markers"| RV["RViz"]
```

| Thành phần | File | Chu kỳ |
|---|---|---|
| Vật lý | `_references/sorting-robot-sim/sim/scene.py:15` | 4 ms |
| Điều khiển robot | `_references/sorting-robot-sim/controller/agv.py:90` | 4 ms |
| Điều phối | `_references/sorting-robot-sim/tools/run_fleet.py:29` | 40 ms, tối đa 3 lần lập kế hoạch mỗi chu kỳ (`_references/sorting-robot-sim/sim/dispatch.py:18`) |
| Gỡ kẹt | `_references/sorting-robot-sim/sim/dispatch.py:361` | 0.5 s |
| Cầu nối ROS 2 | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:93` | 20 ms |

**Những thứ đề bài hỏi mà repo không có**: IK tay máy, quỹ đạo pick-and-place, behavior tree, Open-RMF, camera nhận dạng kiện. Tương ứng gần nhất: "IK" của khay là chiều dài xi lanh theo góc nghiêng ([R2.2.6](#tray)), và máy trạng thái viết tay ([R2.2.4](#dispatch)). `qr_cam` có trong mô hình nhưng không ai đọc ảnh của nó.

**Tự đo trước khi tin**: `ros2 topic echo /clock` không có gì, vì cầu nối không phát đồng hồ mô phỏng.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Bạn gửi hai lệnh `/R01/goal_cell` và `/R02/goal_cell` ngược chiều trên cùng một hàng ô. Chuyện gì xảy ra?</summary>

Chúng đâm nhau. Đã chạy: hai robot cách nhau 10 ô, chạm ở 3.87 s, lực tiếp xúc cực đại 2219 N, tâm cách nhau chỉ 0.49 m. BFS không biết robot kia tồn tại. Đây là B-02 bằng con số.
</details>

## R2.2. Giải phẫu thuật toán từng module {#modules}

| Module | File | Code làm gì | Lệch so với lý thuyết hoặc thực tế |
|---|---|---|---|
| Định vị | `_references/sorting-robot-sim/controller/agv.py:49-52` | đọc pose thật của MuJoCo | sai số 0, robot thật đọc QR mỗi 0.8 m |
| Bám đoạn thẳng | `_references/sorting-robot-sim/controller/agv.py:105-128` | P trên sai lệch hướng và ngang | $\zeta=0.75$ ở 1.2 m/s, ổn định |
| Lập kế hoạch | `_references/sorting-robot-sim/sim/traffic.py:144-213` | A* có cửa sổ 15 bước | heuristic bỏ qua chi phí quay |
| Thời gian một ô | `_references/sorting-robot-sim/sim/traffic.py:19-21` | 0.8 s, quay 1.6 s, lùi 2.4 s | dừng tới dừng cần 2.0 s |
| Khóa ô | `_references/sorting-robot-sim/sim/traffic.py:293-334` | tối đa 3 ô phía trước | `waits_for` bỏ sót luật ô cụt |
| Phát hiện kiện | `_references/sorting-robot-sim/sim/dispatch.py:129-146` | 2 tia `mj_ray` ngang khay | đúng nguyên lý ToF thật |
| Băng tải | `_references/sorting-robot-sim/sim/conveyor.py:95-104` | gán đè `qvel` của kiện | không có quán tính, không có trượt trên băng |
| Khay | `_references/sorting-robot-sim/controller/agv.py:141-146` | mở van tới 36° hoặc hết 3 s | hết giờ vẫn coi là xong |

### R2.2.1. Hình học an toàn của một ô {#clearance}

**Tại sao cần.** Mọi luật giữ chỗ đều dựa trên câu "mỗi ô một robot thì không va". Câu đó chỉ đúng khi robot ở gần tâm ô.

**Giải phẫu.** Khay vuông cạnh $s$ quay tại chỗ quét một đĩa bán kính $\rho=s/\sqrt2=0.368$ m. Robot bên cạnh đứng thẳng hàng chiếm nửa cạnh $s/2=0.26$ m. Hai tâm ô cách $c$. Độ lệch tâm tối đa cho phép:

$$
\delta_1=c-\frac{s}{\sqrt2}-\frac s2=0.8-0.368-0.26=0.172\ \text{m},\qquad
\delta_2=c-\frac{2s}{\sqrt2}=0.065\ \text{m}
$$

$\delta_1$ khi một robot quay, $\delta_2$ khi cả hai cùng quay.

**Ví dụ số.** Lần chạm khay B-05 xảy ra khi `R22` quay trong ô nhận hàng lúc lệch tâm **17 cm**, đúng bằng $\delta_1$. Khoảng cách tâm lúc đó là $0.8-0.172=0.628$ m, đúng bằng con số 0.63 m đo được. Hai phép đo độc lập khớp công thức tới mm.

!!! warning "Bẫy"
    `_references/sorting-robot-sim/tools/run_fleet.py:100` in "< 0.45 m mới có thể chạm". Ngưỡng đúng là $2\rho=0.735$ m khi cả hai có thể quay, 0.628 m khi chỉ một quay. Số 0.45 lấy theo thân xe, quên cái khay rộng hơn thân.

```python title="docs/scripts/repo_b_fleet_lab.py"
--8<-- "docs/scripts/repo_b_fleet_lab.py:clearance"
```

### R2.2.2. A* theo không gian và thời gian {#whca}

**Tại sao cần.** A* thường tìm đường ngắn nhất cho **một** robot trong thế giới đứng yên. Với 40 robot, ô trống bây giờ có thể có người sau 3 giây. Phải thêm thời gian vào trạng thái.

**Hình dung.** Đặt chỗ rạp phim: mỗi ghế là cặp (ô, thời điểm). Robot nào lập kế hoạch trước được đặt trước, robot sau đi vòng qua ghế đã bán.

**Giải phẫu.** Trạng thái $(\mathbf c,h,t)$: ô, hướng (4 giá trị), bước thời gian. Hành động và chi phí theo `_references/sorting-robot-sim/sim/traffic.py:179-189`:

| Hành động | Chi phí (bước) | Ô chiếm |
|---|---|---|
| Tiến một ô | 1 | ô mới |
| Quay 90° | 2 | ô đang đứng, trong 2 bước |
| Lùi khỏi ô nhận hàng hoặc ô sạc | 3 | cả hai ô, trong 3 bước |
| Chờ | 1 | ô đang đứng, chỉ trong cửa sổ |

Một bước hợp lệ khi không ô nào nó chiếm đã có người giữ, và không **đổi chỗ**: robot khác không đi từ ô đích của ta về ô của ta cùng lúc (`_references/sorting-robot-sim/sim/traffic.py:196-200`). Thiếu luật đổi chỗ, hai robot sẽ đi xuyên nhau giữa hai ô mà bảng giữ chỗ vẫn thấy hợp lệ.

Bảng giữ chỗ chỉ có hiệu lực trong $W=15$ bước (12 s). Sau đó mọi robot khác coi như biến mất và trạng thái gộp theo $(\mathbf c,h)$. Đây là Windowed Cooperative A* (Silver, 2005).

**Pseudocode**

```text
plan(start, heading, goal, t0):
    h ← BFS ngược từ goal theo luật một chiều        # đã lưu lại theo goal
    open ← {(start, heading, t0)}, f = h(start)
    while open:
        lấy trạng thái f nhỏ nhất; nếu bằng nhau ưu tiên g lớn
        if ở goal và goal không ai cần sau đó: return đường đi
        for hành động in {chờ, quay trái, quay phải, tiến, lùi}:
            bỏ nếu phạm luật một chiều, ô đã giữ, hoặc đổi chỗ
            khóa trạng thái = (ô, hướng, t) nếu t ≤ t0 + W, ngược lại (ô, hướng)
            thêm vào open với f = g + h(ô)
    return thất bại
```

**Heuristic thiếu gì.** `h` đếm số ô, không đếm quay (`_references/sorting-robot-sim/sim/traffic.py:112-125`). Nó chấp nhận được nên vẫn đúng, nhưng quá lạc quan: mỗi góc cua thật tốn 2 bước mà `h` không biết. A* phải mở hết mọi trạng thái có $f$ nhỏ hơn chi phí thật.

Còn một chi tiết làm mất tối ưu: `seen` được đánh dấu lúc **thêm** vào hàng đợi, không phải lúc lấy ra. Sau cửa sổ, trạng thái gộp $(\mathbf c,h)$ bị khóa bởi đường tới **đầu tiên**, không phải đường rẻ nhất.

**Sửa**: chạy Dijkstra ngược trên $(\mathbf c,h)$ với đúng chi phí quay và lùi. Kết quả là chi phí còn lại **chính xác** khi không có robot khác.

```python title="docs/scripts/repo_b_fleet_lab.py"
--8<-- "docs/scripts/repo_b_fleet_lab.py:turn_heuristic"
```

**Ví dụ số** (đã chạy, 200 yêu cầu ngẫu nhiên từ ô nhận hàng tới lỗ, sàn trống):

| Heuristic | Trạng thái mở, trung bình | p95 | Chi phí đường, trung bình |
|---|---|---|---|
| BFS theo ô (gốc) | 826 | 1256 | 49.30 bước |
| Có chi phí quay | **43** | 59 | **48.34 bước** |

Ít hơn 19 lần, và 48 % số đường gốc dài hơn mức cần thiết, tới 4 bước (3.2 s).

**Độ phức tạp**: với $N$ ô đi được, heuristic mới tốn $O(4N\log 4N)$ một lần cho mỗi đích, lưu lại. Trong thí nghiệm trên, thời gian trung bình gồm cả lần dựng đầu là 17 ms so với 12 ms, tức nó chỉ có lợi khi đích lặp lại. Ở đây có 15 ô nhận, 40 ô sạc và số ô cạnh lỗ hữu hạn, nên mọi đích đều lặp.

### R2.2.3. Kế hoạch theo bước và chuyển động thật {#timing}

**Tại sao cần.** Kế hoạch nói "bước 7 ở ô A, bước 8 ở ô B". Robot thật có gia tốc. Hai lịch lệch nhau thì bảng giữ chỗ mất ý nghĩa.

**Giải phẫu.** Đoạn dài $d$, từ đứng yên tới đứng yên, giới hạn $v_{\max}=1.2$ m/s, $a=0.8$ m/s² (`_references/sorting-robot-sim/controller/agv.py:18-21`):

$$
T(d)=\begin{cases}2\sqrt{d/a}, & d\le v_{\max}^2/a=1.8\ \text{m}\\[2pt] d/v_{\max}+v_{\max}/a, & d>1.8\ \text{m}\end{cases}
$$

Quay với $\omega=\min(2,\,3e)$ rad/s: bão hòa tới $e=2/3$ rad, rồi giảm theo hàm mũ, nên $T=\frac{\pi/2-2/3}{2}+\frac13\ln\frac{2/3}{e_{\text{tol}}}$.

**Ví dụ số** (đã chạy):

| Chuyển động | Thật | Kế hoạch | Tỉ lệ |
|---|---|---|---|
| 1 ô, dừng tới dừng | 2.00 s | 0.8 s | 2.5 |
| 3 ô | 3.50 s | 2.4 s | 1.46 |
| 10 ô | 8.17 s | 8.0 s | 1.02 |
| Quay 90° tới sai số 10° | 0.90 s | 1.6 s | 0.56 |
| Quay 90° tới sai số 2° | 1.44 s | 1.6 s | 0.90 |

Đo trên cả đội: thời gian chạy thật bằng **1.09 lần** kế hoạch. Vượt nhau đủ để thứ tự qua ngã tư khác kế hoạch, nên tác giả **không tin kế hoạch khi chạy**. An toàn nằm ở tầng khóa ô: robot chỉ chạy vào ô mà nó đã khóa. Đây là lựa chọn đúng. Kế hoạch chỉ còn là gợi ý, khóa mới là luật.

Khóa trước 3 ô là 2.4 m, quãng phanh từ 1.2 m/s là $v^2/2a=0.9$ m, dư 1.5 m.

```python title="docs/scripts/repo_b_fleet_lab.py"
--8<-- "docs/scripts/repo_b_fleet_lab.py:motion_time"
```

### R2.2.4. Giao việc và máy trạng thái {#dispatch}

```mermaid
stateDiagram-v2
    direction TB
    home --> to_slot1: có đơn, dãy hai chỗ
    home --> to_pick: có đơn, ô nhận trống
    to_slot1 --> at_slot1
    at_slot1 --> to_pick: ô nhận vừa trống
    to_pick --> loading
    loading --> to_drop: cảm biến khay thấy kiện
    to_drop --> dropping: tới ô cạnh lỗ
    dropping --> free: nghiêng khay rồi hạ
    free --> to_home: không dãy nào cần
    free --> to_pick: có đơn
    to_home --> home
```

Quy tắc giao việc (`_references/sorting-robot-sim/sim/dispatch.py:219-262`): dãy có đơn cũ nhất trước, robot rảnh gần nhất theo luật một chiều, mỗi dãy tối đa 2 robot (dãy đi lên) hoặc 1 robot (dãy đi xuống).

**Vì sao không đạt 1800 kiện/giờ?** Dùng định luật Little: số robot đang ở một công đoạn bằng tốc độ nhân thời gian lưu, $\bar n=\lambda\bar W$. Phân bố thời gian đo được của 40 robot (baseline, seed 11):

| Công đoạn | Tỉ lệ thời gian | Robot trung bình |
|---|---|---|
| `to_slot1`, `at_slot1`, `to_pick`, `loading` | 39.7 % | 15.9 |
| `to_drop`, `dropping` | 26.8 % | 10.7 |
| `to_home`, `home` (**không có việc**) | 33.3 % | **13.3** |

118 chuyến trong 600 s cho $\lambda=0.197$/s, nên một robot chiếm chỗ trong công đoạn lấy hàng $\bar W=15.9/0.197=81$ s. Có 8 dãy hai chỗ và 7 dãy một chỗ, tổng $8\cdot2+7=23$ chỗ. Trần lý thuyết:

$$
\lambda_{\max}=\frac{23}{81}=0.284\ \text{s}^{-1}
$$

tức 1022 kiện mỗi giờ. Trần này thấp hơn 1800 dù một phần ba số robot đang rảnh. **Nút thắt là chỗ bị giữ từ lúc giao việc**, khi robot còn ở xa, chứ không phải số robot. Mua thêm robot không giúp gì.

### R2.2.5. Lỗi gốc: quay 180° dưới gầm máng {#spin-bug}

**Tại sao cần.** Đây là lỗi đứng sau B-05.

**Hình dung.** Bản kế hoạch ghi "lùi ra một ô rồi mới quay". Tầng thực thi gộp mọi ô thẳng hàng thành một đoạn cho robot chạy mượt. Lùi một ô rồi đi tiếp cùng hướng cũng là "thẳng hàng".

**Giải phẫu.** `Dispatcher.drive` gộp các ô cùng hướng (`_references/sorting-robot-sim/sim/dispatch.py:182-205`). `AgvController` chỉ chạy lùi khi đích sau lưng **và gần hơn 1.0 m** (`_references/sorting-robot-sim/controller/agv.py:114`). Robot vừa nhận kiện khóa được 2 hoặc 3 ô phía sau, đích gộp thành 1.6 m hoặc 2.4 m, điều kiện lùi sai, nên robot **quay tại chỗ 180°** ngay trong ô nhận hàng, dưới gầm máng, cạnh robot khác cũng đang nhận hàng cách 0.8 m.

**Ví dụ số** (đã chạy, 10 phút, seed 11): tổng thời gian quay trong ô nhận hàng là **73 s** ở bản gốc, **0 s** sau khi sửa. Khoảng cách tâm nhỏ nhất ở seed này tăng từ 0.63 lên 0.76 m, qua ngưỡng an toàn 0.735 m. Seed 12 thì chưa: lùi đúng nhưng vẫn có 0.4 s chạm khay. Kết quả đủ 5 seed ở [R2.5](#roadmap).

```diff title="sim/dispatch.py, đã chạy bằng bản vá trong bộ nhớ"
-        while k + 1 < len(ahead) and (ahead[k + 1][0] - ahead[k][0], ahead[k + 1][1] - ahead[k][1]) == d0:
+        leaving = self.G.kind(*ahead[0]) in "IC"      # ô cụt: đi đúng một ô, và đi lùi
+        while not leaving and k + 1 < len(ahead) and (ahead[k + 1][0] - ahead[k][0], ahead[k + 1][1] - ahead[k][1]) == d0:
             k += 1
```

### R2.2.6. Khay nghiêng: "IK" một bậc tự do {#tray}

**Tại sao cần.** Xi lanh đẩy thẳng, khay thì quay. Muốn biết xi lanh có đủ sức không, phải biết cánh tay đòn ở từng góc.

**Giải phẫu.** Trong mặt phẳng $yz$ của robot: bản lề $\mathbf h=(-0.24,\,0.27)$, chốt đáy $\mathbf b=(-0.04,\,0.05)$, chốt đầu cần cách bản lề $a=0.16$ m và lệch vuông góc $o=7.5$ mm (`_references/sorting-robot-sim/tools/gen_robot.py:49-60`).

$$
\mathbf p(\theta)=\mathbf h+\begin{bmatrix}a\cos\theta-o\sin\theta\\ a\sin\theta+o\cos\theta\end{bmatrix},\qquad
\ell(\theta)=\lVert\mathbf p(\theta)-\mathbf b\rVert
$$

Bảo toàn công, $F\,d\ell=\tau\,d\theta$, cho mô-men quanh bản lề $\tau=F\,\dfrac{d\ell}{d\theta}$. Đạo hàm $d\ell/d\theta$ chính là cánh tay đòn, cũng là Jacobian $1\times1$ của cơ cấu này.

**Ví dụ số.** Xi lanh trong mô phỏng: Ø25 mm, 6 bar, $F=6\cdot10^5\cdot4.909\cdot10^{-4}=294.5$ N. Ở $\theta=0$ cánh tay đòn 158.9 mm, $\tau=46.8$ N·m. Khay 4.8 kg có trọng tâm cách bản lề 0.245 m. Tải tối đa $m_p$ nhấc được:

$$
m_p=\frac{46.8}{9.81\cdot0.245}-4.8=14.7\ \text{kg}
$$

Cấu hình ghi `max_payload: 20.0` (`_references/sorting-robot-sim/config/robot.yaml:38`). Kiểm chứng bằng MuJoCo với `robot.xml` gốc: 14 kg nghiêng tới 40°, **16 kg và 20 kg đứng yên ở 0°**. Mô phỏng hiện không bộc lộ lỗi này vì kiện chỉ nặng 0.8 đến 3.0 kg (`_references/sorting-robot-sim/sim/conveyor.py:27-28`). Thiết kế thật hai xi lanh điện 500 N thì dư: 159 N·m so với 60 N·m cần.

Kiện có trượt khỏi khay hay không là chuyện ma sát, đã phân tích ở [MuJoCo 02.5](../mujoco/02_physics_contacts_solvers.md#friction): MuJoCo lấy hệ số **lớn hơn** của hai mặt, nên $\mu$ thật trong mô phỏng là 1.0 chứ không phải 0.5 như báo cáo giả định.

```python title="docs/scripts/repo_b_fleet_lab.py"
--8<-- "docs/scripts/repo_b_fleet_lab.py:tray"
```

### R2.2.7. Đồng bộ băng tải và cửa máng {#conveyor}

Ba khóa liên động, tất cả đọc từ `_references/sorting-robot-sim/sim/station.py:20-40` và `_references/sorting-robot-sim/sim/conveyor.py:95-104`:

1. Cửa mở khi robot **đứng yên** trong ô nhận, có kiện chờ, và khay trống.
2. Cửa đóng khi robot **rời ô**. Băng đứng thêm 1.5 s cho cửa hạ hết (`_references/sorting-robot-sim/sim/station.py:9`).
3. Kiện trên băng chỉ tiến khi kiện trước cách hơn 0.75 m (zero-pressure accumulation).

Băng chạy bằng cách ghi đè `qvel[0:2]` của kiện. Kiện dừng tức thì, không trượt trên băng. Điều đó đúng cho logic điều phối, **sai** nếu dùng mô phỏng này để chỉnh thời điểm cửa: kiện thật 0.3 m/s với $\mu=0.5$ còn trượt $v^2/2\mu g=9$ mm.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao không thể dựa vào kế hoạch A* để bảo đảm không va?</summary>

Robot chạy chậm hơn kế hoạch trung bình 9 %, một ô lẻ chậm 2.5 lần. Lịch lệch dần. Khóa ô mới bảo đảm.
</details>

<details markdown="1">
<summary markdown="span">Thêm 20 robot thì năng suất tăng bao nhiêu?</summary>

Gần như không. Chỗ ở dãy nhận là nút thắt, 13 robot đã rảnh sẵn.
</details>

<details markdown="1">
<summary markdown="span">Vì sao robot hết 3 s nghiêng khay vẫn chuyển sang `level`?</summary>

`_references/sorting-robot-sim/controller/agv.py:145` coi hết giờ là xong. Với kiện quá nặng, robot "đổ" mà khay không nhúc nhích, rồi đi tiếp với kiện còn trên khay.
</details>

## R2.3. Hệ tọa độ, QoS, tần số và đồng bộ thời gian {#frames-time}

**REP-103 và REP-105**

| Quy ước | Kiểm tra | Kết quả |
|---|---|---|
| $x$ tới, $y$ trái, $z$ lên | hai bánh đặt trên trục $y$ | đúng |
| Đơn vị SI | trừ `/Rxx/goal_cell` mang **chỉ số ô** trong `geometry_msgs/Point` | vi phạm: `Point` theo quy ước là mét |
| `map → odom → base_link` | phát thẳng `map → Rxx/base_link` | thiếu `odom`, chấp nhận được cho mô phỏng có pose thật |
| Tên frame có tiền tố robot | `R01/base_link` | đúng |
| `use_sim_time`, `/clock` | không có; TF đóng dấu giờ máy (`_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:143`) | **vi phạm** |

**Hậu quả của việc thiếu `/clock`.** Vòng mô phỏng chạy trong timer callback. Gọi $\rho_t$ là tỉ số thời gian mô phỏng trên thời gian thật. Khi máy không kịp, $\rho_t<1$, TF vẫn mang giờ máy, nên vận tốc suy ra từ TF là $\rho_t v$: robot 1.2 m/s trông như 0.6 m/s nếu $\rho_t=0.5$. Mọi bộ lọc nối vào sẽ học sai động học. Trên máy tôi (4 nhân, chạy song song nhiều tiến trình) $\rho_t\approx1.5$ cho bản độc lập, nên hiện tượng chưa lộ.

**QoS**

| Topic | QoS | Nhận xét |
|---|---|---|
| `/map`, `/warehouse/markers`, `/robots/markers` | transient local | đúng, RViz mở sau vẫn thấy |
| `/sim/markers` | reliable, depth 10, 10 Hz | được |
| `/tf` | mặc định, 50 Hz × 40 robot trong một message | được |
| `/Rxx/goal_cell` | reliable, depth 10 | lệnh mới **nối thêm** vào hàng đợi, không thay lệnh cũ |

Không có `/Rxx/odom`, `/Rxx/cmd_vel`, `/Rxx/scan`, nên Nav2 và RMF chưa cắm vào được.

**Chuỗi trễ.** Không có cảm biến và mạng nên trễ duy nhất là lấy mẫu: điều phối 40 ms, điều khiển 4 ms, bánh xe servo vận tốc. Robot thật thêm: ảnh QR 30 ms, Wi-Fi tới máy chủ 5 đến 50 ms, và quan trọng hơn cả là **đi mù giữa hai mã QR**. Với sai số hướng $\varepsilon$, độ lệch ngang khi tới mã kế là

$$
e_y=c\,\sin\varepsilon,\qquad \varepsilon=2°\Rightarrow e_y=0.8\cdot0.0349=28\ \text{mm}
$$

So với $\delta_1=172$ mm thì đọc sót một mã vẫn an toàn, sót **sáu mã liên tiếp** thì hết biên.

**Ổn định của luật bám đường.** Với $\dot e=v\tilde\psi$ và $\omega=-4(\tilde\psi+1.5e)$:

$$
\ddot e+4\dot e+6v\,e=0,\qquad \omega_n=\sqrt{6v},\qquad \zeta=\frac{4}{2\sqrt{6v}}
$$

Ở 1.2 m/s: $\omega_n=2.68$ rad/s, $\zeta=0.75$. Ở 0.3 m/s: $\zeta=1.49$. Ổn định với mọi $v>0$ trong mô phỏng. Trễ cảm biến thật 100 ms ăn khoảng $2.7\cdot0.1=15°$ pha, vẫn được.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Gửi `/R01/goal_cell` lần hai khi robot đang chạy lệnh đầu. Robot đi đâu?</summary>

Đi hết đích thứ nhất, rồi đi tuyến thứ hai. Nhưng tuyến thứ hai được tính bằng BFS **từ ô lúc nhận lệnh**, không phải từ đích thứ nhất, nên đoạn nối giữa hai tuyến là một đường thẳng có thể cắt ngang lỗ. Phải hủy hàng đợi trước khi nhận lệnh mới.
</details>

## R2.4. Lỗi tiềm ẩn, nút thắt và trường hợp biên {#faults}

| # | Lỗi | Vị trí | Hậu quả đã đo | Sửa |
|---|---|---|---|---|
| 1 | Cầu nối ROS không điều phối | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:117-123` | hai robot đâm nhau, 2219 N | gọi `Dispatcher` hoặc `Traffic` trong bridge |
| 2 | Quay trong ô nhận hàng | `_references/sorting-robot-sim/sim/dispatch.py:182-205` | 73 s quay sai chỗ mỗi 10 phút, gốc của B-05 | [R2.2.5](#spin-bug) |
| 3 | Chỗ ở dãy nhận bị giữ từ lúc giao việc | `_references/sorting-robot-sim/sim/dispatch.py:219-262` | trần 1022 kiện/giờ, 13 robot rảnh | [R2.5](#roadmap) |
| 4 | Tải thiết kế 20 kg, xi lanh mô phỏng chỉ nhấc 14.7 kg | `_references/sorting-robot-sim/config/robot.yaml:38,46-50` | 16 kg không nhúc nhích | mô phỏng đúng 2 xi lanh điện |
| 5 | Nghiêng hết giờ vẫn tính là xong | `_references/sorting-robot-sim/controller/agv.py:145` | giao hàng "thành công" giả | kiểm tra khay trống trước khi về `free` |
| 6 | Ngưỡng cảnh báo va chạm 0.45 m | `_references/sorting-robot-sim/tools/run_fleet.py:100` | báo an toàn khi khay đã chạm | dùng 0.735 m hoặc đếm tiếp xúc |
| 7 | `waits_for` bỏ sót luật ô cụt | `_references/sorting-robot-sim/sim/traffic.py:327-334` | gỡ kẹt không thấy robot đang bị chặn | xem cảnh báo dưới |
| 8 | Heuristic không tính quay | `_references/sorting-robot-sim/sim/traffic.py:112-125` | mở thêm 19 lần trạng thái, đường dài hơn | [R2.2.2](#whca) |
| 9 | `now` thay cho giờ mô phỏng | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:143` | vận tốc suy ra sai khi máy chậm | phát `/clock` |

!!! warning "Sửa đúng từng lỗi chưa chắc cả hệ tốt lên"
    Tôi đã thử vá riêng lỗi 7. `waits_for` thấy đủ robot bị chặn, nên bộ gỡ kẹt chạy nhiều hơn: số lần gỡ kẹt tăng từ 78 lên 132, số lần lập kế hoạch thất bại từ 217 lên 410, và một robot đứng chờ **363 s**. Bản gốc "mù" với trường hợp này nhưng nhờ thế không tốn lượt lập kế hoạch vào việc vô ích: robot bị chặn bởi ô cụt chỉ cần chờ robot kia đi ra. Kết luận: `waits_for` nên phân biệt **chờ có kết thúc** (ô cụt đang được phục vụ) với **chờ vòng tròn**, chứ không gộp chung.

**Đã kiểm tra, không phải lỗi**: rò bộ nhớ của bảng giữ chỗ (`cleanup` chạy định kỳ, `_references/sorting-robot-sim/sim/traffic.py:343`); race condition (mọi thứ chạy một luồng); trôi số (pose lấy từ MuJoCo mỗi bước, không tích phân).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao khoảng cách tâm nhỏ nhất 0.76 m của bản đã sửa vẫn nhỏ hơn 0.8 m, dù mỗi ô chỉ có một robot?</summary>

Robot dừng trong dung sai 2 cm, cộng sai lệch ngang khi bám đường, nên hai robot ở hai ô kề có thể gần nhau hơn vài cm so với khoảng cách tâm ô. Điều quan trọng là so với 0.735 m chứ không phải với 0.8 m.
</details>

## R2.5. Lộ trình nâng cấp 3 cấp độ {#roadmap}

Mọi mục V1, V2 là `[Đề xuất mới - chưa có trong repo gốc]`.

| Mảng | Baseline | V1, sửa nhanh | V2, chuyên sâu |
|---|---|---|---|
| Rời ô nhận | quay 180° tại chỗ | lùi đúng một ô, 1 dòng ở `sim/dispatch.py` | dock hai đầu, vào xuôi ra xuôi |
| Heuristic | đếm ô | Dijkstra trên (ô, hướng), `sim/traffic.py` | SIPP: gộp thời gian thành khoảng an toàn |
| Lập kế hoạch đội | ưu tiên theo thứ tự xin | giữ | PIBT hoặc RHCR: lập lại cho cả đội mỗi vài bước |
| Giao việc | gần nhất, giữ chỗ lúc giao | cho robot thứ ba xuất phát khi thời gian đi dài hơn thời gian phục vụ | gán tối ưu theo cửa sổ (Hungarian trên chi phí thời gian) |
| Thời gian | 1 ô = 1 bước | bảng thời gian theo độ dài đoạn thẳng | MAPF-POST: xếp lịch có gia tốc |
| ROS 2 | BFS, giờ máy | `Dispatcher` trong bridge, `/clock` | Open-RMF với fleet adapter |
| Khay | 1 xi lanh khí, 14.7 kg | 2 actuator 500 N trong `tools/gen_robot.py` | phản hồi lực, phát hiện kẹt |

**Lợi ích đo được của V1** (đã chạy, 10 phút mô phỏng mỗi lần, 5 seed đơn hàng khác nhau):

| | Bản gốc | Lùi khỏi ô nhận | Heuristic tính quay | **Cả hai** |
|---|---|---|---|---|
| Kiện/giờ, seed 11 đến 15 | 825, 705, 803, 728, 623 | 870, 743, 833, 660, 623 | 945, 788, 803, 660, **360** | 795, 758, 818, 683, 713 |
| Trung bình ± độ lệch chuẩn | 736 ± 81 | 746 ± 107 | 711 ± 221 | 753 ± 56 |
| Hiệu theo cặp so với bản gốc | | +9 ± 21 | −26 ± 68 | +16 ± 25 |
| Quay sai chỗ mỗi 10 phút | 61 s | 0.2 s | 80 s | 0.2 s |
| Khoảng cách tâm nhỏ nhất trong 5 lần | 0.63 m | 0.58 m | **0.52 m** | **0.70 m** |
| Số lần chạy có khay chồng nhau | 0/5 | 1/5 (0.4 s) | **3/5** (2.3, 2.5, 53.8 s) | **0/5** |
| Trạng thái A* mở mỗi lần thành công | 480 | 483 | 67 | **72** |
| Chờ lâu nhất của một robot | 43 s | 28 s | 434 s | 35 s |

± ở hàng "theo cặp" là sai số chuẩn của trung bình. Đọc bảng:

- **Năng suất không đổi** trong phạm vi đo được. Ai chỉ chạy seed 11 sẽ kết luận heuristic mới tăng 15 % (825 → 945).
- **Heuristic mới đứng một mình là có hại.** Nó cho robot đi sát lịch hơn, và ở seed 15 một robot đang chạy gặp đúng lúc robot bên cạnh lệch hướng trong ô: hai khay mắc vào nhau 54 s, kẹt dây chuyền, năng suất còn 360. Lỗi quay sai chỗ vốn "ngủ" trong bản gốc bị đánh thức.
- **Cả hai cùng nhau** là cấu hình duy nhất vừa không chạm trong cả 5 lần, vừa mở ít trạng thái hơn 6.7 lần. Lợi ích của V1 là **an toàn và chi phí tính toán**, không phải năng suất. Năm lần chạy không chạm chưa chứng minh được là không bao giờ chạm.

**V1 cho giao việc, tính trước khi viết code.** Số robot nên có mặt hoặc đang tới một dãy để dãy không đói là

$$
n^\star=\Bigl\lceil\frac{T_{go}+T_{srv}}{T_{srv}}\Bigr\rceil
$$

Hiện thời gian lưu 81 s gồm khoảng 16 s phục vụ: 9.6 s ở trạng thái `loading` (đo: $0.047\cdot40\cdot600/118$) cộng ước lượng 3 s vào ô và 3 s lùi ra. Phần còn lại là $T_{go}$, nên $n^\star=\lceil81/16\rceil=6$ cho dãy đông nhất, trong khi code cho 2. Trần lý thuyết khi đó chuyển sang tốc độ phục vụ: $15\cdot3600/16\approx3400$ kiện/giờ. Con số thật sẽ thấp hơn vì hành lang trước ô nhận chỉ chứa được một robot chờ mỗi dãy, nên robot đang tới phải chờ ở trục chính. Chưa chạy.

**V2, PIBT.** Thay A* từng robot bằng một quy tắc mỗi bước: robot ưu tiên cao chọn ô tốt nhất, robot bị chắn **thừa kế ưu tiên** và phải nhường. Chi phí mỗi bước $O(n\cdot\deg)$ với $n$ robot, bảo đảm mọi robot tới đích trên đồ thị song liên thông. Lưu ý sàn này **không** song liên thông tại các ô cụt, nên phải giữ luật khóa ô cụt hiện có.

**Chi phí tính toán đo được**: điều phối chiếm 12 % thời gian máy, vật lý 65 %, điều khiển 19 %. Tối ưu A* không làm mô phỏng nhanh hơn đáng kể. Nó quan trọng khi tăng số robot, vì lần lập kế hoạch chậm nhất đã là 118 ms, gấp ba chu kỳ điều phối 40 ms.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao nâng số robot tối đa mỗi dãy từ 2 lên 3 phải làm **sau** khi sửa lỗi quay trong ô nhận hàng?</summary>

Nhiều robot hơn quanh dãy nhận nghĩa là nhiều cặp robot ở hai ô kề hơn. Lỗi quay 180° đang ăn hết biên 172 mm, nên tăng mật độ trước sẽ biến một lần chạm hiếm thành chạm thường xuyên.
</details>

## R2.6. Giao thức đo và so sánh {#benchmark}

**Tại sao cần.** Hệ 40 robot là hệ hỗn loạn: đổi một dòng code làm mọi chuyến sau đó khác đi. Một lần chạy không nói lên gì.

| Metric | Định nghĩa | Baseline đo được |
|---|---|---|
| Năng suất | kiện vào đúng bao mỗi giờ, bỏ 2 phút khởi động | 736 ± 81 (5 seed) |
| Thời gian chờ đơn | $t_{pick}-t_{arr}$, trung bình và p90 | 159 s, 276 s (seed 11) |
| Tỉ lệ đúng bao | `right_bag / done` | 100 % |
| Khoảng cách nhỏ nhất, thời gian chồng khay | kiểm tra hình vuông xoay, không dùng khoảng cách tâm | 0.63 m, 0 s (5 seed) |
| Cycle time | tổng thời gian robot chia số chuyến | 203 s |
| Tỉ lệ lập kế hoạch thất bại | `fails / plans` | 29 % |
| Trạng thái A* mở mỗi lần thành công | | 477 |
| Tỉ lệ chạy thật trên kế hoạch | | 1.09 |

**Cách chạy lặp lại được:**

1. Cố định `--seed` và `--minutes`. Mô phỏng tất định: cùng seed, cùng phiên bản MuJoCo cho cùng kết quả.
2. So hai cấu hình **theo cặp cùng seed**, ít nhất 5 seed. Báo cáo hiệu theo cặp và độ lệch chuẩn của hiệu, không so hai trung bình riêng.
3. Bỏ 120 s đầu. 10 phút vẫn ngắn: một chuyến dài 200 s nên mỗi robot chỉ chạy khoảng 3 chuyến.
4. Chạy song song mỗi tiến trình một nhân, đặt `OMP_NUM_THREADS=1`.

```bash
OMP_NUM_THREADS=1 python3 docs/scripts/repo_b_fleet_lab.py --minutes 10 --seed 12 --variant reverse+turns
```

!!! warning "Bẫy"
    Độ lệch giữa các seed của **cùng một** cấu hình lớn hơn lợi ích của hầu hết bản vá nhỏ. Seed 11 cho thấy heuristic mới tăng 15 %. Seed 15 cho thấy nó giảm 42 %. Chạy đủ 5 seed mới thấy điều quan trọng thật sự: nó làm robot chạm nhau (bảng ở [R2.5](#roadmap)).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao so theo cặp cùng seed tốt hơn so hai trung bình riêng?</summary>

Cùng seed thì cùng chuỗi đơn hàng. Phần dao động do đơn hàng dễ hay khó xuất hiện ở cả hai bên và triệt tiêu khi lấy hiệu. Phần còn lại là tác dụng của bản vá cộng nhiễu do thứ tự sự kiện.
</details>

## R2.7. Kiểm chứng chéo trên MuJoCo {#mujoco}

Repo này đã là MuJoCo, nên "twin" ở đây nghĩa là: **mô phỏng khác robot thật ở đâu, và phải sửa gì trước khi tin nó**.

| Chi tiết | Trong repo | Phải làm để thành twin |
|---|---|---|
| Định vị | pose thật mỗi 4 ms | chỉ cập nhật pose tại tâm ô, giữa các ô tích phân encoder và gyro có nhiễu |
| Ma sát khay và kiện | $\max(0.5,\,1.0)=1.0$ | đặt `priority="1"` cho geom `tray` để giá trị 0.5 có hiệu lực |
| Băng tải | ghi đè `qvel` | mặt băng có vận tốc tiếp tuyến ([MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels)) |
| Xi lanh | 1 khí nén | 2 actuator `position` hoặc `motor` 500 N, tốc độ 0.07 m/s |
| Bánh xe | servo vận tốc `kv=10`, chặn ±12 N·m | thêm giới hạn dòng, sụt áp theo dung lượng pin |
| Cảm biến | tắt bằng `mjDSBL_SENSOR` để chạy nhanh | gọi `mj_sensorPos` theo chu kỳ cảm biến thật |
| `timestep` | 4 ms cho cả đội, 2 ms trong file gốc | kiểm tra tiếp xúc khay ở 2 ms trước khi kết luận về trượt |

**Thứ tự kiểm chứng một robot thật đầu tiên:**

1. Một robot, một đoạn thẳng 8 m: so $T(d)$ đo được với 8.17 s.
2. Quay 90° tại tâm ô 20 lần: đo độ lệch tâm tích lũy, so với $\delta_1=172$ mm và $\delta_2=65$ mm.
3. Nghiêng khay với 5, 10, 15, 20 kg: ghi góc cuối và thời gian.
4. Hai robot ở hai ô kề, một quay: đo khe hở bằng thước lá.
5. Chỉ sau bốn bước trên mới chạy đội.

Cấu hình bộ giải và tiếp xúc khởi điểm cho robot này: [MuJoCo 02.8](../mujoco/02_physics_contacts_solvers.md#presets).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Mô phỏng nói 0 lần rơi kiện. Bạn có tin con số đó không?</summary>

Không. Pose hoàn hảo, băng tải không có quán tính, ma sát khay gấp đôi giá trị thiết kế, và kiện nhẹ hơn tải thiết kế 7 lần. Cả bốn đều làm mô phỏng **dễ** hơn thật.
</details>

## Nguồn

- D. Silver, *Cooperative Pathfinding*, AIIDE 2005.
- M. Phillips, M. Likhachev, *SIPP: Safe Interval Path Planning for Dynamic Environments*, ICRA 2011.
- W. Hönig và cộng sự, *Multi-Agent Path Finding with Kinematic Constraints*, ICAPS 2016 (MAPF-POST).
- K. Okumura và cộng sự, *Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding*, IJCAI 2019.
- J. Li và cộng sự, *Lifelong Multi-Agent Path Finding in Large-Scale Warehouses*, AAAI 2021 (RHCR).
- J. D. C. Little, *A Proof for the Queuing Formula L = λW*, Operations Research, 1961.
