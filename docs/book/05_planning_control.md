# 05. Lập kế hoạch và điều khiển

!!! abstract "Bước 12/22 · Tầng 3: Thuật toán tổng quát"
    - **Cần có trước**: bản đồ ([Bước 11](04_slam_mapping.md)), PID ([Bước 6](02_wheel_speed_pid.md)). Phần tay máy cần [mục 02.7](02_kinematics_dynamics.md#dynamics).
    - **Học xong làm được**: chỉnh costmap, bộ tìm đường, bộ bám đường của Nav2 mà biết mình đang đổi số hạng nào.
    - **Nối sang bước sau**: phần xe đã đủ để chạy baseline Nav2. Bước 13 thêm mắt cho tay máy và đi xuống tận con chip.

Robot đã biết mình ở đâu ([AMCL](04_amcl.md), [SLAM](04_slam_mapping.md)). Chương này trả lời hai câu còn lại: **đi đường nào** (planner) và **bám đường đó ra sao** (controller), từ costmap đến mô-men khớp.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi con số lấy từ [`planning_control.py`](../scripts/planning_control.py) và [`trajectory_optimal_control.py`](../scripts/trajectory_optimal_control.py), với 51 test. Các test đối chiếu với OMPL (Dubins), SciPy (Riccati), OSQP (QP), Ruckig (jerk) và TOPP-RA (thời gian).
    - **Đã chạy, không kèm code trong sách**: `planner_server` (NavFn, Theta\*, Smac Hybrid-A\*, Smac Lattice) và `controller_server` (RPP) 1.1.20 thật của Nav2 Humble với đúng file tham số của repo A trên bản đồ và robot giả lập; class `Traffic` thật của repo B; các planner của OMPL. RPP, DWB, MPPI bản apt chính thức 1.1.12 trên cảnh có cọc, và bốn planner trên bản đồ 50 m x 50 m, để lấy CPU và RAM (mục 05.5.5, 05.7.3).
    - **Chỉ đọc**: mã nguồn Humble của Nav2 (costmap, NavFn, Smac, RPP, DWB, MPPI) và MoveIt 2 (`moveit_planners_ompl`, TOTG, Ruckig); `spatio_temporal_voxel_layer` nhánh `humble`; `teb_local_planner` nhánh `humble-devel`.
    - **Chỉ tra qua trích đoạn**: các bài báo ở mục Nguồn.
    - **Chưa chạy**: MoveIt 2, RViz, robot thật. BIT\* chỉ chạy bằng OMPL, sách không cài lại.

```bash
pip install numpy pytest
python3 docs/scripts/planning_control.py                  # khoảng 60 giây; hoặc từng mục: cost graph replan hybrid sampling theory pursuit track local
python3 docs/scripts/trajectory_optimal_control.py        # khoảng 10 giây; từng mục: poly snap time jerk windup lqr margins mpc horizon ctc regulate
python3 -m pytest -q docs/scripts/test_planning_control.py docs/scripts/test_trajectory_optimal_control.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Chương này thêm gì |
|---|---|---|
| [Odometry, mục 1.3](01_diff_drive_odometry.md#13-odometry-theo-cung-tron) | Robot vi sai chạy theo cung tròn | Dùng cung đó làm bước mở nút, làm rollout |
| [PID, mục 2.4](02_wheel_speed_pid.md#24-pid-roi-rac-va-cach-chon-he-so) và [2.5](02_wheel_speed_pid.md#windup) | PID rời rạc, đạo hàm trên phép đo, lọc thông thấp, đặt cực, [chống windup bằng kẹp](02_wheel_speed_pid.md#windup) | Back-calculation và so sánh với kẹp |
| [Tay máy, mục 02.7](02_kinematics_dynamics.md#dynamics) | $M(\mathbf q)$, $C(\mathbf q,\dot{\mathbf q})$, $\mathbf g(\mathbf q)$, RNEA | Dùng chúng để khử phi tuyến (CTC) |
| [Tay máy, mục 02.5](02_kinematics_dynamics.md#ik-numeric) | Nghịch đảo có hãm (DLS) | Levenberg–Marquardt cho TEB |
| [SLAM, mục 04.3](04_slam_mapping.md#pose-graph) | Bình phương tối thiểu trên đồ thị thưa | TEB là cùng loại bài toán |
| [AMCL, mục 4.3](04_amcl.md#43-mo-hinh-toan-va-dan-xuat) | Likelihood field (trường khoảng cách) | Dùng lại hàm khoảng cách cho inflation |

**Ký hiệu chung** (đơn vị SI): pose $\mathbf q=(x,y,\theta)$ trong frame `map`, m và rad. $v$ (m/s), $\omega$ (rad/s) là lệnh trong `base_link`. $h$ là cạnh ô lưới (m). $\kappa=\omega/v$ là độ cong (1/m), $R=1/\kappa$ là bán kính quay (m). $T$ là chu kỳ điều khiển (s).

!!! tip "Chạy nền song song"
    Khóa [ROS2 Nav2 with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/) của Edouard Renard dạy thao tác Nav2. Học khóa đó để quen công cụ, dùng chương này để biết mỗi tham số nằm ở đâu trong công thức. Tác giả sách mới xem trang giới thiệu nên không ghi số bài giảng.

## 05.1. Không gian cấu hình và costmap {#costmap}

### 05.1.1. Tại sao cần

Robot có hình dạng, vật cản cũng có hình dạng. Kiểm tra va chạm giữa hai hình ở mỗi bước tìm đường thì chậm. Ý tưởng: **phình vật cản lên theo hình robot, rồi coi robot là một điểm**. Costmap là cách Nav2 làm việc đó trên lưới. Hiểu sai chỗ này là nguyên nhân của phần lớn ca "planner vẽ đường mà robot đứng im".

### 05.1.2. Hình dung

Lăn một cái đĩa quanh bàn ghế và tô mực vào tâm đĩa. Vùng tâm đĩa không bao giờ tới được chính là vật cản đã phình. Đi trong phần còn lại thì đĩa không chạm gì.

```mermaid
flowchart TB
    subgraph layers["Mỗi lớp ghi vào lưới chung, theo thứ tự"]
        direction LR
        S["static_layer<br/>bản đồ"] --> O["obstacle_layer<br/>2D: mark + raytrace clear"] --> V["voxel / STVL<br/>3D nén xuống 2D"] --> I["inflation_layer<br/>phình theo khoảng cách"]
    end
    layers --> M["costmap 0..255"]
    M --> P["planner: coi robot là 1 điểm"]
    M --> C["controller: kiểm tra cả footprint"]
```

### 05.1.3. Giải phẫu

**Bước 1: định nghĩa.** Gọi $\mathcal A\subset\mathbb R^2$ là hình robot trong `base_link`, $\mathcal O$ là vùng có vật trong `map`, $R_\theta$ là phép quay góc $\theta$. Tập va chạm trong không gian cấu hình:

$$
\mathcal C_{obs}=\{(\mathbf t,\theta)\;:\;(\mathbf t+R_\theta\mathcal A)\cap\mathcal O\neq\emptyset\}
$$

**Bước 2: cắt tại một góc $\theta$.** Có va chạm khi và chỉ khi tồn tại $\mathbf a\in\mathcal A$, $\mathbf o\in\mathcal O$ với $\mathbf t+R_\theta\mathbf a=\mathbf o$, tức $\mathbf t=\mathbf o-R_\theta\mathbf a$. Vậy lát cắt là **tổng Minkowski**:

$$
\mathcal C_{obs}^\theta=\mathcal O\oplus(-R_\theta\mathcal A)=\{\mathbf o-R_\theta\mathbf a\}
$$

Không gian đầy đủ có 3 chiều vì mỗi $\theta$ cho một lát khác nhau. Lưu cả ba chiều thì đắt.

**Bước 3: hai bán kính thay cho cả chồng lát.** Đo từ gốc `base_link`: $r_{in}$ là khoảng cách tới **cạnh gần nhất** (inscribed), $r_{out}$ là khoảng cách tới **góc xa nhất** (circumscribed). Gọi $d$ là khoảng cách từ $\mathbf t$ tới vật gần nhất:

- $d\le r_{in}$: chắc chắn va chạm ở **mọi** góc.
- $d>r_{out}$: chắc chắn an toàn ở mọi góc.
- Ở giữa: tùy góc, phải thử đúng đa giác footprint.

**Bước 4: hàm suy giảm của Nav2.**

$$
\boxed{c(d)=\begin{cases}254 & d=0\\ 253 & 0<d\le r_{in}\\ \big\lfloor 252\,e^{-\alpha(d-r_{in})}\big\rfloor & r_{in}<d\le r_{inf}\\ 0 & d>r_{inf}\end{cases}}
$$

- $\alpha$ là `cost_scaling_factor` (1/m): **lớn** thì chi phí tắt **nhanh**. $r_{inf}$ là `inflation_radius` (m), làm tròn lên bội của $h$.
- Chọn hàm mũ vì tính ngược được: $d=r_{in}-\ln(c/252)/\alpha$. RPP dùng đúng công thức ngược này để suy khoảng cách từ chi phí (mục 05.5).
- Planner chỉ cấm ô $\ge253$. Ô từ 1 đến 252 vẫn đi được, chỉ đắt hơn.

**Bước 5: chi phí đi vào planner thế nào.** Sách dùng công thức của họ Smac: đi quãng $s$ qua ô chi phí $c$ tốn $s\,(1+w\,c/252)$, $w$ là `cost_penalty`. NavFn dùng $50+0.8c$ cho mỗi ô, tức ô 252 đắt gấp $(50+201.6)/50=5.0$ lần ô trống.

**Các lớp vật cản:**

| Lớp | Lưu gì | Xóa vật cũ bằng | Dùng khi | Mức kiểm chứng |
|---|---|---|---|---|
| `ObstacleLayer` | Lưới 2D, một bit có/không | Raytrace: tia đi xuyên qua thì xóa | LiDAR 2D | Đã đọc, đã chạy |
| `VoxelLayer` | Cột 3D, tối đa 16 tầng nén trong số 32 bit; mặc định 10 tầng × 0.2 m | Raytrace 3D | Camera depth, vật treo | Chỉ đọc |
| Spatio-temporal voxel layer | Lưới 3D thưa (OpenVDB), mỗi voxel có **tuổi** | Hết hạn theo thời gian (`voxel_decay`) và theo hình chóp nhìn của cảm biến | Nhiều camera, vật động | Đọc mã, chưa chạy plugin |

Khác biệt cốt lõi: hai lớp đầu chỉ xóa khi **có tia đi xuyên qua**. Vật rời đi lúc camera quay chỗ khác sẽ thành "bóng ma" cho đến khi nhìn lại. Lớp có tuổi thì tự quên.

**Luật tuổi của spatio-temporal voxel layer** (đọc mã nhánh `humble`). Mỗi voxel lưu thời điểm $t_m$ được đo lần cuối. Tuổi là $\tau=t-t_m$ (s), $D$ là `voxel_decay` (s), $a$ là `decay_acceleration` (1/s²). Mỗi lần cập nhật:

$$
\tau_{left}=\begin{cases}D-\tau&\text{linear}\\ D\,e^{-\tau}&\text{exponential}\end{cases},\qquad
\text{clear if }\ \tau_{left}-\underbrace{\tfrac16a\tau^3}_{\text{in frustum}}<0,\qquad
t_m\leftarrow t_m-\tfrac16a\tau^3
$$

- Ngoài tầm nhìn: chỉ có $D$. Trong tầm nhìn mà không được đo lại: cảm biến đang nhìn xuyên qua chỗ đó, nên voxel già nhanh hơn. $t_m$ bị đẩy lùi mỗi vòng, vì vậy tuổi tăng **dồn**.
- **Bẫy**: $D\,e^{-\tau}$ luôn dương. Với `decay_model: 1`, voxel ngoài tầm nhìn **không bao giờ** hết hạn, và nếu $a=0$ thì trong tầm nhìn cũng vậy. Muốn "tự quên" thì dùng `linear`.

### 05.1.4. Mã giả và code

```text
function INFLATE(occupied, r_in, r_inf, alpha):
    d <- distance from every cell to the nearest occupied cell
    c <- 254 if occupied; 253 if d <= r_in; 0 if d > r_inf
    c <- floor(252 * exp(-alpha * (d - r_in)))   otherwise
```

```python title="docs/scripts/planning_control.py"
--8<-- "docs/scripts/planning_control.py:inflation"
```

**Độ phức tạp**: Nav2 loang từ các ô có vật bằng hàng đợi theo khoảng cách, $O(n)$ với $n$ là số ô nằm trong vùng phình. Chỉ vùng thay đổi được tính lại. **RAM**: 1 byte mỗi ô.

| Tham số | Repo A | Nếu tăng |
|---|---|---|
| `inflation_radius` | 0.13 m | Đường giữ xa tường hơn; đường hẹp đắt hơn nhưng không bị cấm |
| `cost_scaling_factor` | 10 | Chi phí tắt nhanh, đường lại sát tường |
| `resolution` | 0.05 m | Nhẹ hơn, mất khe hẹp |
| `footprint_padding` | 0.01 m | $r_{in},r_{out}$ cùng lớn lên |

**Điều kiện thất bại**: $r_{inf}<r_{out}$ (xem ví dụ dưới); vật thấp hơn hoặc cao hơn mặt phẳng quét; kính; bản đồ lệch so với thực tế.

```python title="docs/scripts/planning_control.py"
--8<-- "docs/scripts/planning_control.py:aging"
```

### 05.1.5. Ví dụ số

Footprint của repo A là hình chữ nhật từ $x=-0.065$ đến $0.245$ m, $y=\pm0.12$ m, đệm 0.01 m (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:179,180`). Gốc `base_link` nằm lệch về phía sau.

- $r_{in}=\min(0.255,\,0.075,\,0.13)=0.075$ m: do **cạnh sau** quyết định, không phải nửa bề rộng.
- $r_{out}=\sqrt{0.255^2+0.13^2}=0.286$ m.
- $c(0.10)=\lfloor252\,e^{-10(0.10-0.075)}\rfloor=\lfloor252\times0.7788\rfloor=196$. $c(0.15)=\lfloor252\,e^{-0.75}\rfloor=119$.

| $d$ (m) | 0 | 0.05 | 0.10 | 0.15 | 0.20 | 0.25 | 0.30 | 0.45 |
|---|---|---|---|---|---|---|---|---|
| Repo A: $r_{inf}=0.13$, $\alpha=10$ | 254 | 253 | 196 | 119 | 0 | 0 | 0 | 0 |
| $r_{inf}=0.45$, $\alpha=10$ | 254 | 253 | 196 | 119 | 72 | 43 | 26 | 5 |
| $r_{inf}=0.45$, $\alpha=4$ | 254 | 253 | 228 | 186 | 152 | 125 | 102 | 56 |

**Hệ quả đã kiểm tra trên `planner_server` thật.** Repo A đặt `inflation_radius: 0.13` (dòng 199 và 236), nhỏ hơn $r_{out}=0.286$ và chỉ bằng nửa bề rộng. Dựng hành lang thẳng rồi yêu cầu đi dọc:

| Bề rộng hành lang | NavFn với tham số repo A | Robot (rộng 0.24 m, có đệm 0.26 m) |
|---|---|---|
| 0.10 m | Từ chối | Không lọt |
| **0.15, 0.20, 0.25 m** | **Vẽ đường** | **Không lọt** (ở 0.25 m chỉ hở 5 mm mỗi bên, footprint có đệm báo va chạm) |
| 0.30 m | Vẽ đường | Lọt |

Planner chỉ cấm $d\le r_{in}=0.075$ m, nên cho qua khe 0.15 m. Đến nơi, RPP kiểm tra cả footprint (dòng 154) và dừng robot. Người dùng thấy "có đường màu xanh mà robot không đi".

**Sửa**: `inflation_radius` $\ge r_{out}$ để mọi chỗ "tùy góc" đều có chi phí khác 0, và $\alpha$ nhỏ (khoảng 3 đến 5) để đường tự giữ giữa hành lang. Muốn cấm hẳn khe hẹp thì dùng Smac, vì nó thử đúng footprint `[Đề xuất mới - chưa có trong repo gốc]`.

**Bóng ma sống bao lâu**, cập nhật 5 Hz, `voxel_decay: 15`:

| `decay_acceleration` | Ngoài tầm nhìn | Trong tầm nhìn, vật đã đi |
|---|---|---|
| 0 | 15.2 s | 15.2 s |
| 1 | 15.2 s | 1.6 s |
| 5 | 15.2 s | 1.2 s |
| 15 (file mẫu của gói) | 15.2 s | **0.8 s** |
| 15, `decay_model: 1` | **mãi mãi** | 0.8 s |

### 05.1.6. Bẫy hay gặp

- **Tưởng `inflation_radius` là khoảng cách an toàn cứng.** Chỉ $r_{in}$ là cứng. Phần còn lại là "đắt", không phải "cấm".
- **Dùng `robot_radius` cho robot dài.** Hình tròn ngoại tiếp cấm nhiều lối đi được; hình tròn nội tiếp cho qua nhiều lối không đi được.
- **`cost_scaling_factor` ngược trực giác**: tăng lên thì robot đi **sát** tường hơn.
- **Local và global costmap khác tham số.** Global vẽ đường qua vùng mà local cho là cấm, controller đứng yên. Giữ hai khối giống nhau.
- **Đặt `inflation_layer` trước `obstacle_layer`.** Lớp chạy theo thứ tự khai báo: vật thêm sau không được phình.

### 05.1.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao r_in của repo A chỉ 0.075 m trong khi robot rộng 0.24 m?</summary>

$r_{in}$ đo từ gốc `base_link` tới cạnh gần nhất. Gốc nằm ở trục bánh sau, cách mép sau 0.065 m (cộng đệm 0.01 m). Nếu gốc nằm giữa thân, $r_{in}$ sẽ là 0.13 m và khe 0.15–0.25 m bị cấm đúng.
</details>

<details markdown="1">
<summary markdown="span">2. Muốn chi phí còn 50 ở cách tường 0.40 m với r_in = 0.075 m thì chọn α bao nhiêu?</summary>

$\alpha=\ln(252/50)/(0.40-0.075)=1.617/0.325=4.98$ 1/m.
</details>

<details markdown="1">
<summary markdown="span">3. Xe đẩy hàng vừa rời đi nhưng costmap vẫn còn vật. Nguyên nhân thường gặp?</summary>

Không có tia nào đi xuyên qua chỗ đó để xóa: vật nằm ngoài `raytrace_max_range` (3.0 m ở repo A), hoặc phía sau không có tường nên tia trả về vô cực và bị bỏ qua. Với camera 3D thì do camera đã quay đi.
</details>

## 05.2. Tìm đường trên đồ thị {#graph-search}

### 05.2.1. Tại sao cần

Costmap là một đồ thị: mỗi ô là đỉnh, đi sang ô bên là cạnh có giá. Cần đường **rẻ nhất**, tìm nhanh, và trên bản đồ vừa đổi thì không phải tính lại từ đầu. Với xe không quay tại chỗ được, còn cần đường **lái được**.

### 05.2.2. Hình dung

Đổ nước ở điểm xuất phát: nước loang đều mọi phía (Dijkstra). Nghiêng mặt sàn về phía đích thì nước chảy về đó trước (A\*). Nghiêng quá tay thì nước tới nhanh nhưng có thể không theo đường ngắn nhất (Weighted A\*).

```mermaid
flowchart TB
    D["Dijkstra<br/>f = g"] -->|thêm heuristic| A["A*<br/>f = g + h"]
    A -->|h nhân w > 1| W["Weighted A*<br/>nhanh, dài hơn tối đa w lần"]
    A -->|tìm từ đích, sửa chỗ đổi| L["D* Lite<br/>replan"]
    A -->|cha = ông nếu nhìn thấy| T["Theta*<br/>góc bất kỳ"]
    A -->|đỉnh là pose liên tục| H["Hybrid A*<br/>lái được"]
    H -->|cung tính sẵn offline| S["State Lattice"]
```

### 05.2.3. Giải phẫu

**A\*.** Mỗi đỉnh $n$ có $g(n)$ là giá đã đi từ đầu và $h(n)$ là ước lượng giá còn lại. Luôn lấy đỉnh có $f=g+h$ nhỏ nhất. Gọi $h^*(n)$ là giá còn lại **thật**, $C^*$ là giá tối ưu, $c(u,v)\ge0$ là giá cạnh.

*Admissible*: $h(n)\le h^*(n)$ với mọi $n$. **Mệnh đề 1**: nếu admissible (và cho phép mở lại đỉnh) thì đường tìm được là tối ưu.

Chứng minh: trước khi đích được lấy ra, luôn có một đỉnh $n$ của đường tối ưu nằm trong hàng đợi với $g(n)=g^*(n)$. Khi đó $f(n)=g^*(n)+h(n)\le g^*(n)+h^*(n)=C^*$. Một đường tệ hơn tới đích có $f=C>C^*$, nên không thể được lấy trước $n$. $\square$

*Consistent*: $h(u)\le c(u,v)+h(v)$ với mọi cạnh, và $h=0$ tại đích. **Mệnh đề 2**: nếu consistent thì mỗi đỉnh chỉ cần mở một lần.

Chứng minh: dọc một đường, $f(v)=g(u)+c(u,v)+h(v)\ge g(u)+h(u)=f(u)$: $f$ không giảm. Giả sử $u$ được lấy ra khi $g(u)>g^*(u)$. Đường tối ưu tới $u$ có đỉnh $n$ đang chờ với $g(n)=g^*(n)$, và $f(n)\le g^*(u)+h(u)<g(u)+h(u)=f(u)$: $n$ phải được lấy trước. Mâu thuẫn. $\square$

Consistent kéo theo admissible (cộng dồn bất đẳng thức tới đích). Chiều ngược lại **sai**; ví dụ ở mục 05.2.5.

**Heuristic cho lưới 8 hướng**: octile $h=\max(\Delta_i,\Delta_j)+(\sqrt2-1)\min(\Delta_i,\Delta_j)$, là đường ngắn nhất khi không có vật. Vì hệ số chi phí $1+w\,c/252\ge1$, octile không bao giờ vượt giá thật. Heuristic Manhattan thì vượt (đi chéo tốn 1.414 nhưng Manhattan tính 2), nên mất tối ưu.

**Weighted A\***: $f=g+w\,h$, $w>1$. Cùng lập luận: $f(n)=g^*(n)+w\,h(n)\le w\,(g^*(n)+h^*(n))=w\,C^*$, nên $C\le w\,C^*$.

**D\* Lite.** Tìm từ **đích** về robot, nên khi robot đi, $g$ (giá tới đích) vẫn đúng. Mỗi đỉnh giữ hai số: $g(s)$ và

$$
rhs(s)=\min_{s'\in N(s)}\big(c(s,s')+g(s')\big),\qquad rhs(s_{goal})=0
$$

Đỉnh có $g=rhs$ là nhất quán. Bản đồ đổi thì chỉ vài đỉnh thành không nhất quán, và chỉ chúng vào hàng đợi với khóa

$$
k(s)=\big[\min(g,rhs)+h(s_{robot},s)+k_m;\ \min(g,rhs)\big]
$$

$k_m$ là chỗ khó nhất: robot đi từ $s_{old}$ sang $s_{new}$ thì $h(s_{robot},s)$ của mọi đỉnh giảm nhiều nhất $h(s_{old},s_{new})$. Thay vì trừ ở **mọi** khóa trong hàng đợi, cộng lượng đó vào $k_m$ của các khóa **mới**. Khóa cũ trở thành cận dưới, vẫn đúng thứ tự.

**Theta\*.** Đường trên lưới chỉ có 8 hướng nên gãy khúc. Khi xét $v$ kề $u$: nếu **ông** (cha của $u$) nhìn thẳng thấy $v$ thì nối luôn ông với $v$. Đường ngắn hơn A\*, nhưng không có bảo đảm là ngắn nhất tuyệt đối, vì chỉ thử ông chứ không thử mọi tổ tiên.

**Hybrid A\*.** Đỉnh là một pose **liên tục** $(x,y,\theta)$; lưới $(i,j,k)$ chỉ dùng để nhận ra trùng. Mỗi bước là một cung bán kính $R$ hoặc đoạn thẳng dài $s$, nên đường luôn lái được.

- **Độ dài bước**: dây cung phải ra khỏi ô, $2R\sin(\Delta\theta/2)\ge\sqrt2\,h$, và $\Delta\theta$ là bội của góc chia. Với $R=0.5$, $h=0.05$: $\Delta\theta\ge2\arcsin(0.0707)=8.1°$, làm tròn lên $10°$, $s=R\,\Delta\theta=0.087$ m.
- **Heuristic** là max của hai cận dưới: $h_1$ là chiều dài đường **Dubins** (biết $R$, không biết vật cản); $h_2$ là Dijkstra từ đích trên lưới (biết vật cản, không biết $R$), nhân $\cos22.5°$ vì đường 8 hướng dài hơn đường tự do tới $1/\cos22.5°=1.082$ lần. Max của hai cận dưới vẫn là cận dưới.
- **Analytic expansion**: thỉnh thoảng thử nối thẳng tới đích bằng một đường Dubins; không chạm gì thì xong. Nhờ đó tới **đúng** góc đích, điều mà lưới không làm được. Đổi lại, tìm kiếm dừng ở phát nối đầu tiên thành công nên không còn tối ưu tuyệt đối.

Đường Dubins giữa hai pose là một trong 6 từ: LSL, RSR, LSR, RSL, RLR, LRL (L, R là cung trái, phải; S là thẳng). Code tính cả 6 rồi lấy ngắn nhất. Cho phép chạy lùi thì thay bằng Reeds–Shepp.

**State Lattice (Smac).** Thay ba cung cố định bằng một **bộ quỹ đạo tính sẵn** nối các pose nằm đúng trên lưới, sinh offline từ mô hình động học bất kỳ (Ackermann, vi sai, omni). Bộ mẫu đi kèm Humble cho xe vi sai, lưới 5 cm, bán kính 0.5 m: 16 hướng, 112 quỹ đạo. Ưu điểm: không có sai số làm tròn pose vào ô; đổi kiểu xe chỉ cần đổi file.

**A\* không gian–thời gian.** Repo B điều phối nhiều AGV bằng WHCA\*: đỉnh là (ô, hướng, bước thời gian), ô đã bị robot khác giữ ở bước $t$ thì cấm (`_references/sorting-robot-sim/sim/traffic.py:144`). Heuristic là BFS ngược trên đồ thị đường một chiều (`_references/sorting-robot-sim/sim/traffic.py:112`), nên admissible. Đã chạy class thật với 400 cặp ô ngẫu nhiên, kho trống: 398 đường tối ưu, **2 đường dài hơn tối đa 2 bước** (ví dụ 49 so với 47). Nguyên nhân là `seen` được đánh dấu lúc **sinh** đỉnh (dòng 209) trong khi cạnh có giá khác nhau (đi 1, quay 2, lùi 3): đường tới trước chưa chắc rẻ hơn. Sửa thành so $g$ trên một bản sao thì cả 400 đều tối ưu.

### 05.2.4. Mã giả và code

```text
function ASTAR(start, goal, w):
    g[start] <- 0;  OPEN <- {start with key w*h(start)}
    while OPEN not empty:
        u <- pop smallest key
        if u in CLOSED: continue
        if u = goal: return BACKTRACK(goal)
        add u to CLOSED
        for v in N(u), v free, v not in CLOSED:
            if g[u] + c(u,v) < g[v]:
                g[v] <- g[u] + c(u,v);  parent[v] <- u
                push v with key g[v] + w*h(v)
```

=== "A\*, Weighted A\*"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:astar"
    ```

=== "Theta\*"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:theta"
    ```

=== "D\* Lite"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:dstar"
    ```

=== "Hybrid A\*"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:hybrid"
    ```

=== "Dubins"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:dubins"
    ```

**Độ phức tạp**: Dijkstra và A\* là $O(E\log V)$ với heap. Heuristic tốt chỉ giảm số đỉnh mở, không đổi bậc. Hybrid A\* có $V=n_x n_y n_\theta$ đỉnh: lưới 120×80×72 là 691 200 đỉnh, so với 9600 của lưới 2D.

| Tham số | Giá trị thường | Nếu tăng |
|---|---|---|
| $w$ (Weighted A\*) | 1 đến 3 | Nhanh hơn, đường dài hơn tối đa $w$ lần |
| `cost_penalty` | 2 | Đường xa tường hơn, mở nhiều đỉnh hơn |
| Số góc chia $n_\theta$ | 72 | Đường mịn hơn, chậm và tốn RAM hơn |
| `minimum_turning_radius` | $\ge v/\omega_{max}$ | Đường dễ bám hơn, khó vào chỗ hẹp |
| `analytic_expansion_ratio` | 3.5 | Thử nối đích thưa hơn: tìm lâu hơn, đường gần tối ưu hơn |

**Điều kiện thất bại**: đích nằm trong vùng 253 (phải lùi đích ra, NavFn có `tolerance`); lưới thô bít kín khe hẹp; $R$ của Hybrid A\* nhỏ hơn bán kính thật của xe nên đường không bám được.

### 05.2.5. Ví dụ số

**Heuristic admissible nhưng không consistent.** Cạnh: S→A 3, S→B 1, B→A 1, A→G 3. Đường tốt nhất S-B-A-G giá **5**. Lấy $h(S)=5$, $h(A)=0$, $h(B)=4$, $h(G)=0$. Admissible, vì giá thật lần lượt là 5, 3, 4, 0. Không consistent, vì $h(B)=4>c(B,A)+h(A)=1$.

| Lấy ra | $f$ | Cập nhật |
|---|---|---|
| S | 5 | A: $g=3,f=3$; B: $g=1,f=5$ |
| A | 3 | G: $g=6,f=6$; A vào CLOSED |
| B | 5 | tìm thấy A với $g=2<3$, nhưng A **đã đóng** |
| G | 6 | Trả về S-A-G, giá **6** |

Cho phép mở lại A thì được 5. Heuristic consistent thì không gặp tình huống này.

**Phòng hình chữ S 6×4 m**, ô 5 cm, footprint và $r_{in}$ của repo A, $r_{inf}=0.45$, $\alpha=4$, từ (0.6, 0.6) tới (5.4, 3.4) m:

| Thuật toán | Giá | Dài (m) | Đỉnh mở |
|---|---|---|---|
| Dijkstra | 9.569 | 9.569 | 8064 |
| A\* | 9.569 | 9.569 | 5633 |
| Weighted A\*, $w=1.5$ | 9.974 (+4 %) | 9.452 | 5036 |
| Weighted A\*, $w=3$ | 10.993 (+15 %) | 7.998 | 2586 |
| A\*, chỉ tính độ dài | 7.735 | 7.735 | 4971 |
| Theta\*, chỉ tính độ dài | 7.499 | 7.499 (7 đoạn) | 4636 |

Weighted A\* ở đây **ngắn hơn** nhưng **đắt hơn**: nó cắt sát tường.

**Replan.** Robot đi vài bước rồi thấy một ô chắn 25×25 cm nằm ngay trên đường, ba lần liên tiếp:

| Lần | D\* Lite | A\* từ đầu | Giá đường |
|---|---|---|---|
| Kế hoạch đầu | 4136 | 4971 | bằng nhau, 7.735 m |
| Ô chắn 1 | **441** | 4632 | bằng nhau, 7.157 m |
| Ô chắn 2 | **82** | 3453 | bằng nhau, 6.300 m |
| Ô chắn 3 | **379** | 2686 | bằng nhau, 5.713 m |

**A\* và Hybrid A\***: xuất phát góc 0°, đích (5.4, 3.0) góc 90°, chỉ chạy tới, $R=0.5$ m:

| | A\* | Hybrid A\* |
|---|---|---|
| Dài | 9.169 m | 8.715 m |
| Góc đầu / cuối | 45° / 45° | 0° / 90° (đúng yêu cầu) |
| Độ cong lớn nhất | Gãy góc, coi như vô hạn | 2.00 1/m = $1/R$ |
| Đỉnh mở | 5420 | 11 304 |
| Thời gian (Python) | 36 ms | 1.1 s |

Vai trò của từng heuristic: chỉ dùng $h_2$ (lưới) mở 10 126 đỉnh; chỉ dùng $h_1$ (Dubins) mở 43 806 đỉnh, vì nó cứ đâm vào tường của phòng chữ S. Ba lần chạy cho giá hơi khác nhau (9.08 đến 9.30) do dừng ở phát nối đích đầu tiên.

**Cùng phòng này trên Nav2 thật** (C++, tới (5.4, 3.0), 90°):

| Planner | Dài (m) | Thời gian |
|---|---|---|
| NavFn, Dijkstra | 8.773 | 0.5 ms |
| NavFn, `use_astar: true` | **8.932** | 0.5 ms |
| Theta\* | 7.551 | 2.0 ms |
| Smac Hybrid, Dubins $R=0.5$ | 8.127 | 3.8 ms |
| Smac Lattice | 8.354 | 2.2 ms |

Chế độ A\* của NavFn cho đường **dài hơn** chế độ Dijkstra và không nhanh hơn đo được. Repo A để `use_astar: false` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:260`), là lựa chọn đúng cho phòng cỡ này.

### 05.2.6. Bẫy hay gặp

- **Lưu nguyên khóa số thực trong D\* Lite.** $\sqrt2$ cộng theo hai thứ tự ra hai số lệch $10^{-16}$, làm vòng lặp dừng sớm hoặc không dừng. Code làm tròn khóa 6 chữ số.
- **Quên $k_m$.** Lần replan đầu vẫn đúng, các lần sau sai lác đác, rất khó tìm.
- **Hybrid A\* với góc đích tùy ý.** Đặt góc đích sai một chút trong phòng hẹp là không có lời giải. Repo A đặt `yaw_goal_tolerance: 3.14`, tức không quan tâm góc, nên chưa cần Hybrid A\*.
- **So thời gian Python với C++.** Hybrid A\* ở hai bảng trên chênh nhau khoảng 300 lần. So **số đỉnh mở** thì công bằng hơn.
- **Goal của NavFn có góc nhưng đường thì không.** NavFn và Theta\* chỉ chép góc đích vào pose cuối cùng; controller phải tự xoay robot về góc đó.

### 05.2.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Nhân đôi hệ số chi phí w của costmap thì octile còn admissible không?</summary>

Còn. Giá cạnh là $s(1+w\,c/252)\ge s$ với mọi $w\ge0$. Nhưng heuristic yếu đi tương đối (giá thật tăng, $h$ đứng yên), nên A\* mở nhiều đỉnh hơn.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao D* Lite tìm từ đích chứ không từ robot?</summary>

$g(s)$ là khoảng cách tới gốc tìm kiếm. Gốc là đích thì robot di chuyển không làm hỏng $g$. Gốc là robot thì mỗi bước đi, mọi $g$ đều sai.
</details>

<details markdown="1">
<summary markdown="span">3. Robot vi sai quay tại chỗ được. Có cần Hybrid A* không?</summary>

Không bắt buộc. Cần khi: kéo rơ-moóc, thân dài khó quay trong hành lang, hoặc chạy nhanh đến mức phải dừng để quay là mất thời gian. Khi dùng, chọn $R\ge v/\omega_{max}$: với 0.2 m/s và 0.4 rad/s là 0.5 m.
</details>

## 05.3. Lập kế hoạch bằng lấy mẫu {#sampling}

### 05.3.1. Tại sao cần

Tay máy 5 khớp, chia mỗi khớp 100 mức là $100^5=10^{10}$ ô: không lưu nổi lưới. Nhưng **thử một cấu hình có va chạm không** thì chỉ mất cỡ micro đến mili giây. Vậy hãy lấy mẫu rồi nối lại, thay vì dựng cả không gian.

### 05.3.2. Hình dung

Người lạc trong sương ném đá ra một hướng ngẫu nhiên, đi về phía đá một bước nếu không vấp, đánh dấu chỗ đứng rồi lặp lại. Vùng chưa ai tới rộng thì hay trúng đá hơn, nên cây tự lan về chỗ trống.

```mermaid
flowchart LR
    R["Lấy mẫu z"] --> N["Nút gần nhất"] --> E["Tiến 1 bước η"] --> C{"Đoạn thẳng<br/>không chạm?"}
    C -- không --> R
    C -- có --> A["Thêm nút"]
    A --> S["RRT*: chọn cha rẻ nhất,<br/>nối lại hàng xóm"]
    S --> G{"Tới đích?"}
    G -- chưa --> R
    G -- rồi --> I["Informed: từ giờ chỉ<br/>lấy mẫu trong elip"]
    I --> R
```

### 05.3.3. Giải phẫu

**RRT.** Xác suất một nút được mở rộng tỉ lệ với diện tích **ô Voronoi** của nó, nên cây ưu tiên vùng trống lớn. RRT **probabilistically complete**: có đường (với khoảng hở dương) thì xác suất tìm ra tiến tới 1. Nhưng nó **không** tiến tới tối ưu: nút đã có cha thì giữ cha đó mãi, nên lấy thêm mẫu hầu như không cải thiện đường.

*Chứng minh.* Giả sử có một đường dài $\ell$ (m) cách vật ít nhất $\delta$ (m). Đặt $\nu=\min(\delta,\eta)$. Rải tâm $\mathbf c_0,\dots,\mathbf c_m$ dọc đường, cách nhau không quá $\nu/5$, $m=\lceil5\ell/\nu\rceil$.

1. Giả sử cây đã có nút $\mathbf a$ cách $\mathbf c_i$ không quá $\nu/5$, và mẫu $\mathbf z$ rơi cách $\mathbf c_{i+1}$ không quá $\nu/5$. Khi đó $\lVert\mathbf a-\mathbf z\rVert\le\frac{3\nu}5$.
2. Nút **gần nhất** $\mathbf b$ có thể khác $\mathbf a$, nhưng cũng cách $\mathbf z$ không quá $\frac{3\nu}5<\eta$: một bước tới thẳng $\mathbf z$.
3. $\lVert\mathbf z-\mathbf c_i\rVert\le\frac{2\nu}5$, nên $\lVert\mathbf b-\mathbf c_i\rVert\le\nu$. Cả đoạn $\mathbf b\mathbf z$ nằm trong quả cầu bán kính $\nu\le\delta$ quanh $\mathbf c_i$: không va chạm.

Vậy mỗi mẫu tiến được một quả cầu với xác suất ít nhất $p=\zeta_d(\nu/5)^d/\mu$. Thất bại sau $n$ mẫu nghĩa là trúng ít hơn $m$ lần trong $n$ lần thử độc lập: xác suất đó giảm theo hàm mũ của $n$. ∎

Cận này đúng nhưng **rất lỏng**: mục 05.3.5 cho thấy thực tế nhanh hơn hàng nghìn lần.

**RRT\*.** Thêm hai việc quanh nút mới, trong bán kính

$$
r_n=\min\!\Big(\eta,\ \gamma\Big(\frac{\log n}{n}\Big)^{1/d}\Big),\qquad \gamma>2\Big(1+\frac1d\Big)^{1/d}\Big(\frac{\mu(\mathcal X_{free})}{\zeta_d}\Big)^{1/d}
$$

$n$ là số nút, $d$ là số chiều, $\mu$ là thể tích vùng trống, $\zeta_d$ là thể tích quả cầu đơn vị ($\zeta_2=\pi$), $\eta$ là bước dài nhất.

1. **Chọn cha**: trong bán kính $r_n$, chọn cha cho giá thấp nhất, không phải cha gần nhất.
2. **Rewire**: nếu đi qua nút mới rẻ hơn thì hàng xóm đổi cha sang nút mới, và cả cây con của nó rẻ theo.

*Bán kính đó từ đâu ra.* Muốn đi sát đường tối ưu thì phải có mẫu trong **mọi** quả cầu bán kính $q$ đặt dọc nó, cách nhau $\theta q$. Hai mẫu ở hai quả kề nhau cách nhau tối đa $(2+\theta)q$, nên cần $r_n=(2+\theta)q$. Đặt $r_n=\gamma(\log n/n)^{1/d}$:

$$
\Pr[\text{one ball empty}]=\Big(1-\frac{\zeta_dq^d}{\mu}\Big)^n\le e^{-n\zeta_dq^d/\mu}=n^{-\beta},\qquad \beta=\frac{\zeta_d}{\mu}\Big(\frac{\gamma}{2+\theta}\Big)^d
$$

Số quả cầu tỉ lệ với $1/q$, tức cỡ $(n/\log n)^{1/d}$. Tổng xác suất "có quả rỗng" theo mọi $n$ hữu hạn khi $\beta>1+\frac1d$; khi đó (bổ đề Borel–Cantelli) từ một lúc nào đó mọi quả đều có mẫu. Cho $\theta\to0$: $\gamma>2(1+\frac1d)^{1/d}(\mu/\zeta_d)^{1/d}$, đúng hằng số ở trên. $\log n$ xuất hiện vì phải thắng số quả cầu ngày càng tăng.

Số hàng xóm trung bình là $n\zeta_dr_n^d/\mu=2^d(1+\frac1d)\log n$: chậm theo $n$ nhưng **mũ theo $d$**. Với $n=10^4$: 55 ở 2 chiều, 688 ở 6 chiều. Mỗi hàng xóm là một lần kiểm tra va chạm.

Lập luận trên dùng mẫu độc lập, đúng cho đồ thị (PRM\*). Cây còn cần các mẫu **đến đúng thứ tự**. Chứng minh gốc năm 2011 có một lỗ hổng, được Solovey và cộng sự chỉ ra; họ chứng minh lại với số mũ $1/(d+1)$. Trên thực tế người ta vẫn dùng công thức gốc.

**RRT-Connect.** Hai cây, từ đầu và từ đích. Cây này thêm nút, cây kia **chạy thẳng về nút đó** cho đến khi vướng, rồi đổi vai. Rất nhanh, không tối ưu, luôn cần làm mượt sau.

**Informed RRT\*.** Khi đã có đường dài $c_{best}$, điểm $\mathbf x$ chỉ có ích nếu đường qua nó có thể ngắn hơn, tức $\|\mathbf x-\mathbf x_s\|+\|\mathbf x-\mathbf x_g\|<c_{best}$. Đó là một **elip** có tiêu điểm là đầu và đích:

$$
a=\frac{c_{best}}2,\qquad b=\frac{\sqrt{c_{best}^2-c_{min}^2}}2,\qquad c_{min}=\|\mathbf x_g-\mathbf x_s\|
$$

Lấy mẫu đều trong elip: lấy đều trong đĩa đơn vị ($r=\sqrt{u}$, không phải $r=u$), kéo giãn theo $(a,b)$, quay và dời. Biến đổi tuyến tính giữ nguyên tính đều.

Trong $d$ chiều, hình đó có $d-1$ trục ngắn bằng nhau:

$$
V=\zeta_d\,\frac{c_{best}}2\Big(\frac{\sqrt{c_{best}^2-c_{min}^2}}2\Big)^{d-1}
$$

Lấy mẫu trong hộp bao rồi bỏ mẫu ngoài thì chỉ giữ được $\zeta_d/2^d$: 79 % ở 2 chiều, 8 % ở 6 chiều. Vì thế phải lấy mẫu trực tiếp.

**BIT\*.** Lấy cả một **mẻ** mẫu trong elip và coi chúng là đồ thị ngầm (hai mẫu gần nhau hơn $r_n$ thì có cạnh). Hàng đợi chứa **cạnh**, xếp theo $g_T(v)+\hat c(v,x)+\hat h(x)$ như A\*. Chỉ kiểm tra va chạm khi cạnh được lấy ra (lazy). Hết cạnh có ích thì cắt tỉa, thêm mẻ mới. Đây là A\* trên đồ thị ngẫu nhiên ngày càng dày.

**OMPL ghép vào MoveIt 2 thế nào** (đọc mã Humble):

```mermaid
flowchart TB
    subgraph req["Request adapters, theo thứ tự trong YAML"]
        direction LR
        A1["AddTimeOptimal<br/>Parameterization"] --> A2["ResolveConstraint<br/>Frames"] --> A3["FixWorkspace<br/>Bounds"] --> A4["FixStartState*"]
    end
    subgraph ompl["ompl_interface: ModelBasedPlanningContext"]
        direction LR
        O1["StateSpace<br/>giới hạn khớp"] --> O2["RRTConnect"] --> O3["simplifySolution<br/>dùng thời gian còn lại"]
    end
    V["StateValidityChecker<br/>PlanningScene: tự va chạm,<br/>va môi trường, ràng buộc"]
    req --> ompl
    O2 <--> V
    ompl -->|đường hình học, chưa có thời gian| A1
    A1 --> T["trajectory có thời gian"]
```

- Adapter gọi lồng nhau: cái đứng đầu danh sách bọc ngoài cùng, nên `AddTimeOptimalParameterization` làm việc trên **kết quả** của planner.
- `StateValidityChecker::isValid` gọi `PlanningScene`. OMPL không biết gì về hình học robot.
- Cạnh được kiểm tra **rời rạc**: mỗi bước dài `longest_valid_segment_fraction` × "độ rộng" không gian. Với một nhóm khớp quay, độ rộng là **tổng** hành trình các khớp, và khoảng cách giữa hai cấu hình là tổng $|\Delta q_j|$.

### 05.3.4. Mã giả và code

```text
function RRT_STAR(start, goal, n):
    repeat n times:
        z <- SAMPLE();  near <- NEAREST(z);  new <- STEER(near, z, eta)
        if not FREE(near, new): continue
        N <- nodes within r_n of new
        parent[new] <- argmin over N of cost[i] + |i - new|   with FREE(i, new)
        for i in N:
            if cost[new] + |new - i| < cost[i] and FREE(new, i): parent[i] <- new; update subtree
```

=== "RRT, RRT*, RRT-Connect"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:rrt"
    ```

=== "Các cận lý thuyết"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:rrttheory"
    ```

**Độ phức tạp**: mỗi mẫu $O(\log n)$ tìm hàng xóm nếu có kd-tree (code trên quét thẳng, $O(n)$) cộng $O(\log n)$ lần kiểm tra va chạm. Thời gian thật gần như dành hết cho kiểm tra va chạm.

| Tham số | Ý nghĩa | Nếu tăng |
|---|---|---|
| $\eta$ (`range`) | Bước dài nhất | Cây lan nhanh, dễ bị từ chối ở chỗ hẹp. 0 trong OMPL là tự chọn |
| Goal bias | Tỉ lệ mẫu đặt ngay tại đích (0.05) | Nhanh khi trống, kẹt khi có vật chắn trước đích |
| `longest_valid_segment_fraction` | Bước kiểm tra va chạm | Nhanh hơn, **bỏ sót vật mỏng** |
| `allowed_planning_time` | Hạn chót | RRT\*, BIT\* dùng hết để cải thiện; RRT-Connect dùng phần thừa để rút gọn đường |

**Điều kiện thất bại**: khe hẹp (xác suất trúng khe gần 0); không có lời giải thì thuật toán chạy mãi chứ không báo "vô nghiệm"; đích IK nằm trong va chạm.

### 05.3.5. Ví dụ số

**Bán kính RRT\*** cho bản đồ 6×4 m: $\gamma=2\sqrt{1.5}\sqrt{24/\pi}=6.77$; code dùng thêm 10 % là 7.45. Với $n=1000$: $7.45\sqrt{6.908/1000}=0.62$ m, lớn hơn $\eta=0.3$ m nên $r_n=0.3$ m.

**Hai bức tường so le, tối ưu 7.391 m.** Trung vị của 10 seed, phần dài thừa sau $n$ mẫu:

| | 250 | 500 | 1000 | 2000 |
|---|---|---|---|---|
| RRT, giữ đường tốt nhất | chưa có | 56.4 % | 56.4 % | 56.4 % |
| RRT\* | chưa có | 45.6 % | 20.4 % | 6.9 % |
| Informed RRT\* | chưa có | 49.7 % | 22.5 % | 6.5 % |

RRT không cải thiện dù mẫu tăng 4 lần. RRT-Connect chỉ cần 182 mẫu để có đường, dài thừa 57.6 %, sau rút gọn còn 15.1 %.

Informed **không** giúp ở đây: elip ứng với đường dài hơn tối ưu 30 % rộng gấp 2.6 lần cả bản đồ. Nó giúp khi bản đồ lớn mà việc cần làm nhỏ. **Bản đồ 12×8 m, đích cách 2.4 m, một bức tường ở giữa** (tối ưu 2.706 m):

| | 250 | 500 | 1000 |
|---|---|---|---|
| RRT\* | 87.3 % | 85.1 % | 85.1 % |
| Informed RRT\* | 83.1 % | 43.6 % | **1.7 %** |

Khi $c_{best}=1.1\times2.706=2.977$ m: $a=1.488$, $b=\tfrac12\sqrt{2.977^2-2.4^2}=0.880$, diện tích $\pi ab=4.12$ m², tức 4.3 % bản đồ. RRT\* ném 95.7 % số mẫu vào chỗ vô ích.

**Chứng minh so với thực tế.** Đường 8 m, hở 0.2 m, bản đồ 24 m², $\eta=0.3$ m: $\nu=0.2$, $m=5\cdot8/0.2=200$ quả cầu bán kính 4 cm, $p=\pi\cdot0.04^2/24=2.1\cdot10^{-4}$. Bảo đảm 99 % cần **1.1 triệu** mẫu. Chạy thật 20 seed: trung vị 366 mẫu, tệ nhất 587. Cận chỉ dùng để biết "chắc chắn sẽ tìm ra", không dùng để đặt `allowed_planning_time`.

**Cùng bản đồ, OMPL thật** (C++ qua Python, trung vị 10 lần): sau 0.5 s, RRT\* dài thừa 12.9 %, Informed RRT\* 1.7 %, **BIT\* 0.5 %**. Sau 0.1 s: 45 %, 7.4 %, 1.1 %.

**Bước kiểm tra va chạm của repo C.** Hành trình 5 khớp là 2.967 + 2.840 + 2.100 + 2.967 + 2.182 = 13.06 rad (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:165-185`). `longest_valid_segment_fraction: 0.005` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/ompl_planning.yaml:17`) cho bước $0.005\times13.06=0.065$ rad. Nếu cả bước dồn vào khớp 1, đầu kẹp ở tầm với 0.35 m đi $0.065\times0.35=$ **23 mm** giữa hai lần thử. Vật mỏng hơn thế có thể bị bỏ sót: phình vật lên hoặc giảm xuống 0.002.

### 05.3.6. Bẫy hay gặp

- **Đường RRT-Connect đưa thẳng cho robot.** Nó ngoằn ngoèo. MoveIt rút gọn bằng thời gian **còn lại**: đặt `allowed_planning_time` quá ngắn thì không còn gì để rút gọn.
- **Đặt $r=u$ khi lấy mẫu trong elip.** Mẫu dồn về tâm. Test kiểm tra phương sai đúng $a^2/4$, $b^2/4$.
- **Mẫu elip rơi ra ngoài bản đồ.** Phải lấy lại, nếu không phần lớn mẫu bị phí lúc đầu.
- **So khoảng cách khớp bằng Euclid khi khớp nặng nhẹ khác nhau.** 0.1 rad ở vai quét xa hơn 0.1 rad ở cổ tay. Đặt trọng số khớp.
- **Chờ planner báo vô nghiệm.** Lấy mẫu không chứng minh được "không có đường". Hết giờ chỉ có nghĩa là hết giờ.

### 05.3.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao bảng trên RRT* đứng yên ở 85 % từ 500 đến 1000 mẫu trong bản đồ lớn?</summary>

Mẫu rải đều trên 96 m², chỉ khoảng 4 % rơi vào vùng có ích. Đường đầu tiên đi vòng qua đầu xa của tường; muốn đổi sang đầu gần cần vài mẫu đúng chỗ. Informed dồn mẫu vào đó.
</details>

<details markdown="1">
<summary markdown="span">2. Khi nào Informed RRT* suy biến thành RRT*?</summary>

Khi elip phủ kín bản đồ: đích xa so với kích thước bản đồ, hoặc $c_{best}$ lớn hơn $c_{min}$ nhiều vì phải đi vòng.
</details>

<details markdown="1">
<summary markdown="span">3. Tay máy lướt qua một thanh sắt 1 cm mà MoveIt báo đường hợp lệ. Kiểm tra gì trước?</summary>

`longest_valid_segment_fraction`. Tính bước theo rad rồi nhân tầm với. Sau đó mới nghi mô hình va chạm hoặc vật chưa có trong `PlanningScene`.
</details>

## 05.4. Làm mượt và gán thời gian {#trajectory}

### 05.4.1. Tại sao cần

Planner trả về một dãy điểm: có hình dạng, chưa có thời gian, thường gãy góc. Động cơ thì cần biết **ở thời điểm $t$ phải ở đâu và chạy nhanh bao nhiêu**. Gãy góc nghĩa là vận tốc phải nhảy, tức gia tốc vô hạn: robot giật, bánh trượt, servo kêu.

### 05.4.2. Hình dung

Tách hai việc: **đường ray** (hình học, $\mathbf q(s)$) và **lịch chạy tàu** (thời gian, $s(t)$). Uốn ray cho mềm trước, rồi xếp lịch nhanh nhất mà không vượt giới hạn ở khúc cua.

```mermaid
flowchart LR
    W["Dãy điểm"] --> G["Hình học q(s)<br/>blend, B-spline,<br/>min-snap"]
    G --> T{"Giới hạn nào?"}
    T -- "v, a" --> O["TOTG / TOPP-RA"]
    T -- "v, a, jerk" --> R["Ruckig"]
    O --> Q["q(t), q̇(t), q̈(t)"]
    R --> Q
```

### 05.4.3. Giải phẫu

**Đa thức qua hai điểm.** Đi từ $q_0$ tới $q_1$ trong $T_f$ giây, $D=q_1-q_0$, $\tau=t/T_f\in[0,1]$.

- **Bậc 3**: 4 hệ số cho 4 điều kiện (vị trí, vận tốc ở hai đầu). Xuất phát và dừng ở vận tốc 0: $c_0=q_0$, $c_1=0$, còn $c_2T_f^2+c_3T_f^3=D$ và $2c_2T_f+3c_3T_f^2=0$. Giải ra $c_2=3D/T_f^2$, $c_3=-2D/T_f^3$:

$$
q=q_0+D\,(3\tau^2-2\tau^3),\qquad \dot q_{max}=\frac{1.5\,D}{T_f},\qquad \ddot q_{max}=\ddot q(0)=\frac{6D}{T_f^2}
$$

- **Bậc 5**: thêm gia tốc bằng 0 ở hai đầu, 6 điều kiện:

$$
q=q_0+D\,(10\tau^3-15\tau^4+6\tau^5),\qquad \dot q_{max}=\frac{1.875\,D}{T_f},\qquad \ddot q_{max}=\frac{5.77\,D}{T_f^2}
$$

*Vì sao bậc 5, không phải một đường cong trơn khác?* Trong mọi $q(t)$ có cùng vị trí, vận tốc, gia tốc ở hai đầu, bậc 5 có $\int\dddot q^2dt$ nhỏ nhất. Viết $q=q^*+h$; $h,\dot h,\ddot h$ bằng 0 ở hai đầu. Tích phân từng phần ba lần, mọi số hạng biên triệt tiêu:

$$
\int\dddot q^2=\int\dddot q^{*2}+2\underbrace{\int\dddot q^*\dddot h}_{=-\int q^{*(6)}h\,=\,0}+\int\dddot h^2\ \ge\int\dddot q^{*2}=\frac{720D^2}{T_f^5}
$$

vì $q^*$ bậc 5 có đạo hàm bậc 6 bằng 0. ∎ Cùng lập luận: cực tiểu $\int(q^{(n)})^2$ luôn là đa thức bậc $2n-1$. Bậc 3 cho gia tốc, bậc 5 cho jerk, **bậc 7 cho snap**.

Bậc 3 có gia tốc **nhảy** từ 0 lên $6D/T_f^2$ lúc xuất phát. Bậc 5 thì gia tốc liên tục, đổi lại vận tốc đỉnh cao hơn 25 %.

**B-spline.** Đường cong là tổng có trọng số của các **điểm điều khiển** $\mathbf P_i$, bậc $p$, vector nút $\mathbf u$:

$$
\mathbf C(u)=\sum_i N_{i,p}(u)\,\mathbf P_i,\qquad
N_{i,p}=\frac{u-u_i}{u_{i+p}-u_i}N_{i,p-1}+\frac{u_{i+p+1}-u}{u_{i+p+1}-u_{i+1}}N_{i+1,p-1}
$$

với $N_{i,0}=1$ trong $[u_i,u_{i+1})$, bằng 0 ở ngoài. Ba tính chất đáng tiền:

1. $\sum_iN_{i,p}=1$, $N\ge0$: đường cong nằm trong **bao lồi** của các điểm điều khiển. Bao lồi không chạm vật thì đường cong không chạm vật.
2. **Cục bộ**: dời một $\mathbf P_i$ chỉ đổi $p+1$ khoảng.
3. Đạo hàm là B-spline bậc $p-1$ với điểm điều khiển $p\,(\mathbf P_{i+1}-\mathbf P_i)/(u_{i+p+1}-u_{i+1})$. Chặn các điểm này là chặn vận tốc ở mọi nơi.

Đường cong **không đi qua** các điểm điều khiển giữa.

**Minimum-snap.** Với quadrotor, mô-men thân tỉ lệ với đạo hàm bậc 4 (snap) của vị trí. Tìm các đa thức bậc 7 nối nhau, cực tiểu

$$
J=\sum_k\int_0^{T_k}\big(q_k^{(4)}(t)\big)^2dt=\mathbf c^\top Q\,\mathbf c,\qquad
Q_{ij}=\frac{i!}{(i-4)!}\frac{j!}{(j-4)!}\frac{T_k^{\,i+j-7}}{i+j-7}\quad(i,j\ge4)
$$

Suy ra $Q_{ij}$: đạo hàm bậc 4 của $t^i$ là $\frac{i!}{(i-4)!}t^{i-4}$; nhân hai số hạng rồi tích phân $t^{i+j-8}$ từ 0 đến $T_k$. Ràng buộc tuyến tính $A\mathbf c=\mathbf b$: đi qua các điểm, liên tục đến đạo hàm bậc 3, hai đầu đứng yên. Không có bất đẳng thức nên nghiệm là **một hệ tuyến tính** (KKT):

$$
\begin{bmatrix}2Q&A^\top\\A&0\end{bmatrix}\begin{bmatrix}\mathbf c\\\boldsymbol\lambda\end{bmatrix}=\begin{bmatrix}\mathbf 0\\\mathbf b\end{bmatrix}
$$

**Gán thời gian tối ưu (TOTG, TOPP-RA).** Đường $\mathbf q(s)$ đã cố định, tìm $s(t)$. Quy tắc chuỗi:

$$
\dot{\mathbf q}=\mathbf q'\dot s,\qquad \ddot{\mathbf q}=\mathbf q'\ddot s+\mathbf q''\dot s^2
$$

Đặt $x=\dot s^2$, $u=\ddot s$. Khi đó mọi giới hạn gia tốc là **tuyến tính** theo $(x,u)$, và $\frac{dx}{ds}=2\dot s\frac{d\dot s}{ds}=2\ddot s=2u$ cũng tuyến tính:

$$
|q'_j\,u+q''_j\,x|\le a_{j,max},\qquad x\le\min_j\Big(\frac{v_{j,max}}{|q'_j|}\Big)^2,\qquad x_{k+1}=x_k+2\,\Delta s\,u_k
$$

Hai lượt quét:

1. **Lùi từ đích** ($x_N=0$): ở mỗi $s_k$ tìm $x_k$ lớn nhất mà vẫn còn $u$ hợp lệ đưa về được mức cho phép ở $s_{k+1}$. Nghĩa là "nhanh tới mức này thì vẫn phanh kịp".
2. **Tiến từ đầu** ($x_0=0$): lấy $u$ lớn nhất, kẹp bởi mức của lượt 1.

*Vì sao tham lam lại tối ưu.* Thời gian là $T_f=\int ds/\sqrt x$, nên đường $x(s)$ nằm trên mọi đường khác thì nhanh nhất. Ràng buộc tuyến tính nên tập $x_k$ "còn phanh kịp" là một đoạn $[0,\bar x_k]$, lượt 1 tính đúng $\bar x_k$. Ở lượt 2, giá trị lớn nhất tới được $x_k+2\Delta s\,u_{max}(x_k)$ là hàm **không giảm** của $x_k$ khi $\Delta s$ đủ nhỏ. Quy nạp: đang ở trên mọi đường tại $k$ thì bước lớn nhất vẫn ở trên tại $k+1$. ∎ Điều kiện "đủ nhỏ" hỏng tại nơi $q'_j=0$ (khớp $j$ đổi chiều): đó là chỗ TOTG và TOPP-RA phải xử lý riêng.

Kết quả là tăng ga hết cỡ, phanh hết cỡ (bang-bang). TOTG tích phân trong mặt phẳng $(s,\dot s)$ thay vì quét lưới, nhưng cùng bài toán. Nó bo tròn góc trước bằng cung tròn, vì tại góc gãy $\mathbf q''$ vô hạn và robot phải dừng hẳn. Góc rẽ $2\beta$, cung lệch khỏi đỉnh góc đúng $\delta$ thì bán kính là

$$
r=\frac{\delta\cos\beta}{1-\cos\beta}
$$

**Giới hạn jerk (Ruckig).** TOTG cho gia tốc nhảy bậc, tức jerk vô hạn: lực nhảy, rung khung. Thêm $|\dddot q|\le j_{max}$ thì đường tốc độ thành chữ S gồm tối đa 7 đoạn jerk hằng ($+j,0,-j,0,-j,0,+j$). Khi quãng đường đủ dài để chạm $v$ và $a$:

$$
T_f=\frac Dv+\frac va+\frac aj
$$

So với hình thang $D/v+v/a$, giá phải trả đúng bằng thời gian dựng gia tốc $a/j$.

Quãng ngắn thì không kịp chạm $v$, thậm chí không kịp chạm $a$. Bốn trường hợp, đi từ đứng yên tới đứng yên:

| Chạm được | Điều kiện | $T_f$ |
|---|---|---|
| $v$ và $a$ | $vj\ge a^2$, $D\ge v(\frac va+\frac aj)$ | $\frac Dv+\frac va+\frac aj$ |
| Chỉ $v$ | $vj<a^2$, $D\ge2v\sqrt{v/j}$ | $\frac Dv+2\sqrt{v/j}$ |
| Chỉ $a$ | $D\ge2a^3/j^2$, chưa tới $v$ | $\frac aj+\sqrt{\frac{a^2}{j^2}+\frac{4D}a}$ |
| Không chạm gì | $D<2a^3/j^2$ | $4\,(D/2j)^{1/3}$ |

Dòng cuối: bốn đoạn jerk dài bằng nhau $t_j$. Hai đoạn đầu đi được $jt_j^3=D/2$, suy ra $t_j=(D/2j)^{1/3}$. Dòng ba: tốc độ đỉnh $v_p$ thỏa $D=v_p(\frac{v_p}a+\frac aj)$, giải bậc hai rồi thay vào $T_f=2(\frac{v_p}a+\frac aj)$.

Ruckig giải bài này cho trạng thái đầu và cuối **bất kỳ** (kể cả đang chạy, đang tăng tốc), đồng bộ mọi khớp, đủ nhanh để tính lại mỗi chu kỳ điều khiển.

### 05.4.4. Mã giả và code

```text
function TOPP(path q(s), v_max, a_max):
    top[N] <- 0
    for k = N-1 .. 0:
        top[k] <- largest x <= (v_max/|q'|)^2 such that some u satisfies the limits
                  and x + 2*ds*u <= top[k+1]
    x[0] <- 0
    for k = 0 .. N-1: x[k+1] <- min(top[k+1], x[k] + 2*ds*u_max(s_k, x[k]))
    t <- integral of ds / sqrt(x)
```

=== "Bo góc và TOPP"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:topp"
    ```

=== "Đa thức"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:poly"
    ```

=== "B-spline"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:bspline"
    ```

=== "Minimum-snap"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:minsnap"
    ```

=== "Giới hạn jerk"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:scurve"
    ```

**Độ phức tạp**: TOPP $O(N\,d)$ với $N$ điểm lưới, $d$ khớp. Min-snap $O((8m)^3)$ nếu giải đặc, $O(m)$ nếu khai thác cấu trúc dải.

| Tham số | MoveIt 2 Humble | Nếu tăng |
|---|---|---|
| `path_tolerance` | 0.1 rad | Bo góc rộng hơn, nhanh hơn, **lệch xa đường đã kiểm tra va chạm hơn** |
| `resample_dt` | 0.1 s | Trajectory thưa hơn |
| Jerk mặc định của Ruckig khi thiếu giới hạn | 1000 rad/s³ | Gần như không giới hạn |

**Điều kiện thất bại**: hai điểm trùng nhau ($\mathbf q'$ không xác định); min-snap với các $T_k$ chênh nhau nhiều (KKT điều kiện xấu); đường bo góc lấn vào vật cản.

### 05.4.5. Ví dụ số

**Một khớp đi 1 rad trong 2 s**, đứng yên hai đầu:

| | Hệ số | $\dot q_{max}$ | $\ddot q_{max}$ | Gia tốc lúc $t=0$ |
|---|---|---|---|---|
| Bậc 3 | $0.75t^2-0.25t^3$ | 0.750 | 1.500 | **1.500** (nhảy) |
| Bậc 5 | $1.25t^3-0.9375t^4+0.1875t^5$ | 0.9375 | 1.443 | 0 |
| Bậc 7 | thêm jerk đầu cuối bằng 0 | 1.094 | 1.878 | 0 |

Repo C dùng bậc 3 cho cả đường: $s=3u^2-2u^3$ và chọn thời gian $1.5\times$ chiều dài / tốc độ đỉnh (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:141,146`). Con số 1.5 chính là hệ số $\dot q_{max}=1.5D/T_f$ ở trên.

**B-spline bậc 3** với 5 điểm điều khiển hình chữ L $(0,0),(0.5,0),(1,0),(1,0.5),(1,1)$, tại $u=0.5$: trọng số $(0,\tfrac14,\tfrac12,\tfrac14,0)$, điểm trên đường là $\tfrac14(0.5,0)+\tfrac12(1,0)+\tfrac14(1,0.5)=(0.875,0.125)$. Cách đỉnh góc $0.125\sqrt2=0.177$ m.

**Minimum-snap** qua $(0,0),(1,0),(1,1),(2,1)$, mỗi đoạn 1 s: $J=16\,246$, đi qua hai điểm giữa ở 1.21 m/s. Bắt dừng ở mỗi điểm thì $J$ gấp **18.6 lần**. Kéo dài thời gian gấp đôi: $J$ giảm $2^7=128$ lần. Ràng buộc chỉ đến đạo hàm bậc 3, nhưng nghiệm tự liên tục đến bậc 6: dấu hiệu của tối ưu, dùng làm test.

**Gán thời gian với giới hạn của repo C**: khớp 1 và 2, hệ số 0.3, tức $v=(0.45,0.30)$ rad/s, $a=(0.9,0.6)$ rad/s² (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/joint_limits.yaml:1,2,4,5`). Đường gãy góc $(0,0)\to(0.8,0)\to(0.8,0.6)$ rad:

| Bo góc $\delta$ | Thời gian | Tốc độ trong góc |
|---|---|---|
| Dừng hẳn ở góc | 4.778 s | 0 |
| 0.01 rad | 4.604 s | 0.113 rad/s |
| 0.05 rad | 4.298 s | 0.264 rad/s |
| 0.10 rad | 3.996 s | 0.300 rad/s |

Với $\delta=0.1$, $\beta=45°$: $r=0.1\times0.7071/0.2929=0.241$ rad.

**Giá của jerk**, khớp 1 đi 1 rad: hình thang $1/0.45+0.45/0.9=2.722$ s.

| $j_{max}$ (rad/s³) | 1000 | 10 | 3 | 1 |
|---|---|---|---|---|
| $T_f$ (s) | 2.723 | 2.812 | 3.022 | 3.564 |

Quãng ngắn trả giá đắt hơn. Cùng khớp, $j=10$: 0.2 rad mất 1.037 s (không giới hạn jerk: 0.943), 0.05 rad mất 0.570 s (0.471), 0.005 rad mất 0.252 s (0.149, **+69 %**). Bài gắp cần nhiều bước nhỏ thì jerk quyết định năng suất.

Với $D=1$, $j=10$: $a/j=0.09$ s, đúng bằng phần chênh. Repo C không khai báo jerk trong `joint_limits.yaml` và dùng `AddTimeOptimalParameterization`, nên gia tốc nhảy bậc. Với servo RC có bánh răng, thêm Ruckig và jerk khoảng 10 rad/s³ chỉ tốn 3 % thời gian `[Đề xuất mới - chưa có trong repo gốc]`.

### 05.4.6. Bẫy hay gặp

- **Kiểm tra va chạm trước khi bo góc.** TOTG được phép lệch `path_tolerance` khỏi đường đã kiểm tra. Bo 0.1 rad ở tầm với 0.35 m là 35 mm.
- **Dùng jerk mặc định 1000 rad/s³ rồi tưởng đã mượt.** Với giới hạn của repo C, gia tốc dựng xong trong 1 ms: không khác TOTG.
- **Làm mượt bằng cách kéo điểm lại gần nhau** (Simple Smoother của Nav2) không thêm giới hạn độ cong. Muốn lái được thì phải từ planner.
- **Tưởng B-spline đi qua điểm điều khiển.** Muốn đi qua thì giải hệ nội suy trước.
- **Đa thức bậc cao cho cả đường dài.** Dao động Runge. Chia đoạn rồi nối.

### 05.4.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Khớp đi 0.5 rad, giới hạn 0.45 rad/s và 0.9 rad/s². Bậc 5 cần ít nhất bao lâu?</summary>

Theo vận tốc: $1.875\times0.5/0.45=2.08$ s. Theo gia tốc: $\sqrt{5.77\times0.5/0.9}=1.79$ s. Lấy lớn hơn: **2.08 s**. Hình thang chỉ cần $0.5/0.45+0.5=1.61$ s.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao đổi biến sang x = ṡ² chứ không dùng ṡ?</summary>

Gia tốc chứa $\dot s^2$ và $d(\dot s^2)/ds=2\ddot s$. Dùng $x$ thì mọi ràng buộc và cả động học đều tuyến tính, mỗi bước chỉ là một bài quy hoạch tuyến tính 2 biến. Dùng $\dot s$ thì phi tuyến.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao dừng ở mỗi điểm lại tốn snap gấp 18.6 lần?</summary>

Mỗi lần dừng phải triệt tiêu vận tốc, gia tốc và jerk rồi dựng lại từ 0 trong cùng quãng thời gian. Đi xuyên qua thì chỉ cần uốn hướng.
</details>

## 05.5. Bám đường cho robot di động {#tracking}

### 05.5.1. Tại sao cần

Đường đã có, giờ mỗi 0.1 s phải ra một cặp $(v,\omega)$. Controller phải kéo robot về đường khi lệch, chậm lại ở khúc cua, và tránh vật mà global planner chưa thấy.

### 05.5.2. Hình dung

Người lái xe nhìn vào một điểm phía trước chứ không nhìn mũi xe. Nhìn gần thì đánh lái gắt, xe lắc. Nhìn xa thì êm nhưng cắt cua. Bốn họ controller khác nhau ở việc họ **tưởng tượng** gì trước khi đánh lái:

```mermaid
flowchart TB
    subgraph geo["Hình học: không tưởng tượng"]
        direction LR
        PP["Pure Pursuit"] --> RPP["Regulated PP<br/>thêm luật giảm tốc"]
    end
    subgraph smp["Lấy mẫu: thử nhiều tương lai"]
        direction LR
        DWB["DWB<br/>lệnh hằng, chọn 1 cái tốt nhất"] --> MPPI["MPPI<br/>chuỗi lệnh, trung bình có trọng số"]
    end
    subgraph opt["Tối ưu: uốn một tương lai"]
        TEB["TEB<br/>dây thun pose + thời gian"]
    end
    geo --> smp --> opt
```

### 05.5.3. Giải phẫu

**Pure Pursuit.** Lấy điểm $(x_c,y_c)$ trên đường, trong frame `base_link`, cách robot $L$ (lookahead, m). Tìm cung tròn tiếp tuyến với trục $x$ và đi qua điểm đó. Tâm cung ở $(0,R)$:

$$
x_c^2+(y_c-R)^2=R^2\ \Rightarrow\ x_c^2+y_c^2=2y_cR\ \Rightarrow\ \boxed{\kappa=\frac1R=\frac{2y_c}{L^2}},\qquad\omega=v\,\kappa
$$

**Vì sao nó ổn định, và khi nào thì không.** Bám đường thẳng, lệch ngang $e_y$ (m), lệch góc $e_\theta$ (rad), cả hai nhỏ. Trong frame robot, điểm ngắm có $y_c\approx-e_y-L\,e_\theta$. Thay vào, với $\dot e_y=v\,e_\theta$, $\dot e_\theta=\omega$:

$$
\omega=-\frac{2v}{L^2}e_y-\frac{2v}{L}e_\theta
\ \Rightarrow\ \ddot e_y+\frac{2v}{L}\dot e_y+\frac{2v^2}{L^2}e_y=0
$$

So với dạng chuẩn $\ddot e+2\zeta\omega_n\dot e+\omega_n^2e=0$:

$$
\omega_n=\frac{\sqrt2\,v}{L},\qquad \zeta=\frac{1}{\sqrt2}=0.707
$$

$\zeta$ không phụ thuộc $v$ hay $L$. Pure Pursuit là một bộ PD đã chỉnh sẵn hệ số tắt đẹp; $L$ chỉ đổi độ nhanh. Đặt $L=v\,t_L$ (lookahead theo vận tốc) thì $\omega_n=\sqrt2/t_L$ không phụ thuộc $v$.

**Trễ phá vỡ điều đó.** Với trễ tổng $T_d$ (s), hàm truyền vòng hở là $\frac{2v}{L}\frac{s+v/L}{s^2}e^{-sT_d}$. Đặt $\xi=\omega_cL/v$; biên độ bằng 1 khi $\xi^4=4\xi^2+4$, tức $\xi=\sqrt{2+2\sqrt2}=2.197$. Dự trữ pha là $\arctan\xi=65.5°=1.144$ rad. Ổn định khi $\omega_cT_d<1.144$:

$$
\boxed{L>1.92\,v\,T_d}
$$

**Regulated Pure Pursuit (RPP)** giữ nguyên $\kappa$, thêm luật cho $v$ rồi tính $\omega=v'\kappa$ **sau** khi giảm:

1. Theo độ cong: $R<R_{min}$ thì $v_1=v\,R/R_{min}$.
2. Theo khoảng cách tới vật: suy $d$ từ chi phí bằng công thức ngược ở mục 05.1, $d<d_0$ thì $v_2=v\,k\,d/d_0$.
3. $v'=\max(\min(v_1,v_2),\,v_{reg,min})$.
4. Gần đích: nhân $\min(1,\ d_{goal}/d_{approach})$, không thấp hơn `min_approach_linear_velocity`.

Ngoài ra RPP phóng footprint dọc cung $\kappa$ và **dừng** nếu sắp chạm. Nó không né vật.

**DWB (Dynamic Window).** Mỗi chu kỳ:

1. **Cửa sổ**: những $(v,\omega)$ với tới được trong một chu kỳ, $v\in[v_0-a_{dec}T,\ v_0+a_{acc}T]$, tương tự cho $\omega$, giao với giới hạn tuyệt đối.
2. Thử lưới mẫu trong cửa sổ. Mỗi mẫu giữ nguyên lệnh trong `sim_time` (1.7 s) và cho ra một cung tròn.
3. Bỏ mẫu va chạm. DWA gốc còn đòi phanh kịp: $v\le\sqrt{2\,a_{dec}\,d}$.
4. Chấm điểm bằng tổng có trọng số các **critic** (gần đường, gần đích, xa vật, không dao động) rồi lấy mẫu tốt nhất.

**TEB (Timed Elastic Band).** Biến là $n$ pose **và** khoảng thời gian giữa chúng: $\{\mathbf x_i\}$, $\{\Delta T_i\}$. Cực tiểu tổng bình phương:

$$
\min\ \sum_i\Delta T_i^2+\sum_k\sigma_k\,\|\mathbf e_k(\cdot)\|^2
$$

Mỗi $\mathbf e_k$ chỉ dính vài biến kề nhau. Vẽ biến là đỉnh, mỗi hạng tử là **siêu cạnh** nối 1 đến 5 đỉnh, ta được hyper-graph. $H=J^\top J$ vì thế là ma trận dải, giải nhanh bằng thư viện đồ thị thưa g2o, giống [pose graph](04_slam_mapping.md#pose-graph).

```mermaid
flowchart LR
    X0((x0)) --- K1["động học<br/>cung tròn"] --- X1((x1))
    X1 --- K2["động học"] --- X2((x2))
    X0 --- V1["giới hạn v, ω"]
    DT0((ΔT0)) --- V1 --- X1
    X1 --- V2["giới hạn v, ω"]
    DT1((ΔT1)) --- V2 --- X2
    X1 --- O["vật cản<br/>d ≥ d_min"]
    DT0 --- AC["giới hạn a"] --- DT1
```

- **Động học vi sai**: hai pose kề nhau phải nằm trên một cung tròn chung, tức góc với dây cung bằng nhau ở hai đầu: $(\cos\theta_i+\cos\theta_{i+1})\,d_y-(\sin\theta_i+\sin\theta_{i+1})\,d_x=0$, với $\mathbf d=\mathbf x_{i+1}-\mathbf x_i$.
- **Giới hạn** là hình phạt $\max(0,|v|-v_{max})$, không phải ràng buộc cứng.
- **Vật cản**: $\max(0,\,d_{min}-d(\mathbf x_i))$.

Tối ưu cục bộ chỉ **uốn** dây chứ không nhấc dây qua vật. Bên nào của vật do phỏng đoán đầu quyết định, nên TEB chạy song song nhiều dây ở các lớp đồng luân khác nhau.

*Nhận ra hai dây khác lớp.* Đứng ở vật $\mathbf o$, dõi theo robot đi hết đường, cộng góc quay của tia nhìn: $\Theta=\sum_i\angle(\mathbf x_i-\mathbf o,\ \mathbf x_{i+1}-\mathbf o)$. Uốn dây mà không chạm $\mathbf o$ thì $\Theta$ đổi liên tục, nhưng hai đầu cố định nên nó chỉ có thể nhảy bội của $2\pi$: tức là **không đổi**. Hai dây cùng đầu cuối, cùng $\Theta$ quanh mọi vật thì cùng phía. `teb_local_planner` dùng một con số cùng ý (H-signature, tích phân đường của hàm phức).

**MPPI (Model Predictive Path Integral).** Câu hỏi: trong mọi phân phối $q$ trên chuỗi lệnh $V=(\mathbf u_0,\dots,\mathbf u_{H-1})$, phân phối nào có chi phí trung bình thấp mà không quá xa phân phối gốc $p$?

$$
\min_q\ \mathbb E_q[S(V)]+\lambda\,\mathrm{KL}(q\,\|\,p)
$$

$S(V)$ là chi phí của quỹ đạo, $\lambda>0$ là **nhiệt độ**. Lập Lagrange với $\int q=1$, đạo hàm theo $q(V)$: $S+\lambda\ln\frac qp+\lambda+\eta=0$, suy ra

$$
q^*(V)=\frac{1}{Z}\,p(V)\,e^{-S(V)/\lambda}
$$

Lệnh cần tìm là kỳ vọng $\mathbf u_t^*=\mathbb E_{q^*}[\mathbf u_t]$. Không lấy mẫu từ $q^*$ được, nên lấy $K$ mẫu quanh chuỗi lệnh hiện tại, $V^k=U+\varepsilon^k$, rồi **importance sampling**:

$$
\boxed{\mathbf u_t\leftarrow\sum_{k=1}^K w^k\,(\mathbf u_t+\varepsilon^k_t),\qquad w^k=\frac{e^{-(\tilde S^k-\tilde S_{min})/\lambda}}{\sum_je^{-(\tilde S^j-\tilde S_{min})/\lambda}}},\qquad
\tilde S^k=S(V^k)+\gamma\sum_t\mathbf u_t^\top\Sigma^{-1}\varepsilon^k_t
$$

- Trừ $\tilde S_{min}$ không đổi kết quả, chỉ tránh việc mọi $e^{-S/\lambda}$ cùng bằng 0.
- Hạng tử $\gamma$ đến từ tỉ số $p/q$ của hai Gauss lệch tâm $\mathbf u$: phạt việc đi xa phân phối gốc. Nav2 dùng `gamma` 0.015 và `temperature` 0.3.
- $\lambda\to0$: lấy mẫu tốt nhất. $\lambda\to\infty$: trung bình cộng, tức không điều khiển.
- **Nó là một bước gradient.** Với nhiễu nhỏ, $S(U+\varepsilon)\approx S_0+\mathbf g^\top\varepsilon$, $\varepsilon\sim\mathcal N(0,\Sigma)$. Nhân mật độ Gauss với $e^{-\mathbf g^\top\varepsilon/\lambda}$ rồi hoàn thành bình phương thì được Gauss tâm $-\Sigma\mathbf g/\lambda$. Vậy MPPI đi $-\frac1\lambda\Sigma\nabla S$: hướng dốc, bước dài $1/\lambda$, không cần tính đạo hàm.
- **Số mẫu hữu hiệu** của trường hợp đó, từ $\mathbb E[e^{-\mathbf g^\top\varepsilon/\lambda}]=e^{\mathbf g^\top\Sigma\mathbf g/2\lambda^2}$ (cùng công thức $n_{eff}$ ở [mục 03.9](03_estimation_localization.md#mcl)):

    $$
    \frac{n_{eff}}K=\frac{(\mathbb E\,w)^2}{\mathbb E\,w^2}=e^{-\mathbf g^\top\Sigma\mathbf g/\lambda^2}
    $$

    $\mathbf g^\top\Sigma\mathbf g$ cộng qua **mọi bước** của chân trời. Chân trời dài gấp đôi thì phần mẫu có ích bị **bình phương**. Đó là giá của việc nhìn xa.

- Chỉ cần **tính được** $S$, không cần đạo hàm. Va chạm, bậc thang, luật tùy ý đều cho vào được.
- Chuỗi lệnh dịch một bước làm điểm khởi đầu cho chu kỳ sau (warm start), nên một vòng lặp mỗi chu kỳ là đủ.

### 05.5.4. Mã giả và code

```text
function MPPI(pose, U):
    for k = 1..K (in parallel):
        V[k] <- U + noise(sigma);   X[k] <- ROLLOUT(pose, V[k] within limits)
        S[k] <- COST(X[k]) + gamma * sum(U * noise / sigma^2)
    w <- softmax(-(S - min S) / lambda)
    U <- clip(sum_k w[k] * V[k]);   send U[0];   shift U by one step
```

=== "Pure Pursuit và RPP"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:pursuit"
    ```

=== "Vòng kín"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:track"
    ```

=== "Dynamic Window"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:dwa"
    ```

=== "TEB"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:teb"
    ```

=== "MPPI"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:mppi"
    ```

=== "Lớp đồng luân"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:winding"
    ```

=== "MPPI như bước gradient"

    ```python title="docs/scripts/planning_control.py"
    --8<-- "docs/scripts/planning_control.py:softmin"
    ```

**Độ phức tạp** mỗi chu kỳ: RPP $O(n)$ theo số điểm đường. DWB $O(N_vN_\omega H)$. TEB $O(n)$ mỗi vòng lặp nếu giải thưa (code trong sách giải đặc, $O(n^3)$). MPPI $O(K\,H)$, song song hóa tốt.

| Tham số | Giá trị | Nếu tăng |
|---|---|---|
| $t_L$ (`lookahead_time`) | 1.5 s (repo A) | Êm hơn, cắt cua nhiều hơn |
| `regulated_linear_scaling_min_radius` | 0.9 m (repo A) | Giảm tốc sớm hơn ở khúc cua |
| `sim_time` (DWB) | 1.7 s | Nhìn xa hơn; cung dài hay chạm vật nên ít mẫu hợp lệ hơn |
| $\lambda$ (`temperature`) | 0.3 | Lệnh êm nhưng lưỡng lự |
| Độ lệch chuẩn nhiễu | 0.2 m/s, 0.4 rad/s | Khám phá rộng hơn, cần nhiều mẫu hơn |
| $\sigma_k$ của TEB | chỉnh tay | Hạng tử nặng thắng; chênh quá lớn làm hệ khó giải |

**Điều kiện thất bại**: RPP gặp vật trên đường thì dừng mãi, phải replan. DWB kẹt ở cực tiểu địa phương. TEB chọn nhầm bên. MPPI thiếu mẫu hữu hiệu khi mọi mẫu đều va chạm.

### 05.5.5. Ví dụ số

**Một bước Pure Pursuit và RPP.** Điểm ngắm $(0.32,\,0.24)$ m, $L=0.4$ m, $v=0.2$ m/s:

- $\kappa=2\times0.24/0.16=3.0$ 1/m, $R=0.333$ m.
- **PP**: $\omega=0.2\times3=0.60$ rad/s. Repo A chặn ở 0.4 rad/s (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:315`), nên robot thật chạy cung $R=0.2/0.4=0.50$ m: **lệch ra ngoài**.
- **RPP**: $R<0.9$ nên $v_1=0.2\times0.333/0.9=0.074$, nâng lên $v_{reg,min}=0.10$ m/s. $\omega=0.10\times3=0.30$ rad/s, trong giới hạn. Robot chạy đúng cung.

Giảm $v$ không làm mất $\kappa$, còn cắt $\omega$ thì có. Đó là toàn bộ lý do RPP tồn tại.

**Giới hạn trễ** $L>1.92\,vT_d$, mô phỏng lệch đầu 30 mm, sau quãng $40L$:

| $L/(vT_d)$ | 1.5 | 1.8 | 2.1 | 3.0 |
|---|---|---|---|---|
| Lệch còn lại | 198 mm | 98 mm | 0.2 mm | 0.0 mm |

Repo A: $L=1.5\,v$, nên chịu được trễ tới $1.5/1.92=0.78$ s.

**Pure Pursuit so với Regulated Pure Pursuit**, giới hạn của repo A, controller 10 Hz, thân xe trễ bậc một 0.1 s:

| Đường | Controller | Thời gian | Lệch lớn nhất | RMS | Đòi $\omega$ quá giới hạn |
|---|---|---|---|---|---|
| Góc vuông | PP, $L=0.40$ | 19.1 s | 139 mm | 51 mm | 20 % |
| | PP, $L=0.30$ | 19.8 s | **235 mm** | 87 mm | 25 % |
| | RPP | 21.8 s | **64 mm** | 15 mm | 10 % |
| Đường A\* | PP, $L=0.40$ | 43.8 s | 143 mm | 40 mm | 17 % |
| | PP, $L=0.30$ | 44.1 s | 143 mm | 35 mm | 22 % |
| | RPP | 55.9 s | 76 mm | 21 mm | 3 % |
| Đường Hybrid A\* | PP, $L=0.40$ | 42.8 s | 32 mm | 14 mm | 4 % |
| | PP, $L=0.30$ | 42.9 s | 18 mm | 6 mm | 7 % |
| | RPP | 51.3 s | **13 mm** | 5 mm | 0 % |
| Hybrid A\*, 0.5 m/s | PP, $L=0.40$ | không tới | lạc đường | | 98 % |
| | PP, $L=0.30$ | không tới | lạc đường | | 99 % |
| | RPP | 23.4 s | 65 mm | 36 mm | 54 % |

Đọc bảng:

- Ở 0.2 m/s RPP cũng dùng $L=0.30$. So hai dòng $L=0.30$ thì thấy phần lợi là do **giảm tốc**, không phải do lookahead ngắn. Ở góc vuông, PP với lookahead ngắn còn tệ hơn vì đánh lái muộn trong khi $\omega$ đã chạm trần.
- Đổi **đường** (A\* sang Hybrid A\*) giảm sai số nhiều hơn đổi **controller**: PP từ 143 xuống 32 mm, vì đường không còn góc gãy.
- Ở 0.5 m/s, $R=0.5$ m đòi $\omega=1$ rad/s, gấp 2.5 lần giới hạn. PP bất lực; RPP tự hạ tốc.

**`controller_server` thật với file của repo A** chạy cùng hai đường trên robot giả lập: góc vuông 22.1 s, lệch lớn nhất 52 mm, RMS 18 mm (sách: 21.8 s, 64 mm, 15 mm). Đường Hybrid: 51.5 s, 12 mm, 4 mm (sách: 51.3 s, 13 mm, 5 mm).

**Trọng số MPPI bằng tay**: 3 mẫu có $\tilde S=(2.0,\,2.3,\,3.5)$, $\lambda=0.3$, $\omega=(0.2,-0.1,-0.5)$ rad/s.

- $e^0=1$, $e^{-1}=0.3679$, $e^{-5}=0.0067$, tổng 1.3746.
- $w=(0.7275,\,0.2676,\,0.0049)$.
- $\omega^*=0.1455-0.0268-0.0025=0.116$ rad/s.
- Số mẫu hữu hiệu $1/\sum w^2=1.66$ trên 3.

**Cọc tròn bán kính 0.10 m nằm trên đường**, lệch trái 5 cm. Robot bán kính 0.18 m, 0.30 m/s, 1 rad/s:

| Controller | Kết quả | Hở nhỏ nhất | Tính mỗi bước (Python) |
|---|---|---|---|
| Pure Pursuit | Đâm thẳng | −230 mm | < 0.1 ms |
| DWA, ưu tiên bám đường | **Đứng trước cọc mãi** | 2 mm | 0.7 ms |
| DWA, ưu tiên tiến tới | Tới sau 14.8 s | 20 mm | 0.7 ms |
| MPPI | Tới sau 13.6 s | 19 mm | 9.6 ms |
| TEB, dây đầu lệch trái | 12.64 s, vòng trái 0.38 m | 44 mm | 453 ms (từ đầu) |
| TEB, dây đầu lệch phải | 12.66 s, vòng phải 0.28 m | 49 mm | 453 ms (từ đầu) |

- DWA kẹt vì mỗi mẫu là một cung **cố định**: không cung đơn nào vừa vòng ra vừa quay lại đường, nên mọi lối tránh đều bị điểm "xa đường". MPPI thử cả **chuỗi** lệnh nên thấy được lối đó.
- TEB cho hai nghiệm khác bên, giá gần bằng nhau. Cả hai đều vượt giới hạn: tốc độ đỉnh 0.35 m/s so với 0.30, vì giới hạn chỉ là hình phạt. Phải kẹp lại trước khi gửi xuống động cơ.

**Hai dây TEB có cùng lớp không?** Quanh tâm cọc, dây vòng trái quét $-3.19$ rad, dây vòng phải $+3.09$ rad. Hiệu đúng $2\pi$: khác lớp, bộ tối ưu không thể tự đổi bên.

**Số mẫu MPPI hữu hiệu trên 1000**, 4 giây đầu của cảnh trên, `model_dt` 0.1 s:

| Số bước | $\lambda=0.1$ | $\lambda=0.3$ | $\lambda=1.0$ |
|---|---|---|---|
| 14 | 33 | 204 | 677 |
| 28 | 6 | 105 | 579 |
| 56 | **1.6** | 15 | 252 |

Chân trời dài và $\lambda$ nhỏ: chỉ còn một hai mẫu quyết định, lệnh giật. Cần thêm mẫu hoặc tăng $\lambda$.

**Controller Nav2 thật trên cùng cảnh.** Bản apt chính thức 1.1.12, robot tròn 0.18 m, 0.30 m/s, LiDAR giả lập, `inflation_radius` 0.45. Đường **không** được lập lại. CPU tính theo một nhân Xeon 2.8 GHz, kể cả costmap (riêng costmap khoảng 2.5 %). RAM là phần riêng của tiến trình:

| Controller | Kết quả | CPU | RAM |
|---|---|---|---|
| RPP, tham số repo A, 20 Hz | Dừng, còn hở 175 mm | 3.7 % | 11 MB |
| DWB mặc định, 20 Hz | **Đứng sát cọc mãi** | 10.5 % | 13 MB |
| DWB, giảm trọng số bám đường 4 lần | Đứng sát cọc mãi | 11.8 % | 13 MB |
| MPPI 300 mẫu, 56 bước x 0.05 s, 20 Hz | Đứng chờ, hở 187 mm | 7.6 % | 14 MB |
| MPPI 1000 mẫu, như trên | Đứng chờ, hở 287 mm | 17.4 % | 16 MB |
| MPPI 2000 mẫu (mặc định), như trên | Đứng chờ, hở 289 mm | 27.9 % | 22 MB |
| MPPI 2000 mẫu, 56 bước x **0.1 s**, 10 Hz | **Vòng qua**, 15.3 s, hở 145 mm | 17.6 % | 21 MB |

- MPPI mặc định nhìn trước 2.8 s. Ở 0.30 m/s đó chỉ là **0.84 m**: chưa thấy phía sau cọc nên mọi cách rẽ đều trông như đi lạc. Kéo chân trời thành 1.68 m thì qua được, lại tốn ít CPU hơn.
- Quy tắc cho xe chậm: $v\cdot H\cdot\Delta t$ phải dài hơn vật cản cộng hai lần bán kính robot, ở đây khoảng 0.56 m, cộng chỗ để quay lại đường.
- Không controller nào thay được planner. Trong Nav2, behavior tree lập lại đường định kỳ, và đó mới là cách qua cọc chính.

### 05.5.6. Bẫy hay gặp

- **`velocity_smoother` cắt $v$ và $\omega$ riêng rẽ.** Repo A để `scale_velocities: False` (dòng 313): $\omega$ bị cắt mà $v$ giữ nguyên, nên độ cong thay đổi. Đặt giới hạn của controller **không lớn hơn** giới hạn của smoother, hoặc bật `scale_velocities`.
- **MPPI kẹp từng mẫu trước khi lấy trung bình.** Trung bình của mẫu đã kẹp luôn nằm dưới $v_{max}$, robot chạy chậm mà không rõ vì sao. Chỉ kẹp kết quả.
- **Dùng MPPI mặc định cho xe chậm.** Tính chân trời bằng mét trước khi chạy (bảng trên).
- **Tin gói đóng sẵn.** Bản MPPI 1.1.20 của RoboStack (dựng với xtensor 0.28) chạy đúng tần số nhưng ra lệnh **như nhau** dù đổi critic: robot không đi. Bản apt chính thức (xtensor 0.23) thì đúng. Luôn thử một đường trống trước.
- **MPPI có `model_dt` khác chu kỳ điều khiển.** Dịch chuỗi lệnh một bước sẽ lệch thời gian.
- **Nhiệt độ quá cao.** Hai lối trái và phải cùng tốt thì trung bình là đâm thẳng vào giữa. Với $\lambda=1.0$ trong cảnh trên, robot thường dao động và không tới.
- **Tăng `desired_linear_vel` mà quên lookahead và trễ.** Kiểm tra $L>1.92\,vT_d$ và $v/\omega_{max}\le$ bán kính nhỏ nhất của đường.
- **Progress checker.** Repo A đòi đi 0.5 m trong 10 s (dòng 129, 130). Ở `min_approach_linear_velocity` 0.05 m/s, mười giây chỉ đi 0.5 m: sát ngưỡng.

### 05.5.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Robot lắc ở 0.6 m/s dù 0.2 m/s chạy êm, lookahead cố định 0.4 m. Trễ tổng ước chừng bao nhiêu?</summary>

Lắc khi $L\approx1.92\,vT_d$, nên $T_d\approx0.4/(1.92\times0.6)=0.35$ s. Sửa: lookahead theo vận tốc, hoặc giảm trễ (tần số controller, chu kỳ gửi lệnh xuống vi điều khiển).
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao RPP tính ω sau khi giảm v, không giảm v rồi giữ ω cũ?</summary>

$\kappa=\omega/v$ là hình dạng cung. Giữ $\omega$ mà giảm $v$ thì cung gắt hơn, robot cắt vào trong. Tính lại $\omega=v'\kappa$ giữ đúng cung.
</details>

<details markdown="1">
<summary markdown="span">3. Cho MPPI λ = 0.3 và hai mẫu có chi phí chênh nhau 0.9. Tỉ số trọng số?</summary>

$e^{-0.9/0.3}=e^{-3}=0.050$. Mẫu kém chỉ góp 5 %. Vì thế thang của chi phí và $\lambda$ phải chỉnh cùng nhau: nhân mọi trọng số critic với 10 tương đương chia $\lambda$ cho 10.
</details>

<details markdown="1">
<summary markdown="span">4. Muốn MPPI nhìn xa gấp đôi. Tăng số bước hay tăng model_dt?</summary>

Tăng $\Delta t$. Số bước gấp đôi thì phần mẫu hữu hiệu bị bình phương và CPU gấp đôi. $\Delta t$ gấp đôi thì cả hai giữ nguyên, đổi lại quỹ đạo thô hơn: mỗi bước không được dài hơn vật cản mỏng nhất, $v\,\Delta t<$ bề dày vật.
</details>

## 05.6. Điều khiển động cơ và tay máy {#control}

### 05.6.1. Tại sao cần

Lệnh $(v,\omega)$ hay quỹ đạo khớp chỉ là mong muốn. Biến mong muốn thành chuyển động phải qua động cơ có giới hạn, thân xe có quán tính, tay máy có các khớp kéo nhau. Bốn công cụ ở đây trả lời bốn câu khác nhau:

| Công cụ | Câu hỏi | Cần biết trước |
|---|---|---|
| PID có anti-windup | Một biến, bám giá trị đặt, đầu ra bị chặn | Gần như không |
| LQR | Nhiều biến, đánh đổi sai số với công sức | Mô hình tuyến tính |
| MPC | Như LQR nhưng có **ràng buộc** | Mô hình và máy tính đủ nhanh |
| Computed torque | Khử phi tuyến và liên kết giữa các khớp | $M,C,\mathbf g$ và động cơ điều khiển được mô-men |

### 05.6.2. Hình dung

PID nhìn quá khứ và hiện tại. LQR đã tính sẵn mọi tương lai, nhưng tin rằng mình muốn gì được nấy. MPC mỗi chu kỳ lại tính tương lai gần, có kể đến giới hạn. Computed torque đeo kính vào để tay máy cong vẹo trông như hai khối trượt thẳng, rồi mới điều khiển.

```mermaid
flowchart TB
    subgraph slow["10 Hz: đường và ràng buộc"]
        direction LR
        P["path"] --> M["MPC / LQR / RPP"]
    end
    subgraph fast["50 đến 1000 Hz: động cơ và khớp"]
        direction LR
        F["PID tốc độ<br/>+ feedforward + anti-windup"] --> B["bánh xe"]
        CT["Computed torque<br/>τ = M(...) + C q̇ + g"] --> A["khớp tay máy"]
    end
    slow -->|"v, ω"| F
    slow -->|"q, q̇, q̈ mong muốn"| CT
    B -->|encoder| F
    A -->|"q, q̇"| CT
```

### 05.6.3. Giải phẫu

#### PID: chống windup bằng tính ngược (back-calculation)

Đạo hàm trên phép đo, lọc thông thấp và chống windup bằng **kẹp** (ngừng tích phân khi bão hòa) đã có đủ dẫn xuất ở mục [2.4](02_wheel_speed_pid.md#24-pid-roi-rac-va-cach-chon-he-so) và [2.5](02_wheel_speed_pid.md#windup). Ở đây thêm cách còn lại. Gọi $u$ là đầu ra chưa kẹp, $u_{sat}$ là đầu ra đã kẹp:

$$
\dot I=K_i\,e+\frac{u_{sat}-u}{T_t}
$$

$T_t$ (s) là hằng số thời gian "xả". Khi không bão hòa, số hạng thứ hai bằng 0: đúng PID thường. Khi bão hòa với sai số $e$ không đổi, $I$ dừng tại $\dot I=0$:

$$
u-u_{sat}=K_i\,e\,T_t
$$

Phần tích phân thừa **bị chặn** và tỉ lệ với $T_t$. Kẹp là trường hợp thừa bằng 0. Rời rạc thì phần thừa nhân $(1-T/T_t)$ mỗi bước, nên cần $T_t>T/2$, và $T_t\ge T$ để không dao động.

| | Kẹp | Back-calculation |
|---|---|---|
| Phần thừa khi thoát bão hòa | 0 | $K_ieT_t$ |
| Tham số thêm | Không | $T_t$ |
| Cần biết $u_{sat}$ thật | Chỉ cần giới hạn | Cần giá trị thật sau mọi khâu cắt |
| Hợp với | Một vòng, giới hạn rõ | Nhiều bộ cùng tranh một đầu ra (chuyển tay/tự động, giới hạn xếp tầng) |

#### LQR

Mô hình $\dot{\mathbf x}=A\mathbf x+B\mathbf u$. Cực tiểu $J=\int_0^\infty(\mathbf x^\top Q\mathbf x+\mathbf u^\top R\mathbf u)\,dt$ với $Q\succeq0$, $R\succ0$.

**Bước 1: thử hàm** $V=\mathbf x^\top P\mathbf x$ với $P=P^\top$. Đạo hàm theo thời gian: $\dot V=\mathbf x^\top(A^\top P+PA)\mathbf x+2\mathbf u^\top B^\top P\mathbf x$.

**Bước 2: cộng $\dot V$ vào hàm dưới dấu tích phân và hoàn thành bình phương.** Đặt $K=R^{-1}B^\top P$:

$$
\mathbf x^\top Q\mathbf x+\mathbf u^\top R\mathbf u+\dot V
=(\mathbf u+K\mathbf x)^\top R(\mathbf u+K\mathbf x)+\mathbf x^\top\big(\underbrace{A^\top P+PA-PBR^{-1}B^\top P+Q}_{=\,0}\big)\mathbf x
$$

**Bước 3: chọn $P$ để ngoặc cuối bằng 0.** Đó là phương trình đại số Riccati (ARE):

$$
\boxed{A^\top P+PA-PBR^{-1}B^\top P+Q=0},\qquad \mathbf u=-K\mathbf x
$$

Tích phân từ 0 đến $\infty$ với $V(\infty)=0$: $J=\mathbf x_0^\top P\mathbf x_0+\int(\mathbf u+K\mathbf x)^\top R(\mathbf u+K\mathbf x)\,dt$. Số hạng sau không âm và bằng 0 khi $\mathbf u=-K\mathbf x$. $\square$

**Giải tay cho bám đường.** Sai số ngang và góc như mục 05.5, điều khiển là $u=\omega-v\kappa$ ($v\kappa$ là feedforward theo độ cong đường):

$$
A=\begin{bmatrix}0&v\\0&0\end{bmatrix},\quad B=\begin{bmatrix}0\\1\end{bmatrix},\quad Q=\operatorname{diag}(q_1,q_2),\quad R=r
$$

Viết ARE theo từng phần tử:

- (1,1): $q_1-p_{12}^2/r=0\Rightarrow p_{12}=\sqrt{q_1r}$.
- (2,2): $2v\,p_{12}+q_2-p_{22}^2/r=0\Rightarrow p_{22}=\sqrt{r\,(q_2+2v\,p_{12})}$.

$$
K=\frac1r\begin{bmatrix}p_{12}&p_{22}\end{bmatrix}=\begin{bmatrix}k_1&\sqrt{\dfrac{q_2}{r}+2vk_1}\end{bmatrix},\qquad k_1=\sqrt{q_1/r}
$$

**Liên hệ với Pure Pursuit.** Đặt $q_2=0$ và $q_1/r=4v^2/L^4$: $k_1=2v/L^2$, $k_2=\sqrt{4v^2/L^2}=2v/L$. Đó **chính là** Pure Pursuit tuyến tính hóa. Pure Pursuit là LQR không quan tâm sai số góc.

**LQR chịu được trễ bao nhiêu?** Đặt $\Phi(s)=(sI-A)^{-1}$ và hàm truyền vòng hở $L(s)=K\Phi(s)B$. Cộng trừ $sP$ vào ARE:

$$
(-sI-A^\top)P+P(sI-A)+K^\top RK=Q
$$

Nhân trái $B^\top\Phi(-s)^\top$, nhân phải $\Phi(s)B$, dùng $B^\top P=RK$:

$$
\big(I+L(-s)\big)^\top R\,\big(I+L(s)\big)=R+B^\top\Phi(-s)^\top Q\,\Phi(s)B
$$

Với một đầu vào và $s=j\omega$, vế phải không nhỏ hơn $R$, nên

$$
\boxed{|1+L(j\omega)|\ge1\quad\forall\omega}
$$

Đường Nyquist **không bao giờ vào** đường tròn đơn vị quanh $-1$. Điểm trên đường tròn đơn vị quanh gốc mà cách $-1$ ít nhất 1 thì lệch ít nhất 60°. Vậy LQR có dự trữ pha $\ge60°$, và độ lợi được sai từ $\frac12$ đến vô cùng lần. ∎

Bảo đảm này **không** nói về trễ: trễ chịu được là $\varphi_m/\omega_c$, và $\omega_c$ tăng khi $r$ giảm. Nó cũng mất đi khi lấy mẫu rời rạc hoặc khi trạng thái phải ước lượng bằng bộ lọc.

**Chọn $Q$, $R$** (quy tắc Bryson): $q_i=1/x_{i,max}^2$ với $x_{i,max}$ là sai số lớn nhất chấp nhận được, $r=1/u_{max}^2$. Chỉ tỉ số giữa chúng có ý nghĩa.

**Rời rạc**: $\mathbf x_{k+1}=A_d\mathbf x_k+B_d\mathbf u_k$. Lặp $P\leftarrow Q+A_d^\top P(A_d-B_dK)$, $K=(R+B_d^\top PB_d)^{-1}B_d^\top PA_d$ đến khi đứng yên.

#### MPC tuyến tính: từ mô hình thành QP

Mỗi chu kỳ: dự đoán $N$ bước, tìm chuỗi lệnh tốt nhất **thỏa ràng buộc**, gửi lệnh đầu, bỏ phần còn lại, lặp.

**Bước 1: gộp trạng thái.** Lặp mô hình: $\mathbf x_1=A\mathbf x_0+B\mathbf u_0$, $\mathbf x_2=A^2\mathbf x_0+AB\mathbf u_0+B\mathbf u_1$, … Xếp thành cột:

$$
X=\underbrace{\begin{bmatrix}A\\A^2\\\vdots\\A^N\end{bmatrix}}_{\Phi}\mathbf x_0+\underbrace{\begin{bmatrix}B&0&\cdots\\AB&B&\cdots\\\vdots&&\ddots\\A^{N-1}B&\cdots&B\end{bmatrix}}_{\Gamma}U
$$

**Bước 2: thế vào chi phí.** $J=X^\top\bar QX+U^\top\bar RU$ với $\bar Q=\operatorname{diag}(Q,\dots,Q,P_f)$, $\bar R=\operatorname{diag}(R,\dots,R)$. Bỏ hằng số và chia 2:

$$
\boxed{\min_U\ \tfrac12U^\top HU+(F\mathbf x_0)^\top U\quad\text{s.t.}\quad \mathbf l\le GU\le\mathbf h},\qquad
H=\Gamma^\top\bar Q\Gamma+\bar R,\quad F=\Gamma^\top\bar Q\Phi
$$

$H\succ0$ nên bài toán lồi, nghiệm duy nhất. $|u|\le u_{max}$ và $|\mathbf x|\le\mathbf x_{max}$ đều thành các hàng của $G$.

**Bước 3: chi phí cuối.** Đặt $P_f=P$ (nghiệm Riccati) thì phần sau chân trời được tính đúng. Không có ràng buộc nào chạm tới thì **MPC trùng LQR với mọi $N$**. Test dùng tính chất này với $N=1,5,25$.

**Vì sao chi phí cuối làm MPC ổn định.** Gọi $\ell(\mathbf x,\mathbf u)=\mathbf x^\top Q\mathbf x+\mathbf u^\top R\mathbf u$, $V_N(\mathbf x)$ là chi phí tối ưu. Giả sử có tập cuối $\mathcal X_f$: từ trong đó, $\mathbf u=-K\mathbf x$ thỏa mọi ràng buộc và không ra khỏi tập.

1. Tại $\mathbf x_0$, nghiệm tối ưu là $(\mathbf u_0,\dots,\mathbf u_{N-1})$, kết thúc ở $\mathbf x_N\in\mathcal X_f$.
2. Chu kỳ sau, thử chuỗi **dịch một bước**: $(\mathbf u_1,\dots,\mathbf u_{N-1},-K\mathbf x_N)$. Nó hợp lệ, nên bài toán không bao giờ hết nghiệm.
3. Chi phí của nó là $V_N(\mathbf x_0)-\ell(\mathbf x_0,\mathbf u_0)+\big[\ell(\mathbf x_N,-K\mathbf x_N)+\mathbf x_{N+1}^\top P\mathbf x_{N+1}-\mathbf x_N^\top P\mathbf x_N\big]$. Riccati làm ngoặc vuông **bằng 0**.
4. Nghiệm tối ưu mới không tệ hơn chuỗi thử: $V_N(\mathbf x_1)\le V_N(\mathbf x_0)-\ell(\mathbf x_0,\mathbf u_0)$.

$V_N$ giảm mỗi chu kỳ, trừ khi đã ở đích: $V_N$ là hàm Lyapunov. ∎ Code trong sách dùng $P$ nhưng không ép $\mathbf x_N\in\mathcal X_f$, nên bảo đảm chỉ đúng khi quỹ đạo dự đoán kết thúc trong vùng không chạm giới hạn.

**Ràng buộc mềm.** Ràng buộc trạng thái có thể vô nghiệm (robot **đã** vượt giới hạn). Cho phép vượt $s_i\ge0$ và phạt: $\min J(U)+\rho\sum_is_i$, $g_i(U)\le s_i$. Khi nào phạt đủ nặng để không đổi nghiệm của bài cứng? Gọi $\lambda_i^*\ge0$ là nhân tử của $g_i$ ở bài cứng. Điều kiện KKT theo $s_i$ là $\rho=\lambda_i+\mu_i$ với $\mu_i\ge0$. Lấy $s=0$, $\lambda=\lambda^*$, $\mu=\rho-\lambda^*$: hợp lệ đúng khi

$$
\boxed{\rho\ge\max_i\lambda_i^*}
$$

Bài toán lồi nên KKT là đủ. ∎ Phạt **bậc nhất** mới có tính chất này; phạt $s^2$ thì luôn vượt một chút.

**Giải QP bằng ADMM** (cách OSQP làm): tách $\mathbf s=GU$, lặp ba phép: giải hệ tuyến tính (phân tích ma trận một lần, dùng lại), kẹp $\mathbf s$ vào $[\mathbf l,\mathbf h]$, cập nhật nhân tử.

**MPC phi tuyến.** Mô hình thật $\dot e_y=v\sin e_\theta$. Tuyến tính hóa quanh chuỗi lệnh đang có, giải QP cho **số gia**, cộng vào, lặp vài lần (SQP, Gauss–Newton). Giữ chuỗi lệnh cũ làm điểm đầu cho chu kỳ sau.

#### Điều khiển theo mô-men tính sẵn (CTC)

Động lực học tay máy ([mục 02.7](02_kinematics_dynamics.md#dynamics)): $M(\mathbf q)\ddot{\mathbf q}+C(\mathbf q,\dot{\mathbf q})\dot{\mathbf q}+\mathbf g(\mathbf q)=\boldsymbol\tau$. Đặt $\mathbf e=\mathbf q_d-\mathbf q$ và chọn

$$
\boxed{\boldsymbol\tau=M(\mathbf q)\big(\ddot{\mathbf q}_d+K_d\dot{\mathbf e}+K_p\mathbf e\big)+C\dot{\mathbf q}+\mathbf g}
$$

Thế vào, $C\dot{\mathbf q}$ và $\mathbf g$ triệt tiêu: $M(\ddot{\mathbf e}+K_d\dot{\mathbf e}+K_p\mathbf e)=0$. Vì $M\succ0$ khả nghịch:

$$
\ddot{\mathbf e}+K_d\dot{\mathbf e}+K_p\mathbf e=\mathbf 0
$$

Các khớp tách rời và tuyến tính. $K_p=\omega_n^2$, $K_d=2\omega_n$ cho tắt dần tới hạn ở mọi tư thế.

**Không có $M$, $C$ thì sao: PD cộng bù trọng lực.** $\boldsymbol\tau=K_p\mathbf e-K_d\dot{\mathbf q}+\mathbf g(\mathbf q)$, đích $\mathbf q_d$ cố định. Lấy năng lượng của tay cộng năng lượng "lò xo ảo":

$$
V=\tfrac12\dot{\mathbf q}^\top M(\mathbf q)\dot{\mathbf q}+\tfrac12\mathbf e^\top K_p\mathbf e
$$

Đạo hàm, thay $M\ddot{\mathbf q}=K_p\mathbf e-K_d\dot{\mathbf q}-C\dot{\mathbf q}$ và $\dot{\mathbf e}=-\dot{\mathbf q}$:

$$
\dot V=-\dot{\mathbf q}^\top K_d\dot{\mathbf q}+\tfrac12\underbrace{\dot{\mathbf q}^\top(\dot M-2C)\dot{\mathbf q}}_{=\,0}=-\dot{\mathbf q}^\top K_d\dot{\mathbf q}\le0
$$

Số hạng giữa bằng 0 vì $\dot M-2C$ phản đối xứng ([mục 02.7](02_kinematics_dynamics.md#dynamics)). $V$ ngừng giảm chỉ khi $\dot{\mathbf q}\equiv0$, lúc đó $\ddot{\mathbf q}=0$ kéo theo $K_p\mathbf e=0$: robot chỉ có thể dừng **ở đích** (nguyên lý LaSalle). ∎ Đúng với mọi $K_p,K_d\succ0$, không cần biết khối lượng. Nhưng chỉ cho điểm đứng yên; bám quỹ đạo nhanh vẫn cần CTC. Bỏ $\mathbf g$ thì dừng lệch $\mathbf e=K_p^{-1}\mathbf g(\mathbf q)$.

**Khi mô hình sai** ($\hat M,\hat C,\hat{\mathbf g}$): vế phải thành $\hat M^{-1}\big(\tilde M\ddot{\mathbf q}+\tilde C\dot{\mathbf q}+\tilde{\mathbf g}\big)$ với $\tilde{(\cdot)}$ là sai lệch. Gọi vế phải là nhiễu $\mathbf d$ (rad/s²). Mỗi khớp là khâu bậc hai tắt dần tới hạn, đáp ứng xung $te^{-\omega_nt}\ge0$, nên

$$
|e_i(t)|\le\int_0^\infty te^{-\omega_nt}dt\ \max|d_i|=\frac{\max|d_i|}{\omega_n^2}
$$

Sai số tĩnh là trường hợp riêng: $K_p^{-1}\hat M^{-1}\tilde{\mathbf g}$. Tăng $\omega_n$ thì giảm, cho đến khi gặp trễ và độ đàn hồi của hộp số.

### 05.6.4. Mã giả và code

```text
function MPC_STEP(x0):                       function CTC_STEP(q, qd, ref):
    q <- F x0;  bounds <- limits - free          a <- qdd_ref + Kd*(qd_ref - qd) + Kp*(q_ref - q)
    U <- SOLVE_QP(H, q, G, bounds)               return M(q)*a + C(q,qd)*qd + g(q)
    return U[0]
```

=== "Back-calculation"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:backcalc"
    ```

=== "LQR"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:lqr"
    ```

=== "Dự trữ ổn định"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:margins"
    ```

=== "MPC tuyến tính"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:mpc"
    ```

=== "Ràng buộc mềm"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:softmpc"
    ```

=== "MPC phi tuyến"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:nmpc"
    ```

=== "Computed torque"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:ctc"
    ```

=== "PD + trọng lực, cận sai số"

    ```python title="docs/scripts/trajectory_optimal_control.py"
    --8<-- "docs/scripts/trajectory_optimal_control.py:regulate"
    ```

**Độ phức tạp** mỗi chu kỳ: PID $O(1)$. LQR $O(nm)$, Riccati giải offline. MPC gộp $O((Nm)^2)$ mỗi vòng ADMM. CTC $O(n)$ với RNEA.

| Tham số | Cách chọn | Nếu tăng |
|---|---|---|
| $T_t$ | Giữa $T$ và hằng số thời gian tích phân $K_p/K_i$ | Xả chậm, vọt lố nhiều hơn |
| $q_i/r$ | Bryson | Gắt hơn, chạm giới hạn sớm hơn |
| $N$ | Đủ để quỹ đạo dự đoán thoát khỏi mọi giới hạn; $P_f=P$ lo phần còn lại | QP lớn hơn; lợi ích giảm dần |
| $\omega_n$ (CTC) | Dưới 1/10 tần số lấy mẫu góc và dưới 1/2 tần số cộng hưởng | Bám chặt hơn, dễ rung |

**Điều kiện thất bại**: LQR khi $(A,B)$ không stabilizable, ở đây là $v=0$ (đứng yên thì không sửa được lệch ngang). MPC khi ràng buộc trạng thái không thể thỏa (infeasible): biến ràng buộc trạng thái thành mềm. CTC khi động cơ bão hòa hoặc không nhận lệnh mô-men.

### 05.6.5. Ví dụ số

**Bánh kẹt 0.8 s rồi thả**, motor của [chương 2](02_wheel_speed_pid.md), đích 3.64 rad/s (0.2 m/s):

| Cách | Tốc độ vọt | Đi thừa | Xác lập sau khi thả |
|---|---|---|---|
| Không anti-windup | 9.95 rad/s | 164 mm | 0.72 s |
| Kẹp | **6.14** | **28 mm** | **0.28 s** |
| Back-calculation, $T_t=0.02$ s | 6.57 | 31 mm | 0.30 s |
| Back-calculation, $T_t=0.10$ s | 7.51 | 43 mm | 0.34 s |
| Back-calculation, $T_t=0.50$ s | 9.46 | 89 mm | 0.48 s |

Với một vòng PID có giới hạn rõ như repo A, kẹp (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_pid.cpp:52-57`) tốt hơn và không có tham số để chỉnh sai.

**LQR bằng tay**, $v=0.2$ m/s, chấp nhận lệch 5 cm, 0.2 rad, lệnh 0.4 rad/s:

- $q_1=1/0.05^2=400$, $q_2=1/0.2^2=25$, $r=1/0.4^2=6.25$.
- $k_1=\sqrt{400/6.25}=8.0$. $k_2=\sqrt{25/6.25+2\times0.2\times8}=\sqrt{7.2}=2.683$.
- Vòng kín $s^2+k_2s+vk_1=0$: $\omega_n=\sqrt{1.6}=1.265$ rad/s, $\zeta=2.683/(2\times1.265)=1.06$.
- Rời rạc ở 10 Hz: $K=(6.997,\ 2.420)$, nhỏ hơn 10–13 % vì lệnh giữ nguyên suốt 0.1 s.
- Pure Pursuit $L=0.3$: $K=(4.44,\ 1.33)$, mềm hơn.

**LQR nhanh hơn thì chịu trễ kém hơn**, $v=0.2$ m/s:

| | $K$ | $\omega_c$ | Dự trữ pha | Trễ chịu được |
|---|---|---|---|---|
| Pure Pursuit, $L=0.3$ | (4.4, 1.3) | 1.46 rad/s | 65.5° | **781 ms** |
| LQR, $r=6.25$ | (8.0, 2.7) | 2.75 | 77.7° | 494 ms |
| LQR, $r=0.625$ | (25.3, 7.1) | 7.12 | 84.3° | 207 ms |
| LQR, $r=0.0625$ | (80, 20.8) | 20.8 | 87.9° | **74 ms** |

Dự trữ pha **tăng** mà trễ chịu được **giảm** 7 lần. Nhìn mỗi con số độ là bị lừa. Qua Wi-Fi, trễ 100 ms là bình thường: dòng cuối sẽ dao động.

**Ràng buộc quan trọng khi nào.** $v=0.5$ m/s, $|\omega|\le0.4$ rad/s, 10 Hz, $N=25$. MPC tuyến tính có thêm $|e_\theta|\le0.6$ rad:

| Lệch đầu | Bộ điều khiển | Vào 20 mm sau | Vọt lố | Góc lớn nhất | $\omega$ chạm trần |
|---|---|---|---|---|---|
| 0.3 m | LQR + kẹp | 2.4 s | 1 mm | 0.41 rad | 4 % |
| | MPC tuyến tính | 2.4 s | 1 mm | 0.41 rad | 4 % |
| | MPC phi tuyến | 2.4 s | 1 mm | 0.41 rad | 4 % |
| 1.0 m | LQR + kẹp | **6.8 s** | **152 mm** | 0.98 rad | 26 % |
| | MPC tuyến tính | 4.8 s | 1 mm | 0.60 rad | 11 % |
| | MPC phi tuyến | **4.2 s** | 9 mm | 0.91 rad | 20 % |

Lệch nhỏ: ba cách như một, dùng LQR cho rẻ. Lệch lớn: LQR tưởng mình bẻ lái được bao nhiêu tùy ý nên quay về quá muộn. MPC tuyến tính an toàn nhờ giữ góc trong vùng $\sin e_\theta\approx e_\theta$. MPC phi tuyến dùng được góc lớn hơn nên nhanh hơn. Bài QP có 25 ẩn, số điều kiện của $H$ là 163.

**Chi phí cuối thay cho chân trời dài**, cùng mô hình, không ràng buộc. Trị riêng lớn nhất của vòng kín (nhỏ hơn 1 là ổn định, càng nhỏ càng nhanh):

| $N$ | $P_f=0$ | $P_f=Q$ | $P_f=P$ |
|---|---|---|---|
| 1 | **1.000** | 0.980 | 0.841 |
| 3 | 0.961 | 0.943 | 0.841 |
| 10 | 0.864 | 0.858 | 0.841 |
| 25 | 0.841 | 0.841 | 0.841 |

$N=1$ không có chi phí cuối thì robot không bao giờ quay về đường. Có $P$ thì $N=1$ đã bằng $N=25$: trên vi điều khiển nên tính $P$ sẵn và giữ $N$ nhỏ.

**Ràng buộc mềm.** Xuất phát lệch 1.5 m, $-0.5$ rad: nhân tử lớn nhất của $|e_\theta|\le0.6$ là 567.

- $\rho=500$: vượt giới hạn 0.060 rad. $\rho=600$: vượt 0, trùng nghiệm cứng.
- Xuất phát ở $e_\theta=0.9$ rad: mỗi bước chỉ quay được $0.4\times0.1=0.04$ rad nên bài cứng **vô nghiệm**. Bộ giải chạy hết 4000 vòng rồi trả về $u_0=-0.485$ rad/s, **ngoài cả giới hạn** 0.4. Bài mềm trả $-0.400$ và vượt 0.26 rad ở bước đầu, đúng bằng $0.9-0.04-0.6$. Luôn đọc trạng thái của bộ giải trước khi gửi lệnh.

**Computed torque trên tay 2R** của chương 02, bám sin 1 Hz biên độ 34° và 46°, cập nhật mô-men 500 Hz, $\omega_n=20$ rad/s:

| Bộ điều khiển | RMS khớp 1 | RMS khớp 2 |
|---|---|---|
| PD độc lập từng khớp | 11.3° | 8.4° |
| PD + bù trọng lực | 6.2° | 6.9° |
| Computed torque | **0.05°** | **0.05°** |
| Computed torque, link 2 nặng hơn mô hình 30 % | 2.8° | 1.9° |

**Cận sai số so với mô phỏng**, link 2 nặng hơn 30 %. Dọc quỹ đạo mong muốn, $\max|d|=(29.8,\ 19.6)$ rad/s²:

| $\omega_n$ (rad/s) | Cận $\max\lvert d\rvert/\omega_n^2$ | Đỉnh đo được |
|---|---|---|
| 10 | 17.1°, 11.2° | 17.0°, 12.6° |
| 20 | 4.27°, 2.81° | 4.22°, 2.73° |
| 40 | 1.07°, 0.70° | 1.06°, 0.71° |

$\mathbf d$ tính tại quỹ đạo mong muốn nên cận chỉ đúng bậc nhất; ở $\omega_n=10$ robot lệch xa và khớp 2 vượt cận. Tăng $\omega_n$ gấp đôi, sai số giảm 4 lần.

**PD + trọng lực** đưa tay tới $(60°,30°)$: sai số cuối 0, $V$ giảm từ 1.153 J về 0 và không tăng ở bước nào. Bỏ bù trọng lực: dừng lệch $(4.85°,1.21°)$, đúng bằng $K_p^{-1}\mathbf g$.

**Một bước bằng tay**: $\mathbf q=(30°,45°)$, $\dot{\mathbf q}=(1.0,-0.5)$; mong muốn $(32°,44°)$, $(1.2,-0.4)$, $\ddot{\mathbf q}_d=(2,1)$; $K_p=400$, $K_d=40$.

- Gia tốc lệnh: khớp 1: $2+40\times0.2+400\times0.0349=23.96$; khớp 2: $1+40\times0.1+400\times(-0.0175)=-1.98$ rad/s².
- $M=\begin{bmatrix}7.384&3.175\\3.175&1.877\end{bmatrix}\times10^{-3}$ kg·m². $M\mathbf a=(0.1706,\ 0.0724)$ N·m.
- $C\dot{\mathbf q}=(0.0010,\ 0.0013)$, $\mathbf g=(0.2606,\ 0.0388)$ N·m.
- $\boldsymbol\tau=(0.432,\ 0.113)$ N·m. Trọng lực chiếm 60 % ở khớp 1.

**Áp dụng cho ba repo**: repo A chỉ cần PID với feedforward và kẹp. Tay của repo C dùng servo RC nhận **lệnh vị trí** qua xung PWM (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:208-222,236-240`): không có cổng mô-men nên **không dùng được** computed torque; việc làm được là gửi quỹ đạo mượt (mục 05.4).

### 05.6.6. Bẫy hay gặp

- **Back-calculation dùng $u_{sat}$ của khâu mình trong khi khâu sau còn cắt nữa.** Tích phân vẫn windup. Phải lấy giá trị thật sự tới động cơ.
- **$T_t<T$ khi rời rạc.** Hệ số $1-T/T_t$ âm, tích phân nảy qua lại.
- **LQR tính ở một $v$ rồi dùng cho mọi $v$.** $k_2$ phụ thuộc $v$. Tính lại theo $v$ (công thức tay ở trên chỉ tốn hai căn bậc hai).
- **MPC không có chi phí cuối và $N$ ngắn.** Nó thấy đi chậm là rẻ, trì hoãn mãi. Đặt $P_f=P$.
- **Ràng buộc trạng thái cứng.** Một nhiễu nhỏ đẩy trạng thái ra ngoài là QP vô nghiệm, robot mất lệnh. Dùng biến mềm (slack).
- **CTC thiếu $\ddot{\mathbf q}_d$.** Quên feedforward gia tốc thì sai số bám tỉ lệ gia tốc, tưởng nhầm là mô hình sai.
- **Khoe dự trữ pha của LQR.** 60° là bảo đảm trên giấy, với trạng thái đo trực tiếp và không trễ. Tính trễ chịu được bằng ms.

### 05.6.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Ki = 0.5, sai số 4 rad/s khi bánh kẹt, Tt = 0.1 s. Tích phân thừa bao nhiêu?</summary>

$K_i\,e\,T_t=0.5\times4\times0.1=0.2$, tức 20 % duty phải xả sau khi thả.
</details>

<details markdown="1">
<summary markdown="span">2. Nhân cả Q và R với 100 thì K đổi thế nào?</summary>

Không đổi. $P$ cũng nhân 100 và $K=R^{-1}B^\top P$ triệt tiêu. Chỉ tỉ số $Q/R$ quan trọng.
</details>

<details markdown="1">
<summary markdown="span">3. MPC tuyến tính ở bảng trên có hàm chi phí thực tế cao hơn LQR kẹp một chút. Vậy sao vẫn chọn nó?</summary>

Vì nó bị buộc giữ $|e_\theta|\le0.6$, một ràng buộc LQR không có, đổi lại không vọt lố 152 mm. Trong hành lang, vọt lố là va tường; giá trị của $J$ thì không ai nhìn thấy.
</details>

<details markdown="1">
<summary markdown="span">4. Tay cầm thêm vật 100 g mà mô hình không biết. CTC sai kiểu gì, sửa thế nào?</summary>

Võng xuống một lượng gần $K_p^{-1}\hat M^{-1}\tilde{\mathbf g}$, thay đổi theo tư thế. Sửa: cập nhật khối lượng vào mô hình khi kẹp vật, hoặc thêm khâu tích phân có anti-windup.
</details>

## 05.7. Chọn bộ tìm đường và bộ bám đường {#choose}

### 05.7.1. Tại sao cần

Không có thuật toán tốt nhất, chỉ có thuật toán hợp với **thân robot**, **môi trường** và **máy tính** đang có. Chọn sai thì chỉnh tham số bao lâu cũng không cứu được.

### 05.7.2. Hình dung

```mermaid
flowchart TB
    Q1{"Bao nhiêu bậc tự do?"}
    Q1 -->|"tay máy, ≥ 5"| OM["RRT-Connect + rút gọn<br/>+ TOTG hoặc Ruckig"]
    Q1 -->|"xe trên mặt phẳng"| Q2{"Quay tại chỗ được?"}
    Q2 -->|"có, thân ngắn"| NF["NavFn hoặc Theta*"]
    Q2 -->|"không, hoặc thân dài"| SM["Smac Hybrid-A*<br/>hoặc Lattice"]
    NF --> Q3{"Vật động nhiều?"}
    SM --> Q3
    Q3 -->|ít| RP["RPP + replan"]
    Q3 -->|nhiều| MP["MPPI hoặc DWB"]
```

### 05.7.3. Giải phẫu

**Planner:**

| Planner | Lái được ngay | Thử đúng footprint | Tối ưu | Hợp với | Tránh khi |
|---|---|---|---|---|---|
| NavFn (Dijkstra) | Không | Không, coi là điểm | Theo lưới | Robot vi sai nhỏ, tròn | Robot dài, khe hẹp |
| Theta\* | Không | Không | Gần | Không gian rộng, đường thẳng dài | Cần góc đích |
| Smac Hybrid-A\* | Có, cung $R$ | Có | Gần | Ackermann, robot dài | Máy yếu, bản đồ rất lớn |
| Smac Lattice | Có, bộ mẫu riêng | Có | Theo bộ mẫu | Omni, mô hình lạ | Chưa sinh bộ mẫu |
| D\* Lite | Không | Không | Theo lưới | Bản đồ đổi liên tục, máy yếu `[Đề xuất mới - chưa có trong repo gốc]` | Dùng Nav2 có sẵn: không có plugin này trong kho Nav2 |
| WHCA\* | Theo ô | Theo ô | Gần, trong cửa sổ | Đội AGV trên lưới (repo B) | Robot chạy tự do |
| RRT-Connect | Không áp dụng | Có, 3D | Không | Tay máy | Cần đường ổn định, lặp lại được |
| RRT\*, BIT\* | Không áp dụng | Có, 3D | Tiệm cận | Tay máy có thời gian nghĩ | Cần trả lời dưới 0.1 s |

**Controller:**

| Controller | Né vật | Tải tính toán | Số tham số | Hợp với | Yếu ở |
|---|---|---|---|---|---|
| Pure Pursuit | Không | Rất thấp | 1 | Tốc độ thấp, đường mềm | Góc gắt, giới hạn $\omega$ |
| RPP | Dừng | Rất thấp | Vài | Kho, đường biết trước | Vật động: dừng và chờ replan |
| DWB | Có, một cung | Thấp | Nhiều critic | Robot vi sai, omni cổ điển | Kẹt cục bộ |
| TEB | Có, chọn bên | Vừa | Nhiều trọng số | Ackermann, chỗ hẹp | Không có trong danh sách gói Humble của rosdistro; chỉ có nhánh mã `humble-devel` |
| MPPI | Có, cả chuỗi | Cao | Critic + $\lambda$, nhiễu | Vật động, mô hình phi tuyến | CPU yếu; xe chậm với tham số mặc định |
| LQR | Không | Rất thấp | $Q,R$ | Bám chính xác, lệch nhỏ | Không biết ràng buộc |
| MPC | Có, nếu mô hình hóa được | Vừa đến cao | $Q,R,N$ | Có giới hạn cứng, tốc độ cao | Công sức triển khai |

**Planner theo thời gian và RAM.** Đo `planner_server` 1.1.20 trên Xeon 2.8 GHz, một nhân. RAM là phần riêng tăng thêm so với lúc mới nạp bản đồ:

| Planner | 6 m x 4 m (9600 ô) | 50 m x 50 m (1 triệu ô, đường 88 m) | RAM thêm | Lập lại 1 Hz trên Raspberry Pi? |
|---|---|---|---|---|
| NavFn | 0.5 ms | 25 ms | 15 MB | Được |
| Theta\* | 2.0 ms | **375 ms** | 41 MB | Chỉ bản đồ nhỏ |
| Smac Hybrid-A\* | 3.8 ms | 54 ms | 8 MB | Được, đo lại nơi nhiều ngõ cụt |
| Smac Lattice | 2.2 ms | 65 ms | 8 MB | Được, đo lại nơi nhiều ngõ cụt |

Riêng `planner_server` với bản đồ 1 triệu ô chiếm 45 đến 67 MB trước khi tìm đường. Cột cuối là suy luận với giả định Pi chậm hơn 3 đến 5 lần, **chưa đo trên Pi**.

**Controller theo CPU, tần số và RAM:**

| Controller | Phép tính mỗi chu kỳ | RAM | Tần số | Chạy ở đâu |
|---|---|---|---|---|
| PID bánh xe | Khoảng 10 phép | Vài chục byte | 50-1000 Hz | ESP32, [chương 2](02_wheel_speed_pid.md) |
| LQR 2 trạng thái | 2 nhân, 1 cộng | 8 byte | 50-500 Hz | ESP32 |
| Pure Pursuit, RPP | $O(n)$ điểm đường | 11 MB (cả node Nav2) | 10-20 Hz | Raspberry Pi: 1.2 % một nhân Xeon |
| DWB, 20 x 20 mẫu | 400 cung | 13 MB | 20 Hz | Raspberry Pi: 8 % một nhân Xeon |
| MPPI, 2000 x 56 | 112 000 bước mô hình | 21 MB | 10-20 Hz | PC, Jetson: 15 % đến 25 % một nhân Xeon |
| MPPI, 300 x 56 | 16 800 bước mô hình | 14 MB | 20 Hz | Raspberry Pi: 5 % một nhân Xeon |
| MPC tuyến tính, $N=25$ | Khoảng 6000 phép mỗi vòng ADMM, 200 vòng | 13 kB (`float32`) | 10 Hz | ESP32: vừa trên giấy, chưa thử |
| MPC, $N=1$ với $P_f=P$ | Như LQR rồi kẹp | 8 byte | 100 Hz | ESP32 |
| CTC 6 khớp (RNEA) | Vài trăm phép | Vài kB | 500-1000 Hz | PC realtime, MCU có FPU; cần động cơ nhận mô-men |
| TOTG, Ruckig | Một lần mỗi đường, hoặc mỗi chu kỳ | Nhỏ | đến 1000 Hz | PC |

CPU trong bảng đã trừ phần costmap (khoảng 2.5 %). Dòng MPC và CTC đếm phép tính trên giấy.

**Theo môi trường thực tế:**

| Môi trường | Planner | Controller | Costmap |
|---|---|---|---|
| Phòng nhỏ, robot tròn, ít người | NavFn | RPP | Inflation 0.45 m trở lên |
| Cửa hẹp, robot dài | Smac Hybrid-A\* | RPP | Footprint đa giác, không dùng bán kính |
| Hành lang đông người | NavFn hoặc Theta\*, lập lại 1 Hz | MPPI, chân trời tính bằng mét | Voxel hoặc lớp có tuổi |
| Kho, nhiều AGV | WHCA\* theo lưới | RPP hoặc luật góc | Bản đồ tĩnh, vùng cấm |
| Xe Ackermann, sân bãi | Smac Hybrid-A\* Reeds-Shepp | MPPI mô hình Ackermann, hoặc RPP | Lớp có tuổi |
| Wi-Fi yếu, trễ trên 100 ms | Như trên | Pure Pursuit, RPP lookahead dài; tránh LQR gắt | Chạy costmap trên robot |
| Tay máy, bàn bừa bộn | RRT-Connect | TOTG rồi Ruckig | Cảnh 3D trong MoveIt 2 |
| Tay máy chạm vật, lực | RRT-Connect | CTC hoặc PD + trọng lực | Như trên |

### 05.7.4. Quy trình chọn

1. Vẽ footprint, tính $r_{in}$, $r_{out}$. Tỉ số $r_{out}/r_{in}>2$ và có khe hẹp hơn $2r_{out}$: cần planner thử footprint.
2. Đo $\omega_{max}$ và $v$ mong muốn, suy $R=v/\omega_{max}$. Đường gãy góc và $R$ lớn: đổi planner trước khi chỉnh controller.
3. Đo trễ tổng $T_d$. Kiểm tra $L>1.92\,vT_d$.
4. Chạy RPP trước. Chỉ chuyển sang MPPI khi đã chứng minh RPP dừng quá nhiều vì vật động.
5. Đo lại bằng cùng một rosbag hoặc cùng một cảnh mô phỏng.

### 05.7.5. Ví dụ số

**Repo A**: $r_{out}/r_{in}=0.286/0.075=3.8$, robot vi sai chậm (0.2 m/s), Wi-Fi.

- Giữ RPP. $R=0.2/0.4=0.5$ m, trễ cho phép 0.78 s, thừa.
- Sửa ngay: `inflation_radius` từ 0.13 lên 0.45 m, `cost_scaling_factor` từ 10 xuống 4. Không đổi một dòng code nào `[Đề xuất mới - chưa có trong repo gốc]`.
- Nếu phải qua cửa hẹp: `SmacPlannerHybrid`, `minimum_turning_radius: 0.5`. Trong thử nghiệm với controller thật, sai số bám giảm từ 52 xuống 12 mm so với đường có góc vuông `[Đề xuất mới - chưa có trong repo gốc]`.

**Repo B**: lưới ô 0.8 m, nhiều AGV, đường một chiều. WHCA\* là đúng loại; vấn đề là **ai đi trước**, không phải đường nào ngắn. Bám đường bằng luật góc $\arctan(1.5\,e_y)$ (`_references/sorting-robot-sim/controller/agv.py:124`) đủ dùng vì chỉ đi thẳng và quay tại chỗ.

**Repo C**: 5 khớp, servo vị trí, RRT-Connect là hợp lý. Ưu tiên `longest_valid_segment_fraction` 0.002 và Ruckig trước khi nghĩ đến planner tối ưu.

**MPPI trên xe 0.2 m/s của repo A có hợp không?** Cọc 0.2 m, robot dài 0.31 m: cần chân trời ít nhất $0.2+2\times0.286+0.5\approx1.3$ m, tức 6.4 s. Với 56 bước thì $\Delta t=0.11$ s: chạy controller ở 9 Hz. Được, nhưng RPP cộng lập lại đường rẻ hơn 10 lần và dễ chỉnh hơn.

### 05.7.6. Bẫy hay gặp

- **Đổi controller để chữa bệnh của costmap.** "Robot đứng im trước cửa" gần như luôn là inflation hoặc footprint.
- **Bật MPPI trên máy yếu.** Trễ tính toán cũng là trễ $T_d$. Đo tần số thật của `/cmd_vel`.
- **Chọn theo bảng rồi không đo.** Bảng trên dựa vào cảnh mô phỏng nhỏ và mã nguồn, không thay được một buổi thử trên sàn thật.

### 05.7.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Xe nâng Ackermann, R = 1.8 m, kho có người qua lại. Chọn gì?</summary>

Smac Hybrid-A\* với Reeds–Shepp (được lùi), $R=1.8$ m, footprint thật. Controller MPPI với mô hình Ackermann. RPP dùng được ở khu vắng người.
</details>

<details markdown="1">
<summary markdown="span">2. Robot hút bụi tròn, bán kính 0.17 m, CPU yếu. Chọn gì?</summary>

NavFn: robot tròn nên $r_{in}=r_{out}$, coi là điểm là **chính xác**. RPP hoặc DWB. Không có lý do dùng Hybrid A\*.
</details>

<details markdown="1">
<summary markdown="span">3. ESP32 bám đường ở 100 Hz, có giới hạn tốc độ quay. LQR, hay MPC?</summary>

LQR rồi kẹp, hoặc tương đương MPC $N=1$ với $P_f=P$. Lệch nhỏ thì ba cách như nhau (bảng 05.6.5). Lệch lớn thì để planner lập lại đường từ chỗ robot đang đứng, thay vì bắt bộ điều khiển sửa 1 m.
</details>

## Nguồn

**Code và cấu hình đã đọc hoặc chạy**

- Repo A: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:115-164,166-200,202-237,252-261,309-322`.
- Repo B: `_references/sorting-robot-sim/sim/traffic.py:112-213`, `_references/sorting-robot-sim/controller/agv.py:102-128`.
- Repo C: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/ompl_planning.yaml:1-17`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/joint_limits.yaml:1-9`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:132-151`.
- [Navigation2](https://github.com/ros-navigation/navigation2) nhánh `humble` và gói 1.1.20: đọc và chạy planner, controller. [MoveIt 2](https://github.com/moveit/moveit2) nhánh `humble`: đọc `model_based_planning_context.cpp`, `state_validity_checker.cpp`, `time_optimal_trajectory_generation.cpp`, `ruckig_traj_smoothing.cpp`.
- [spatio_temporal_voxel_layer](https://github.com/SteveMacenski/spatio_temporal_voxel_layer) nhánh `humble`, commit `357ce43`: đọc `spatio_temporal_voxel_grid.cpp`. [teb_local_planner](https://github.com/rst-tu-dortmund/teb_local_planner) nhánh `humble-devel`, commit `630a22e`: đọc các file `g2o_types/edge_*.h`, `penalties.h`. Danh sách gói Humble: [rosdistro](https://github.com/ros/rosdistro).
- Bản apt Nav2 1.1.12 lấy từ image Docker `husarion/navigation2:humble`, chạy không nối mạng.
- Thư viện đối chiếu: [OMPL](https://ompl.kavrakilab.org/), [Ruckig](https://github.com/pantor/ruckig), [TOPP-RA](https://github.com/hungpham2511/toppra), [OSQP](https://osqp.org/), SciPy.

**Bài báo và tài liệu, chỉ tra qua trích đoạn, chưa đọc toàn văn.** Công thức trong chương được dẫn xuất lại và kiểm tra bằng test:

- S. Koenig, M. Likhachev, [D\* Lite](https://aaai.org/papers/00476-aaai02-072-d-lite/), AAAI 2002. A. Nash, K. Daniel, S. Koenig, A. Felner, *Theta\**, AAAI 2007.
- D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, [Practical Search Techniques in Path Planning for Autonomous Driving](https://ai.stanford.edu/~ddolgov/dolgov08gppSTAIR.html), 2008.
- M. Pivtoraiko, R. Knepper, A. Kelly, [Differentially constrained mobile robot motion planning in state lattices](https://www.cs.cmu.edu/~alonzo/pubs/papers/JFR_09Final.pdf), JFR 2009.
- S. Karaman, E. Frazzoli, [Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/pdf/1105.1186.pdf), 2011. K. Solovey và cộng sự, [Revisiting the Asymptotic Optimality of RRT\*](https://arxiv.org/abs/1909.09688), 2019.
- J. Gammell, S. Srinivasa, T. Barfoot, [Informed RRT\*](https://arxiv.org/pdf/1404.2334), 2014 và [BIT\*](https://arxiv.org/pdf/1405.5848), 2015.
- C. Richter, A. Bry, N. Roy, [Polynomial Trajectory Planning for Aggressive Quadrotor Flight](https://groups.csail.mit.edu/rrg/papers/Richter_ISRR13.pdf), ISRR 2013.
- T. Kunz, M. Stilman, [Time-Optimal Trajectory Generation for Path Following](https://roboticsproceedings.org/rss08/p27.html), RSS 2012. L. Berscheid, T. Kröger, [Jerk-limited Real-time Trajectory Generation](https://arxiv.org/abs/2105.04830), RSS 2021.
- S. Macenski và cộng sự, [Regulated Pure Pursuit](https://arxiv.org/pdf/2305.20026), 2023. C. Rösmann và cộng sự, [Efficient Trajectory Optimization using a Sparse Model](https://rst.etit.tu-dortmund.de/storages/rst-etit/r/Global/Paper/Roesmann/2013_Roesmann_ECMR.PDF), ECMR 2013. G. Williams và cộng sự, [Information Theoretic MPC](https://arxiv.org/pdf/1707.02342), 2017.
- [Spatio-Temporal Voxel Layer](https://index.ros.org/p/spatio_temporal_voxel_layer/), [teb_local_planner](https://index.ros.org/p/teb_local_planner), [MoveIt 2: time parameterization](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html).

**Khóa học chạy nền**: [ROS2 Nav2 with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/), Edouard Renard. Mới xem trang giới thiệu.
