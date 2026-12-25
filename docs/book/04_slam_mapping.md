# 04. SLAM và lập bản đồ

!!! abstract "Bước 11/22 · Tầng 3: Thuật toán tổng quát"
    - **Cần có trước**: khớp vòng quét ([mục 03.8](03_estimation_localization.md#scan-matching)), AMCL ([Bước 8](04_amcl.md)).
    - **Học xong làm được**: dựng bản đồ, hiểu vì sao một vòng đóng sai phá cả bản đồ, chỉnh SLAM Toolbox.
    - **Nối sang bước sau**: đã có bản đồ và vị trí. Bước 12 quyết định đi đường nào.

[AMCL](04_amcl.md) cần một bản đồ có sẵn. Chương này trả lời câu trước đó: bản đồ ấy từ đâu ra, khi chính vị trí của robot cũng chưa biết. SLAM (Simultaneous Localization and Mapping) ước lượng cả hai cùng lúc.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi con số lấy từ [`slam_occupancy_posegraph.py`](../scripts/slam_occupancy_posegraph.py), với 27 test trong [`test_slam_occupancy_posegraph.py`](../scripts/test_slam_occupancy_posegraph.py). Bộ tối ưu pose graph trên $SE(3)$ cho cùng nghiệm với thư viện GTSAM.
    - **Đã chạy, không kèm code trong sách**: node `async_slam_toolbox_node` 2.6.10 thật với đúng file tham số của repo A trên robot giả lập, gồm cả đo CPU và RAM ở mục 04.6; phép đếm hit/pass bằng thư viện Karto đã biên dịch.
    - **Chỉ đọc**: header Karto đi kèm SLAM Toolbox; file cấu hình và header của Cartographer 2.0.0.
    - **Chỉ tra qua trích đoạn**: bài báo của Cartographer, FAST-LIO, Scan Context.
    - **Chưa chạy**: Cartographer, FAST-LIO, RViz, robot thật. Mọi dữ liệu LiDAR ở đây là mô phỏng.

```bash
pip install numpy pytest
python3 docs/scripts/slam_occupancy_posegraph.py                 # khoảng 60 giây
python3 docs/scripts/slam_occupancy_posegraph.py slam --pgm /tmp/maps   # ghi 3 ảnh bản đồ để xem
python3 -m pytest -q docs/scripts/test_slam_occupancy_posegraph.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Chương này thêm gì |
|---|---|---|
| [Odometry, mục 1.3](01_diff_drive_odometry.md#13-odometry-theo-cung-tron) | Pose từ encoder | Dùng làm cạnh odometry của đồ thị |
| [LiDAR, mục 3.5](03_lidar_deskew.md#deskew) | Khử méo vòng quét | Mọi vòng quét ở đây đã khử méo |
| [Ước lượng, mục 03.8](03_estimation_localization.md#scan-matching) | ICP, GICP, NDT | Tìm vét khi phỏng đoán đầu quá xa |
| [Ước lượng, mục 03.5](03_estimation_localization.md#eskf) | Sai số trên manifold | EKF lặp cho LiDAR-IMU |
| [AMCL, mục 4.3](04_amcl.md#43-mo-hinh-toan-va-dan-xuat) | Bộ lọc hạt, resample, `map → odom` | Mỗi hạt mang thêm một bản đồ |
| [Kiến trúc, mục 01.5](01_architecture_dds_tf2.md#geometry) | $\exp$, $\log$ trên $SE(3)$ | Sai số và Jacobian của cạnh |

**Ký hiệu chung** (đơn vị SI): $T_i\in SE(3)$ là pose thứ $i$ của robot trong `map`. $T_{ij}=T_i^{-1}T_j$ đưa tọa độ từ frame $j$ về frame $i$. $\operatorname{Exp},\operatorname{Log}$ nối $\mathbb R^6$ với $SE(3)$, vector 6 chiều xếp $(\mathbf v,\boldsymbol\omega)$, m và rad. $\Omega=\Sigma^{-1}$ là ma trận thông tin.

!!! tip "Chạy nền song song"
    Khóa [ROS2 Nav2 with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/) của Edouard Renard có phần dựng bản đồ bằng `slam_toolbox`. Học phần đó để quen thao tác, dùng chương này để hiểu bên trong. Tác giả sách mới xem trang giới thiệu nên không ghi số bài giảng. Với robot của repo A: `ros2 launch amr_bringup slam.launch.py` (`_references/esp32-4wd-amr-ros2-humble/buoi/buoi10_slam_ve_ban_do.md:85`).

## 04.1. Bản đồ lưới chiếm chỗ (occupancy grid) và log-odds {#occupancy}

### 04.1.1. Tại sao cần

Nav2 cần biết ô nào đi được, ô nào có vật, ô nào chưa biết. Một vòng quét có nhiễu và có người đi ngang, nên không thể tin một lần đo. Cần cách **cộng dồn bằng chứng** cho từng ô, rẻ đến mức làm được hàng triệu ô mỗi giây.

### 04.1.2. Hình dung

Mỗi ô là một phiên tòa. Tia kết thúc ở ô là một nhân chứng nói "có vật". Tia đi xuyên qua là một nhân chứng nói "trống". Quan tòa cộng điểm hai phe; điểm 0 là chưa biết gì.

```mermaid
flowchart LR
    S["Vòng quét + pose"] --> R["Bresenham<br/>các ô mỗi tia đi qua"]
    R --> M["Ô bị xuyên qua<br/>cộng l_miss < 0"]
    R --> H["Ô cuối tia<br/>cộng l_hit > 0"]
    M --> C["Kẹp trong ±l_max"]
    H --> C
    C --> O["/map: -1, 0..100"]
```

### 04.1.3. Giải phẫu

Gọi $m\in\{0,1\}$ là "ô bị chiếm". Hai giả thiết: thế giới đứng yên, và các ô độc lập với nhau.

**Bước 1: Bayes.** Với $\mathbf z_t$ là vòng quét lần $t$ (pose coi như đã biết):

$$
p(m\mid\mathbf z_{1:t})=\frac{p(\mathbf z_t\mid m)\,p(m\mid\mathbf z_{1:t-1})}{p(\mathbf z_t\mid\mathbf z_{1:t-1})}
$$

**Bước 2: đảo mô hình đo.** $p(\mathbf z_t\mid m)$ khó viết, nhưng $p(m\mid\mathbf z_t)$ (**inverse sensor model**: "thấy tia này thì ô bị chiếm với xác suất bao nhiêu") thì dễ. Bayes lần nữa: $p(\mathbf z_t\mid m)=\frac{p(m\mid\mathbf z_t)\,p(\mathbf z_t)}{p(m)}$.

**Bước 3: chia cho phương trình của $\bar m$** (ô trống). Mọi thừa số chỉ chứa $\mathbf z$ triệt tiêu:

$$
\frac{p(m\mid\mathbf z_{1:t})}{p(\bar m\mid\mathbf z_{1:t})}=
\frac{p(m\mid\mathbf z_t)}{p(\bar m\mid\mathbf z_t)}\cdot
\frac{p(m\mid\mathbf z_{1:t-1})}{p(\bar m\mid\mathbf z_{1:t-1})}\cdot
\frac{p(\bar m)}{p(m)}
$$

**Bước 4: lấy log.** Đặt $l=\ln\frac{p}{1-p}$ (log-odds):

$$
\boxed{l_t=l_{t-1}+\underbrace{\ln\frac{p(m\mid\mathbf z_t)}{1-p(m\mid\mathbf z_t)}}_{l_{hit}\ /\ l_{miss}}-l_0},\qquad p=\frac{1}{1+e^{-l}}
$$

$l_0=0$ khi xác suất ban đầu là 0.5. Với $p_{hit}=0.7$: $l_{hit}=\ln\frac{0.7}{0.3}=+0.847$. Với $p_{miss}=0.4$: $l_{miss}=\ln\frac{0.4}{0.6}=-0.405$.

**Tại sao cộng log-odds thay vì nhân xác suất.** Về toán hai cách là một. Khác nhau ở ba chỗ thực tế:

1. **Rẻ**: một phép cộng, không chuẩn hóa. Nhân xác suất cần 2 phép nhân, 1 phép cộng và 1 phép chia.
2. **Không kẹt ở 1.** Trong `float32`, nhân xác suất cho ra đúng 1.0 sau 20 lần hit ($1-p<6\cdot10^{-8}$). Từ đó $1-p=0$, và 1000 lần miss sau cũng không kéo xuống được. `float64` kẹt sau 44 lần.
3. **Kẹp dễ.** Giới hạn $|l|\le l_{max}$ giữ cho bản đồ còn khả năng đổi ý. Với $l_{max}=3.5$ ($p=0.971$), ô bị chiếm lâu bao nhiêu cũng trống lại sau 9 lần miss. Không kẹp, sau 200 hit cần 418 miss.

**Bresenham: tia đi qua ô nào.** Đi từ ô $(x_0,y_0)$ đến $(x_1,y_1)$ chỉ bằng số nguyên. Đường thẳng là $F(x,y)=d_y(x-x_0)-d_x(y-y_0)=0$ với $d_x=|x_1-x_0|$, $d_y=|y_1-y_0|$. Biến `err` theo dõi $F$ tại vị trí xét, nên mỗi bước chỉ cần cộng $d_x$ hoặc $-d_y$ và so dấu, không có phép chia hay số thực. Độ lệch khỏi đường thật không quá nửa ô (có test).

### 04.1.4. Mã giả và code

```text
function INTEGRATE(scan, pose):
    for each ray:
        cells <- BRESENHAM(cell(sensor), cell(end))
        misses <- misses + cells[:-1]
        if range < max_range: hits <- hits + cells[-1]
    for c in misses \ hits: l[c] <- clamp(l[c] + l_miss)       # each cell once per scan
    for c in hits:          l[c] <- clamp(l[c] + l_hit)
```

=== "Bresenham"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:bresenham"
    ```

=== "Lưới log-odds"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:grid"
    ```

**Độ phức tạp**: mỗi vòng quét $O(N\,r/h)$ với $N$ tia, tầm $r$ (m), cạnh ô $h$ (m). 360 tia, trung bình 2.5 m, $h=0.05$ m: 18 000 ô. **RAM**: 4 byte mỗi ô `float32`.

| Tham số | Giá trị | Nếu tăng |
|---|---|---|
| $h$ | 0.05 m | Bản đồ nhẹ hơn, mất khe hẹp |
| $p_{hit}$ | 0.7 | Vật mới hiện nhanh, nhiễu cũng hiện nhanh |
| $p_{miss}$ | 0.4 | Gần 0.5: vật đã dời đi biến mất chậm |
| $l_{max}$ | 3.5 | Bản đồ ổn định hơn, đổi ý chậm hơn |

### 04.1.5. Ví dụ số

**Một ô, năm vòng quét**: hit, hit, miss, hit, miss.

| Lần | Cộng | $l$ | $p$ |
|---|---|---|---|
| hit | +0.847 | 0.847 | 0.700 |
| hit | +0.847 | 1.695 | 0.845 |
| miss | −0.405 | 1.289 | 0.784 |
| hit | +0.847 | 2.136 | 0.894 |
| miss | −0.405 | 1.731 | 0.850 |

**Bresenham** từ $(0,0)$ đến $(5,2)$: $d_x=5$, `dy = -2`, `err = 3`.

| Bước | `e2 = 2·err` | Sang cột (`e2 ≥ -2`) | Lên hàng (`e2 ≤ 5`) | Ô | `err` mới |
|---|---|---|---|---|---|
| 1 | 6 | có | không | (1,0) | 1 |
| 2 | 2 | có | có | (2,1) | 4 |
| 3 | 8 | có | không | (3,1) | 2 |
| 4 | 4 | có | có | (4,2) | 5 |
| 5 | 10 | có | không | (5,2) | 3 |

**Người đứng rồi đi.** Người đứng ở một ô trong một số vòng quét rồi rời đi. Cần bao nhiêu tia xuyên qua để ô trống lại?

| Số hit | Log-odds của mục này | SLAM Toolbox với cấu hình repo A | Cartographer (0.55 / 0.49) |
|---|---|---|---|
| 2 | 5 | **16** | 11 |
| 5 | 9 | **40** | 26 |
| 20 | 9 | **160** | 55 |

SLAM Toolbox **không** dùng log-odds. Karto đếm và lấy tỉ số `hit/pass`, so với `occupancy_threshold`. Hàm vạch tia tăng `pass` ở cả ô cuối, rồi phần xử lý điểm cuối tăng `pass` thêm một lần nữa, nên mỗi hit tính là 2 pass:

$$
\frac{hit}{2\,hit+miss}>0.1\iff miss<8\,hit
$$

Repo A để ngưỡng 0.1 và cần hơn 2 pass (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:63,64`). Hệ quả: người đứng lâu lúc vẽ bản đồ để lại **bóng ma** gần như không xóa được. Số 16 và 40 đã kiểm tra bằng thư viện Karto thật.

### 04.1.6. Bẫy hay gặp

- **Cộng một ô nhiều lần trong một vòng quét.** Hàng trăm tia cùng đi qua các ô sát robot. Cộng dồn làm bản đồ quá tự tin. Code gom ô vào tập hợp rồi cộng một lần.
- **Tia không có tiếng vọng.** Bỏ hẳn thì vùng trống xa không được ghi. Coi là hit ở tầm tối đa thì sinh tường giả hình cung. Đúng: ghi miss dọc tia, không ghi hit.
- **Tưởng log-odds sửa được pose sai.** Mọi công thức trên coi pose là đúng. Pose lệch 2° thì tường cách 5 m bị vẽ dày 17 cm. Phần còn lại của chương lo việc này.
- **Kính và vật dưới tầm quét.** LiDAR xuyên kính, và quét trên đầu vật thấp. Vẽ tay thêm vào ảnh bản đồ hoặc dùng keepout zone.

### 04.1.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao p_miss chọn 0.4 mà không phải 0.3 cho đối xứng với p_hit = 0.7?</summary>

Tia xuyên qua ô là bằng chứng yếu hơn: ô 5 cm chỉ bị chiếm một phần, hoặc tia sượt mép. Ngoài ra ô trống nhận nhiều tia hơn ô tường rất nhiều. Miss quá mạnh sẽ gặm mòn các bức tường mỏng nhìn xiên.
</details>

<details markdown="1">
<summary markdown="span">2. Ô có l = 0 có phải lúc nào cũng là "chưa biết" không?</summary>

Không hẳn. Hit và miss có thể triệt tiêu gần về 0. Với hai số 0.847 và −0.405 thì gần như không bao giờ bằng đúng 0, nên code dùng `l == 0` làm dấu "chưa biết". Hệ thống thật thường giữ thêm một cờ riêng.
</details>

<details markdown="1">
<summary markdown="span">3. Muốn bản đồ của repo A bớt bóng ma, nên tăng hay giảm occupancy_threshold?</summary>

Tăng. Ngưỡng 0.25 cho $miss<2\,hit$. Cái giá: tường nhìn xiên hoặc chân ghế có ít hit có thể biến mất. Tường nhìn thẳng có tỉ số gần 0.5, nên ngưỡng phải nhỏ hơn 0.5. Cách rẻ hơn: vẽ bản đồ lúc vắng người.
</details>

## 04.2. SLAM bằng bộ lọc: Rao-Blackwellized và FastSLAM {#filter-slam}

### 04.2.1. Tại sao cần

Pose sai thì bản đồ sai, bản đồ sai thì pose tính từ nó cũng sai. Bộ lọc hạt của AMCL giữ nhiều giả thuyết về pose, nhưng bản đồ có hàng nghìn biến: lấy mẫu cả bản đồ là không thể.

### 04.2.2. Hình dung

Mỗi hạt là một **nhà thám hiểm tin chắc vào nhật ký hành trình của mình**, và tự vẽ bản đồ theo nhật ký đó. Người có nhật ký sai sẽ vẽ ra bản đồ tự mâu thuẫn khi quay lại chỗ cũ, và bị loại.

```mermaid
flowchart LR
    A["n hạt<br/>mỗi hạt: quỹ đạo + bản đồ"] --> B["Dời hạt<br/>mẫu từ odometry"]
    B --> C["So phép đo với bản đồ riêng<br/>ra trọng số"]
    C --> D["Cập nhật bản đồ riêng<br/>EKF 2x2 mỗi landmark"]
    D --> E{"n_eff < n/2?"}
    E -- "có" --> F["Resample<br/>chép cả bản đồ"]
    E -- "không" --> B
    F --> B
```

### 04.2.3. Giải phẫu

**Tách Rao-Blackwell.** Gọi $\mathbf m_1..\mathbf m_K$ là các landmark. Quy tắc nhân xác suất:

$$
p(\mathbf x_{1:t},\mathbf m\mid\mathbf z,\mathbf u)=
\underbrace{p(\mathbf x_{1:t}\mid\mathbf z,\mathbf u)}_{\text{lấy mẫu bằng hạt}}\;
\underbrace{\prod_{k=1}^{K}p(\mathbf m_k\mid\mathbf x_{1:t},\mathbf z)}_{\text{tính bằng công thức đóng}}
$$

**Vì sao viết được thành tích.** Hai landmark chỉ liên hệ với nhau **qua** quỹ đạo: cả hai được nhìn từ cùng một chỗ chưa chắc chắn. Khi quỹ đạo đã cho trước, mỗi phép đo chỉ dính một landmark, nên chúng độc lập. Mỗi hạt vì thế chỉ cần $K$ EKF kích thước $2\times2$, thay cho một EKF $(3+2K)\times(3+2K)$.

**Trọng số.** Hạt $j$ thấy landmark $k$ với innovation $\boldsymbol\nu$ và $S=HP_kH^\top+R$ (đúng công thức của [mục 03.2](03_estimation_localization.md#kf)):

$$
w^{[j]}\leftarrow w^{[j]}\,\frac{1}{\sqrt{\det S}}\exp\!\big(-\tfrac12\boldsymbol\nu^\top S^{-1}\boldsymbol\nu\big)
$$

Công thức này là likelihood của phép đo khi **chưa** biết landmark, tức đã lấy trung bình theo mọi vị trí có thể của nó: $\int\mathcal N(\mathbf z;h(\mathbf m),R)\,\mathcal N(\mathbf m;\boldsymbol\mu_k,P_k)\,d\mathbf m$. Sau tuyến tính hóa, $\mathbf z=h(\boldsymbol\mu_k)+H(\mathbf m-\boldsymbol\mu_k)+\text{noise}$ là tổng hai Gauss độc lập, nên hiệp phương sai cộng lại thành $S$.

**Số hạt hiệu dụng** $n_{eff}$ và lý do chỉ resample khi $n_{eff}<n/2$: xem [mục 03.9](03_estimation_localization.md#mcl).

**Proposal của GMapping và FastSLAM 2.0.** LiDAR nét hơn odometry nhiều lần, nên rải hạt theo odometry thì hầu hết hạt rơi vào chỗ LiDAR bác bỏ. [Mệnh đề 3, mục 03.9](03_estimation_localization.md#mcl) cho proposal tối ưu $p(\mathbf x_t\mid\mathbf x_{t-1},\mathbf z_t)\propto p(\mathbf z_t\mid\mathbf m,\mathbf x_t)\,p(\mathbf x_t\mid\mathbf x_{t-1},\mathbf u_t)$. Nó không có dạng đóng, nên mỗi hạt làm như sau:

1. Scan matching với bản đồ riêng của hạt, được đỉnh $\hat{\mathbf x}$.
2. Lấy $K$ điểm $\mathbf x_k$ quanh $\hat{\mathbf x}$, tính $\pi_k=p(\mathbf z_t\mid\mathbf m,\mathbf x_k)\,p(\mathbf x_k\mid\mathbf x_{t-1},\mathbf u_t)$ và khớp một Gauss:

    $$
    \eta=\sum_k\pi_k,\qquad \boldsymbol\mu=\frac1\eta\sum_k\pi_k\mathbf x_k,\qquad \Sigma=\frac1\eta\sum_k\pi_k(\mathbf x_k-\boldsymbol\mu)(\mathbf x_k-\boldsymbol\mu)^\top
    $$

3. Rút $\mathbf x_t\sim\mathcal N(\boldsymbol\mu,\Sigma)$, nhân trọng số với $\eta\approx p(\mathbf z_t\mid\mathbf x_{t-1})$.

Trọng số không phụ thuộc mẫu rút được nên ít phân tán, và cần ít hạt hơn hẳn. Code của chương dùng proposal đơn giản (odometry); bước này chỉ dẫn xuất, chưa cài đặt.

**Với occupancy grid** (cách của GMapping), "$K$ EKF" được thay bằng một lưới log-odds riêng cho mỗi hạt.

### 04.2.4. Mã giả và code

```text
for each particle:
    x <- x + u + noise
    for each sighting (id, range, bearing):
        new landmark: mean, cov <- inverse model
        known landmark: w <- w * N(nu; 0, S);  EKF update of that landmark
if n_eff < n / 2: resample (copy pose AND map)
```

```python title="docs/scripts/slam_occupancy_posegraph.py"
--8<-- "docs/scripts/slam_occupancy_posegraph.py:fastslam"
```

**Độ phức tạp**: $O(n\,z)$ mỗi bước với $z$ landmark đang thấy; resample $O(nK)$ vì chép bản đồ (FastSLAM gốc dùng cây để còn $O(n\log K)$). **RAM** với lưới $1000\times1000$ ô, 30 hạt: 120 MB. **Tham số**: `n` tăng theo độ dài vòng phải nhớ; `sigma_u` nên hơi lớn hơn nhiễu thật.

### 04.2.5. Ví dụ số

Robot chạy 2 vòng tròn bán kính 3 m giữa 12 landmark. Nhiễu odometry mỗi bước 25 cm là 2 cm và 1.5°. Sai số vị trí RMS ở vòng thứ hai, 12 lần chạy:

| | RMS | Lần tệ nhất | Tổ tiên còn lại từ bước đầu |
|---|---|---|---|
| Chỉ odometry | 1077 mm | 1649 mm | |
| 1 hạt | 1569 mm | 2557 mm | 1 |
| 10 hạt | 354 mm | 585 mm | 1 |
| 100 hạt | 353 mm | 550 mm | 1 |
| 1000 hạt | 182 mm | 420 mm | 1 |

- **1 hạt tệ hơn odometry**: nó cộng thêm nhiễu lấy mẫu mà không có ai để so.
- **Cột cuối là điểm yếu cốt lõi**: sau 2 vòng, 1000 hạt đều là con cháu của **một** hạt ban đầu. Mọi giả thuyết khác về đoạn đầu quỹ đạo đã mất. Nếu tổ tiên đó sai, không gì sửa được nữa. Hiện tượng này gọi là **particle depletion**.

### 04.2.6. Bẫy hay gặp

- **Resample mỗi bước.** Mất đa dạng rất nhanh. Dùng $n_{eff}$.
- **Quên chép bản đồ khi resample.** Hai hạt con cùng trỏ vào một vùng nhớ sẽ vẽ đè lên nhau.
- **Tăng hạt để chữa vòng dài.** Số hạt cần tăng rất nhanh theo độ dài vòng. Vòng dài thì đổi sang đồ thị, mục 04.3.
- **Gán nhầm landmark.** Ví dụ trên cho sẵn `id`. Thực tế phải đoán, và đoán sai một lần là hỏng hạt đó.

### 04.2.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao không dùng một EKF lớn chứa cả pose và mọi landmark?</summary>

EKF-SLAM làm vậy. Hiệp phương sai $(3+2K)^2$ đặc, mỗi lần cập nhật $O(K^2)$: 1000 landmark là 4 triệu số. Nó cũng tuyến tính hóa một lần và không quay lại sửa, nên sai số hướng làm bộ lọc tự tin sai.
</details>

<details markdown="1">
<summary markdown="span">2. AMCL và FastSLAM đều là bộ lọc hạt. Khác nhau ở đâu?</summary>

AMCL: bản đồ chung, cố định; hạt chỉ là pose hiện tại nên 24 byte. FastSLAM: mỗi hạt có bản đồ riêng đang lớn dần. AMCL có thể rải lại hạt để phục hồi; FastSLAM thì không, vì hạt mới không có bản đồ.
</details>

## 04.3. SLAM bằng đồ thị: tối ưu đồ thị tư thế (pose graph) {#pose-graph}

### 04.3.1. Tại sao cần

Bộ lọc **quên** quá khứ: khi phát hiện đã đi sai từ 5 phút trước, nó không quay lại sửa được. Đồ thị giữ toàn bộ quỹ đạo và mọi ràng buộc, rồi giải lại tất cả cùng lúc. Đây là cách SLAM Toolbox và Cartographer làm.

### 04.3.2. Hình dung

Các pose là hạt cườm, các phép đo là **lò xo** nối chúng. Lò xo càng cứng khi phép đo càng chính xác. Đóng vòng là gắn thêm một lò xo nối đầu với cuối. Thả ra, cả chuỗi tự co về hình dạng ít căng nhất.

```mermaid
flowchart LR
    x0(("T0<br/>cố định")) -- "odom" --- x1(("T1")) -- "odom" --- x2(("T2")) -- "odom" --- x3(("T3"))
    x3 == "đóng vòng" === x0
```

### 04.3.3. Giải phẫu

**Hàm sai số.** Cạnh $(i,j)$ mang phép đo $Z_{ij}$ của $T_i^{-1}T_j$. Sai số là phần còn thừa, đưa về vector 6 chiều:

$$
\mathbf e_{ij}=\operatorname{Log}\big(Z_{ij}^{-1}\,T_i^{-1}\,T_j\big)\in\mathbb R^6,\qquad
F(T)=\sum_{(i,j)}\mathbf e_{ij}^\top\,\Omega_{ij}\,\mathbf e_{ij}
$$

Nếu nhiễu là Gauss thì $F$ bằng $-2\ln p$ cộng hằng số: cực tiểu $F$ là tìm quỹ đạo có xác suất lớn nhất.

**Nhiễu loạn trên manifold.** Không thể viết $T+\Delta$. Đặt $T_i\leftarrow T_i\operatorname{Exp}(\boldsymbol\delta_i)$. Dùng $\operatorname{Exp}(-\boldsymbol\delta)\,T=T\operatorname{Exp}(-\operatorname{Ad}_{T^{-1}}\boldsymbol\delta)$ để dồn mọi nhiễu loạn về bên phải:

$$
\mathbf e(\boldsymbol\delta_i,\boldsymbol\delta_j)=\operatorname{Log}\big(Z^{-1}T_{ij}\operatorname{Exp}(-\operatorname{Ad}_{T_{ij}^{-1}}\boldsymbol\delta_i)\operatorname{Exp}(\boldsymbol\delta_j)\big)
\approx\mathbf e+J_r^{-1}(\mathbf e)\big(\boldsymbol\delta_j-\operatorname{Ad}_{T_{ij}^{-1}}\boldsymbol\delta_i\big)
$$

$$
\boxed{J_j=J_r^{-1}(\mathbf e),\qquad J_i=-J_r^{-1}(\mathbf e)\,\operatorname{Ad}_{T_{ij}^{-1}}}
$$

- $\operatorname{Ad}_T=\begin{bmatrix}R&[\mathbf p]_\times R\\0&R\end{bmatrix}$ đổi một twist sang frame khác.
- $J_r^{-1}(\boldsymbol\xi)=I+\frac12A+\frac1{12}A^2-\frac1{720}A^4+\dots$ với $A=\begin{bmatrix}[\boldsymbol\omega]_\times&[\mathbf v]_\times\\0&[\boldsymbol\omega]_\times\end{bmatrix}$. Khi $\mathbf e\approx0$ thì $J_r^{-1}\approx I$, và nhiều thư viện bỏ luôn.
- Robot phẳng chỉ giữ 3 thành phần $(v_x,v_y,\omega_z)$: cùng một code chạy cho $SE(2)$.

**Gauss–Newton.** Thay $\mathbf e+J\boldsymbol\delta$ vào $F$, đạo hàm bằng 0:

$$
\underbrace{\Big(\sum J^\top\Omega J\Big)}_{H}\,\boldsymbol\delta=-\underbrace{\sum J^\top\Omega\,\mathbf e}_{\mathbf g}
$$

rồi cập nhật $T_i\leftarrow T_i\operatorname{Exp}(\boldsymbol\delta_i)$ và lặp lại.

**Levenberg–Marquardt.** Giải $(H+\lambda\operatorname{diag}H)\boldsymbol\delta=-\mathbf g$. $F$ giảm thì nhận bước và giảm $\lambda$ (gần Gauss–Newton). $F$ tăng thì **bỏ** bước và tăng $\lambda$ (bước ngắn, gần gradient descent). $F$ không bao giờ tăng.

*Vì sao LM luôn tìm được bước giảm.* Gradient của $F$ là $2\mathbf g$. Với $\boldsymbol\delta=-(H+\lambda D)^{-1}\mathbf g$ và $D=\operatorname{diag}H$, đạo hàm theo hướng đó là $2\mathbf g^\top\boldsymbol\delta=-2\mathbf g^\top(H+\lambda D)^{-1}\mathbf g<0$ vì ma trận xác định dương. Khi $\lambda$ lớn, $\boldsymbol\delta\approx-\frac1\lambda D^{-1}\mathbf g$ và $F$ đổi một lượng $-\frac2\lambda\mathbf g^\top D^{-1}\mathbf g+O(\lambda^{-2})$: đủ lớn thì chắc chắn giảm. Gauss–Newton không có bảo đảm này vì bước dài cố định.

**Gauge.** Dời cả bản đồ 1 m thì mọi $\mathbf e_{ij}$ không đổi.

**Mệnh đề 1.** Đồ thị liên thông thì $H$ mất đúng 6 hướng, không hơn.
*Chứng minh.* Theo công thức trong khung,

$$
\boldsymbol\delta^\top H\boldsymbol\delta=\sum_{(i,j)}\big\|J_r^{-1}(\mathbf e_{ij})\big(\boldsymbol\delta_j-\operatorname{Ad}_{T_{ij}^{-1}}\boldsymbol\delta_i\big)\big\|^2_{\Omega_{ij}}
$$

$J_r^{-1}$ khả nghịch và $\Omega_{ij}\succ0$, nên tổng bằng 0 khi và chỉ khi $\boldsymbol\delta_j=\operatorname{Ad}_{T_{ij}^{-1}}\boldsymbol\delta_i$ trên mọi cạnh. Đi dọc các cạnh từ nút 0, mọi $\boldsymbol\delta_j$ được quyết định bởi $\boldsymbol\delta_0\in\mathbb R^6$. Đi theo đường nào cũng ra cùng kết quả vì $\operatorname{Ad}_{AB}=\operatorname{Ad}_A\operatorname{Ad}_B$ và tích các $T_{ij}$ quanh một vòng bằng $I$. ∎

Cố định $T_0$ là đủ. Ngược lại, đồ thị gồm hai mảnh rời nhau mất 12 hướng: phải có ít nhất một cạnh nối.

**Cấu trúc thưa.** Khối $H_{ij}\ne0$ chỉ khi có cạnh nối $i$ với $j$. 1000 pose với 50 đóng vòng có 2049 khối khác 0 trên 500 500 khối của nửa dưới: 0.4 %.

**Cholesky và Schur là một.** Tách biến $a$ cần loại và phần còn lại $b$:

$$
\begin{bmatrix}H_{aa}&H_{ab}\\H_{ba}&H_{bb}\end{bmatrix}\begin{bmatrix}\boldsymbol\delta_a\\\boldsymbol\delta_b\end{bmatrix}=-\begin{bmatrix}\mathbf g_a\\\mathbf g_b\end{bmatrix}
\;\Longrightarrow\;
\underbrace{\big(H_{bb}-H_{ba}H_{aa}^{-1}H_{ab}\big)}_{\text{Schur complement}}\boldsymbol\delta_b=-\mathbf g_b+H_{ba}H_{aa}^{-1}\mathbf g_a
$$

Cholesky thưa làm đúng phép này cho từng pose một. Loại pose $a$ **nối mọi hàng xóm của nó với nhau** (số hạng $H_{ba}H_{aa}^{-1}H_{ab}$), tạo khối mới gọi là **fill-in**. Loại nút ít hàng xóm trước (minimum degree) thì ít fill-in. Trong bundle adjustment, $a$ là toàn bộ landmark: $H_{aa}$ là đường chéo khối, nghịch đảo gần như miễn phí, nên người ta gọi riêng tên "Schur complement trick".

**Schur complement cũng là phép quên đúng cách.** Đồ thị lớn mãi thì phải bỏ pose cũ. Viết niềm tin ở dạng thông tin: $p(\mathbf x)\propto\exp(-\frac12\mathbf x^\top H\mathbf x+\mathbf b^\top\mathbf x)$.

**Mệnh đề 2.** Lấy tích phân bỏ $\mathbf x_a$ thì phần còn lại là Gauss với

$$
\boxed{H'=H_{bb}-H_{ba}H_{aa}^{-1}H_{ab},\qquad \mathbf b'=\mathbf b_b-H_{ba}H_{aa}^{-1}\mathbf b_a}
$$

*Chứng minh.* Gom các số hạng chứa $\mathbf x_a$: $-\frac12\mathbf x_a^\top H_{aa}\mathbf x_a+\mathbf x_a^\top\mathbf c$ với $\mathbf c=\mathbf b_a-H_{ab}\mathbf x_b$. Hoàn thành bình phương, tích phân Gauss theo $\mathbf x_a$ cho hằng số nhân $\exp(\frac12\mathbf c^\top H_{aa}^{-1}\mathbf c)$. Khai triển $\mathbf c$ rồi gộp với các số hạng của $\mathbf x_b$ được hai công thức trên. ∎

Chỉ **xóa hàng và cột** của $\mathbf x_a$ là phép khác hẳn: đó là giả định $\mathbf x_a$ đã biết chính xác, nên phần còn lại quá tự tin (ví dụ ở 04.3.5). Giá của phép quên đúng: mọi hàng xóm của $\mathbf x_a$ bị nối với nhau, đồ thị dày dần lên.

**Đóng vòng giảm bất định ở đâu.** Đường thẳng, odometry độc lập từng bước với phương sai $\sigma_i^2$. Đặt $s_k=\sum_{i\le k}\sigma_i^2$. Cạnh đóng vòng nối pose cuối $N$ về gốc, phương sai $\sigma_c^2$.

**Mệnh đề 3.** Với $S=s_N+\sigma_c^2$ và $\nu$ là độ hở khi đóng vòng (phép đo trừ odometry):

$$
\boxed{x_k\leftarrow x_k+\frac{s_k}S\,\nu,\qquad \operatorname{var}(x_k)=s_k-\frac{s_k^2}S}
$$

*Chứng minh.* Cập nhật Kalman với phép đo của $x_N$. $x_k$ là tổng $k$ bước đầu nên $\operatorname{cov}(x_k,x_N)=s_k$, phương sai của innovation là $S$, độ lợi là $s_k/S$. ∎

Với $\sigma_c\to0$, phương sai lớn nhất ở **giữa** vòng và bằng $\frac{s_N}4$: sai số giảm một nửa tại đó, còn hai đầu gần như bằng 0. Muốn bản đồ chính xác ở giữa thì cần thêm đóng vòng, không phải thêm scan. Khi có cả góc quay, sai lệch hướng nhân với quãng đường nên con số khác đi, nhưng dạng "phình ở giữa" vẫn vậy.

### 04.3.4. Mã giả và code

```text
order <- minimum degree ordering of the graph          # once: the pattern never changes
repeat:
    H, g <- sum over edges of J' Omega J, J' Omega e
    solve (H + lambda diag H) d = -g by sparse Cholesky
    T_new <- T Exp(d)
    if F decreased: accept, lambda <- lambda / 10
    else:           reject, lambda <- lambda * 10
until |d| small
```

=== "Sai số và Jacobian"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:graph"
    ```

=== "Cholesky thưa"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:sparse"
    ```

=== "Gauss–Newton và LM"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:optimize"
    ```

=== "Quên pose, bất định của chuỗi"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:marginal"
    ```

**Độ phức tạp**: lắp $H$ là $O(E)$ với $E$ cạnh. Giải: chuỗi không đóng vòng $O(n)$, ma trận đặc $O(n^3)$, thực tế ở giữa, tùy fill-in.

| Tham số | Vai trò |
|---|---|
| $\Omega$ odometry | Từ covariance của [mục 03.7](03_estimation_localization.md#integration) |
| $\Omega$ đóng vòng | Từ độ nhọn của điểm khớp; quá lớn thì một vòng sai phá cả bản đồ |
| $\lambda_0$ | $10^{-4}$; lớn hơn khi phỏng đoán đầu tệ |

### 04.3.5. Ví dụ số

**Bốn pose trên một đường thẳng, giải tay.** $x_0=0$. Odometry báo $+1.0$, $+1.0$, $+1.1$ m ($\sigma=0.1$, $\Omega=100$). Đóng vòng báo $x_3-x_0=2.8$ m ($\sigma=0.05$, $\Omega=400$). Odometry cộng lại 3.1 m: thừa 0.3 m.

$$
H=\begin{bmatrix}200&-100&0\\-100&200&-100\\0&-100&500\end{bmatrix},\qquad
\mathbf b=\begin{bmatrix}0\\-10\\1230\end{bmatrix}
$$

1. Loại $x_1$: $200-\frac{100^2}{200}=150$. Còn $\begin{bmatrix}150&-100\\-100&500\end{bmatrix}$, vế phải $(-10,\ 1230)$.
2. Định thức $75\,000-10\,000=65\,000$. $x_2=\frac{-10\cdot500+100\cdot1230}{65\,000}=1.8154$; $x_3=\frac{150\cdot1230-100\cdot10}{65\,000}=2.8231$ m.
3. Thế ngược: $x_1=\frac{100\cdot1.8154}{200}=0.9077$ m.
4. Phần dư: ba cạnh odometry mỗi cạnh $-0.0923$ m, cạnh đóng vòng $+0.0231$ m.

Sai lệch 0.3 m được **chia theo phương sai**: mỗi cạnh odometry chịu $0.3\cdot\frac{0.01}{0.0325}$, cạnh đóng vòng chịu $0.3\cdot\frac{0.0025}{0.0325}$. Đúng như Mệnh đề 3: $x_3$ dời $-0.3\cdot\frac{0.03}{0.0325}=-0.277$ m.

**Quên pose $x_1$.** Bước 1 ở trên chính là Mệnh đề 2: $H'=\begin{bmatrix}150&-100\\-100&500\end{bmatrix}$.

| Cách bỏ $x_1$ | $\sigma(x_2)$ | $\sigma(x_3)$ |
|---|---|---|
| Giữ đủ ba biến | 87.7 mm | 48.0 mm |
| Schur complement | 87.7 mm | 48.0 mm |
| Xóa hàng và cột | **74.5 mm** | 47.1 mm |

Cách xóa báo nhỏ hơn sự thật 15 %, chỉ sau một lần quên.

**Bất định dọc 100 bước odometry**, mỗi bước $\sigma=2$ cm, cạnh đóng vòng $\sigma=2$ cm:

| Pose | 25 | 50 | 75 | 100 |
|---|---|---|---|---|
| Chưa đóng vòng | 100 mm | 141 mm | 173 mm | 200 mm |
| Đã đóng vòng | 87 mm | **100 mm** | 88 mm | 20 mm |

**Vòng 3D**, 24 pose, chu vi khoảng 31 m, một cạnh đóng vòng: sai số RMS 700 mm xuống 104 mm, pose cuối 1195 mm xuống 55 mm. $F$ qua từng bước: 5923 → 8.30 → 8.006 → 8.006. Gauss–Newton hội tụ trong 3 bước vì phỏng đoán đầu tốt.

**Gauss–Newton so với LM khi phỏng đoán đầu tệ** (24 lần thử mỗi dòng):

| Lệch đầu mỗi trục | Về đúng cực tiểu: GN | LM | Có lúc $F$ tăng: GN | LM |
|---|---|---|---|---|
| 1 m, 0.3 rad | 100 % | 100 % | 0 % | 0 % |
| 3 m, 1.0 rad | 38 % | 33 % | 71 % | 0 % |
| 5 m, 3.0 rad | 46 % | 58 % | 75 % | 0 % |

LM bảo đảm $F$ không tăng, **không** bảo đảm tìm ra cực tiểu toàn cục. Phỏng đoán đầu tốt quan trọng hơn thuật toán.

**Lợi ích của tính thưa** (khối $6\times6$, nửa dưới):

| Pose, đóng vòng | $H$ | $L$ theo thứ tự thời gian | $L$ minimum degree | Ma trận đặc |
|---|---|---|---|---|
| 100, 5 | 204 | 337 | 283 | 5 050 |
| 400, 20 | 819 | 3 596 | 1 250 | 80 200 |
| 1000, 50 | 2 049 | 15 193 | **3 295** | 500 500 |

Ở 1000 pose, code Python thuần với thứ tự tốt mất 0.07 s, còn LAPACK trên ma trận đặc mất 1.1 s.

### 04.3.6. Bẫy hay gặp

- **Quên cố định một pose.** Cholesky báo ma trận không xác định dương, hoặc bản đồ trôi tự do.
- **Nhầm chiều của $Z_{ij}$.** Phép đo là "$j$ nhìn từ $i$". Đảo chiều thì $F$ lớn ngay cả khi pose đúng. Kiểm tra: $F$ tại quỹ đạo thật phải nhỏ.
- **$\Omega$ sai thứ tự.** GTSAM xếp $(\boldsymbol\omega,\mathbf v)$, chương này xếp $(\mathbf v,\boldsymbol\omega)$. Không báo lỗi, chỉ cho kết quả sai.
- **Đồ thị lớn mãi.** Robot chạy cả ngày quanh một phòng vẫn thêm pose. Cần xóa pose thừa, hoặc chuyển sang chế độ chỉ định vị.
- **`map` nhảy khi tối ưu xong.** Đúng thiết kế: `map → odom` nhảy, còn `odom → base` vẫn mượt ([mục 4.3.6](04_amcl.md#436-tu-am-hat-en-map-odom)).

### 04.3.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Đồ thị chỉ có cạnh odometry, chưa đóng vòng. Tối ưu sẽ làm gì?</summary>

Không gì cả. Quỹ đạo cộng dồn từ odometry đã làm mọi $\mathbf e=0$, nên $F=0$. Tối ưu chỉ có tác dụng khi có ràng buộc thừa.
</details>

<details markdown="1">
<summary markdown="span">2. Trong ví dụ 1D, nếu σ đóng vòng = 0.001 thì x3 bằng bao nhiêu?</summary>

Gần như 2.8 m. Toàn bộ 0.3 m chia đều cho ba cạnh odometry: $x_1=0.9$, $x_2=1.8$, $x_3=2.8$. Đó cũng là lý do một vòng **sai** với $\Omega$ lớn rất nguy hiểm.
</details>

<details markdown="1">
<summary markdown="span">3. Repo A chọn SPARSE_NORMAL_CHOLESKY và SCHUR_JACOBI. Cái nào thật sự có tác dụng?</summary>

`SPARSE_NORMAL_CHOLESKY` giải trực tiếp, không dùng preconditioner. `SCHUR_JACOBI` chỉ có nghĩa với bộ giải lặp (CGNR, ITERATIVE_SCHUR). Dòng `ceres_preconditioner` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:6`) vì vậy không ảnh hưởng gì ở cấu hình này.
</details>

## 04.4. Đóng vòng và loại vòng sai {#loop-closure}

### 04.4.1. Tại sao cần

Không đóng vòng, đồ thị ở mục 04.3 vô dụng. Đóng vòng **sai** còn tệ hơn: hai hành lang giống nhau bị dán chồng lên nhau. Cần hai việc: tìm được chỗ cũ dù pose đã trôi xa, và chống chịu khi tìm nhầm.

### 04.4.2. Hình dung

Tìm lại chỗ cũ như nhận ra một quán quen: **nhìn lướt** cả phố để lọc vài quán có vẻ giống (descriptor), **vào xem kỹ** từng quán (scan matching), rồi **hỏi lại**: nếu đúng quán này thì quãng đường vừa đi có hợp lý không (kiểm tra $\chi^2$).

```mermaid
flowchart LR
    S["Vòng quét mới"] --> A["Lọc ứng viên<br/>khoảng cách hoặc Scan Context"]
    A --> B["Khớp vét<br/>CSM + branch and bound"]
    B --> C{"Điểm đủ cao?"}
    C -- "không" --> X["Bỏ"]
    C -- "có" --> D["Tinh chỉnh ICP"]
    D --> E{"χ² hợp với đồ thị?"}
    E -- "không" --> X
    E -- "có" --> F["Thêm cạnh<br/>có robust kernel"]
```

### 04.4.3. Giải phẫu

**Correlative Scan Matching (CSM).** Bôi nhòe vòng quét cũ thành ảnh $\mathcal S$ (Gauss quanh mỗi điểm, lấy max), rồi chấm điểm **mọi** pose trong cửa sổ:

$$
s(\mathbf t,\theta)=\frac1N\sum_{i=1}^{N}\mathcal S\big(R_\theta\mathbf p_i+\mathbf t\big)\in[0,1]
$$

Không có đạo hàm nên không mắc cực tiểu địa phương trong cửa sổ. Giá phải trả là số pose: $65\times65$ vị trí nhân 91 góc là 384 475.

**Branch and bound.** Dựng trước ảnh $\mathcal S_h(\mathbf c)=\max$ của $\mathcal S$ trên khối $2^h\times2^h$ ô bắt đầu từ $\mathbf c$. Với mọi độ dời $\mathbf o$ trong khối đó:

$$
\frac1N\sum_i\mathcal S(\mathbf c_i+\mathbf o)\ \le\ \frac1N\sum_i\mathcal S_h(\mathbf c_i)
$$

vì mỗi số hạng bên trái không vượt quá max tương ứng. Vế phải là **cận trên của cả khối**. Luôn mở khối có cận trên lớn nhất và chia tư nó. Khi một pose đơn lẻ ($h=0$) lên đầu hàng đợi, điểm thật của nó lớn hơn mọi cận trên còn lại: đó là nghiệm tối ưu, không cần xét tiếp.

**Scan Context** (cho LiDAR 3D). Chia mặt phẳng quanh xe thành $N_r$ vành và $N_s$ múi, mỗi ngăn ghi **độ cao lớn nhất**. Xe xoay một góc thì ma trận chỉ **dịch vòng các cột**. Khoảng cách giữa hai nơi:

$$
d(A,B)=\min_{k}\ \frac1{N_s}\sum_{c}\Big(1-\frac{\mathbf a_c^\top\mathbf b_{c+k}}{\|\mathbf a_c\|\,\|\mathbf b_{c+k}\|}\Big)
$$

$k$ tốt nhất cho luôn góc lệch yaw. Trung bình theo vành (ring key) không đổi khi xoay, nên dùng để tìm nhanh ứng viên bằng k-d tree.

**Kiểm tra $\chi^2$.** Trước khi thêm cạnh, tính $\mathbf e^\top(\Sigma_{loop}+\Sigma_{path})^{-1}\mathbf e$, với $\Sigma_{path}$ là độ bất định tích lũy giữa hai pose. Vượt 16.3 (3 bậc tự do, 99.9 %) thì nghi ngờ.

**Robust kernel.** Thay $s^2=\mathbf e^\top\Omega\mathbf e$ bằng $\rho(s^2)$ tăng chậm hơn. Vì $\nabla\rho(s^2)=\rho'(s^2)\,\nabla s^2$, chỉ cần nhân $\Omega$ với trọng số $w=\rho'$ tính lại sau mỗi bước:

| Kernel | $\rho(s^2)$ khi $s>c$ | $w$ | "Lực kéo" $w\,s$ khi $s\to\infty$ |
|---|---|---|---|
| Không | $s^2$ | $1$ | $\infty$ |
| Huber | $2cs-c^2$ | $c/s$ | $c$: kéo mãi với lực không đổi |
| Cauchy | $c^2\ln(1+s^2/c^2)$ | $\frac{1}{1+s^2/c^2}$ | $0$: gần như buông |

*Kernel từ đâu ra.* Nếu nhiễu có mật độ $p(s)$ thì $\rho=-2\ln p$. Gauss cho $s^2$. Đuôi hàm mũ $e^{-c|s|}$ cho Huber. Đuôi lũy thừa $(1+s^2/c^2)^{-c^2/2}$ cho Cauchy. Chọn kernel là nói "sai lớn hiếm đến mức nào".

*Vì sao lặp với trọng số $w$ luôn làm giảm hàm mục tiêu.* Cả hai kernel đều **lõm** theo $u=s^2$, nên nằm dưới tiếp tuyến: $\rho(u)\le\rho(u_0)+\rho'(u_0)(u-u_0)$, dấu bằng tại $u_0$. Vế phải chính là bài toán bình phương tối thiểu có trọng số $w=\rho'(u_0)$. Hạ một hàm nằm trên và chạm tại $u_0$ thì hàm bên dưới cũng hạ. ∎

Huber lồi nên ít phụ thuộc phỏng đoán đầu. Cauchy buông được cạnh sai hoàn toàn, nhưng không lồi: phỏng đoán đầu tệ thì có thể buông nhầm cạnh đúng.

**Các vòng đóng tự kiểm tra lẫn nhau.** $\chi^2$ so từng vòng với odometry. Khi odometry đã trôi nhiều, $\Sigma_{path}$ lớn và cổng này cho qua gần như mọi thứ. Hai vòng đóng gần nhau thì đoạn odometry giữa chúng ngắn, nên so chúng **với nhau** chặt hơn nhiều. Vòng $a$ nói $Z_{ij}$, vòng $b$ nói $Z_{kl}$. Đi $i\to j\to l\to k\to i$ phải về đúng chỗ cũ:

$$
\mathbf e_{ab}=\operatorname{Log}\big(Z_{ij}\,T_{jl}\,Z_{kl}^{-1}\,T_{ki}\big),\qquad \mathbf e_{ab}^\top\Sigma_{ab}^{-1}\mathbf e_{ab}<16.3\ \Rightarrow\ a,b\text{ consistent}
$$

$T_{jl},T_{ki}$ lấy từ odometry. $\Sigma_{ab}$ cộng dồn từ bốn đoạn theo hai quy tắc, suy ra từ $\operatorname{Exp}(\boldsymbol\delta)\,T=T\operatorname{Exp}(\operatorname{Ad}_{T^{-1}}\boldsymbol\delta)$:

$$
\Sigma_{AB}=\operatorname{Ad}_{B^{-1}}\Sigma_A\operatorname{Ad}_{B^{-1}}^\top+\Sigma_B,\qquad \Sigma_{A^{-1}}=\operatorname{Ad}_A\Sigma_A\operatorname{Ad}_A^\top
$$

Vẽ đồ thị mà mỗi đỉnh là một vòng đóng, nối hai đỉnh nếu chúng hợp nhau. **Clique lớn nhất** là tập vòng đóng đáng tin nhất. Ý này có tên Pairwise Consistency Maximization trong tài liệu; ở đây tự cài đặt `[Đề xuất mới - chưa có trong repo gốc]`.

### 04.4.4. Mã giả và code

```text
function BRANCH_AND_BOUND(points, window):
    heap <- all coarse blocks with their upper bounds
    loop:
        node <- block with the largest bound
        if node is a single pose: return it              # nothing left can beat it
        split node into 4 blocks, push them with their bounds
```

=== "CSM và branch and bound"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:correlative"
    ```

=== "Tập vòng đóng hợp nhau"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:consistency"
    ```

=== "Scan Context"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:context"
    ```

=== "Ghép cả hệ"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:slam"
    ```

**Độ phức tạp**: CSM vét $O(N\,W^2A)$ với $W$ ô mỗi chiều và $A$ góc; branch and bound cùng bậc ở trường hợp tệ nhất, thực tế ít hơn trăm lần. Scan Context $O(N_rN_s^2)$ mỗi cặp. Tìm clique lớn nhất là hàm mũ ở trường hợp tệ nhất, nhưng với vài chục vòng đóng thì tức thời. **Thất bại khi** nơi chốn tự giống nhau, hoặc cửa sổ nhỏ hơn mức trôi.

### 04.4.5. Ví dụ số

**CSM so với ICP** khi phỏng đoán đầu lệch 1.6 m và 38°, cửa sổ ±1.6 m, ±45°:

| | Sai số | Số lần chấm điểm | Thời gian (Python) |
|---|---|---|---|
| Vét cạn | 28 mm, 1.4° | 384 475 | 2.9 s |
| Branch and bound | 28 mm, 1.4° (cùng nghiệm) | **3 315** | 0.04 s |
| Point-to-Plane ICP từ cùng phỏng đoán | **3303 mm**, 10.5° | | |
| ICP bắt đầu từ kết quả CSM | 23 mm, 0.8° | | |

CSM tìm đúng vùng, ICP làm mịn.

**Scan Context**: 30 nơi giả lập, quay lại nơi số 7, lệch 0.7 m và xoay 120°. Nơi đúng có $d=0.139$, nơi giống nhì $d=0.743$. Cột dịch 20 múi × 6° = 120°. Đi lệch lối cũ 1, 3, 5 m thì $d$ là 0.19, 0.54, 0.75: quá 3 m là khó nhận ra.

**Một vòng sai trong 5 vòng đúng.** Robot đi 2 vòng quanh ô vuông 5 m, 41 pose. Thêm một cạnh nói "pose 30 trùng pose 2", trong khi thực tế cách 5 m. 12 lần chạy:

| Kernel cho cạnh đóng vòng | RMS | Tệ nhất | Trọng số của cạnh sai |
|---|---|---|---|
| Không (`None` của repo A) | **2479 mm** | 2944 mm | 1 |
| Huber, $c=1.345$ | 245 mm | 413 mm | 0.004 |
| Cauchy, $c=2.385$ | **116 mm** | 247 mm | 0.00005 |
| Cauchy, $c=0.5$ | 325 mm | 616 mm | 0.000002 |
| Không có cạnh sai | 119 mm | | |
| Chỉ odometry | 431 mm | | |

- Không có kernel: **một** cạnh sai làm bản đồ tệ hơn 6 lần so với không đóng vòng.
- Cauchy với $c$ quá nhỏ buông cả cạnh đúng.
- $\chi^2$ của cạnh sai là 113 307, so với ngưỡng 16.3: phép kiểm tra trước đã đủ để loại nó.

**Ba vòng sai cùng kể một chuyện.** Dãy kệ giống nhau làm robot nhầm cùng một kiểu ba lần: ba cạnh sai, lệch 5 m, **hợp nhau hoàn toàn**. RMS (tệ nhất) theo mm, 12 lần chạy:

| Nhiễu hướng mỗi bước, vòng đúng / sai | Không kernel | Huber | Cauchy | Tập hợp nhau lớn nhất | Odometry |
|---|---|---|---|---|---|
| 0.02 rad, 5 / 3 | 2069 | 161 (299) | **116** (247) | 119 (247) | 431 |
| 0.05 rad, 3 / 3 | 3336 | 1994 (2204) | 363 (563) | **347** (514) | 990 |
| 0.15 rad, 3 / 3 | 4004 | 2842 (3465) | 1646 (**4216**) | **982** (1500) | 2805 |
| 0.02 rad, **2 / 3** | 2584 | 2195 (2349) | **203** (387) | 3774 (3895) | 431 |

- Odometry tốt: Cauchy là đủ, vì cạnh đúng có phần dư nhỏ ngay từ đầu.
- Odometry tệ: Cauchy có lần buông **cả** cạnh đúng, sai 4.2 m. Tập hợp nhau không phụ thuộc phỏng đoán đầu nên ổn định hơn.
- Vòng sai **đông hơn** vòng đúng: tập lớn nhất là tập sai. Phải ghép với cổng $\chi^2$ so với odometry. Không phương pháp nào đúng một mình.

Repo A để `ceres_loss_function: None` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:9`). Plugin Ceres của SLAM Toolbox nhận thêm `HuberLoss` và `CauchyLoss`. Đề xuất cho nhà xưởng nhiều kệ giống nhau: `HuberLoss` `[Đề xuất mới - chưa có trong repo gốc]`.

**Ghép cả hệ.** Phòng của [chương 3](03_lidar_deskew.md#31-ky-hieu-frame-va-tham-so), 2 vòng, odometry sai 2 % quãng đường và 3 % góc:

| | Vị trí RMS | Pose cuối | Ô bị chiếm (tường thật: 436) | Nằm sát tường thật |
|---|---|---|---|---|
| Odometry | 420 mm | 435 mm | 1172 | 33 % |
| Sau tối ưu, 150 pose, 14 đóng vòng | **38 mm** | **9 mm** | 855 | 92 % |
| Pose thật | 0 | 0 | 729 | 100 % |

Dùng `--pgm` để thấy bằng mắt: bản đồ odometry là hai căn phòng xoay lệch chồng lên nhau, bản đồ sau tối ưu là một phòng.

### 04.4.6. Bẫy hay gặp

- **Hạ ngưỡng điểm để "đóng vòng nhiều hơn".** Đóng vòng sai tốn hơn bỏ sót một vòng rất nhiều.
- **Cửa sổ tìm nhỏ hơn mức trôi.** Repo A tìm ứng viên trong 3 m (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:39`). Trôi 3° trên hành lang 60 m đã là 3.1 m.
- **Tin vào số đông.** Ba vòng sai giống nhau thắng hai vòng đúng. Nơi có cấu trúc lặp lại cần thêm nguồn khác: mã QR ở đầu mỗi dãy kệ là đủ.
- **Đặt kernel cho cả cạnh odometry.** Khi có căng thẳng, bộ tối ưu buông odometry thay vì cạnh sai. Chỉ đặt cho cạnh đóng vòng.
- **Đứng yên vẫn đóng vòng.** So với pose vừa đi qua luôn khớp và không thêm thông tin. Phải bỏ qua các pose gần theo thời gian (`gap` trong code).

### 04.4.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao branch and bound cho đúng nghiệm của vét cạn, không phải nghiệm gần đúng?</summary>

Một khối chỉ bị bỏ khi cận trên của nó nhỏ hơn một điểm **thật** đã tìm được. Mọi pose trong khối có điểm không vượt cận trên, nên không pose nào bị bỏ có thể tốt hơn nghiệm.
</details>

<details markdown="1">
<summary markdown="span">2. Kho có 10 dãy kệ giống hệt nhau. Scan Context có giúp không?</summary>

Không, vì các dãy cho ma trận gần như nhau. Cần thông tin khác: mã QR, WiFi, cường độ phản xạ, hoặc giới hạn ứng viên theo $\Sigma_{path}$. Khi trôi nhỏ hơn nửa khoảng cách giữa hai kệ thì kiểm tra $\chi^2$ phân biệt được.
</details>

<details markdown="1">
<summary markdown="span">3. Cạnh sai có lỗi 5 m, Ω = 1111 trên mỗi trục. Tính trọng số Cauchy với c = 2.385.</summary>

$s^2=5^2\cdot1111=27\,775$. $w=\frac{1}{1+27\,775/5.69}=2.0\cdot10^{-4}$. Trong bảng trên $w$ nhỏ hơn vì cạnh đó còn sai cả hướng.
</details>

## 04.5. Giải phẫu ba hệ thống thực tế {#systems}

### 04.5.1. Tại sao cần

Tên tham số trong file YAML chỉ có nghĩa khi biết nó thuộc khối nào. Ba hệ thống dưới đây ghép cùng những viên gạch của mục 04.1 đến 04.4 theo ba cách khác nhau.

### 04.5.2. Hình dung

- **SLAM Toolbox** giữ **ảnh chụp**: mỗi vòng quét đã nhận là một nút, bản đồ được vẽ lại từ tất cả các ảnh.
- **Cartographer** giữ **mảnh ghép**: gom vài chục vòng quét thành submap cứng, rồi xếp các mảnh.
- **FAST-LIO** giữ **trạng thái hiện tại** và một đám mây điểm: bám rất nhanh, bản thân nó không đóng vòng.

=== "SLAM Toolbox"

    ```mermaid
    flowchart TB
        subgraph F["Front-end: mỗi vòng quét"]
            direction LR
            S["/scan + TF odom"] --> G{"Đi 0.2 m<br/>hoặc quay 0.1 rad?"}
            G -- "có" --> M["CorrelateScan<br/>với các scan vừa qua"]
            M --> E["AddEdges<br/>scan trước, chuỗi gần"]
        end
        subgraph B["Back-end: khi đóng vòng, khi vẽ"]
            direction LR
            L["TryCloseLoop<br/>chuỗi cũ trong 3 m"] --> C["Ceres<br/>sparse Cholesky"]
            C --> P["Đếm hit/pass lại<br/>từ mọi scan"]
            P --> O["/map, map → odom"]
        end
        F --> B
    ```

=== "Cartographer"

    ```mermaid
    flowchart TB
        subgraph F["Local SLAM"]
            direction LR
            S["Scan, IMU, odom"] --> C["Ceres scan matcher<br/>với submap cũ hơn"]
            C --> M["Motion filter<br/>5 s, 0.2 m, 1°"]
            M --> I["Ghi vào 2 submap<br/>gối nhau 90 scan"]
        end
        subgraph B["Global SLAM"]
            direction LR
            D["Branch and bound<br/>scan với submap đã đóng băng"] --> G["Tối ưu mỗi 90 nút<br/>Huber"]
            G --> O["Bản đồ, TF"]
        end
        F --> B
    ```

=== "FAST-LIO"

    ```mermaid
    flowchart LR
        I["IMU 100 Hz+"] --> F["Lan truyền tới<br/>trạng thái, P"]
        F --> B["Lan truyền ngược<br/>khử méo từng điểm"]
        L["Điểm LiDAR"] --> B
        B --> K["Tìm mặt phẳng gần nhất<br/>trong bản đồ"]
        K --> E["EKF lặp"]
        E -- "chưa hội tụ" --> K
        E --> M["Thêm điểm vào bản đồ"]
        M --> F
    ```

### 04.5.3. Giải phẫu

**SLAM Toolbox (Karto).** Tham số của repo A trong `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml`:

| Khối | Tham số và dòng | Ý nghĩa |
|---|---|---|
| Nhận scan | `minimum_travel_distance` 0.2 (33), `minimum_travel_heading` 0.1 (34) | Khoảng cách giữa hai nút |
| Khớp cục bộ | `correlation_search_space_dimension` 0.5 (46), `..._resolution` 0.01 (47), `..._smear_deviation` 0.1 (48) | Cửa sổ CSM và độ nhòe (m) |
| Chuỗi | `scan_buffer_size` 10 (35), `link_scan_maximum_distance` 1.5 (38) | Khớp với bao nhiêu scan, nối scan gần |
| Đóng vòng | `loop_search_maximum_distance` 3.0 (39), `loop_match_minimum_chain_size` 10 (41), `loop_match_minimum_response_fine` 0.45 (44), `loop_search_space_dimension` 8.0 (50) | Tìm đâu, cần chuỗi dài bao nhiêu, ngưỡng điểm |
| Tối ưu | `ceres_linear_solver` (5), `ceres_loss_function` (9) | Mục 04.3 và 04.4 |
| Vẽ | `resolution` 0.05 (22), `min_pass_through` 2 (63), `occupancy_threshold` 0.1 (64) | Mục 04.1 |

- Đơn vị của nút là **từng vòng quét**, nên sau tối ưu có thể vẽ lại bản đồ chính xác, đổi lại phải lưu mọi vòng quét.
- Trên TF: nó phát `map → odom` và đọc `odom → base_footprint`, giống vai trò của AMCL. Không chạy cả hai cùng lúc.
- Đồ thị lưu lại được, nên repo A dùng chính nó để định vị khi không có encoder (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam.launch.py:51-53`).
- Tài liệu buổi 10 của repo A ghi ngưỡng quay 0.2 rad (`_references/esp32-4wd-amr-ros2-humble/buoi/buoi10_slam_ve_ban_do.md:61`), nhưng file YAML đặt 0.1. Lấy YAML làm chuẩn.

**Cartographer.** Giá trị mặc định đọc từ `pose_graph.lua` và `trajectory_builder_2d.lua` bản 2.0.0:

- **Submap** là lưới xác suất. Mỗi vòng quét ghi vào **hai** submap: cái cũ dùng để khớp, cái mới đang được nạp. Khi cái mới đủ `num_range_data` (90) vòng quét, cái cũ đóng băng và cái mới thay chỗ nó. Một submap hoàn chỉnh vì vậy chứa 180 vòng quét.
- **Khớp cục bộ** là bài toán phi tuyến trên ảnh nội suy mượt, có hai lò xo giữ gần phỏng đoán đầu:

    $$
    \min_{T}\ w_o\sum_i\big(1-\mathcal S(T\mathbf p_i)\big)^2+w_t\|\mathbf t-\mathbf t_0\|^2+w_r(\theta-\theta_0)^2
    $$

    với trọng số 1, 10, 40. Hai lò xo này cứu nó trong hành lang (mục 03.8), và cũng làm nó tin odometry sai.

- **Đóng vòng** bằng đúng branch and bound của mục 04.4: cửa sổ 7 m và 30°, độ sâu 7, nhận khi điểm từ 0.55.
- **Tối ưu** mỗi 90 nút, biến gồm cả pose của nút và của submap, Huber với `huber_scale` 10.
- **Cập nhật ô** nhân odds bằng bảng tra trên số nguyên 16 bit, kẹp $p$ trong $[0.1,0.9]$: cùng toán với log-odds. Hit 0.55 nhân odds với 1.222, miss 0.49 nhân 0.961. Từ 0.5 lên 0.9 cần 11 hit.

**FAST-LIO.** Trạng thái là pose, vận tốc, bias gyro, bias accelerometer, trọng lực: 18 biến sai số ([FAST-LIO2](https://arxiv.org/abs/2107.06829) thêm 6 biến ngoại tham số LiDAR-IMU thành 24). Mỗi điểm LiDAR cho một số dư điểm tới mặt phẳng $r_i=\mathbf n_i^\top(T\mathbf p_i)+d_i$ (m).

*Khó khăn 1: hàng nghìn phép đo.* Công thức Kalman thường nghịch đảo $S$ cỡ $m\times m$. Từ đẳng thức

$$
(H^\top R^{-1}H+P^{-1})\,PH^\top=H^\top R^{-1}(HPH^\top+R)
$$

nhân nghịch đảo hai phía:

$$
\boxed{K=PH^\top(HPH^\top+R)^{-1}=(H^\top R^{-1}H+P^{-1})^{-1}H^\top R^{-1}}
$$

Vế phải chỉ nghịch đảo ma trận cỡ **số trạng thái** (18), và $H^\top R^{-1}H$ cộng dồn từng điểm một.

*Khó khăn 2: phi tuyến.* EKF tuyến tính hóa một lần tại phỏng đoán từ IMU. EKF **lặp** tuyến tính hóa lại tại nghiệm vừa tìm được, và nhớ khoảng cách tới phỏng đoán ban đầu $\boldsymbol\delta_0=\operatorname{Log}(T_0^{-1}T)$:

$$
\boldsymbol\delta=-K\mathbf r-(I-KH)J^{-1}\boldsymbol\delta_0,\qquad J=J_r^{-1}(\boldsymbol\delta_0),\quad P_k=J^{-1}PJ^{-\top}
$$

Đây chính là Gauss–Newton cho bài toán $\|\boldsymbol\delta_0\|^2_{P^{-1}}+\sum r_i^2/\sigma^2$. Có test xác nhận gradient bằng 0 tại điểm dừng.

*Dự đoán bằng IMU.* Giữa hai vòng quét, mỗi mẫu gyro $\tilde{\boldsymbol\omega}$ (rad/s) và accelerometer $\tilde{\mathbf a}$ (m/s²) đẩy trạng thái đi $\Delta t$. Đặt $\mathbf a=\tilde{\mathbf a}-\mathbf b_a$, $\boldsymbol\omega=\tilde{\boldsymbol\omega}-\mathbf b_g$:

$$
R^+=R\operatorname{Exp}(\boldsymbol\omega\Delta t),\qquad
\mathbf v^+=\mathbf v+(R\mathbf a+\mathbf g)\Delta t,\qquad
\mathbf p^+=\mathbf p+\tfrac12(\mathbf v+\mathbf v^+)\Delta t
$$

Sai số hướng đặt bên phải, $R_{true}=R\operatorname{Exp}(\delta\boldsymbol\theta)$. Thay vào phương trình vận tốc, giữ bậc nhất và dùng $[\delta\boldsymbol\theta]_\times\mathbf a=-[\mathbf a]_\times\delta\boldsymbol\theta$:

$$
\boxed{\begin{aligned}
\delta\boldsymbol\theta^+&=\operatorname{Exp}(-\boldsymbol\omega\Delta t)\,\delta\boldsymbol\theta-J_r(\boldsymbol\omega\Delta t)\,\Delta t\,\delta\mathbf b_g\\
\delta\mathbf v^+&=\delta\mathbf v-R[\mathbf a]_\times\Delta t\,\delta\boldsymbol\theta-R\,\Delta t\,\delta\mathbf b_a+\Delta t\,\delta\mathbf g\\
\delta\mathbf p^+&=\delta\mathbf p+\tfrac{\Delta t}2(\delta\mathbf v+\delta\mathbf v^+)
\end{aligned}}
$$

Dòng đầu đã có ở [ESKF, mục 03.5](03_estimation_localization.md#eskf). Dòng hai là chỗ nguy hiểm: xe đứng yên có $\lVert\mathbf a\rVert=g$, nên sai hướng 1° lập tức thành gia tốc ma $9.81\sin1°=0.17$ m/s².

*Tightly-coupled nghĩa là gì.* **Loosely**: chạy scan matching trước, được một pose, rồi trộn pose đó với IMU. **Tightly**: từng số dư $r_i$ vào thẳng bộ lọc, IMU là prior. Khác nhau khi hình học thiếu ràng buộc. Trong hành lang, scan matching riêng lẻ không có nghiệm duy nhất, nên cách loosely phải bỏ cả vòng quét hoặc nhận một pose bịa. Cách tightly dùng đủ các hướng đo được, còn hướng dọc hành lang tự động do IMU giữ, vì $H^\top R^{-1}H$ bằng 0 theo hướng đó và công thức trong khung trả về đúng prior.

*Khó khăn 3: xe di chuyển trong lúc quét.* Lan truyền ngược từ IMU đưa từng điểm về cuối vòng quét: cùng ý với [de-skew ở mục 3.5](03_lidar_deskew.md#deskew), nhưng dùng IMU thay cho encoder.

### 04.5.4. Mã giả và code

```text
function LIO_UPDATE(T0, P, points):                      # after IMU propagation and de-skew
    T <- T0
    repeat:
        for each point: find nearest plane (n, d) at T p
        r, H <- point-to-plane residuals and Jacobian at T
        K <- (H'H / s^2 + Pk^-1)^-1 H' / s^2             # inverts 18 x 18, not m x m
        T <- T Exp(-K r - (I - K H) J^-1 Log(T0^-1 T))
    until converged
    P <- (I - K H) Pk;  add points to the map
```

=== "EKF lặp"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:iekf"
    ```

=== "Dự đoán bằng IMU, 18 biến"

    ```python title="docs/scripts/slam_occupancy_posegraph.py"
    --8<-- "docs/scripts/slam_occupancy_posegraph.py:imustate"
    ```

Code EKF lặp là bản rút gọn: 6 trạng thái, biết sẵn điểm nào thuộc mặt nào. Hệ thật phải tìm mặt phẳng gần nhất ở mỗi vòng lặp.

**Độ phức tạp**: `iterated_ekf` $O(m\,n^2+n^3)$ mỗi vòng lặp.

### 04.5.5. Ví dụ số

**EKF một lần và EKF lặp**, 300 điểm trên 6 mặt của nhà xưởng 10 × 8 × 3 m, nhiễu 2 cm, phỏng đoán lệch 0.3 m mỗi trục:

| Lệch hướng mỗi trục | EKF một lần | EKF lặp 5 lần |
|---|---|---|
| 2° | 11.9 mm, 0.07° | 4.0 mm, 0.06° |
| 10° | 83.7 mm, 1.9° | 3.8 mm, 0.07° |
| 30° | 745 mm, 23° | 3.4 mm, 0.07° |

**Hai dạng của độ lợi Kalman**, 18 trạng thái, đo trên máy tính:

| Số điểm | Nghịch đảo $m\times m$ | Nghịch đảo $18\times18$ | Lệch nhau |
|---|---|---|---|
| 300 | 2.2 ms | 0.17 ms | $10^{-12}$ |
| 1200 | 29 ms | 0.57 ms | $3\cdot10^{-12}$ |
| 3000 | 206 ms | 1.1 ms | $9\cdot10^{-12}$ |

**IMU tự chạy được bao lâu.** Lệch vị trí do sai hướng $\theta$ là $\frac12g\sin\theta\,t^2$:

| Sai hướng | 0.1 s (LiDAR 10 Hz) | 1 s | 10 s |
|---|---|---|---|
| 1° | 0.9 mm | 86 mm | **8.6 m** |
| 0.1° | 0.09 mm | 8.6 mm | 0.86 m |

IMU là cầu nối tuyệt vời giữa hai vòng quét và vô dụng sau vài giây.

**Hành lang, tightly-coupled.** Nhà xưởng ở trên, bỏ hai bức tường đầu. Prior lệch 5 cm mỗi trục, $\sigma=5$ cm:

| | Sai số $(x,y,z)$ sau cập nhật | $\sigma$ tự báo | Trị riêng nhỏ nhất của $H^\top H/m$ |
|---|---|---|---|
| Đủ sáu mặt | $(-1.0,-1.0,0.3)$ mm | 1.0, 1.0, 1.0 mm | 0.33 |
| Hành lang dọc $x$ | $(\mathbf{50},-1.0,0.3)$ mm | **50**, 1.0, 1.0 mm | 0 |

Hướng $x$ giữ nguyên prior và bộ lọc **biết** là mình không biết. Ví dụ này dùng pháp tuyến đúng tuyệt đối. Pháp tuyến ước lượng từ điểm nhiễu tạo ràng buộc giả như ở [mục 03.8.5](03_estimation_localization.md#scan-matching), và tightly-coupled không tự chữa được lỗi đó: vẫn phải kiểm tra trị riêng.

**`slam_toolbox` thật với tham số của repo A.** Robot giả lập đi 2 vòng trong phòng 6 m × 4 m, odometry sai 2 % và 3 %:

| | Vị trí cuối | Hướng cuối | Nút | Cạnh |
|---|---|---|---|---|
| Odometry | 370 mm | 21.6° | | |
| SLAM Toolbox, tham số repo A | **12 mm** | **0.2°** | 106 | 105 |
| Như trên, tắt `do_loop_closing` | 12 mm | 0.2° | 106 | 105 |
| Như trên, bật đóng vòng, `loop_search_maximum_distance` 1.0 | 5 mm | 0.4° | 106 | 166 |

Bản đồ có 639 ô bị chiếm (599 ở dòng cuối), 100 % nằm sát tường thật. Đọc hai cột cuối:

- 106 nút với 105 cạnh là một **chuỗi**: với tham số của repo A, node **không đóng vòng lần nào**, dù xe đã đi 2 vòng. Tắt `do_loop_closing` vì thế cho đúng cùng kết quả.
- Lý do: trước khi tìm vòng, Karto lấy các scan nối với scan hiện tại qua đồ thị và nằm trong `loop_search_maximum_distance` (hàm `FindNearLinkedScans`), rồi loại chúng khỏi danh sách ứng viên. Phòng 6 m × 4 m nằm gần trọn trong bán kính 3 m. Giảm còn 1 m thì có thêm 61 cạnh.
- Bản đồ vẫn đúng vì LiDAR luôn thấy đủ bốn tường: khớp với các scan gần đã giữ được pose. Bán kính 3 m hợp với nơi rộng hơn, không phải với một phòng.

**Chạy lâu hơn thì khác hẳn.** Cùng node, 10 vòng (110 m), odometry cuối lệch 1.6 m và 108°:

| | Vị trí cuối | Hướng cuối | Nút, cạnh | Ô nằm sát tường thật |
|---|---|---|---|---|
| Tham số repo A | 75 mm | 1.22° | 527, 526 | 76 % |
| `loop_search_maximum_distance` 1.0 | **6 mm** | **0.30°** | 500, 2541 | 100 % |

Sau 2 vòng hai cấu hình gần như nhau (12 và 5 mm). Sau 10 vòng, chuỗi không đóng vòng trôi dần và tường bắt đầu dày lên. Đề xuất cho phòng nhỏ: giảm còn 1.0 `[Đề xuất mới - chưa có trong repo gốc]`, mới thử trên robot giả lập.

### 04.5.6. Bẫy hay gặp

- **Đổi hệ SLAM để chữa odometry tệ.** Cả ba đều cần phỏng đoán đầu tốt. Hiệu chỉnh [bánh xe](01_diff_drive_odometry.md#calibration) và dấu của LiDAR trước.
- **Tưởng `do_loop_closing: true` là có đóng vòng.** Đếm cạnh trên `/slam_toolbox/graph_visualization`: số cạnh bằng số nút trừ 1 nghĩa là chưa có vòng nào.
- **Chạy SLAM Toolbox và AMCL cùng lúc.** Hai node cùng phát `map → odom`.
- **Cartographer 2D không có IMU mà quên khai.** Đặt `use_imu_data = false`; nếu không, node đứng chờ IMU.
- **Dùng LIO với IMU không đồng bộ giờ.** Lệch 10 ms khi quay 1 rad/s là 0.6°, đủ làm điểm ở 10 m lệch 10 cm.
- **Tưởng FAST-LIO đóng vòng.** Đó là odometry rất tốt. Muốn đóng vòng phải ghép thêm Scan Context và pose graph.

### 04.5.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Repo A có dùng được FAST-LIO không?</summary>

Không. LDS-006 là LiDAR 2D 4.8 Hz, xe chưa có IMU. FAST-LIO cần LiDAR 3D có mốc thời gian từng điểm và IMU từ khoảng 100 Hz.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao Cartographer ghi mỗi vòng quét vào hai submap?</summary>

Để submap mới không bắt đầu từ trống rỗng. Khi submap cũ đóng băng, submap đang mở đã có một nửa nội dung, nên khớp cục bộ luôn có đủ tường để bám.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao SLAM Toolbox lưu cả .posegraph lẫn .pgm?</summary>

`.pgm` là ảnh cuối cho AMCL và Nav2: không sửa tiếp được. `.posegraph` với `.data` giữ các nút, cạnh và vòng quét gốc, nên vẽ tiếp hoặc định vị bằng scan matching được. Script của repo A lưu cả hai (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/save_map.sh:9,13`).
</details>

## 04.6. Chọn hệ SLAM {#choose}

### 04.6.1. Tại sao cần

Đổi hệ SLAM giữa dự án tốn hàng tuần. Phần lớn lựa chọn được quyết định bởi **cảm biến đang có**, không phải bởi độ chính xác trong bài báo.

### 04.6.2. Hình dung

```mermaid
flowchart TB
    A{"LiDAR?"} -->|"2D"| B{"Diện tích và máy tính?"}
    A -->|"3D + IMU"| C["LiDAR-Inertial<br/>FAST-LIO2 + đóng vòng"]
    B -->|"một tầng, mặc định của Nav2"| D["SLAM Toolbox"]
    B -->|"rất lớn, có IMU,<br/>chịu chỉnh file Lua"| E["Cartographer 2D"]
    A -->|"không có"| F["Camera hoặc mã QR"]
```

### 04.6.3. Giải phẫu

| | Bộ lọc hạt (GMapping) | SLAM Toolbox | Cartographer 2D | FAST-LIO2 |
|---|---|---|---|---|
| Kiểu | RBPF | Pose graph | Pose graph trên submap | EKF lặp |
| Cảm biến | LiDAR 2D + odometry | LiDAR 2D + odometry | LiDAR 2D, IMU và odometry tùy chọn | LiDAR 3D + IMU |
| Khớp cục bộ | Từng hạt | CSM | Ceres, CSM tùy chọn | Điểm tới mặt phẳng |
| Đóng vòng | Ngầm, qua trọng số hạt | CSM theo chuỗi | Branch and bound với submap | Không |
| Sửa lại quá khứ | Không | Có | Có | Không |
| Bộ nhớ lớn theo | Hạt × diện tích | Số vòng quét | Diện tích | Số điểm giữ lại |
| Ô của bản đồ | Mỗi hạt một lưới | Tỉ số hit/pass | Odds 16 bit | Đám mây điểm |
| Trong sách | Bản landmark, mục 04.2 | Đã chạy node thật | Chỉ đọc cấu hình | Bản rút gọn, mục 04.5 |

**Theo CPU, tần số và RAM.** Đo trên Xeon 2.8 GHz, một nhân, node C++ của gói RoboStack Humble, LiDAR 360 tia 4.8 Hz. Raspberry Pi chậm hơn vài lần, chưa đo.

| Việc | CPU | RAM | Tần số | Chạy ở đâu |
|---|---|---|---|---|
| Vẽ lưới khi đã biết pose, phòng 7 m x 5 m, ô 5 cm | 360 tia x dưới 160 ô, chỉ cộng số nguyên | 14 kB (`int8`) | 5 Hz | ESP32 cũng được (ước lượng, chưa đo) |
| FastSLAM landmark, 100 hạt | $O(nz)$ | dưới 1 MB | 10 Hz | Raspberry Pi |
| RBPF lưới, 30 hạt, 50 m x 50 m, ô 5 cm | Scan matching cho từng hạt | 30 MB (`int8`) đến 120 MB (`float32`) | 1-5 Hz | PC |
| SLAM Toolbox, repo A, 2 vòng | **4.3 %** một nhân | 49 MB, phần riêng 17 MB | 4.8 Hz | Raspberry Pi 4, PC |
| SLAM Toolbox, 10 vòng, 527 nút | 3.7 % | 59 MB, tăng **25 kB mỗi nút** | 4.8 Hz | như trên |
| Như trên, bật đóng vòng bán kính 1 m, 2541 cạnh | **13 %** | 61 MB | 4.8 Hz | như trên |
| Tối ưu pose graph 1000 nút, 50 vòng | 0.07 s mỗi bước (Python, thưa) | 3295 khối $6\times6$: 0.9 MB (`float64`) | khi đóng vòng | PC |
| [AMCL](04_amcl.md#461-o-phuc-tap) 500 đến 2000 hạt | 1.5 % đến 3.3 % | [mục 03.10](03_estimation_localization.md#choose) | theo quãng đường | Raspberry Pi, PC |
| Cập nhật kiểu FAST-LIO, 1200 điểm, 18 biến | 0.6 ms mỗi vòng lặp cho độ lợi (Python), **chưa kể** tìm mặt phẳng | bản đồ điểm 3D | 10 Hz | PC, Jetson; chưa chạy hệ thật |

**Theo môi trường thực tế:**

| Môi trường | Rủi ro chính | Cấu hình nên bắt đầu |
|---|---|---|
| Một phòng, văn phòng nhỏ | Không đóng vòng lần nào | SLAM Toolbox, `loop_search_maximum_distance` 1 m |
| Hành lang dài | Trượt dọc, bản đồ ngắn lại | Odometry đã hiệu chỉnh, giảm tốc, quay lại đầu hành lang để đóng vòng |
| Kho nhiều kệ giống nhau | Đóng vòng sai hàng loạt | Kernel Huber hoặc Cauchy, ngưỡng điểm cao, mã QR đầu dãy |
| Đông người lúc vẽ | Bóng ma | Vẽ ngoài giờ; nếu không được thì chọn hệ cộng log-odds có kẹp |
| Vài nghìn m², nhiều tầng | Đồ thị và RAM lớn | Chia bản đồ theo khu, chế độ chỉ định vị khi vận hành |
| Ngoài trời, dốc, gồ ghề | Mặt quét 2D cắt xuống đất | LiDAR 3D và IMU |
| Kính, inox, vật đen | Mất tia, tường ma | Dán băng che lúc vẽ, thêm vùng cấm bằng tay |

### 04.6.4. Quy trình chọn

```text
1. list sensors, rates, time synchronisation
2. drive one loop, record a rosbag
3. run the candidate with default parameters on the bag
4. measure: end pose error, wall thickness, CPU, RAM
5. only then tune, one parameter at a time
```

### 04.6.5. Ví dụ số

**Repo A**: LiDAR 2D 4.8 Hz, tầm 8 m, encoder, không IMU. SLAM Toolbox là lựa chọn đúng. Giả sử đi 0.25 m/s, thêm nút mỗi 0.2 m: 0.8 s một nút, 1125 nút sau 15 phút. Với kết quả ở mục 04.3, đồ thị cỡ này giải dưới 0.1 s ngay cả bằng Python.

**Repo B**: 224 lỗ trên sàn, mã QR mỗi 0.8 m, không LiDAR (`_references/sorting-robot-sim/docs/bao_cao/main.tex:124,127,129`). Bản đồ biết trước, nên **không cần SLAM**.

### 04.6.6. Bẫy hay gặp

- **So hai hệ trên hai lần chạy khác nhau.** Dùng cùng một rosbag.
- **Chỉ nhìn bản đồ đẹp.** Đo khoảng cách thật giữa hai bức tường xa nhất rồi so với bản đồ: sai số tỉ lệ không hiện ra trong RViz.
- **Vẽ bản đồ và chạy sản xuất cùng một node.** Vẽ xong thì lưu, rồi chuyển sang định vị. Bản đồ tiếp tục đổi lúc robot đang giao hàng là nguồn lỗi khó tìm.

### 04.6.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bản đồ thẳng, đẹp, nhưng hành lang 30 m đo được 29.1 m. Lỗi ở đâu?</summary>

Tỉ lệ sai 3 %, đều và không méo: gần như chắc là bán kính bánh. Trong hành lang, scan matching không ràng buộc hướng dọc ([mục 03.8](03_estimation_localization.md#scan-matching)), nên chiều dài hoàn toàn do odometry quyết định. Hiệu chỉnh $r$.
</details>

<details markdown="1">
<summary markdown="span">2. Khi nào nên dùng bộ lọc hạt thay vì đồ thị?</summary>

Khi cần nhiều giả thuyết cùng lúc và khu vực nhỏ, ví dụ định vị toàn cục trên bản đồ có sẵn: đó là AMCL. Để **vẽ** bản đồ có vòng lớn thì dùng đồ thị.
</details>

<details markdown="1">
<summary markdown="span">3. Robot tuần tra 8 giờ, mỗi 0.2 m một nút, 0.3 m/s. Có để SLAM Toolbox chạy ở chế độ vẽ cả ngày không?</summary>

$0.3\cdot28\,800/0.2=43\,200$ nút. Với 25 kB mỗi nút là khoảng 1.1 GB, và bản đồ còn bị sửa liên tục. Vẽ xong thì lưu, rồi chạy AMCL hoặc chế độ định vị.
</details>

## Nguồn

**Code và cấu hình đã đọc hoặc chạy**

- Repo A: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:4-64`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam.launch.py:51-92`, `_references/esp32-4wd-amr-ros2-humble/buoi/buoi10_slam_ve_ban_do.md:61,85`.
- SLAM Toolbox 2.6.10 (gói Humble của RoboStack): chạy node, đọc `Karto.h` (`TraceLine`, `RayTrace`, `UpdateCell`) và `Mapper.h`. [Mã nguồn](https://github.com/SteveMacenski/slam_toolbox), [bài báo JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783).
- Cartographer 2.0.0: đọc `pose_graph.lua`, `trajectory_builder_2d.lua`, `probability_values.h`. [Mã nguồn](https://github.com/cartographer-project/cartographer).
- [GTSAM](https://github.com/borglab/gtsam) 4.3.0: đối chiếu nghiệm của pose graph.

**Bài báo, chỉ tra qua trích đoạn, chưa đọc toàn văn.** Công thức trong chương được dẫn xuất lại và kiểm tra bằng test:

- W. Hess, D. Kohler, H. Rapp, D. Andor, [Real-Time Loop Closure in 2D LIDAR SLAM](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/), ICRA 2016.
- E. Olson, [M3RSM: Many-to-Many Multi-Resolution Scan Matching](https://april.eecs.umich.edu/media/pdfs/olson2015scanmatch.pdf), ICRA 2015.
- G. Kim, A. Kim, [Scan Context](https://ieeexplore.ieee.org/abstract/document/8593953), IROS 2018.
- W. Xu, F. Zhang, [FAST-LIO](https://arxiv.org/abs/2010.08196), 2021; W. Xu và cộng sự, [FAST-LIO2](https://arxiv.org/abs/2107.06829), 2022.

**Khóa học chạy nền**: [ROS2 Nav2 with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/), Edouard Renard. Mới xem trang giới thiệu.
