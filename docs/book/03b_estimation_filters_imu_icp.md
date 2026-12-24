# 03b. Ước lượng trạng thái: Kalman, IMU và scan matching

Không cảm biến nào cho biết thẳng robot đang ở đâu. Encoder trượt, gyro trôi, accelerometer lẫn gia tốc của xe, LiDAR chỉ thấy tường. Chương này xây bộ công cụ để gộp chúng: bộ lọc Kalman và các biến thể, bộ lọc hướng IMU, sai số tích phân và ghép vòng quét (scan matching).

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi con số lấy từ [`estimation_ekf2d.py`](../scripts/estimation_ekf2d.py), với 27 test trong [`test_estimation_ekf2d.py`](../scripts/test_estimation_ekf2d.py).
    - **Đã chạy với phần mềm thật**: node `ekf_node` của `robot_localization` 3.5.5 (gói Humble của RoboStack, không phải Ubuntu 22.04) với đúng file `ekf.yaml` in ở mục 03b.7; Madgwick và Mahony so với thư viện `ahrs`; ICP và GICP so với `small_gicp`; accelerometer đọc từ mô hình MuJoCo của repo B.
    - **Mô phỏng, không phải robot thật**: quỹ đạo, nhiễu encoder, nhiễu và bias IMU là giá trị giả định, ghi rõ ở từng mục.
    - **Ước lượng, chưa đo**: thời gian chạy trên vi điều khiển ở mục 03b.9. Chưa có IMU thật nào được dùng.

```bash
pip install numpy pytest
python3 docs/scripts/estimation_ekf2d.py          # khoảng 40 giây trên máy 4 nhân
python3 -m pytest -q docs/scripts/test_estimation_ekf2d.py   # phần cần ROS 2 tự bỏ qua nếu thiếu
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Chương này thêm gì |
|---|---|---|
| [Odometry, mục 1.3](01_diff_drive_odometry.md#13-odometry-theo-cung-tron) | Công thức cung tròn, sai số Euler và midpoint | Bậc của RK tổng quát, khi nào RK4 có ích |
| [Odometry, mục 1.4](01_diff_drive_odometry.md#14-lan-truyen-covariance) | $P\leftarrow FPF^\top+GQG^\top$ cho $(x,y,\theta)$ | Chứng minh tổng quát, khi nào tuyến tính hóa sai |
| [Odometry, mục 1.5](01_diff_drive_odometry.md#calibration) | Hiệu chỉnh $r$, $L$ | Ước lượng sai số tỉ lệ ngay khi chạy |
| [LiDAR, mục 3.5](03_lidar_deskew.md#deskew) | Khử méo vòng quét | Vòng quét đã khử méo là đầu vào của scan matching |
| [AMCL, mục 4.3.1](04_amcl.md#431-tu-bo-loc-bayes-en-bo-loc-hat) | Công thức Bayes đệ quy, bộ lọc hạt | Nhánh Gauss của cùng công thức đó |
| [Kiến trúc, mục 01.5](01_architecture_dds_tf2.md#geometry) | $\exp$, $\log$ trên $SO(3)$, quaternion | Dùng để viết ESKF |

**Ký hiệu chung** (đơn vị SI):

| Ký hiệu | Ý nghĩa |
|---|---|
| $\mathbf x\in\mathbb R^n$, $P\in\mathbb R^{n\times n}$ | Trạng thái ước lượng và hiệp phương sai của sai số |
| $\mathbf x^-,P^-$ và $\mathbf x^+,P^+$ | Trước và sau khi dùng phép đo |
| $\mathbf z\in\mathbb R^m$, $h(\cdot)$, $H$ | Phép đo, hàm dự đoán phép đo, đạo hàm $\partial h/\partial\mathbf x$ |
| $f(\cdot)$, $F$ | Mô hình chuyển động, đạo hàm $\partial f/\partial\mathbf x$ |
| $Q$, $R$ | Hiệp phương sai nhiễu chuyển động, nhiễu đo. Từ mục 03b.5, $\mathbf R$ in đậm là ma trận quay |
| $\boldsymbol\nu$, $S$, $K$ | Innovation, hiệp phương sai của nó, độ lợi Kalman |
| $[\mathbf a]_\times$ | Ma trận phản đối xứng: $[\mathbf a]_\times\mathbf b=\mathbf a\times\mathbf b$ |

## 03b.1. Bayes, phân phối Gauss và lan truyền hiệp phương sai {#bayes}

### 03b.1.1. Tại sao cần

Hai cảm biến nói hai điều khác nhau thì tin ai? Lấy trung bình là sai khi một bên chính xác gấp 30 lần bên kia. Cần một quy tắc dùng cả **độ chắc chắn** của từng nguồn.

[AMCL](04_amcl.md) trả lời bằng 500 đến 2000 hạt cho 3 biến. Với 15 biến của `robot_localization`, số hạt cần thiết tăng theo hàm mũ. Phân phối Gauss chỉ cần giữ một vector trung bình và một ma trận.

### 03b.1.2. Mental model

Bạn đi trong nhà tối. Mỗi bước chân làm bạn **kém chắc chắn** hơn về vị trí. Mỗi lần chạm tay vào tường, bạn **chắc chắn hơn**. Mọi bộ lọc trong chương đều là vòng lặp hai nhịp này.

```mermaid
flowchart LR
    B["Niềm tin cũ<br/>x, P"] --> P["Dự đoán<br/>P nở ra"]
    U["Encoder, gyro"] --> P
    P --> C["Hiệu chỉnh<br/>P co lại"]
    Z["Phép đo z"] --> C
    C --> B
```

### 03b.1.3. Giải phẫu

**Bộ lọc Bayes** (công thức đã nêu ở [mục 4.3.1](04_amcl.md#431-tu-bo-loc-bayes-en-bo-loc-hat)) gồm hai nhịp:

$$
\underbrace{\overline{\mathrm{bel}}(\mathbf x_t)=\int p(\mathbf x_t\mid\mathbf u_t,\mathbf x_{t-1})\,\mathrm{bel}(\mathbf x_{t-1})\,d\mathbf x_{t-1}}_{\text{dự đoán: cộng mọi đường đi tới }\mathbf x_t},
\qquad
\underbrace{\mathrm{bel}(\mathbf x_t)=\eta\,p(\mathbf z_t\mid\mathbf x_t)\,\overline{\mathrm{bel}}(\mathbf x_t)}_{\text{hiệu chỉnh: nhân rồi chuẩn hóa}}
$$

**Phân phối Gauss** $\mathcal N(\boldsymbol\mu,\Sigma)$ có mật độ

$$
p(\mathbf x)=\frac{1}{\sqrt{(2\pi)^n\det\Sigma}}\exp\!\Big(-\tfrac12\underbrace{(\mathbf x-\boldsymbol\mu)^\top\Sigma^{-1}(\mathbf x-\boldsymbol\mu)}_{\text{bình phương khoảng cách Mahalanobis}}\Big)
$$

- $\Sigma_{ii}$ là phương sai của biến $i$, đơn vị bình phương của biến đó. $\Sigma_{ij}$ cho biết biến $i$ và $j$ sai **cùng nhau** ra sao.
- Khoảng cách Mahalanobis đo "lệch bao nhiêu sigma", không có đơn vị. Bình phương của nó tuân theo $\chi^2_n$.

Gauss đóng kín qua hai nhịp trên nếu mô hình là tuyến tính, nhờ ba tính chất:

1. **Biến đổi tuyến tính.** Với $\mathbf y=A\mathbf x+\mathbf b$, sai số là $\mathbf y-\bar{\mathbf y}=A(\mathbf x-\bar{\mathbf x})$, nên
   $\Sigma_y=E[A(\mathbf x-\bar{\mathbf x})(\mathbf x-\bar{\mathbf x})^\top A^\top]=A\Sigma A^\top$.
2. **Cộng nhiễu độc lập.** Tích chéo có kỳ vọng 0, nên hiệp phương sai cộng với nhau: $\Sigma_y+Q$.
3. **Nhân hai Gauss** được một Gauss. Với một biến: $\frac1{\sigma^2}=\frac1{\sigma_1^2}+\frac1{\sigma_2^2}$ và $\mu=\sigma^2\big(\frac{\mu_1}{\sigma_1^2}+\frac{\mu_2}{\sigma_2^2}\big)$. **Độ chính xác cộng lại**, nên kết quả luôn hẹp hơn cả hai.

**Hàm phi tuyến.** Khai triển Taylor quanh $\bar{\mathbf x}$, với $J=\partial f/\partial\mathbf x$:

$$
f(\mathbf x)\approx f(\bar{\mathbf x})+J(\mathbf x-\bar{\mathbf x})
\quad\Longrightarrow\quad
\boxed{\bar{\mathbf y}\approx f(\bar{\mathbf x}),\qquad\Sigma_y\approx J\Sigma J^\top}
$$

Hai công thức covariance ở mục 1.4 là trường hợp riêng của dòng này. Phần bị bỏ là số hạng bậc hai: trung bình thật của thành phần $i$ lệch thêm khoảng $\tfrac12\operatorname{tr}(\nabla^2f_i\,\Sigma)$. Tuyến tính hóa hỏng khi độ bất định đủ lớn để hàm **cong rõ rệt** trong phạm vi một sigma.

### 03b.1.4. Pseudocode và code

```text
function BAYES_STEP(bel, u, z):
    bel_bar <- push bel through p(x_t | u, x_{t-1})     # predict: wider
    bel     <- bel_bar * p(z | x_t), then normalize     # correct: narrower
```

```python title="docs/scripts/estimation_ekf2d.py"
--8<-- "docs/scripts/estimation_ekf2d.py:gauss"
```

`numeric_jacobian` không dùng trong bộ lọc chạy thật (chậm). Nó là công cụ kiểm tra: mọi Jacobian viết tay trong chương đều được test so với nó.

**Độ phức tạp**: $J\Sigma J^\top$ tốn $O(n^3)$ phép nhân với $n$ biến; Jacobian số tốn $2n$ lần gọi $f$. **Tham số**: `h` khoảng $10^{-6}$ với `float64`; nhỏ hơn nữa thì sai số làm tròn lấn át.

### 03b.1.5. Ví dụ số

**Bayes rời rạc.** Hành lang có 3 ô, cửa ở ô 2. Robot chắc chắn ở ô 1: $\mathrm{bel}=(1,0,0)$. Lệnh "tiến một ô" thành công với xác suất 0.8, đứng yên 0.2. Cảm biến báo "thấy cửa" với xác suất 0.7 khi đứng ở cửa, 0.1 khi không.

1. Dự đoán: $\overline{\mathrm{bel}}=(0.2,\ 0.8,\ 0)$.
2. Báo "thấy cửa": nhân với $(0.1,0.7,0.1)$ được $(0.02,\ 0.56,\ 0)$, tổng $0.58$.
3. Chia cho tổng: $\mathrm{bel}=(0.034,\ 0.966,\ 0)$.
4. Tiến tiếp rồi báo "không thấy cửa": dự đoán $(0.007,0.221,0.772)$, nhân với $(0.9,0.3,0.9)$, chuẩn hóa được $(0.008,\ 0.086,\ 0.906)$.

**Lan truyền phi tuyến.** LiDAR đo $r=3$ m, $\alpha=90°$, $\sigma_r=15$ mm. Đổi sang $(x,y)=(r\cos\alpha,r\sin\alpha)$, Jacobian tại đó là $J=\begin{bmatrix}0&-3\\1&0\end{bmatrix}$, nên $\sigma_x=3\sigma_\alpha$, $\sigma_y=\sigma_r$:

| $\sigma_\alpha$ | Tuyến tính hóa: $\bar y$, $\sigma_x$, $\sigma_y$ | Monte Carlo 200 000 mẫu |
|---|---|---|
| 0.5° | 3.0000, 0.0262, 0.0150 m | 2.9998, 0.0261, 0.0150 m |
| 20° | 3.0000, 1.0472, **0.0150** m | **2.8230**, 0.9858, **0.2436** m |

Với 0.5° hai cột trùng nhau. Với 20°, tuyến tính hóa đặt điểm xa thêm 18 cm và tự tin gấp 16 lần thực tế ở trục $y$.

### 03b.1.6. Bẫy hay gặp

- **Cộng độ lệch chuẩn.** Phương sai mới cộng được. Hai nguồn độc lập 3 mm và 4 mm cho 5 mm, không phải 7 mm.
- **Trộn độ và radian.** $\sigma=0.5$ viết nhầm độ thay cho radian làm phương sai sai $3283$ lần.
- **Dùng một dữ liệu hai lần.** Nhân hai lần cùng một phép đo làm $\Sigma$ co lại như có thêm thông tin. Đây là lỗi khi đưa cả `pose` và `twist` của cùng một odometry vào bộ lọc.
- **Tin $\Sigma$ là sai số thật.** $\Sigma$ là điều bộ lọc **nghĩ**. Nó chỉ đúng khi mô hình nhiễu đúng, và phải kiểm tra bằng NIS, NEES (mục 03b.2 và 03b.3).

### 03b.1.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Hai phép đo độc lập cùng một chiều dài: 2.00 m (σ = 10 mm) và 2.03 m (σ = 20 mm). Kết quả gộp là bao nhiêu?</summary>

Độ chính xác: $1/0.01^2=10000$ và $1/0.02^2=2500$. Trung bình $=(10000\cdot2.00+2500\cdot2.03)/12500=2.006$ m. $\sigma=1/\sqrt{12500}=8.9$ mm, nhỏ hơn cả hai.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao phép dự đoán không bao giờ làm P nhỏ đi do nhiễu, còn phép đo không bao giờ làm P lớn lên?</summary>

Dự đoán cộng thêm $Q\succeq0$. Phép đo cộng thêm thông tin: $(P^+)^{-1}=(P^-)^{-1}+H^\top R^{-1}H$, với số hạng cuối $\succeq0$, nên $P^+\preceq P^-$. Kể cả phép đo rất tệ cũng chỉ làm $P$ giữ nguyên.
</details>

<details markdown="1">
<summary markdown="span">3. Yaw bất định 20° và điểm cách 3 m. Vì sao đám mây điểm thật có hình quả chuối còn Gauss thì không?</summary>

Các điểm thật nằm trên cung tròn bán kính 3 m. $J\Sigma J^\top$ thay cung bằng tiếp tuyến của nó, nên elip dẹt theo tiếp tuyến và không cong theo cung. Muốn đúng hơn: giảm bất định trước khi tuyến tính hóa, dùng UKF (mục 03b.4), hoặc đặt sai số trên $SE(2)$ như [mục 01.5](01_architecture_dds_tf2.md#geometry).
</details>

## 03b.2. Bộ lọc Kalman tuyến tính {#kf}

### 03b.2.1. Tại sao cần

Nhịp hiệu chỉnh của Bayes viết cho nhiều biến và nhiều cảm biến khác đơn vị (m, rad/s) cần một công thức ma trận duy nhất. Kalman cho đúng công thức đó, tối ưu theo nghĩa phương sai nhỏ nhất, với chi phí cố định mỗi bước.

### 03b.2.2. Mental model

Innovation $\boldsymbol\nu$ là **mức ngạc nhiên**: phép đo khác dự đoán bao nhiêu. Độ lợi $K$ là **tỉ lệ nghe theo**: cảm biến càng tốt so với dự đoán thì $K$ càng gần 1.

```mermaid
flowchart LR
    X["x⁻, P⁻"] --> H["Dự đoán phép đo<br/>H x⁻"]
    Z["z, R"] --> N["Ngạc nhiên<br/>ν = z − H x⁻"]
    H --> N
    N --> G{"ν có hợp lý?<br/>NIS dưới ngưỡng"}
    G -- "có" --> U["x⁺ = x⁻ + K ν<br/>P co lại"]
    G -- "không" --> S["Bỏ phép đo"]
```

### 03b.2.3. Giải phẫu

**Mô hình**: $\mathbf x_k=F\mathbf x_{k-1}+\mathbf u_k+\mathbf w_k$ và $\mathbf z_k=H\mathbf x_k+\mathbf v_k$, với $\mathbf w\sim\mathcal N(0,Q)$, $\mathbf v\sim\mathcal N(0,R)$ độc lập với nhau và giữa các bước.

**Dự đoán** dùng thẳng tính chất 1 và 2 của mục 03b.1:

$$
\mathbf x^-=F\mathbf x+\mathbf u,\qquad P^-=FPF^\top+Q
$$

**Hiệu chỉnh.** Tìm $K$ sao cho $\mathbf x^+=\mathbf x^-+K(\mathbf z-H\mathbf x^-)$ có sai số nhỏ nhất.

*Bước 1: sai số sau hiệu chỉnh.* Gọi $\mathbf e=\mathbf x_{true}-\hat{\mathbf x}$. Thay $\mathbf z=H\mathbf x_{true}+\mathbf v$:

$$
\mathbf e^+=\mathbf e^--K(H\mathbf e^-+\mathbf v)=(I-KH)\mathbf e^--K\mathbf v
$$

*Bước 2: hiệp phương sai của nó.* $\mathbf e^-$ và $\mathbf v$ độc lập, nên

$$
\boxed{P^+=(I-KH)P^-(I-KH)^\top+KRK^\top}\qquad\text{(Joseph form, đúng với \textbf{mọi} }K)
$$

*Bước 3: cực tiểu hóa.* Tổng phương sai là $\operatorname{tr}P^+$. Đạo hàm theo $K$ bằng 0:

$$
-2(I-KH)P^-H^\top+2KR=0
\quad\Longrightarrow\quad
\boxed{K=P^-H^\top S^{-1},\qquad S=HP^-H^\top+R}
$$

*Bước 4: dạng ngắn.* Khai triển Joseph: $P^+=(I-KH)P^--\big[P^-H^\top-KS\big]K^\top$. Với $K$ tối ưu, ngoặc vuông bằng 0, còn lại $P^+=(I-KH)P^-$. Dạng ngắn **chỉ đúng khi $K$ đúng tuyệt đối**; mục 03b.3 cho thấy hậu quả.

**Kiểm tra mức ngạc nhiên.** $S$ chính là hiệp phương sai của $\boldsymbol\nu$, nên

$$
\mathrm{NIS}=\boldsymbol\nu^\top S^{-1}\boldsymbol\nu\ \sim\ \chi^2_m
$$

NIS (normalized innovation squared) trung bình phải bằng $m$. Lớn hơn nhiều: bộ lọc quá tự tin. Nhỏ hơn nhiều: $R$ hoặc $Q$ đặt quá rộng. Ngưỡng để **bỏ** phép đo lạ (gating):

| Số chiều $m$ | 95 % | 99 % | 99.9 % |
|---|---|---|---|
| 1 | 3.84 | 6.63 | 10.83 |
| 2 | 5.99 | 9.21 | 13.82 |
| 3 | 7.81 | 11.34 | 16.27 |

### 03b.2.4. Pseudocode và code

```text
predict:  x <- F x + u;  P <- F P F' + Q
update:   nu <- z - H x;  S <- H P H' + R
          if nu' S^-1 nu > gate: return            # reject outlier
          K <- P H' S^-1;  x <- x + K nu
          P <- (I-KH) P (I-KH)' + K R K'
```

```python title="docs/scripts/estimation_ekf2d.py"
--8<-- "docs/scripts/estimation_ekf2d.py:kf"
```

`np.linalg.solve(S, H @ P).T` tránh tính $S^{-1}$: nhanh hơn và ít sai số hơn.

**Độ phức tạp**: dự đoán $O(n^3)$, hiệu chỉnh $O(n^2m+m^3)$ với dạng ngắn, $O(n^3)$ với Joseph viết thẳng. **Tham số**: $R$ lấy từ đo thật khi đứng yên; $Q$ là mức xe có thể lệch khỏi mô hình trong một chu kỳ, chỉnh cho đến khi NIS trung bình gần $m$. **Điều kiện thất bại**: nhiễu có tương quan theo thời gian (bias), mô hình phi tuyến, phép đo ngoại lai không bị chặn.

### 03b.2.5. Ví dụ số

Robot trên hành lang, $x=2.0$ m, $P=0.04$ m² ($\sigma=20$ cm). Encoder báo đi 0.5 m với $Q=0.01$ m². LiDAR báo cách mốc $z=2.6$ m với $R=0.01$ m².

1. $x^-=2.0+0.5=2.5$ m; $P^-=0.04+0.01=0.05$ m².
2. $\nu=2.6-2.5=0.1$ m; $S=0.05+0.01=0.06$ m².
3. NIS $=0.1^2/0.06=0.167<3.84$: dùng được.
4. $K=0.05/0.06=0.833$: nghe LiDAR 83 %, vì phương sai của nó nhỏ hơn 5 lần.
5. $x^+=2.5+0.833\cdot0.1=2.583$ m.
6. $P^+=(1-0.833)\cdot0.05=0.00833$ m², tức $\sigma=9.1$ cm, nhỏ hơn cả LiDAR (10 cm).

### 03b.2.6. Bẫy hay gặp

- **$Q=0$ vì "mô hình chuẩn".** $P$ co về 0, $K\to0$, bộ lọc ngừng nghe cảm biến và trôi mà vẫn báo rất chắc chắn.
- **Bias coi như nhiễu.** Kalman giả định nhiễu trung bình 0 và độc lập từng mẫu. Bias gyro lặp lại y hệt ở mọi mẫu, nên lấy trung bình không làm nó biến mất. Phải đưa bias vào trạng thái.
- **Sai thứ tự thời gian.** Phép đo chụp cách đây 100 ms mà so với trạng thái hiện tại tạo innovation giả $v\cdot0.1$ s.
- **Ngưỡng gating quá chặt.** Bộ lọc lệch một chút là bỏ hết phép đo đúng và không bao giờ về lại được. Đếm số phép đo bị bỏ và cảnh báo khi bỏ liên tiếp.

### 03b.2.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Trong ví dụ, nếu LiDAR báo 3.6 m thay vì 2.6 m thì sao?</summary>

$\nu=1.1$ m, NIS $=1.21/0.06=20.2>10.83$. Xác suất gặp giá trị này khi mô hình đúng nhỏ hơn 0.1 %, nên bỏ. Không gating thì $x^+=3.42$ m: một phép đo sai kéo xe đi 0.9 m.
</details>

<details markdown="1">
<summary markdown="span">2. P và K có phụ thuộc giá trị đo z không?</summary>

Không, với hệ tuyến tính. $P$, $S$, $K$ chỉ phụ thuộc $F,H,Q,R$ nên tính trước được, và hội tụ về hằng số nếu các ma trận này không đổi. Vì vậy $P$ nhỏ **không** chứng minh ước lượng tốt.
</details>

<details markdown="1">
<summary markdown="span">3. NIS trung bình của một cảm biến 2 chiều là 0.3. Nên làm gì?</summary>

Kỳ vọng là 2. Innovation thật nhỏ hơn nhiều so với $S$, tức $R$ hoặc $Q$ khai quá lớn. Giảm $R$ về mức đo được khi đứng yên trước, rồi mới giảm $Q$.
</details>

## 03b.3. Extended Kalman Filter và Joseph form {#ekf}

### 03b.3.1. Tại sao cần

Robot rẽ là hệ phi tuyến: $\dot x=v\cos\theta$. KF không dùng được. Ngoài ra repo A chỉ có encoder, và encoder sai hệ thống khi xoay vì $L$ hiệu dụng khác giá trị nạp trong firmware ([mục 1.5](01_diff_drive_odometry.md#calibration)). Tài liệu của repo A đề xuất thêm IMU và `robot_localization` (`_references/esp32-4wd-amr-ros2-humble/buoi/buoi12_van_hanh_va_trinh_bay.md:63`), chân I2C đã để dành (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/README.md:62`). Bộ lọc dưới đây là phần đó, viết từ đầu: `[Đề xuất mới - chưa có trong repo gốc]`.

### 03b.3.2. Mental model

EKF thay đường cong bằng **tiếp tuyến tại chỗ đang đứng**, rồi chạy KF trên tiếp tuyến đó. Đứng gần đúng chỗ thì tiếp tuyến sát đường cong. Đứng sai xa thì tiếp tuyến chỉ sai hướng.

```mermaid
flowchart LR
    E["Encoder<br/>v, ω·(1+s)"] --> U1["Hiệu chỉnh 2 chiều<br/>có gating"]
    G["Gyro<br/>ω + b"] --> U2["Hiệu chỉnh 1 chiều"]
    P["Dự đoán<br/>cung tròn, F, Q"] --> U2 --> U1
    T["Không có tick 0.5 s"] --> Z["Đứng yên<br/>v = ω = 0"]
    Z --> O
    U1 --> O["x, y, θ, v, ω, b, s"]
    O --> P
```

### 03b.3.3. Giải phẫu

**Trạng thái** $\mathbf x=(x,y,\theta,v,\omega,b,s)$: pose trong `odom` (m, m, rad), twist trong thân xe (m/s, rad/s), bias gyro $b$ (rad/s) và sai số tỉ lệ $s$ của vận tốc góc encoder (không đơn vị).

**Vì sao có $b$ và $s$.** Đó là hai sai số **hệ thống**. Khi xoay, encoder đọc $\omega_{enc}=\frac{L}{L_{fw}}\,\omega=(1+s)\,\omega$; với $L=0.229$ và $L_{fw}=0.223$ m thì $s=0.0269$. Coi chúng là nhiễu trắng thì bộ lọc cứ sai mãi một phía.

**Dự đoán** với $\Delta s=v\,dt$, $\beta=\theta+\frac{\omega\,dt}2$ (midpoint, mục 1.3):

$$
f(\mathbf x)=\begin{bmatrix}x+\Delta s\cos\beta\\y+\Delta s\sin\beta\\\theta+\omega\,dt\\v\\\omega\\b\\s\end{bmatrix},\qquad
F_{1:3}=
\begin{bmatrix}
1&0&-\Delta s\sin\beta&dt\cos\beta&-\frac{dt}2\Delta s\sin\beta&0&0\\
0&1&\Delta s\cos\beta&dt\sin\beta&\frac{dt}2\Delta s\cos\beta&0&0\\
0&0&1&0&dt&0&0
\end{bmatrix}
$$

$F_{1:3}$ là ba hàng đầu của $F=\partial f/\partial\mathbf x$; bốn hàng còn lại ($v,\omega,b,s$) là hàng của ma trận đơn vị. Cột thứ 5 đến từ $\partial\beta/\partial\omega=dt/2$.

**Hiệu chỉnh** dùng đúng công thức KF, chỉ thay $H\mathbf x^-$ bằng $h(\mathbf x^-)$ và $H=\partial h/\partial\mathbf x$ tính tại $\mathbf x^-$:

| Phép đo | $h(\mathbf x)$ | $H$ (các phần tử khác 0) |
|---|---|---|
| Gyro $\omega_z$ | $\omega+b$ | $H_\omega=1,\ H_b=1$ |
| Encoder $(v,\omega_{enc})$ | $\big(v,\ (1+s)\,\omega\big)$ | $H_{1v}=1;\ H_{2\omega}=1+s,\ H_{2s}=\omega$ |
| Đứng yên | $(v,\omega)$ | $H_{1v}=1,\ H_{2\omega}=1$ |

Đọc bảng để thấy **khi nào học được gì**:

- $H_{2s}=\omega$: đi thẳng thì $\omega=0$, không học được $s$. Chỉ học khi quay.
- Gyro đọc tổng $\omega+b$: muốn tách $b$ cần biết $\omega$ từ nguồn khác. Lúc đứng yên biết chắc $\omega=0$.

**Joseph form.** Trong EKF, $K$ không bao giờ đúng tuyệt đối: $H$ là xấp xỉ, `float32` làm tròn, có người kẹp $K$ bằng tay. Joseph form cộng hai số hạng dạng $APA^\top$ và $KRK^\top$. Cả hai **đối xứng và nửa xác định dương với mọi $K$**, nên tổng cũng vậy. Dạng ngắn là một hiệu, và hiệu có thể ra âm.

### 03b.3.4. Pseudocode và code

```text
every dt = 20 ms:
    predict(dt)
    gyro update                                     # h = w + b
    if no encoder tick for 0.5 s: standstill update # v = w = 0
    else: encoder update with gate 13.8             # rejects wheel slip
```

=== "Bộ lọc"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:ekf"
    ```

=== "Dead reckoning và vòng chạy"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:fuse"
    ```

=== "Mô phỏng"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:simulate"
    ```

**Độ phức tạp**: khoảng 2000 phép nhân mỗi chu kỳ với $n=7$, $m=3$ (mục 03b.9).

| Tham số | Giá trị | Cách chọn |
|---|---|---|
| `q_v`, `q_w` | 0.12 m/s/√s, 0.4 rad/s/√s | Để $v,\omega$ kịp đổi theo gia tốc 0.8 m/s² và 2 rad/s² (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:317`) |
| `q_b` | $10^{-4}$ rad/s/√s | Bias trôi chậm; lấy từ Allan variance của IMU thật |
| `sigma_b0` | 2°/s | Mức bias tối đa trong datasheet |
| `sigma_s0` | 0.05 | Sai số tương đối của $L$ sau hiệu chỉnh thô |
| `gate` | 13.8 | $\chi^2_2$ mức 99.9 % |

### 03b.3.5. Ví dụ số

**Học bias bằng tay.** Robot đứng yên. Xét hai biến $(\omega,b)$ với $P=\operatorname{diag}(0.1^2,\ 0.0349^2)$, tức $\sigma_b=2°$/s. Gyro ($\sigma=0.003$ rad/s) đọc 0.014 rad/s.

1. Gyro, $H=[1\ \ 1]$: $S=0.01+0.001218+0.000009=0.011227$; $K=(0.8907,\ 0.1085)$.
2. $\omega=0.01247$, $b=0.00152$ rad/s. Bộ lọc nghĩ xe đang quay, vì $\sigma_\omega$ lớn hơn. Nhưng $P_{\omega b}=-0.001085$: nó **nhớ** rằng nếu $\omega$ nhỏ hơn thì $b$ phải lớn hơn.
3. Đứng yên, $\omega=0$ với $\sigma=10^{-3}$: $\nu=-0.01247$, $K=(0.9991,\ -0.9918)$.
4. $\omega=0.00001$, $b=0.00152+0.01237=0.01389$ rad/s (thật: 0.014), $\sigma_b=0.0031$ rad/s.

Không cảm biến nào đo $b$ trực tiếp. Nó được suy ra nhờ phần tử chéo của $P$.

**EKF so với dead reckoning.** Hình học repo A, 3 vòng vuông cạnh 1.2 m, 14.4 m trong 106 s, bias 0.8°/s. Nửa giây trên cạnh thứ hai, bánh phải trượt quay nhanh thêm 0.3 m/s. Trung bình 8 lần chạy:

| Cách tính | Vị trí RMS | Vị trí cuối | Hướng cuối | NEES | Bias học được |
|---|---|---|---|---|---|
| Encoder | 694 mm | 1101 mm | 64.5° | | |
| Gyro thô + quãng đường encoder | 591 mm | 1050 mm | 85.8° | | |
| EKF, bỏ trạng thái $s$ | 53 mm | 136 mm | 8.7° | 9.7 | 0.685°/s |
| EKF, bỏ gating | 57 mm | 55 mm | 3.5° | 19.7 | 0.769°/s |
| EKF, bỏ hiệu chỉnh đứng yên | 42 mm | 74 mm | 5.2° | 2.9 | 0.829°/s |
| **EKF đầy đủ** | **21 mm** | **36 mm** | **1.9°** | **2.3** | **0.799°/s** |

- Khi không trượt, encoder một mình cho 188 mm RMS, EKF cho 20 mm.
- **NEES** (normalized estimation error squared) $=\mathbf e^\top P^{-1}\mathbf e$ với sai số pose thật, kỳ vọng 3. Giá trị 19.7 nghĩa là bộ lọc sai xa hơn nhiều so với mức nó tự báo. NEES chỉ tính được trong mô phỏng, vì cần giá trị thật.
- Gating bỏ khoảng 25 phép đo, đúng bằng 0.5 s trượt ở 50 Hz.
- $\sigma_\theta$ do bộ lọc báo vẫn tăng: 0.02° ở giây 3, 0.66° ở giây 30, 3.4° ở giây 105. Encoder và gyro chỉ đo **vận tốc**, nên EKF làm trôi chậm lại chứ không xóa được trôi. Xóa trôi cần [AMCL](04_amcl.md) hoặc [SLAM](04_slam_mapping.md).

**Joseph form.** Một biến, $P=0.05$, $R=0.01$, $H=1$:

| $K$ | Dạng ngắn $(1-K)P$ | Joseph |
|---|---|---|
| 0.833 (tối ưu) | 0.00833 | 0.00833 |
| 1.2 (sai) | **−0.01000** | 0.01640 |

Phương sai âm là vô nghĩa. Bộ lọc 3 biến (quãng đường, tốc độ, bias của cảm biến tốc độ) khởi tạo gần như không biết gì, chạy 500 bước:

| Cách tính | Trị riêng nhỏ nhất cuối cùng | Âm lần đầu |
|---|---|---|
| Dạng ngắn, `float32` | $-3.0\cdot10^{-6}$ | bước 233 |
| Joseph, `float32` | $+2.12\cdot10^{-7}$ | không |
| Joseph, `float64` | $+2.12\cdot10^{-7}$ | không |

Sau bước đầu, trị riêng của $P$ trải từ $5\cdot10^{-6}$ đến 2. `float32` giữ khoảng 7 chữ số nên phần nhỏ mất gần hết, và dạng ngắn không tự sửa lại. ESP32 chỉ có FPU `float32`, nên firmware cần Joseph.

### 03b.3.6. Bẫy hay gặp

- **Không wrap innovation góc.** Đo $\theta=179°$, dự đoán $-179°$: $\nu=358°$ thay vì $-2°$. Luôn wrap hiệu góc về $(-\pi,\pi]$. Bộ lọc trên tránh được vì không đo góc trực tiếp.
- **Tuyến tính hóa ở trạng thái đã sửa.** Trong một lần hiệu chỉnh, $h$ và $H$ phải tính tại cùng $\mathbf x^-$.
- **Coi "không có tick" là encoder bình thường.** Ở tốc độ thấp, một tick dài 0.432 mm trong 20 ms tương đương 0.0216 m/s. Vì vậy $R$ của encoder phải có số hạng lượng tử hóa, và cần trạng thái "đứng yên" riêng.
- **Sai Jacobian mà vẫn chạy.** EKF với $H$ sai dấu ở một phần tử nhỏ vẫn cho đường trông hợp lý. Test bằng đạo hàm số.

### 03b.3.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bánh trượt đều cả hai bên khi đi thẳng thì EKF này có phát hiện không?</summary>

Không chắc. Hai bánh cùng nhanh thêm thì $\omega_{enc}$ không đổi, gyro vẫn khớp; chỉ $v$ nhảy. Gating bắt được cú **nhảy** nhanh hơn mức `q_v` cho phép, nhưng trượt tăng dần thì lọt. Không cảm biến nào khác đo $v$ ở đây; cần LiDAR, camera hoặc bánh tự do gắn encoder.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao khởi tạo P của x, y, θ bằng 0?</summary>

Gốc `odom` được **định nghĩa** là chỗ robot bật máy, nên pose ban đầu trong `odom` là chính xác theo định nghĩa. Trong `map` thì khác: phải khởi tạo $P$ theo độ không chắc của vị trí đặt xe.
</details>

<details markdown="1">
<summary markdown="span">3. Đổi thứ tự hiệu chỉnh gyro và encoder có làm kết quả khác không?</summary>

Với KF tuyến tính và nhiễu hai cảm biến độc lập: không, vì thông tin cộng lại không phụ thuộc thứ tự. Với EKF có khác chút ít do điểm tuyến tính hóa khác, và khác rõ ở gating: chạy gyro trước làm $P_{\omega\omega}$ nhỏ, nên encoder trượt bị phát hiện dễ hơn.
</details>

## 03b.4. Unscented Kalman Filter {#ukf}

### 03b.4.1. Tại sao cần

Mục 03b.1.5 cho thấy tuyến tính hóa hỏng khi bất định lớn. Ngoài ra có những $h$ khó lấy đạo hàm bằng tay. UKF bỏ Jacobian: nó **thử** hàm tại vài điểm chọn trước.

### 03b.4.2. Mental model

Thay vì đo độ dốc tại một điểm rồi suy ra cả vùng, cử $2n+1$ trinh sát đứng quanh vùng bất định, cho mỗi người đi qua hàm thật, rồi tính lại trung bình và hiệp phương sai từ nơi họ đến.

```mermaid
flowchart LR
    A["x, P"] --> B["2n+1 sigma points"]
    B --> C["Cho từng điểm qua f hoặc h"]
    C --> D["Trung bình và hiệp phương sai<br/>có trọng số"]
    D --> E["K = Cov(x,z) · S⁻¹"]
```

### 03b.4.3. Giải phẫu

Gọi $\mathbf a_i$ là cột $i$ của $\sqrt{(n+\lambda)P}$ (phân tích Cholesky, $AA^\top=(n+\lambda)P$):

$$
\mathcal X_0=\bar{\mathbf x},\qquad \mathcal X_i=\bar{\mathbf x}+\mathbf a_i,\qquad \mathcal X_{n+i}=\bar{\mathbf x}-\mathbf a_i,\qquad i=1..n
$$

$$
\lambda=\alpha^2(n+\kappa)-n,\qquad
w_0^m=\frac{\lambda}{n+\lambda},\qquad w_0^c=w_0^m+1-\alpha^2+\beta,\qquad w_{i>0}=\frac{1}{2(n+\lambda)}
$$

**Vì sao đúng các trọng số này.** Hai điểm $\pm\mathbf a_i$ đối xứng nên trung bình là $\bar{\mathbf x}$. Hiệp phương sai:

$$
\sum_{i=1}^{n}2\cdot\frac{1}{2(n+\lambda)}\,\mathbf a_i\mathbf a_i^\top=\frac{AA^\top}{n+\lambda}=P
$$

**Unscented Transform**: $\mathcal Y_i=f(\mathcal X_i)$, $\bar{\mathbf y}=\sum w_i^m\mathcal Y_i$, $\Sigma_y=\sum w_i^c(\mathcal Y_i-\bar{\mathbf y})(\mathcal Y_i-\bar{\mathbf y})^\top$. Trung bình đúng đến bậc 2 của chuỗi Taylor (chính số hạng $\frac12\operatorname{tr}$ mà EKF bỏ).

| Tham số | Ý nghĩa | Hai cách đặt hay gặp |
|---|---|---|
| $\alpha$ | Độ xa của điểm | $1$ hoặc $10^{-3}$ |
| $\kappa$ | Bù mômen bậc 4 | $3-n$ khi $\alpha=1$; $0$ khi $\alpha=10^{-3}$ |
| $\beta$ | Bù cho $w_0^c$ khi điểm rất gần tâm | $0$ khi $\alpha=1$; $2$ khi $\alpha\ll1$ |

**Hiệu chỉnh** không cần $H$: $K=C_{xz}S^{-1}$ với $C_{xz}=\sum w_i^c(\mathcal X_i-\bar{\mathbf x})(\mathcal Z_i-\bar{\mathbf z})^\top$ và $P^+=P^--KSK^\top$. Khi $h$ tuyến tính, $C_{xz}=PH^\top$ và UKF trùng KF (có test).

### 03b.4.4. Pseudocode và code

```text
X, wm, wc <- sigma_points(x, P)
Z <- h(X_i);  zbar <- sum wm Z;  S <- sum wc (Z-zbar)(Z-zbar)' + R
C <- sum wc (X-x)(Z-zbar)';  K <- C S^-1
x <- x + K (z - zbar);  P <- P - K S K'
```

```python title="docs/scripts/estimation_ekf2d.py"
--8<-- "docs/scripts/estimation_ekf2d.py:ukf"
```

**Độ phức tạp**: Cholesky $n^3/3$, cộng $2n+1$ lần gọi hàm và $O(n^3)$ cho hiệp phương sai: cùng bậc với EKF. **Thất bại khi** $P$ mất xác định dương (Cholesky báo lỗi) hoặc $w_0<0$ làm $\Sigma_y$ có trị riêng âm.

### 03b.4.5. Ví dụ số

$r=1$ m, $\alpha=90°$, $\sigma_r=0.02$ m, $\sigma_\alpha=15°$, dùng $\alpha=1,\kappa=3-n,\beta=0$ nên $n+\lambda=3$.

1. Độ dời: $\sqrt3\cdot0.02=0.0346$ m và $\sqrt3\cdot15°=25.98°$.
2. Năm điểm $(r,\alpha)$: $(1,90°)$, $(1.0346,90°)$, $(1,115.98°)$, $(0.9654,90°)$, $(1,64.02°)$.
3. Trọng số: $\frac13$ cho điểm giữa, $\frac16$ cho mỗi điểm còn lại.
4. $\bar y=\frac13\cdot1+\frac16(1.0346+0.9654)+\frac16\cdot2\cos25.98°=0.3333+0.3333+0.2997=0.9663$ m.

| | $\bar y$ | $\sigma_x$ | $\sigma_y$ |
|---|---|---|---|
| Tuyến tính hóa | 1.0000 | 0.2618 | 0.0200 |
| Unscented | **0.9663** | 0.2529 | 0.0517 |
| Monte Carlo $10^6$ mẫu | 0.9663 | 0.2531 | 0.0507 |
| Chính xác $e^{-\sigma_\alpha^2/2}$ | 0.9663 | | |

Đặt $\beta=2$ trong khi $\alpha=1$ cho $\sigma_y=0.0703$: thừa 39 %. $\beta=2$ chỉ đi với $\alpha$ nhỏ.

### 03b.4.6. Bẫy hay gặp

- **Trọng số khổng lồ trong `float32`.** `ukf.yaml` của `robot_localization` 3.5.5 đặt $\alpha=0.001,\kappa=0,\beta=2$ với $n=15$: $w_0^m=-999\,999$, $w_i=33\,333$. Tổng bằng 1 nhưng là hiệu của hai số cỡ $10^6$. Với bài toán 2 biến ở trên, `float64` ra 0.965731, `float32` ra 0.968750. Trên PC (`double`) không sao; trên MCU phải dùng $\alpha=1$.
- **Trung bình các góc.** $\sum w_i\theta_i$ sai khi các điểm nằm hai phía $\pm180°$. Lấy trung bình $\sin,\cos$ hoặc đặt sai số trên manifold.
- **Tưởng UKF luôn hơn EKF.** Khi bất định nhỏ (odometry 50 Hz), hai bộ lọc gần như trùng nhau. UKF chỉ đáng dùng khi bất định lớn hoặc khó lấy đạo hàm.

### 03b.4.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao gọi là "không cần đạo hàm" mà vẫn chính xác hơn EKF?</summary>

Các điểm $\pm\mathbf a_i$ là sai phân trung tâm với bước bằng $\sqrt{n+\lambda}$ sigma. Tổng của chúng giữ cả thông tin bậc 1 (hiệu) và bậc 2 (tổng trừ hai lần tâm). EKF chỉ giữ bậc 1.
</details>

<details markdown="1">
<summary markdown="span">2. UKF khác bộ lọc hạt ở điểm nào?</summary>

Hạt lấy ngẫu nhiên, số lượng lớn, biểu diễn được phân phối nhiều đỉnh. Sigma points chọn cố định, chỉ $2n+1$ điểm, và kết quả vẫn bị ép về **một** Gauss. Robot bị nhấc đi (hai giả thuyết) thì UKF không biểu diễn được.
</details>

## 03b.5. Error-State Kalman Filter trên SO(3) {#eskf}

### 03b.5.1. Tại sao cần

Hướng 3D có 3 bậc tự do, nhưng mọi cách viết đều vướng:

- **Euler**: 3 số, nhưng suy biến khi pitch $=\pm90°$ (cùng loại với [suy biến ở mục 02b](02b_manipulator_kinematics_dynamics.md#singularity)).
- **Quaternion**: 4 số với ràng buộc $\|q\|=1$. $P$ kích thước $4\times4$ có một hướng phương sai 0, và $q+K\boldsymbol\nu$ rời khỏi mặt cầu đơn vị.

ESKF giữ hướng bằng ma trận quay hoặc quaternion, và chỉ lọc **sai số nhỏ**, vốn luôn là 3 số.

### 03b.5.2. Mental model

Bản đồ thế giới là mặt cầu nhưng bản đồ thành phố vẽ phẳng vẫn đủ đúng. ESKF đi trên mặt cầu (trạng thái danh định), còn mỗi lần tính toán xác suất thì trải một **tờ giấy phẳng** ngay tại chỗ đứng (sai số $\delta\boldsymbol\theta$).

```mermaid
flowchart LR
    G["Gyro 100 Hz+"] --> N["Danh định<br/>R̂ ← R̂·Exp(ω̂ dt)"]
    N --> E["Sai số δθ, δb<br/>P ← F P Fᵀ + Q"]
    A["Accelerometer"] --> K["KF trên sai số"]
    E --> K
    K --> I["Tiêm sai số<br/>R̂ ← R̂·Exp(δθ), b̂ ← b̂ + δb"]
    I --> R["Đặt lại δ = 0<br/>P ← J P Jᵀ"]
    R --> N
```

### 03b.5.3. Giải phẫu

Từ đây $\mathbf R$ đưa vector từ thân (IMU) sang thế giới. Định nghĩa sai số:

$$
\mathbf R=\hat{\mathbf R}\,\operatorname{Exp}(\delta\boldsymbol\theta),\qquad \mathbf b=\hat{\mathbf b}+\delta\mathbf b,\qquad \delta\boldsymbol\theta\in\mathbb R^3\ \text{(rad, trong thân)}
$$

**Động học sai số.** Gyro đọc $\boldsymbol\omega_m=\boldsymbol\omega+\mathbf b+\mathbf n$. Đặt $\hat{\boldsymbol\omega}=\boldsymbol\omega_m-\hat{\mathbf b}$, suy ra $\boldsymbol\omega=\hat{\boldsymbol\omega}-\delta\mathbf b-\mathbf n$. Với $E=\hat{\mathbf R}^\top\mathbf R$ và $\dot{\mathbf R}=\mathbf R[\boldsymbol\omega]_\times$:

$$
\dot E=-[\hat{\boldsymbol\omega}]_\times E+E[\boldsymbol\omega]_\times
$$

Thay $E\approx I+[\delta\boldsymbol\theta]_\times$, bỏ tích của hai đại lượng nhỏ:

$$
[\delta\dot{\boldsymbol\theta}]_\times\approx-\big([\hat{\boldsymbol\omega}]_\times[\delta\boldsymbol\theta]_\times-[\delta\boldsymbol\theta]_\times[\hat{\boldsymbol\omega}]_\times\big)-[\delta\mathbf b+\mathbf n]_\times
$$

Ngoặc tròn đúng bằng $[\hat{\boldsymbol\omega}\times\delta\boldsymbol\theta]_\times$, nên

$$
\boxed{\delta\dot{\boldsymbol\theta}=-[\hat{\boldsymbol\omega}]_\times\delta\boldsymbol\theta-\delta\mathbf b-\mathbf n},\qquad
F=\begin{bmatrix}\operatorname{Exp}(\hat{\boldsymbol\omega}dt)^\top&-I\,dt\\0&I\end{bmatrix}
$$

**Phép đo trọng lực.** Khi thân không gia tốc, accelerometer đọc $\mathbf a=\mathbf R^\top\mathbf g_u$, với $\mathbf g_u=(0,0,g)$ hướng **lên**. Đặt $\hat{\mathbf g}=\hat{\mathbf R}^\top\mathbf g_u$:

$$
\mathbf a=\operatorname{Exp}(\delta\boldsymbol\theta)^\top\hat{\mathbf g}\approx\hat{\mathbf g}-\delta\boldsymbol\theta\times\hat{\mathbf g}=\hat{\mathbf g}+[\hat{\mathbf g}]_\times\delta\boldsymbol\theta
\quad\Longrightarrow\quad
H=\begin{bmatrix}[\hat{\mathbf g}]_\times&0\end{bmatrix}
$$

$[\hat{\mathbf g}]_\times\hat{\mathbf g}=0$: xoay quanh trục đứng không đổi số đọc. **Accelerometer không bao giờ cho biết yaw.**

**Đặt lại.** Sau khi tiêm $\mathbf d=\delta\hat{\boldsymbol\theta}$, sai số được đo từ hướng mới: $\operatorname{Exp}(\delta\boldsymbol\theta^{new})=\operatorname{Exp}(\mathbf d)^\top\operatorname{Exp}(\delta\boldsymbol\theta)$. Đạo hàm tại $\delta\boldsymbol\theta=\mathbf d$ là $J\approx I-\frac12[\mathbf d]_\times$, nên $P\leftarrow JPJ^\top$.

### 03b.5.4. Pseudocode và code

```text
predict:  w <- gyro - b;  R <- R Exp(w dt);  P <- F P F' + Q
gravity:  g_b <- R'(0,0,g);  r <- acc - g_b
          if r' S^-1 r > 11.3: skip                    # the robot is accelerating
          (dth, db) <- K r;  R <- R Exp(dth);  b <- b + db
          P <- Joseph;  P <- J P J'
standstill: r <- gyro - b;  H = [0 I]                  # wheels report no motion
```

```python title="docs/scripts/estimation_ekf2d.py"
--8<-- "docs/scripts/estimation_ekf2d.py:eskf"
```

**Độ phức tạp**: $n=6$, khoảng 1400 phép nhân mỗi chu kỳ, 168 byte cho sai số và $P$ (`float32`). **Tham số**: `sigma_g`, `sigma_bg` lấy từ Allan variance; `sigma_a` đặt lớn hơn nhiễu cảm biến (0.2 so với 0.05 m/s²) để bù rung; `gate` 11.3 là $\chi^2_3$ mức 99 %. **Thất bại khi** xe gia tốc đều quá lâu, hoặc bật máy lúc đang chạy.

### 03b.5.5. Ví dụ số

**Gating chỉ có tác dụng khi bộ lọc đã chắc chắn.** Xe nằm ngang tăng tốc 0.8 m/s²: $\mathbf a=(0.8,0,9.81)$, $\hat{\mathbf R}=I$, nên $\mathbf r=(0.8,0,0)$.

| | $\sigma_\theta$ | $S_{11}=g^2\sigma_\theta^2+0.2^2$ | NIS | Kết quả |
|---|---|---|---|---|
| Vừa bật máy | 0.1 rad = 5.7° | $0.9624+0.04=1.0024$ | $0.64/1.0024=0.638$ | Lọt qua, sửa sai $-4.49°$ |
| Sau 4 s đứng yên | 0.117° | $0.0004+0.04=0.0404$ | $15.8$ | Bị bỏ, đúng |

Cùng một phép đo, cùng ngưỡng 11.3. Vì vậy phải **khởi tạo lúc đứng yên**.

**Qua thẳng đứng.** Cho thân pitch 860° trong 30 s, đi qua $\pm90°$ nhiều lần: sai số nghiêng lớn nhất sau 10 s đầu là 0.077°. $\sigma$ của $\delta\boldsymbol\theta$ quanh trục trọng lực là 10.25°, hai trục kia 0.023°: bộ lọc tự biết yaw không quan sát được.

**Đứng yên 2 s**: bias $z$ học được 0.01400 rad/s (thật 0.01400), $\sigma=0.0002$ rad/s.

### 03b.5.6. Bẫy hay gặp

- **Nhầm phía của sai số.** Sai số trong thân dùng $\hat{\mathbf R}\operatorname{Exp}(\delta\boldsymbol\theta)$; sai số trong thế giới dùng $\operatorname{Exp}(\delta\boldsymbol\theta)\hat{\mathbf R}$. $F$ và $H$ khác nhau hoàn toàn. Trộn hai quy ước vẫn chạy được khi robot nằm ngang, và sai khi nghiêng.
- **Dấu trọng lực.** Accelerometer đứng yên đọc $+g$ theo trục hướng lên, không phải $-g$ (mục 03b.6).
- **Quên trục IMU khác trục thân.** Phải xoay số đọc về thân bằng `imu_link` trong [URDF](01_architecture_dds_tf2.md#urdf) trước khi lọc.
- **Để yaw trôi tự do rồi tin nó.** Không có từ kế hoặc nguồn ngoài, $\sigma$ yaw phải tăng theo thời gian.

### 03b.5.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao P của ESKF là 6 x 6 chứ không phải 7 x 7 khi hướng lưu bằng quaternion?</summary>

$P$ mô tả sai số, và sai số hướng là 3 số $\delta\boldsymbol\theta$ trong không gian tiếp tuyến. Quaternion 4 số chỉ dùng để lưu trạng thái danh định, không có hiệp phương sai riêng.
</details>

<details markdown="1">
<summary markdown="span">2. Đi thẳng đều 0.2 m/s thì accelerometer có dùng được để đo nghiêng không?</summary>

Được. Điều kiện là gia tốc bằng 0, không phải vận tốc bằng 0. Số đọc không phân biệt đứng yên với chuyển động thẳng đều.
</details>

<details markdown="1">
<summary markdown="span">3. Tại sao phép đo đứng yên có H = [0 I], không phải [I 0]?</summary>

Đứng yên cho biết $\boldsymbol\omega=0$, nên gyro đọc thẳng $\mathbf b+\mathbf n$. Phần dư $\boldsymbol\omega_m-\hat{\mathbf b}=\delta\mathbf b+\mathbf n$ chỉ chứa sai số bias. Nó sửa được hướng gián tiếp nhờ phần tử chéo của $P$.
</details>

## 03b.6. Bộ lọc hướng IMU: complementary, Mahony, Madgwick {#imu}

### 03b.6.1. Tại sao cần

ESKF cần ma trận $6\times6$. Vi điều khiển nhỏ chỉ cần roll, pitch thì có cách rẻ hơn hàng chục lần. Muốn dùng đúng phải hiểu vì sao từng cảm biến một mình đều hỏng.

### 03b.6.2. Mental model

- **Gyro** là người đếm bước giỏi nhưng la bàn trong đầu lệch dần: đúng trong vài giây, sai sau vài phút.
- **Accelerometer** là dây dọi: đúng về lâu dài, nhưng xe tăng tốc thì dây dọi nghiêng theo.

Ba bộ lọc đều cùng một ý: **tin gyro ở tần số cao, tin accelerometer ở tần số thấp.**

```mermaid
flowchart LR
    G["Gyro"] --> I["Tích phân"] --> H["Lọc thông cao"]
    A["Accelerometer"] --> T["Góc nghiêng"] --> L["Lọc thông thấp"]
    H --> S((+))
    L --> S
    S --> O["Roll, pitch"]
```

### 03b.6.3. Giải phẫu

**Vì sao tích phân thuần gyro bị trôi.** Mô hình $\omega_m=\omega+b+n$, tích phân sau thời gian $t$ với chu kỳ $dt$:

$$
\delta\theta(t)=\underbrace{b\,t}_{\text{bias: tăng tuyến tính}}+\underbrace{\sigma_g\sqrt{t\,dt}}_{\text{nhiễu trắng: tăng theo căn}}
$$

Số hạng hai là độ lệch chuẩn của tổng $t/dt$ mẫu độc lập: $\sigma_g\,dt\sqrt{t/dt}$. Bias lấn át: lấy trung bình không khử được nó.

**Accelerometer đo gì.** Nó đo **lực riêng** (specific force), tức gia tốc của thân trừ gia tốc trọng trường, trong hệ thân:

$$
\boxed{\mathbf a_m=\mathbf R^\top(\mathbf a-\mathbf g)+\mathbf b_a+\mathbf n_a},\qquad \mathbf g=(0,0,-9.81)\ \text{m/s}^2
$$

- Đứng yên: $\mathbf a=0$ nên $\mathbf a_m=(0,0,+9.81)$. Rơi tự do: $\mathbf a=\mathbf g$ nên $\mathbf a_m=0$.
- Đã kiểm tra trên mô hình robot của repo B trong MuJoCo (`_references/sorting-robot-sim/models/robot/robot.xml:27,110-111`): rơi đọc gần 0, đứng đọc $+9.81$, tăng tốc 0.8 m/s² đọc $(0.8,0,9.81)$.

**Góc nghiêng từ accelerometer** khi $\mathbf a=0$ (quy ước RPY của [mục 01.5](01_architecture_dds_tf2.md#geometry)):

$$
\phi=\operatorname{atan2}(a_y,a_z),\qquad \theta=\operatorname{atan2}\!\big(-a_x,\sqrt{a_y^2+a_z^2}\big)
$$

**Chỉ đúng khi không gia tốc.** Xe nằm ngang tăng tốc $a$ thì công thức trên trả về góc giả $\arctan(a/g)$:

- Tăng tốc 0.8 m/s²: **4.66°**.
- Quay 3 rad/s khi đang chạy 0.4 m/s, gia tốc hướng tâm $v\omega=1.2$ m/s²: **6.97°**. Đó là giới hạn tốc độ của repo A (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:23,24`).
- Kiểm tra $\|\mathbf a_m\|\approx g$ **không** cứu được: ở 0.8 m/s², $\|\mathbf a_m\|=9.843$, chỉ hơn $g$ 0.33 %.

Đặt IMU lệch tâm quay một đoạn $\rho$ thì thêm $\omega^2\rho$. Repo B đặt IMU đúng tâm trục bánh để tránh điều này (`_references/sorting-robot-sim/docs/bao_cao/main.tex:307`).

=== "Complementary"

    $$
    \hat\theta_k=\alpha\,(\hat\theta_{k-1}+\omega_m dt)+(1-\alpha)\,\theta_{acc},\qquad \alpha=\frac{\tau}{\tau+dt}
    $$

    Trong miền Laplace: $\hat\theta=\frac{\tau s}{1+\tau s}\cdot\frac{\omega_m}{s}+\frac1{1+\tau s}\,\theta_{acc}$. Hai hàm truyền **cộng lại bằng 1**, nên tín hiệu thật đi qua nguyên vẹn; tên "complementary" từ đó mà ra.

    **Sai số xác lập do bias.** Ở trạng thái dừng $e=\alpha(e+b\,dt)$, suy ra $e=\frac{\alpha}{1-\alpha}b\,dt=b\,\tau$. Bias 0.5°/s với $\tau=1$ s để lại đúng 0.5°. $\tau$ lớn: ít nhạy với gia tốc, sai số bias lớn. $\tau$ nhỏ: ngược lại.

=== "Mahony"

    Đo sai lệch giữa hướng "lên" đo được $\hat{\mathbf a}=\mathbf a_m/\|\mathbf a_m\|$ và hướng "lên" dự đoán $\hat{\mathbf v}=\mathbf R(q)^\top\mathbf z$ bằng tích có hướng, rồi đưa qua bộ PI:

    $$
    \mathbf e=\hat{\mathbf a}\times\hat{\mathbf v},\qquad
    \boldsymbol\omega'=\boldsymbol\omega_m+k_P\mathbf e+k_I\!\int\!\mathbf e\,dt,\qquad
    \dot q=\tfrac12\,q\otimes(\boldsymbol\omega',0)
    $$

    $\|\mathbf e\|=\sin$ của góc lệch, hướng của $\mathbf e$ là trục cần xoay. Khâu $P$ tương đương complementary với $\tau=1/k_P$. Khâu $I$ hội tụ về $-\mathbf b$: đây là chỗ Mahony hơn complementary.

=== "Madgwick"

    Coi hướng là nghiệm của bài toán tối thiểu $F(q)=\frac12\|\mathbf f\|^2$ với $\mathbf f=\mathbf R(q)^\top\mathbf z-\hat{\mathbf a}$. Mỗi chu kỳ đi **một** bước gradient đã chuẩn hóa:

    $$
    \dot q=\tfrac12\,q\otimes(\boldsymbol\omega_m,0)-\beta\,\frac{J^\top\mathbf f}{\|J^\top\mathbf f\|},\qquad J=\frac{\partial\mathbf f}{\partial q}
    $$

    $\beta$ là tốc độ sửa tối đa (1/s). Gyro sai $\mathbf b$ làm $\dot q$ sai $\frac12\|\mathbf b\|$, nên cần $\beta\ge\frac12\|\mathbf b\|$. Với sai số bằng nhau $b$ ở ba trục: $\beta=\frac{\sqrt3}2b$; 0.5°/s cho $\beta=0.0076$.

### 03b.6.4. Pseudocode và code

```text
every IMU sample:
    predict attitude with the gyro
    compare measured up (accelerometer) with predicted up
    rotate a little toward the measured one    # fixed gain: alpha, (kp, ki) or beta
```

```python title="docs/scripts/estimation_ekf2d.py"
--8<-- "docs/scripts/estimation_ekf2d.py:imu"
```

`quat_integrate` và `quat_mul` kế thừa từ [mục 01.5](01_architecture_dds_tf2.md#geometry).

**Độ phức tạp**: $O(1)$. [Báo cáo gốc của Madgwick](https://courses.cs.washington.edu/courses/cse466/14au/labs/l4/madgwick_internal_report.pdf) nêu 109 phép tính vô hướng mỗi mẫu cho bản 6 trục. **Thất bại khi** gia tốc kéo dài hơn $\tau$ (hoặc $1/k_P$): độ lợi cố định nên không có cơ chế nghi ngờ phép đo.

### 03b.6.5. Ví dụ số

**Một bước complementary.** $\hat\theta=0$, $\omega_m=0.5$ rad/s, $dt=0.01$ s, $\theta_{acc}=0.02$ rad, $\tau=1$ s:
$\alpha=1/1.01=0.9901$; $\hat\theta=0.9901\cdot(0+0.005)+0.0099\cdot0.02=0.00515$ rad. Gần hết là gyro.

**Trôi của gyro** với $b=0.5$°/s, $\sigma_g=0.003$ rad/s, 100 Hz:

| Sau | Do bias | Do nhiễu trắng |
|---|---|---|
| 10 s | 5° | 0.054° |
| 60 s | 30° | 0.13° |
| 600 s | 300° | 0.42° |

**So sánh**: AMR trên dốc nghiêng tới 5°, cứ 5 s tăng hoặc giảm tốc 0.8 m/s² trong 0.5 s, bias $(0.5,-0.3,0.4)$°/s, 100 Hz, tính trên 20 s đến 60 s, trung bình 4 lần chạy:

| Bộ lọc | Nghiêng RMS | Nghiêng tệ nhất | Lệch yaw sau 60 s |
|---|---|---|---|
| Chỉ gyro | 23.7° | 33.7° | 17° |
| Chỉ accelerometer | 1.53° | 5.55° | không có yaw |
| Complementary, $\tau=1$ s | 0.92° | 2.24° | không có yaw |
| Mahony, $k_P=1$, $k_I=0.1$ | 0.72° | 1.92° | 22° |
| Madgwick, $\beta=0.05$ | 0.76° | 3.16° | 24° |
| ESKF có gating | **0.07°** | **0.16°** | 7.4° |

ESKF hơn 10 lần không phải vì toán phức tạp, mà vì nó **từ chối** accelerometer lúc xe tăng tốc và ước lượng bias. Cột yaw cho thấy không bộ lọc nào giữ được yaw. Bias trục $z$ của Mahony chỉ ra 0.04 trong khi thật là 0.4°/s, vì trọng lực không chứa thông tin đó.

### 03b.6.6. Bẫy hay gặp

- **Dùng yaw của IMU 6 trục làm hướng tuyệt đối.** Bài học 09 của repo D bật cờ yaw của IMU trong `ekf.yaml` (`_references/ros2-zero-to-robot/09-odometry-sensor-fusion.html:263-268`). Chỉ đúng khi IMU có từ kế đã hiệu chỉnh; nếu không, yaw trôi như bảng trên kéo cả bộ lọc theo.
- **Thứ tự quaternion.** ROS dùng $(x,y,z,w)$; code gốc của Madgwick và thư viện `ahrs` dùng $(w,x,y,z)$.
- **Đơn vị gyro.** MPU6050 trả về LSB hoặc độ/giây. `sensor_msgs/msg/Imu` yêu cầu rad/s và m/s².
- **Lọc khi đang rung.** Rung động cơ 100 Hz lấy mẫu ở 50 Hz gập phổ thành tín hiệu chậm giả. Bật bộ lọc thông thấp trong chip IMU trước khi giảm tần số.
- **$\beta$ lớn cho "nhanh hội tụ".** Bước chuẩn hóa có độ dài cố định, nên $\beta$ lớn làm góc rung quanh nghiệm.

### 03b.6.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Robot của repo A có cần đo roll, pitch không?</summary>

Trên sàn phẳng gần như không: `two_d_mode` đặt chúng bằng 0. Thứ có giá trị là $\omega_z$ của gyro, để sửa sai số xoay của encoder. Roll, pitch cần khi có dốc, vì LiDAR nghiêng 2° ở tầm 5 m đã chạm sàn hoặc lệch cao 17 cm.
</details>

<details markdown="1">
<summary markdown="span">2. Complementary với τ = 10 s thay vì 1 s thay đổi hai cột sai số thế nào?</summary>

Sai số do bias tăng 10 lần thành $b\tau=5°$. Sai số do cú tăng tốc 0.5 s giảm khoảng 10 lần, vì accelerometer chỉ góp $dt/\tau$ mỗi mẫu. Muốn $\tau$ lớn phải trừ bias trước, ví dụ lấy trung bình gyro lúc đứng yên.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao Mahony hội tụ về âm bias?</summary>

Trạng thái dừng có $\mathbf e=0$, nên tốc độ dùng để tích phân phải bằng tốc độ thật: $\boldsymbol\omega+\mathbf b+\mathbf I=\boldsymbol\omega$, suy ra $\mathbf I=-\mathbf b$. Đúng hai trục vuông góc với trọng lực; trục song song thì $\mathbf e$ luôn bằng 0 nên $\mathbf I$ đứng yên.
</details>

## 03b.7. Tích phân odometry, sai số và covariance cho `robot_localization` {#integration}

### 03b.7.1. Tại sao cần

Ba câu hỏi thường bị trộn làm một: tích phân bằng RK4 có hết trôi không, sai số đến từ đâu, và phải điền số mấy vào `covariance`. Trả lời sai câu cuối thì `robot_localization` tin nhầm cảm biến mà không báo lỗi gì.

### 03b.7.2. Mental model

Tính lương bằng bảng tính chính xác đến 10 chữ số không giúp gì nếu bảng chấm công ghi sai giờ. Bộ tích phân là bảng tính; bán kính bánh, khoảng cách bánh và trượt là bảng chấm công.

```mermaid
flowchart TB
    E["Sai số odometry"] --> T["Cắt cụt<br/>do bộ tích phân"]
    E --> S["Hệ thống<br/>r, L sai, bias"]
    E --> R["Ngẫu nhiên<br/>trượt nhỏ, lượng tử hóa"]
    T --> T1["Dùng cung tròn: gần bằng 0"]
    S --> S1["Hiệu chỉnh hoặc đưa vào trạng thái"]
    R --> R1["Ma trận covariance"]
```

### 03b.7.3. Giải phẫu

**Bậc của phương pháp.** Giải $\dot{\mathbf y}=f(t,\mathbf y)$ với bước $h$. Taylor của nghiệm đúng:

$$
\mathbf y(t+h)=\mathbf y+hf+\tfrac{h^2}{2}\big(f_t+f_{\mathbf y}f\big)+O(h^3)
$$

- **Euler** $\mathbf y+hf$: thiếu từ số hạng $h^2$. Sai mỗi bước $O(h^2)$, có $T/h$ bước, sai tổng $O(h)$: **bậc 1**.
- **RK2 (midpoint)** $\mathbf y+h\,\mathbf k_2$ với $\mathbf k_2=f\big(t+\frac h2,\mathbf y+\frac h2f\big)=f+\frac h2(f_t+f_{\mathbf y}f)+O(h^2)$. Khớp đúng số hạng $h^2$, sai tổng $O(h^2)$: **bậc 2**.
- **RK4** trộn 4 độ dốc theo trọng số $\frac16(1,2,2,1)$, khớp đến $h^4$: **bậc 4**. Khi $f$ chỉ phụ thuộc $t$, nó chính là quy tắc Simpson.

Giảm $h$ một nửa thì sai số giảm 2, 4 và 16 lần (có test). Công thức riêng cho robot vi sai với $\omega$ không đổi đã có ở [mục 1.3.2](01_diff_drive_odometry.md#132-mo-hinh-toan-va-dan-xuat).

**Khi nào RK4 vô ích.** RK4 cần $v(t),\omega(t)$ **ở giữa bước**. Encoder không cho giá trị giữa bước, nhưng cho thứ tốt hơn: **tích phân chính xác** $\Delta s$, $\Delta\theta$ của cả bước. Công thức cung tròn trên $\Delta s,\Delta\theta$ là lựa chọn đúng cho odometry. RK4 dành cho **dự đoán** từ lệnh hoặc mô hình động lực học (MPC, mô phỏng).

**Hệ thống và ngẫu nhiên** khác nhau ở cách lớn lên theo quãng đường $D$ khi đi thẳng, $\epsilon$ là sai số bán kính tương đối, $\epsilon_{lr}$ là độ lệch tương đối giữa hai bánh:

| | Dọc đường | Ngang đường | Cách xử lý |
|---|---|---|---|
| Ngẫu nhiên ($k$ của mục 1.4) | $\sqrt{kD/2}\ \propto D^{1/2}$ | $\sqrt{\frac{2k}{3L^2}}\,D^{3/2}$ | Covariance |
| Hệ thống | $\epsilon D\ \propto D$ | $\frac{\epsilon_{lr}}{2L}D^2$ | Hiệu chỉnh, hoặc đưa vào trạng thái |

Hai cột "ngang" cắt nhau: gần thì ngẫu nhiên lớn hơn, xa thì hệ thống thắng. Chạy lặp 10 lần: **trung bình** của điểm cuối cho phần hệ thống, **độ tản** cho phần ngẫu nhiên.

**Lập covariance cho twist của encoder.** Từ $v=\frac{\Delta s_l+\Delta s_r}{2dt}$, $\omega=\frac{\Delta s_r-\Delta s_l}{L\,dt}$:

$$
\Sigma_{v\omega}=J\begin{bmatrix}k|\Delta s_l|+\frac{q^2}6&0\\0&k|\Delta s_r|+\frac{q^2}6\end{bmatrix}J^\top,\qquad
J=\frac1{dt}\begin{bmatrix}\frac12&\frac12\\-\frac1L&\frac1L\end{bmatrix}
$$

- $k|\Delta s|$: trượt ngẫu nhiên, $k$ (m) đo theo [mục 1.4](01_diff_drive_odometry.md#14-lan-truyen-covariance).
- $q=2\pi r/N$: quãng đường của một tick (m). Bộ đếm làm tròn xuống ở cả đầu và cuối chu kỳ. Mỗi lần làm tròn có phương sai $q^2/12$, hiệu của hai lần là $q^2/6$.

**Sai số tỉ lệ không phải nhiễu trắng.** `robot_localization` không có trạng thái cho $\epsilon_\omega$. Sai số $\epsilon_\omega\omega$ giữ nguyên dấu suốt cú rẽ dài $T$ tạo góc sai $\epsilon_\omega\omega T$. Bộ lọc coi nó là nhiễu trắng $\sigma$ mỗi mẫu thì chỉ dự trù $\sigma\sqrt{T\,dt}$. Cho hai vế bằng nhau:

$$
\boxed{\sigma^2=(\epsilon_\omega\,\omega)^2\,\frac{T}{dt}}
$$

Phải thổi phồng phương sai lên $T/dt$ lần, thường là 50 đến 150.

**`robot_localization` nhận gì.** Trạng thái 15 biến theo thứ tự $(x,y,z,\phi,\theta,\psi,v_x,v_y,v_z,\omega_x,\omega_y,\omega_z,a_x,a_y,a_z)$. **Không có bias gyro.** Bảng `_config` 15 cờ chọn biến lấy từ từng topic; phương sai lấy từ đường chéo `covariance` trong message.

### 03b.7.4. Pseudocode và code

=== "Bộ tích phân"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:rk"
    ```

=== "Covariance của twist"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:twistcov"
    ```

Cấu hình cho repo A sau khi thêm IMU, `[Đề xuất mới - chưa có trong repo gốc]`. File này đã chạy với `ekf_node` thật bằng message giả lập:

```yaml title="ekf.yaml (đề xuất, đã chạy với ekf_node 3.5.5)"
ekf_filter_node:
  ros__parameters:
    frequency: 50.0
    sensor_timeout: 0.1
    two_d_mode: true          # flat floor: z, roll, pitch forced to 0
    publish_tf: true          # then set PUBLISH_ODOM_TF 0 in the firmware
    map_frame: map
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom

    odom0: /odom
    #              x      y      z      roll   pitch  yaw    vx     vy     vz     wx     wy     wz     ax     ay     az
    odom0_config: [false, false, false, false, false, false, true,  true,  false, false, false, true,  false, false, false]
    odom0_twist_rejection_threshold: 4.0   # Mahalanobis distance, 3 values: sqrt(16.27) = 4.03

    imu0: /imu/data
    imu0_config: [false, false, false, false, false, false, false, false, false, false, false, true,  false, false, false]
```

| Trường | Điền gì cho repo A |
|---|---|
| `odom.twist.covariance[0]` ($v_x$) | $\Sigma_{v\omega}(1,1)$ theo công thức trên |
| `odom.twist.covariance[7]` ($v_y$) | $10^{-3}$: bánh không trượt ngang, $v_y=0$ là một **phép đo** thật |
| `odom.twist.covariance[35]` ($\omega_z$) | $\Sigma_{v\omega}(2,2)$ cộng số hạng thổi phồng của $L$ |
| `imu.angular_velocity_covariance[8]` | $\sigma_g^2$ đo lúc đứng yên, **sau khi** trừ bias |
| `imu.orientation_covariance[0]` | $-1$: "không có hướng" |

**Độ phức tạp**: Euler, RK2, RK4 gọi $f$ 1, 2, 4 lần mỗi bước. `twist_covariance` $O(1)$.

### 03b.7.5. Ví dụ số

**Sai số cắt cụt.** Cột trái: $v=0.2$ m/s, $\omega=0.5$ rad/s không đổi trong 7 s, sai số điểm cuối. Cột phải: $v,\omega$ biến thiên trong 10 s, sai số lớn nhất dọc đường (mm):

| Tần số | Euler | RK2 | RK4 | Euler | RK2 | RK4 | Cung tròn trên $\Delta s,\Delta\theta$ |
|---|---|---|---|---|---|---|---|
| | *không đổi* | | | *biến thiên* | | | |
| 50 Hz | 2.83 | 0.0024 | $2\cdot10^{-9}$ | 7.97 | 0.069 | $10^{-6}$ | 0.049 |
| 10 Hz | 14.3 | 0.061 | $10^{-6}$ | 40.3 | 1.74 | 0.0007 | 1.21 |
| 5 Hz | 27.8 | 0.23 | $2\cdot10^{-5}$ | 81.6 | 7.02 | 0.012 | 4.83 |

Ở 50 Hz của repo A (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:34`), cung tròn sai 0.05 mm, trong khi một tick dài 0.43 mm. Đổi sang RK4 không cải thiện gì thấy được.

**Ngân sách sai số khi đi thẳng**: $k=10^{-5}$ m, $\epsilon=1$ %, $\epsilon_{lr}=0.2$ %, $L=0.223$ m:

| $D$ | Ngẫu nhiên dọc | Ngẫu nhiên ngang | Hệ thống dọc | Hệ thống ngang |
|---|---|---|---|---|
| 1 m | 2.2 mm | 11.6 mm | 10 mm | 4 mm |
| 5 m | 5.0 mm | 130 mm | 50 mm | 112 mm |
| 20 m | 10 mm | 1036 mm | 200 mm | **1789 mm** |

**Covariance của repo A** tại $v=0.2$ m/s, $\omega=0.5$ rad/s, 50 Hz:

1. $\Delta s_l=(0.2-0.5\cdot0.1115)\cdot0.02=2.885$ mm; $\Delta s_r=5.115$ mm; $q=0.432$ mm.
2. Trượt: $k|\Delta s|=2.89\cdot10^{-8}$ và $5.12\cdot10^{-8}$ m². Lượng tử: $q^2/6=3.11\cdot10^{-8}$ m², cùng cỡ.
3. $\operatorname{Var}(v)=\frac{(2.885+5.115+2\cdot3.110)\cdot10^{-8}}{4\cdot0.02^2}=8.89\cdot10^{-5}$, tức $\sigma_v=9.4$ mm/s.
4. $\operatorname{Var}(\omega)=\frac{14.22\cdot10^{-8}}{0.223^2\cdot0.02^2}=7.15\cdot10^{-3}$, tức $\sigma_\omega=0.085$ rad/s.
5. $L$ sai 5 %: $\epsilon_\omega\omega=0.025$ rad/s. Cú rẽ 180° dài 6.28 s ở tốc độ này nên $T/dt=314$ và $\sigma^2=0.025^2\cdot314=0.196$. Riêng số hạng này gấp 27 lần nhiễu ngẫu nhiên.

Repo A gửi hằng số $10^{-3}$ và $10^{-2}$ (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:59,60`, dùng tại `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:102-104`): $\sigma_v=32$ mm/s là rộng gấp 3, $\sigma_\omega=0.1$ rad/s hợp lý cho nhiễu nhưng quá hẹp nếu $L$ chưa hiệu chỉnh.

**Bias rò qua `robot_localization`.** Khi cả hai cùng đo $\omega$, trọng số của gyro là $\frac{R_{enc}}{R_{enc}+R_{gyro}}$. Đứng yên, gyro bias 0.014 rad/s, đã đo trên `ekf_node` thật:

| $R_{enc}$, $R_{gyro}$ | Trọng số gyro | $\omega$ bộ lọc phát ra |
|---|---|---|
| $10^{-2}$, $10^{-2}$ | 0.5 | 0.0070 rad/s |
| $10^{-2}$, $9\cdot10^{-6}$ | 0.9991 | 0.0140 rad/s, tức 48° mỗi phút |
| $10^{-2}$, $0$ | 1 | 0.0140 rad/s, phương sai báo ra $10^{-9}$ |

Robot **đứng yên** mà yaw trôi 48° mỗi phút. Phải trừ bias gyro **trước khi** publish: lấy trung bình lúc đứng yên, hoặc dùng EKF của mục 03b.3.

### 03b.7.6. Bẫy hay gặp

- **Để `covariance` toàn số 0.** `robot_localization` không hiểu là "không biết": nó thay bằng $10^{-9}$, tức tin tuyệt đối (dòng cuối bảng trên).
- **Tin rằng EKF tự hạ trọng số khi bánh trượt.** Bài học 09 của repo D nói việc cân bằng này "happens automatically" (`_references/ros2-zero-to-robot/09-odometry-sensor-fusion.html:304-308`). Bộ lọc chỉ biết con số trong message, và firmware gửi hằng số. Đã đo trên `ekf_node`: cho encoder nhảy từ 0.20 lên 0.35 m/s do trượt, không có `rejection_threshold` thì đầu ra theo tới 0.35 m/s; có ngưỡng thì giữ 0.20 m/s.
- **Hai node cùng phát `odom → base_footprint`.** Firmware repo A đang phát (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:55`). Bật `publish_tf` mà quên tắt nó làm robot nhảy qua lại trong RViz ([TF2](01_architecture_dds_tf2.md#tf2)).
- **Đưa cả `pose` và `twist` của `/odom`.** Hai cái cùng một nguồn, nên bộ lọc đếm một thông tin hai lần.
- **Bật $a_x$ của IMU.** Tích phân gia tốc hai lần: nghiêng 1° chưa bù tạo 0.17 m/s², sau 10 s là 8.6 m nếu không có encoder giữ lại.

### 03b.7.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao covariance của pose không được dùng ở đây mà firmware vẫn nên điền?</summary>

Cấu hình trên chỉ lấy twist, nên bộ lọc bỏ qua `pose.covariance`. Nhưng AMCL, SLAM và người dùng khác có thể đọc nó. Pose tích lũy nên $P$ phải lớn dần (mục 1.4), không phải hằng số như repo A.
</details>

<details markdown="1">
<summary markdown="span">2. Đo k thế nào mà không lẫn sai số hệ thống?</summary>

Chạy cùng quỹ đạo $D$ ít nhất 10 lần. Lấy **phương sai của điểm cuối quanh trung bình của chính nó**, không phải quanh điểm lý thuyết. Từ $\operatorname{Var}(x)=kD/2$ suy ra $k$. Trung bình của điểm cuối trừ điểm lý thuyết là phần hệ thống, đưa sang mục 1.5.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao đưa v_y = 0 vào bộ lọc lại hữu ích?</summary>

Bánh thường không trượt ngang, nên $v_y=0$ là ràng buộc vật lý. Không đưa vào thì $v_y$ là biến tự do, phương sai tăng mãi và pose có thể trôi ngang.
</details>

## 03b.8. Scan matching: ICP, GICP, NDT {#scan-matching}

### 03b.8.1. Tại sao cần

Encoder trượt thì odometry sai, nhưng tường không di chuyển. So hai vòng quét liên tiếp cho biết xe đã đi đâu mà không cần bánh xe. Đây là khối xây của mọi hệ SLAM ở [chương 04](04_slam_mapping.md). Repo A và B không tự viết scan matching: `[Đề xuất mới - chưa có trong repo gốc]`. Khác với likelihood field của [AMCL](04_amcl.md#433-mo-hinh-o-likelihood-field), ở đây không có bản đồ và cần **một** lời giải chính xác thay vì điểm số cho từng hạt.

### 03b.8.2. Mental model

Hai tấm phim trong suốt in hai vòng quét. Xoay và trượt tấm trên cho tới khi các bức tường chồng khít. ICP làm việc này bằng cách lặp: "mỗi điểm chọn điểm gần nhất làm bạn", rồi "dời tấm phim để gần bạn nhất".

```mermaid
flowchart LR
    G["Phỏng đoán đầu<br/>từ odometry"] --> M["Ghép cặp<br/>điểm gần nhất"]
    M --> F["Loại cặp quá xa"]
    F --> S["Tìm T tối thiểu hóa<br/>tổng sai số"]
    S --> C{"Bước dời<br/>đủ nhỏ?"}
    C -- "chưa" --> M
    C -- "rồi" --> K["T và Hessian H"]
```

### 03b.8.3. Giải phẫu

Cho đám điểm nguồn $\mathbf p_i$ (vòng quét mới) và đích $\mathbf q_j$ (vòng quét cũ), đơn vị m. Tìm $T=(\mathbf t,\theta)$ đưa điểm mới về frame của vòng quét cũ. Cả bốn phương pháp là một công thức với ma trận trọng số $M_i$ khác nhau:

$$
\min_T\sum_i\mathbf d_i^\top M_i\,\mathbf d_i,\qquad \mathbf d_i=R\mathbf p_i+\mathbf t-\mathbf q_{c(i)}
$$

| Phương pháp | $M_i$ | Ý nghĩa |
|---|---|---|
| Point-to-Point | $I$ | Khoảng cách thường tới điểm bạn |
| Point-to-Plane | $\mathbf n\mathbf n^\top$ | Chỉ phạt độ lệch **vuông góc** với tường; $\mathbf n$ là pháp tuyến tại $\mathbf q_{c(i)}$ |
| GICP | $(C^q_{c(i)}+RC^p_iR^\top)^{-1}$ | Cả hai phía đều là mảnh tường nhỏ: dẹt theo pháp tuyến, dài theo tường |
| NDT | $e^{-\frac12\mathbf d_i^\top\Sigma^{-1}\mathbf d_i}\,\Sigma^{-1}$ | Không ghép điểm: mỗi ô lưới là một Gauss $(\boldsymbol\mu,\Sigma)$, $\mathbf d_i$ tính tới $\boldsymbol\mu$ |

GICP bao trùm hai dòng đầu: $C^q=I,C^p=0$ cho Point-to-Point; $C^q=\mathbf t\mathbf t^\top+\epsilon\,\mathbf n\mathbf n^\top$ với $\epsilon\to0$ và $C^p=0$ tiến tới Point-to-Plane (sau khi nhân $\epsilon$).

**Point-to-Point có nghiệm đóng.** Đạo hàm theo $\mathbf t$ bằng 0 cho $\mathbf t=\bar{\mathbf q}-R\bar{\mathbf p}$: khớp trọng tâm. Đặt $\mathbf a_i=\mathbf p_i-\bar{\mathbf p}$, $\mathbf b_i=\mathbf q_i-\bar{\mathbf q}$. Còn lại

$$
\sum\|R\mathbf a_i-\mathbf b_i\|^2=\text{const}-2\sum\mathbf b_i^\top R\,\mathbf a_i
=\text{const}-2\Big[\cos\theta\underbrace{\sum\mathbf a_i\cdot\mathbf b_i}_{A}+\sin\theta\underbrace{\sum(a_{ix}b_{iy}-a_{iy}b_{ix})}_{B}\Big]
$$

Ngoặc vuông lớn nhất khi $(\cos\theta,\sin\theta)$ cùng hướng $(A,B)$, nên $\boxed{\theta=\operatorname{atan2}(B,A)}$. Trong 3D dùng SVD của $\sum\mathbf b_i\mathbf a_i^\top$.

**Ba phương pháp còn lại** dùng Gauss–Newton. Với $\mathbf r_i=R\mathbf p_i$, đạo hàm của $\mathbf d_i$ theo $(t_x,t_y,\theta)$:

$$
J_i=\begin{bmatrix}1&0&-r_{iy}\\0&1&r_{ix}\end{bmatrix},\qquad
\underbrace{\Big(\sum J_i^\top M_iJ_i\Big)}_{H}\Delta T=-\sum J_i^\top M_i\mathbf d_i
$$

**Vì sao ICP hội tụ, và hội tụ về đâu.** Với Point-to-Point, bước ghép cặp chọn bạn gần nhất nên không làm tổng tăng; bước giải $T$ là cực tiểu với cặp cố định nên cũng không làm tổng tăng. Dãy giảm và bị chặn dưới bởi 0 nên hội tụ. Chứng minh **không** nói đó là cực tiểu toàn cục: kết quả phụ thuộc phỏng đoán đầu. Muốn chắc chắn hơn cần tìm vét, xem Correlative Scan Matching ở [mục 04.4](04_slam_mapping.md#loop-closure).

**Suy biến.** $H$ cho biết hướng nào được ràng buộc. Trong hành lang, mọi $\mathbf n$ vuông góc trục hành lang, nên $\mathbf u^\top H\mathbf u\approx0$ với $\mathbf u$ dọc hành lang: trượt dọc không tốn gì. Kiểm tra trị riêng nhỏ nhất của $H/N$.

### 03b.8.4. Pseudocode và code

```text
function REGISTER(P, Q, T0):
    precompute normals / covariances of Q (and P)
    repeat:
        c(i) <- nearest point of Q to T p_i;  drop pairs farther than max_dist
        T <- closed form (point) or one Gauss-Newton step (plane, GICP)
    until step < tol
    check eigenvalues of H before trusting T
```

=== "ICP và GICP"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:icp"
    ```

=== "NDT"

    ```python title="docs/scripts/estimation_ekf2d.py"
    --8<-- "docs/scripts/estimation_ekf2d.py:ndt"
    ```

**Độ phức tạp** mỗi vòng lặp với $N$ điểm nguồn, $M$ điểm đích: ghép cặp vét cạn $O(NM)$, k-d tree $O(N\log M)$; NDT $O(N)$ vì chỉ tra ô.

| Tham số | Giá trị | Nếu tăng |
|---|---|---|
| `max_dist` | 1.0 m | Chịu được phỏng đoán xa hơn, nhưng nhận cả cặp sai |
| `k` (điểm tính pháp tuyến) | 6 | Pháp tuyến ít nhiễu, nhưng bo tròn góc tường |
| `cells` của NDT | 2 → 1 → 0.5 m | Ô to: vùng hội tụ rộng. Ô nhỏ: chính xác |

### 03b.8.5. Ví dụ số

**Hai cặp điểm, tính tay.** $\mathbf p=(1,0),(0,1)$ và $\mathbf q=(1.366,0.700),(0,1.066)$ m.

1. Trọng tâm: $\bar{\mathbf p}=(0.5,0.5)$, $\bar{\mathbf q}=(0.683,0.883)$.
2. $\mathbf a_1=(0.5,-0.5)$, $\mathbf b_1=(0.683,-0.183)$; $\mathbf a_2=-\mathbf a_1$, $\mathbf b_2=-\mathbf b_1$.
3. $A=2(0.3415+0.0915)=0.866$; $B=2(-0.0915+0.3415)=0.500$.
4. $\theta=\operatorname{atan2}(0.5,0.866)=30°$.
5. $R\bar{\mathbf p}=(0.183,0.683)$, nên $\mathbf t=(0.683-0.183,\ 0.883-0.683)=(0.5,0.2)$ m.

**Vì sao Point-to-Plane nhanh hơn.** Điểm cách tường 3 cm, nhưng điểm bạn lệch 40 cm dọc tường, $\mathbf n=(1,0)$, $\mathbf d=(0.03,0.40)$. Point-to-Point phạt $0.03^2+0.40^2=0.161$, 99 % là phần **vô nghĩa** dọc tường, nên nó kìm chuyển động trượt. Point-to-Plane phạt $0.0009$.

**Bốn phương pháp**, phòng 6 m × 4 m của [chương 3](03_lidar_deskew.md#31-ky-hieu-frame-va-tham-so), 360 tia, nhiễu 15 mm, chuyển động thật $(0.30,-0.10)$ m và 8°, bắt đầu từ 0:

| | Point | Plane | GICP | NDT |
|---|---|---|---|---|
| Số vòng lặp | 28 | 7 | 6 | 28 (cả 3 cỡ ô) |
| Sai số | 4.3 mm, 0.10° | 2.1 mm, 0.04° | 2.3 mm, 0.05° | 2.4 mm, 0.05° |

**Vùng hội tụ**: tỉ lệ trong 16 lần bắt đầu lệch khác nhau mà kết thúc trong 5 cm và 1°:

| Lệch ban đầu | Point | Plane | GICP | NDT |
|---|---|---|---|---|
| 0.5 m, 10° | 100 % | 100 % | 100 % | 100 % |
| 1.0 m, 10° | 100 % | 100 % | 100 % | 88 % |
| 1.5 m, 10° | 69 % | 69 % | 69 % | 69 % |
| 0.2 m, 30° | 100 % | 100 % | 100 % | 100 % |
| 0.2 m, 60° | 100 % | 100 % | 0 % | 0 % |
| 0.2 m, 75° | 62 % | 62 % | 6 % | 0 % |

Phòng nhỏ, trống, chữ nhật là trường hợp dễ. Nhà kho nhiều kệ giống nhau có vùng hội tụ hẹp hơn nhiều, cỡ nửa khoảng cách giữa hai kệ.

**Hành lang.** Xe đi 0.300 m dọc hành lang dài, Point-to-Plane trả lời **0.010 m**:

| | Trị riêng của $H/N$ | Kết quả | $\sigma$ tự báo |
|---|---|---|---|
| Phòng | 0.39, 0.61, 1.43 | 0.301 m | 1.8 mm |
| Hành lang | **0.028**, 0.97, 3.62 | 0.010 m | 7.0 mm |

Sai 290 mm mà tự báo 7 mm: $\sigma^2H^{-1}$ không phát hiện được suy biến, vì pháp tuyến nhiễu làm $H$ có vẻ có ràng buộc. Phải nhìn **tỉ số** trị riêng.

### 03b.8.6. Bẫy hay gặp

- **Không khử méo trước.** Vòng quét méo do xe quay thì không phép dời cứng nào làm khít. Chạy [de-skew](03_lidar_deskew.md#deskew) trước.
- **Bắt đầu từ 0 thay vì từ odometry.** Quay nhanh 60° giữa hai lần so là ra ngoài vùng hội tụ của GICP và NDT.
- **Tin kết quả trong hành lang.** Đặt ngưỡng trị riêng; dưới ngưỡng thì chỉ dùng hướng được ràng buộc, hướng còn lại lấy từ encoder.
- **Vật chuyển động.** Người đi ngang tạo cặp sai. Giảm `max_dist` dần theo vòng lặp, hoặc dùng robust kernel ([mục 04.4](04_slam_mapping.md#loop-closure)).
- **Ghép vòng quét liên tiếp mãi mãi.** Mỗi lần sai 2 mm, 1000 lần cộng lại thành trôi. Phải ghép với submap hoặc bản đồ.

### 03b.8.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Robot đứng giữa một phòng tròn trống. H suy biến theo hướng nào?</summary>

Hướng xoay. Mọi pháp tuyến đi qua tâm nên $\mathbf n\cdot\partial\mathbf d/\partial\theta=0$. Vị trí thì xác định tốt. Ngược với hành lang.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao NDT không cần tìm điểm gần nhất?</summary>

Đích được nén thành Gauss theo ô lưới. Với một điểm, chỉ số ô tính bằng phép chia và làm tròn, $O(1)$. Đổi lại, hàm điểm nhảy ở biên ô, nên code dùng hai lưới lệch nhau nửa ô.
</details>

<details markdown="1">
<summary markdown="span">3. Point-to-Plane cho 2 vòng quét, tổng sai số bằng 0. Có chắc T đúng không?</summary>

Không. Trong hành lang, trượt dọc bất kỳ đoạn nào cũng cho tổng bằng 0. Tổng sai số nhỏ chỉ nói "khít", không nói "duy nhất".
</details>

## 03b.9. Chọn bộ lọc theo CPU, MCU, tần số và RAM {#choose}

### 03b.9.1. Tại sao cần

Chọn thừa thì ESP32 lỡ nhịp PID 50 Hz. Chọn thiếu thì robot xoay lệch mà không biết.

### 03b.9.2. Mental model

```mermaid
flowchart TB
    A{"Cần gì?"} -->|"Chỉ roll, pitch"| B{"Xe hay tăng tốc?"}
    B -- "ít" --> C["Complementary hoặc Mahony<br/>trên MCU"]
    B -- "nhiều" --> D["ESKF có gating<br/>trên MCU"]
    A -->|"x, y, θ trên sàn phẳng"| E{"Trừ được bias gyro<br/>lúc đứng yên?"}
    E -- "có" --> F["robot_localization<br/>trên PC"]
    E -- "không" --> G["EKF 7 biến, mục 03b.3"]
    A -->|"Bánh trượt nhiều"| H["Scan matching<br/>trên PC, 5-10 Hz"]
    A -->|"Hướng 3D và vị trí 3D"| I["LiDAR-Inertial, chương 04"]
```

### 03b.9.3. Giải phẫu

Bộ lọc viết thẳng với $n$ biến, $m$ phép đo, Joseph form cần khoảng $2n^3$ phép nhân cho $FPF^\top$ và $2n^3$ cho $APA^\top$, cộng các số hạng có $m$. RAM cho trạng thái và $P$ ở `float32` là $4(n+n^2)$ byte. Thời gian ước lượng:

$$
t\approx\frac{c\,N_{mul}}{f_{clk}},\qquad \text{tải CPU}=t\cdot f_{loop}
$$

$c$ là số chu kỳ máy cho mỗi phép nhân, kể cả cộng, đọc và ghi bộ nhớ. Bảng dưới **giả định** $c=10$, $f_{clk}=240$ MHz (ESP32, `float32`). Số phép nhân là đếm được; cột thời gian là **ước lượng, chưa đo**.

| Bộ lọc | $n$ | Phép nhân mỗi chu kỳ | RAM | Ước lượng trên ESP32 | Tần số hợp lý | Nơi chạy |
|---|---|---|---|---|---|---|
| Complementary | 2 | khoảng 10, cộng `atan2` | 8 B | vài µs | 100-1000 Hz | MCU bất kỳ |
| Mahony | 4 + 3 | dưới 100 | 28 B | vài µs | 100-1000 Hz | MCU có FPU |
| Madgwick 6 trục | 4 | 109 phép tính ([tác giả](https://courses.cs.washington.edu/courses/cse466/14au/labs/l4/madgwick_internal_report.pdf)) | 16 B | khoảng 5 µs | 100-1000 Hz | MCU có FPU |
| ESKF hướng | 6 | 1359 | 168 B | 0.06 ms | 100-400 Hz | MCU có FPU |
| EKF 2D, mục 03b.3 | 7 | 2011 | 224 B | 0.08 ms | 50-100 Hz | MCU có FPU hoặc PC |
| `robot_localization` EKF | 15 | 16 941 | 960 B | 0.7 ms (gói gốc chỉ chạy trên Linux) | 30-100 Hz | Raspberry Pi, PC |
| UKF 15 biến | 15 | 19 787, cộng 31 lần gọi $f$, $h$ | 960 B | 0.8 ms | 30-100 Hz | PC |
| [AMCL](04_amcl.md) 2000 hạt | 3 | tỉ lệ với hạt × tia | khoảng 128 kB | không | theo LiDAR, 5-10 Hz | PC |
| ICP, GICP, NDT | 3 hoặc 6 | tỉ lệ với số điểm × số vòng lặp | đám điểm | không | 5-20 Hz | PC |

Dùng `double` trên ESP32 thì phải mô phỏng bằng phần mềm, chậm hơn nhiều lần.

### 03b.9.4. Đánh đổi

| Bộ lọc | Mạnh | Yếu |
|---|---|---|
| Complementary, Mahony, Madgwick | Rẻ, dễ chỉnh | Độ lợi cố định, không biết mình đang sai |
| EKF | Rẻ nhất trong nhóm có hiệp phương sai | Cần Jacobian, hỏng khi bất định lớn |
| UKF | Không cần Jacobian | Trọng số âm, Cholesky có thể lỗi |
| ESKF | Đúng cho hướng 3D, sai số luôn nhỏ | Nhiều quy ước dễ nhầm |
| Hạt | Nhiều giả thuyết | Tốn, chỉ hợp với ít biến |

### 03b.9.5. Ví dụ số

ESP32 của repo A chạy PID 50 Hz, chu kỳ 20 ms. Thêm EKF 7 biến ở 50 Hz: $2011\cdot10/240\cdot10^6=84$ µs, tải $84\ \mu s\cdot50=0.4$ %. Thêm ESKF hướng ở 200 Hz: $57\ \mu s\cdot200=1.1$ %. Về tính toán, cả hai đều vừa. Nghẽn thật nằm ở thời gian đọc I2C và gửi micro-ROS qua Wi-Fi, chưa đo trong sách.

### 03b.9.6. Bẫy hay gặp

- **Đặt tần số bộ lọc cao hơn cảm biến.** `frequency: 200` với odometry 30 Hz chỉ phát thêm dự đoán, không thêm thông tin.
- **Lọc hai lần nối tiếp.** Đưa hướng đã qua Madgwick vào EKF: nhiễu có tương quan theo thời gian, bộ lọc sau tự tin quá mức. Ưu tiên đưa $\omega_z$ thô đã trừ bias.
- **Chọn theo tên.** UKF không tốt hơn EKF chỉ vì mới hơn. Đo NIS và NEES trên dữ liệu của mình.

### 03b.9.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Repo A muốn thêm MPU6050 cho robot chạy sàn phẳng. Chọn gì?</summary>

Trên ESP32: đọc $\omega_z$ ở 100 Hz trở lên, trừ bias lúc đứng yên, publish `/imu/data`. Trên PC: `robot_localization` với `ekf.yaml` ở mục 03b.7. Không cần Madgwick, vì roll và pitch không dùng. Không cần UKF, vì bất định mỗi bước rất nhỏ.
</details>

<details markdown="1">
<summary markdown="span">2. Repo B dừng ở mã QR mỗi 0.8 m. Có cần EKF không?</summary>

Mỗi mã QR cho vị trí tuyệt đối và đưa sai số về mức vài mm (`_references/sorting-robot-sim/docs/bao_cao/main.tex:441`). Trong 0.8 m, encoder với gyro đã trừ bias là đủ. EKF có ích để loại lần đọc QR sai bằng gating và để ước lượng $s$, $b$ dần dần.
</details>

## Nguồn

**Code và cấu hình đã đọc hoặc chạy**

- Repo A: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:23-61`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:95-104`, `_references/esp32-4wd-amr-ros2-humble/buoi/buoi12_van_hanh_va_trinh_bay.md:63`.
- Repo B: `_references/sorting-robot-sim/models/robot/robot.xml:27,110-111`, `_references/sorting-robot-sim/docs/bao_cao/main.tex:307,441`.
- `robot_localization` 3.5.5 (Humble): chạy `ekf_node`, đọc header và `ukf.yaml`. [Tài liệu cấu hình](https://docs.ros.org/en/rolling/p/robot_localization/configuring_robot_localization.html).
- Repo D: *ROS 2 Zero to Robot*, bài 09, Pouya Mansournia, [github.com/pouya-mansournia/ros2-zero-to-robot](https://github.com/pouya-mansournia/ros2-zero-to-robot), giấy phép CC BY 4.0. Viết cho ROS 2 Jazzy. Chương này chỉ trích ý ở mục 03b.6.6 và 03b.7.6 để phản biện, không chép nội dung.

**Tài liệu gốc của thuật toán.** Các công thức trong chương được dẫn xuất lại và kiểm tra bằng test. Những bài dưới đây chỉ được tra qua trích đoạn, chưa đọc toàn văn:

- S. Madgwick, [An efficient orientation filter for inertial and inertial/magnetic sensor arrays](https://courses.cs.washington.edu/courses/cse466/14au/labs/l4/madgwick_internal_report.pdf), 2010.
- R. Mahony, T. Hamel, J.-M. Pflimlin, [Nonlinear Complementary Filters on the Special Orthogonal Group](https://hal.archives-ouvertes.fr/hal-00488376), 2008.
- Tài liệu thư viện [`ahrs`](https://ahrs.readthedocs.io/en/latest/filters/madgwick.html), dùng để đối chiếu Madgwick và Mahony.

**Khóa học chạy nền**: [ROS2 Nav2 with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/) của Edouard Renard. Mới xem trang giới thiệu, không xem video. Phần giới thiệu không nêu các bộ lọc của chương này; khóa học hợp với chương 04 hơn.
