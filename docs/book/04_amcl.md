# Chương 4. AMCL: định vị trên bản đồ có sẵn

!!! abstract "Bước 8/22 · Tầng 2: Chiếc xe đầu tiên"
    - **Cần có trước**: mô hình chuyển động và covariance ([Bước 5](01_diff_drive_odometry.md)), vòng quét ([Bước 7](03_lidar_deskew.md)), xác suất cơ bản.
    - **Học xong làm được**: giải thích từng tham số AMCL của repo A, biết khi nào xe bị lạc và cách cứu.
    - **Nối sang bước sau**: bạn vừa đi trọn một robot thật, từ bánh xe tới bản đồ. Từ Bước 9, từng ý ở tầng này được làm lại ở dạng tổng quát.
    - **Đọc lần đầu**: đọc mục 4.2, các phần *Tại sao cần và hình dung*, *Tự kiểm tra* trong 4.3, rồi 4.6.4 và 4.6.6. Chứng minh, bảng đo và mục 4.6 còn lại để lượt hai.

Odometry ở chương 1 trôi dần, còn vòng quét ở chương 3 chỉ cho biết khoảng cách quanh xe. Chương này ghép hai nguồn đó với một bản đồ đã lưu để tìm vị trí thật của xe, bằng bộ lọc hạt (particle filter) mà Nav2 dùng: AMCL (Adaptive Monte Carlo Localization).

!!! info "Mức kiểm chứng"
    - **Đã chạy**: toàn bộ code và số liệu ([`ch04_amcl.py`](../scripts/ch04_amcl.py), 23 test trong [`test_ch04_amcl.py`](../scripts/test_ch04_amcl.py)). Ví dụ hành lang và số trong phần tự kiểm tra: [`test_tier2_examples.py`](../scripts/test_tier2_examples.py).
    - **Đã chạy với `nav2_amcl` 1.1.20 thật** (gói Humble của RoboStack, không phải Ubuntu 22.04): 11 test so từng công thức với thư viện đã biên dịch qua [`ch04_nav2_amcl.cpp`](../scripts/ch04_nav2_amcl.cpp); một test chạy node `amcl` với đúng `nav2_params.yaml` của repo A trên robot giả lập [`ch04_fake_robot.py`](../scripts/ch04_fake_robot.py).
    - **Mô phỏng, không phải robot thật**: phòng 6 m x 4 m của chương 3, bản đồ hoàn hảo trừ khi ghi khác, nhiễu tầm đo 15 mm (giả định).
    - **Chưa chạy**: launch file của repo A, `map_server`, phần còn lại của Nav2, xe thật.

```bash
pip install numpy pytest
python3 docs/scripts/ch04_amcl.py                 # khoảng 1 phút
python3 -m pytest -q docs/scripts/test_ch04_amcl.py   # phần cần Nav2 tự bỏ qua nếu thiếu
```

## 4.1. Ký hiệu, frame và tham số

Frame: `map` ($M$) → `odom` ($O$) → `base_footprint` ($B$) → `laser_frame` ($L$). $\mathbf T_{AB}$ đưa tọa độ từ $B$ sang $A$, như chương 3.

??? note "Ôn nhanh: xác suất cần cho chương này"
    - **Xác suất** là số từ 0 đến 1. Cộng mọi khả năng lại phải bằng 1.
    - **$p(A\mid B)$** đọc là "xác suất của $A$ **khi đã biết** $B$". $p(\text{thấy cửa}\mid\text{đứng ở cửa})$ và $p(\text{đứng ở cửa}\mid\text{thấy cửa})$ là hai số khác nhau. Cảm biến cho số đầu, ta cần số sau.
    - **Định lý Bayes** nối hai số đó: *niềm tin mới* tỉ lệ với *(khả năng thấy điều vừa thấy)* nhân *(niềm tin cũ)*. Nhân xong thì chia cho tổng để cộng lại bằng 1.
    - **Mẫu, hạt**: thay vì viết công thức của một phân bố, ta rải nhiều điểm. Chỗ nào dày điểm là chỗ xác suất cao.
    - **Độc lập**: biết cái này không giúp đoán cái kia. Khi đó xác suất cả hai cùng xảy ra bằng tích hai xác suất.

| Ký hiệu | Ý nghĩa | Đơn vị |
|---|---|---|
| $\mathbf x_t=(x,y,\theta)$ | Tư thế của $B$ trong $M$ tại lần cập nhật $t$ | m, m, rad |
| $\mathbf u_t$ | Độ dịch của odometry giữa hai lần cập nhật | m, m, rad |
| $\mathbf z_t=\{\mathbf p_i\}$ | Điểm cuối các tia LiDAR, trong $L$ | m |
| $\mathcal M$ | Bản đồ lưới chiếm dụng, cạnh ô $h$ | $h$: m |
| $\mathbf x^{[m]},\ w^{[m]}$ | Tư thế và trọng số của hạt $m=1,\dots,n$ | không thứ nguyên ($w$) |
| $\delta_{r1},\ \delta_t,\ \delta_{r2}$ | Quay lần đầu, tịnh tiến, quay lần hai | rad, m, rad |
| $\alpha_1,\dots,\alpha_4$ | Hệ số nhiễu chuyển động | mục 4.3.2 |
| $D(\cdot)$ | Khoảng cách từ một điểm tới ô bị chiếm gần nhất | m |
| $q_i$ | Điểm khớp của tia $i$ | không thứ nguyên |
| $k,\ \varepsilon,\ z$ | Số ngăn histogram có hạt, sai số KL cho phép, phân vị chuẩn | không thứ nguyên |
| $N,\ N_b$ | Số tia của vòng quét, số tia được dùng (`max_beams`) | không thứ nguyên |

Cấu hình của repo A trong `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml`:

| Tham số | Giá trị | Dòng |
|---|---|---|
| `alpha1` đến `alpha4` | 0.2 | 4-7 |
| `min_particles`, `max_particles` | 500, 2000 | 22, 21 |
| `pf_err` ($\varepsilon$), `pf_z` ($z$) | 0.05, 0.99 | 24, 25 |
| `laser_model_type`, `max_beams` | `likelihood_field`, 60 | 19, 20 |
| `z_hit`, `z_rand`, `sigma_hit` | 0.5, 0.5, 0.2 m | 36, 38, 31 |
| `laser_likelihood_max_dist`, `laser_max_range` | 2.0 m, 8.0 m | 16, 17 |
| `update_min_d`, `update_min_a` | 0.10 m, 0.15 rad | 35, 34 |
| `recovery_alpha_slow`, `recovery_alpha_fast` | 0, 0 (tắt) | 27, 26 |
| `transform_tolerance` | 0.5 s | 33 |
| `set_initial_pose`, `initial_pose` | `true`, gốc bản đồ | 41-46 |

AMCL chỉ chạy khi có encoder và không bật `slam:=true` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/navigation.launch.py:101-109`).

```mermaid
flowchart LR
    A["TF odom → base"] --> B["Dời hạt<br/>4.3.2"]
    B --> C["Chấm trọng số<br/>4.3.3"]
    S["/scan"] --> C
    M["/map"] --> C
    C --> D["Resample, KLD<br/>4.3.4"]
    D --> E["Cụm nặng nhất<br/>4.3.6"]
    E -->|"map → odom"| F["Nav2"]
    D --> B
```

## 4.2. Bài toán

### 4.2.1. Tại sao cần

Odometry trôi mãi không dừng: trong phép thử của chương, sau hai vòng phòng nó lệch 0.37 m và 21.6°. Gửi đích "đến cạnh bàn" thì xe đâm vào bàn.

LiDAR nhìn thấy tường, nhưng một vòng quét chỉ nói "phía trước 2 m có tường". Trong phòng có hàng trăm chỗ mà phía trước 2 m có tường. Phải ghép cả hai với bản đồ, qua nhiều lần nhìn, mới biết mình ở đâu.

### 4.2.2. Hình dung

Bạn bị bịt mắt đưa vào một tòa nhà quen, rồi được mở mắt trong một hành lang. Bạn nghĩ ra vài chỗ **có thể** là chỗ này. Đi vài bước, nhìn thêm, chỗ nào không khớp thì loại. Sau một lúc chỉ còn một chỗ.

AMCL làm y như vậy với vài nghìn "phỏng đoán". Mỗi phỏng đoán gọi là một **hạt**: một chiếc xe tưởng tượng đứng ở một chỗ, quay một hướng. Vòng lặp có ba nhịp:

1. **Dời**: xe thật đi 10 cm thì mọi xe tưởng tượng cũng đi khoảng 10 cm.
2. **Chấm điểm**: đặt vòng quét thật vào từng xe tưởng tượng. Điểm quét trùng tường trên bản đồ thì điểm cao.
3. **Chọn lọc**: hạt điểm cao được nhân thêm bản sao, hạt điểm thấp biến mất.

```mermaid
flowchart LR
    G["Nhiều phỏng đoán<br/>rải khắp nơi"] --> M["Dời theo<br/>odometry"]
    M --> S["Chấm điểm:<br/>vòng quét có khớp<br/>bản đồ không?"]
    S --> K["Giữ và nhân bản<br/>chỗ khớp"]
    K --> M
    K -.->|"sau vài lần"| O["Đám hạt gom<br/>quanh một chỗ"]
```

### 4.2.3. Vào và ra

- **Vào**: bản đồ $\mathcal M$ cố định; $\mathbf T_{OB}(t)$ từ odometry; vòng quét $\mathbf z_t$; có thể có phỏng đoán ban đầu.
- **Ra**: $\mathbf T_{MO}$, phần sửa sao cho $\mathbf T_{MO}\mathbf T_{OB}$ là tư thế thật của xe trên bản đồ.

Ba mức khó tăng dần:

1. **Bám vị trí**: biết gần đúng chỗ xuất phát.
2. **Định vị toàn cục**: không biết xe ở đâu.
3. **Robot bị nhấc đi** (kidnapped): bộ lọc đang tin chắc vào một chỗ sai.

Repo A chỉ cấu hình cho mức 1.

## 4.3. Mô hình toán và dẫn xuất

### 4.3.1. Từ bộ lọc Bayes đến bộ lọc hạt

#### Tại sao cần

Ba nhịp ở mục 4.2.2 nghe hợp lý, nhưng "chấm điểm" bao nhiêu là đúng? Định lý Bayes trả lời câu đó, và cho biết khi nào thì làm tắt được.

#### Giải phẫu

Giả sử $\mathbf x_t$ chỉ phụ thuộc $\mathbf x_{t-1},\mathbf u_t$, và $\mathbf z_t$ chỉ phụ thuộc $\mathbf x_t$ (giả thiết Markov, môi trường tĩnh). Định lý Bayes cho:

$$
\mathrm{bel}(\mathbf x_t)=\eta\,p(\mathbf z_t\mid\mathbf x_t,\mathcal M)\int p(\mathbf x_t\mid\mathbf u_t,\mathbf x_{t-1})\,\mathrm{bel}(\mathbf x_{t-1})\,d\mathbf x_{t-1}
$$

| Mảnh | Đọc bằng lời |
|---|---|
| $\mathrm{bel}(\mathbf x_{t-1})$ | Niềm tin cũ: xe ở từng chỗ với xác suất bao nhiêu |
| $p(\mathbf x_t\mid\mathbf u_t,\mathbf x_{t-1})$ | Nếu lúc trước ở $\mathbf x_{t-1}$ và odometry báo $\mathbf u_t$, thì giờ ở $\mathbf x_t$ dễ tới mức nào |
| $\int\dots d\mathbf x_{t-1}$ | Cộng qua **mọi** chỗ xuất phát có thể. Đây là nhịp **dời** |
| $p(\mathbf z_t\mid\mathbf x_t,\mathcal M)$ | Nếu xe đúng là ở $\mathbf x_t$, thì thấy vòng quét này dễ tới mức nào. Đây là nhịp **chấm điểm** |
| $\eta$ | Chia cho tổng, để mọi xác suất cộng lại bằng 1 |

Tích phân này không có dạng đóng vì $p(\mathbf z_t\mid\mathbf x_t,\mathcal M)$ phụ thuộc hình dạng phòng. Bộ lọc hạt biểu diễn $\mathrm{bel}$ bằng $n$ mẫu.

**Mệnh đề 1.** Nếu các hạt được dời bằng cách lấy mẫu $\mathbf x_t^{[m]}\sim p(\mathbf x_t\mid\mathbf u_t,\mathbf x_{t-1}^{[m]})$, thì trọng số đúng là $w^{[m]}\propto p(\mathbf z_t\mid\mathbf x_t^{[m]},\mathcal M)$.
*Chứng minh.* Xét cả quỹ đạo. Phân bố cần lấy mẫu là

$$
p(\mathbf x_{0:t}\mid\mathbf z_{1:t},\mathbf u_{1:t})=\eta\,p(\mathbf z_t\mid\mathbf x_t)\,p(\mathbf x_t\mid\mathbf x_{t-1},\mathbf u_t)\,p(\mathbf x_{0:t-1}\mid\mathbf z_{1:t-1},\mathbf u_{1:t-1})
$$

Sau resample ở bước trước, quỹ đạo của hạt theo phân bố $p(\mathbf x_{0:t-1}\mid\cdot)$; sau khi dời, theo tích của hai thừa số cuối. Trọng số là tỉ số giữa phân bố cần và phân bố đã dùng, bằng $\eta\,p(\mathbf z_t\mid\mathbf x_t)$. ∎

Nói gọn: nhịp dời đã lo phần tích phân, nên điểm của hạt **chỉ** còn là "vòng quét khớp tới mức nào".

#### Ví dụ số: lạc giữa ba cánh cửa giống nhau

Hành lang vòng khép kín có 5 ô, cửa ở ô 0, 1 và 3. Cảm biến báo "thấy cửa" với xác suất 0.8 khi đứng ở cửa, 0.1 khi không. Xe không biết mình ở đâu. Để dễ tính, coi mỗi lần xe tiến đúng một ô; [mục 03.1.5](03_estimation_localization.md#0315-vi-du-so) có ví dụ mà bước tiến cũng không chắc chắn.

| Bước | Ô 0 (cửa) | Ô 1 (cửa) | Ô 2 | Ô 3 (cửa) | Ô 4 |
|---|---|---|---|---|---|
| Lúc đầu | 0.200 | 0.200 | 0.200 | 0.200 | 0.200 |
| Thấy cửa: nhân với | 0.8 | 0.8 | 0.1 | 0.8 | 0.1 |
| Chia cho tổng 0.52 | 0.308 | 0.308 | 0.038 | 0.308 | 0.038 |
| Tiến một ô: dời cả hàng sang phải | 0.038 | 0.308 | 0.308 | 0.038 | 0.308 |
| Lại thấy cửa: nhân với | 0.8 | 0.8 | 0.1 | 0.8 | 0.1 |
| Chia cho tổng 0.369 | 0.083 | **0.667** | 0.083 | 0.083 | 0.083 |

Lần nhìn đầu không phân biệt nổi ba cửa. Nhưng chỉ có một chỗ mà **hai cửa nằm liền nhau**, nên lần nhìn thứ hai dồn niềm tin về ô 1. Một vòng quét mơ hồ không sao, miễn là xe di chuyển và nhìn tiếp.

#### Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Xe tiến thêm một ô nữa và lần này không thấy cửa. Niềm tin ở ô 2 là bao nhiêu?</summary>

Dời: $(0.083,\ 0.083,\ 0.667,\ 0.083,\ 0.083)$. Xác suất "không thấy cửa" là 0.2 ở ô có cửa, 0.9 ở ô không cửa. Nhân: $(0.017,\ 0.017,\ 0.600,\ 0.017,\ 0.075)$, tổng 0.725. Ô 2 được $\frac{0.600}{0.725}=0.83$. **Không thấy** cũng là thông tin.
</details>

<details markdown="1">
<summary markdown="span">2. Nếu cảm biến báo "thấy cửa" với xác suất 0.5 ở mọi nơi thì sao?</summary>

Mọi ô nhân với cùng một số, chia cho tổng thì về như cũ. Cảm biến không phân biệt được các chỗ thì không cho thông tin gì, dù đo bao nhiêu lần.
</details>

### 4.3.2. Mô hình chuyển động

#### Tại sao cần và hình dung

Odometry báo tiến 10 cm. Thật ra xe có thể đã tiến 9.7 hay 10.4 cm. Nếu mọi hạt đều dời đúng 10 cm thì đám hạt không bao giờ chứa vị trí thật. Vì vậy **mỗi hạt dời một chút khác nhau**: cả đám nở ra, và trong đó có vài hạt trúng.

Cho 500 người cùng nghe lệnh "đi 10 bước", mỗi người dừng ở một chỗ hơi khác. Mọi chuyển động nhỏ được tách thành ba động tác, mỗi động tác có sai số riêng:

```mermaid
flowchart LR
    A["Xoay về hướng<br/>điểm đến: δ_r1"] --> B["Đi thẳng: δ_t"] --> C["Xoay về hướng<br/>cuối cùng: δ_r2"]
    A -.- NA["± nhiễu"]
    B -.- NB["± nhiễu"]
    C -.- NC["± nhiễu"]
```

#### Giải phẫu

Tách độ dịch của odometry từ $(\bar x,\bar y,\bar\theta)$ đến $(\bar x',\bar y',\bar\theta')$ thành quay, đi thẳng, quay:

$$
\delta_t=\sqrt{(\bar x'-\bar x)^2+(\bar y'-\bar y)^2},\quad
\delta_{r1}=\operatorname{atan2}(\bar y'-\bar y,\ \bar x'-\bar x)-\bar\theta,\quad
\delta_{r2}=\bar\theta'-\bar\theta-\delta_{r1}
$$

Nếu $\delta_t<0.01$ m thì đặt $\delta_{r1}=0$, vì hướng của một đoạn quá ngắn chỉ là nhiễu. Mỗi hạt nhận một bộ $(\hat\delta_{r1},\hat\delta_t,\hat\delta_{r2})$ có nhiễu Gauss riêng, với phương sai

$$
\sigma_{r1}^2=\alpha_1\tilde\delta_{r1}^2+\alpha_2\delta_t^2,\qquad
\sigma_{r2}^2=\alpha_1\tilde\delta_{r2}^2+\alpha_2\delta_t^2
$$

$$
\sigma_t^2=\alpha_3\delta_t^2+\alpha_4(\tilde\delta_{r1}^2+\tilde\delta_{r2}^2),\qquad
\tilde\delta=\min(\lvert\delta\rvert,\ \pi-\lvert\delta\rvert)
$$

$\tilde\delta$ làm cho chạy lùi ($\delta_{r1}=\pm\pi$) không bị coi là quay đầu. Hạt được dời:

$$
x\leftarrow x+\hat\delta_t\cos(\theta+\hat\delta_{r1}),\quad
y\leftarrow y+\hat\delta_t\sin(\theta+\hat\delta_{r1}),\quad
\theta\leftarrow\theta+\hat\delta_{r1}+\hat\delta_{r2}
$$

Bốn hệ số trả lời bốn câu hỏi, càng lớn thì đám hạt càng nở nhanh:

| Hệ số | Câu hỏi | Đơn vị |
|---|---|---|
| $\alpha_1$ | Xoay làm sai **góc** bao nhiêu? | không thứ nguyên |
| $\alpha_2$ | Đi thẳng làm sai **góc** bao nhiêu? | rad²/m² |
| $\alpha_3$ | Đi thẳng làm sai **quãng đường** bao nhiêu? | không thứ nguyên |
| $\alpha_4$ | Xoay làm sai **quãng đường** bao nhiêu? | m²/rad² |

**$\alpha$ là tỉ số phương sai, không phải tỉ số sai số.** $\alpha_3=0.2$ nghĩa là $\sigma_t=\sqrt{0.2}\,\delta_t=45\ \%$ quãng đường, không phải 20 %.

**Nhiễu tích lũy phụ thuộc bước cập nhật.** Đi quãng $S$ theo $S/d$ bước độc lập, phương sai cộng dồn:

$$
\sigma_S=\sqrt{\tfrac Sd\,\alpha_3d^2}=\sqrt{\alpha_3\,d\,S}
$$

Tăng `update_min_d` cũng là tăng nhiễu. Sai số thật của odometry ở chương 1 thì ngược lại: sai bán kính $s$ % gây lệch $s$ % của $S$, không giảm nhờ trung bình. Vì vậy phải chọn $\alpha$ đủ lớn để đám hạt trùm được độ lệch hệ thống trong một bước.

#### Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Repo A, xe xoay tại chỗ 0.15 rad (đúng ngưỡng cập nhật). Đám hạt nở ra bao nhiêu?</summary>

$\delta_t=0$, $\delta_{r1}=0$, $\delta_{r2}=0.15$. Góc: $\sigma_{r2}=\sqrt{0.2}\cdot0.15=0.067$ rad $=3.8°$. Vị trí cũng nở: $\sigma_t=\sqrt{0.2\cdot0.15^2}=0.067$ m, dù odometry báo không đi đâu cả. Đó là việc của $\alpha_4$.
</details>

<details markdown="1">
<summary markdown="span">2. Muốn sai số quãng đường mỗi bước bằng 10 % thì đặt alpha3 bao nhiêu?</summary>

$\sqrt{\alpha_3}=0.1$ nên $\alpha_3=0.01$. Đặt 0.1 thì sai số là 32 %.
</details>

### 4.3.3. Mô hình đo likelihood field

#### Tại sao cần và hình dung

Đây là nhịp chấm điểm. In vòng quét lên một tấm phim trong suốt rồi đặt tấm phim lên bản đồ, theo đúng vị trí và hướng của hạt. Chấm nào nằm trúng tường được điểm cao, càng xa tường càng ít điểm. Cộng điểm các chấm là điểm của hạt.

Mỗi lần chấm phải làm cho vài trăm hạt, mỗi hạt 60 tia. Để nhanh, ta tính **trước một lần** khoảng cách từ mọi ô tới bức tường gần nhất, lúc chạy chỉ tra bảng.

```mermaid
flowchart LR
    P["Điểm cuối tia<br/>trong LiDAR"] -->|"tư thế của hạt"| E["Điểm trên bản đồ"]
    E -->|"tra bảng"| D["D: cách tường<br/>gần nhất bao xa"]
    D -->|"đường cong chuông"| Q["q: điểm của tia"]
    Q -->|"gộp 60 tia"| W["W: điểm của hạt"]
```

#### Giải phẫu

Đặt điểm cuối của tia lên bản đồ theo tư thế của hạt, rồi tra khoảng cách tới vật cản gần nhất:

$$
\mathbf e_i=\mathbf T_{MB}\big(\mathbf x^{[m]}\big)\,\mathbf T_{BL}\,\mathbf p_i,\qquad
\boxed{q_i=z_{hit}\exp\Big(-\frac{D(\mathbf e_i)^2}{2\sigma_{hit}^2}\Big)+\frac{z_{rand}}{r_{max}}}
$$

- **Phần thứ nhất** là đường cong hình chuông: bằng $z_{hit}$ khi trúng tường ($D=0$), còn 61 % khi lệch $1\sigma_{hit}$, gần 0 khi lệch $3\sigma_{hit}$.
- **Phần thứ hai** là mức sàn: tia nào cũng có thể trúng người, chân ghế hay đo sai. Nhờ mức sàn, một tia lạ không kéo điểm về 0.
- $D$ được tính sẵn cho mọi ô, chặn trên ở `laser_likelihood_max_dist`. Điểm rơi ngoài bản đồ nhận giá trị chặn.
- Tia dài từ $r_{max}$ trở lên bị bỏ, nên tia $+\infty$ của chương 3 không ảnh hưởng.
- Chỉ dùng một tia trong mỗi $\big\lfloor\frac{N-1}{N_b-1}\big\rfloor$ tia. Với $N=360$, $N_b=60$ là 60 tia, cách nhau 6°.
- Mô hình này không xét vật chắn giữa đường tia. Đổi lại, $q_i$ liên tục theo tư thế và mỗi tia chỉ tốn một lần tra bảng.

**Ghép các tia.** Nếu các tia độc lập thì $p(\mathbf z\mid\mathbf x)=\prod_iq_i$. Nhưng `likelihood_field` của `nav2_amcl` không làm vậy:

$$
\boxed{W=1+\sum_{i=1}^{N_b}q_i^3}
\qquad\text{thay cho}\qquad
W_\Pi=\prod_{i=1}^{N_b}q_i
$$

Công thức bên trái đã được đối chiếu với thư viện biên dịch, sai khác dưới $10^{-6}$. Tích đúng nghĩa xác suất có trong `likelihood_field_prob`. Hệ quả với tham số của repo A, $q_i\in[0.0625,\ 0.5625]$:

| | $W$ (`likelihood_field`) | $W_\Pi$ (`likelihood_field_prob`) |
|---|---|---|
| Tỉ số trọng số lớn nhất / nhỏ nhất với 60 tia | 11.5 | $9^{60}\approx1.8\cdot10^{57}$ |
| Một tia sai tác động tối đa | Cộng thêm 0.18 | Chia cho 9 |
| Trọng số khi lệch 5 cm (đúng chỗ = 1) | 0.97 | 0.53 |
| Lệch 10 cm | 0.90 | 0.086 |
| Lệch 5° | 0.78 | 0.0009 |

$W$ phân biệt kém nên đám hạt luôn rộng, nhưng khó bị vật lạ đánh lừa. $W_\Pi$ ngược lại. Mục 4.6 đo cả hai mặt.

#### Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Ba hạt: hạt A mọi tia trúng tường, hạt B mọi tia lệch 10 cm, hạt C mọi tia lệch 50 cm. Tính phần trọng số của mỗi hạt theo hai cách ghép.</summary>

$q=0.5625,\ 0.5037,\ 0.0845$. Theo $W=1+60q^3$: $11.68,\ 8.67,\ 1.04$, tức **55 %, 41 %, 5 %**. Theo tích: **99.9 %, 0.1 %, gần 0 %**. Cách của Nav2 giữ lại cả hạt lệch 10 cm, cách tích gần như chỉ giữ A.
</details>

<details markdown="1">
<summary markdown="span">2. Nếu đặt z_rand = 0 với cách ghép tích thì chuyện gì xảy ra khi có một người đứng trước xe?</summary>

Tia trúng người kết thúc giữa phòng, $D$ lớn nên $q\approx0$ và tích của hạt **đúng** gần bằng 0. Một hạt sai mà các tia đó tình cờ rơi gần tường lại thắng áp đảo. $z_{rand}$ là phần dành cho những gì bản đồ không biết.
</details>

### 4.3.4. Lấy mẫu lại và KLD-sampling {#resampling}

#### Tại sao cần và hình dung

Không chọn lọc thì sau vài lần, phần lớn hạt nằm ở chỗ vô lý và chỉ một hai hạt có trọng số đáng kể: tốn CPU cho những chiếc xe tưởng tượng chắc chắn sai. Resample là **bốc thăm có hoàn lại**, hạt điểm cao có nhiều vé hơn. Hạt tốt được bốc nhiều lần, hạt tệ không được bốc lần nào.

Bao nhiêu hạt thì đủ? Đám hạt rải khắp phòng cần nhiều, đám hạt đã gom một chỗ cần ít. KLD-sampling đếm xem đám hạt **chiếm bao nhiêu ngăn**, rồi chọn số hạt theo đó.

```mermaid
flowchart TB
    A["Bốc một hạt<br/>theo trọng số"] --> B{"Rơi vào<br/>ngăn mới?"}
    B -->|"có"| K["k tăng 1<br/>cần thêm hạt: n(k) tăng"]
    B -->|"không"| C{"Đã đủ<br/>n(k) hạt?"}
    K --> C
    C -->|"chưa"| A
    C -->|"đủ"| D["Dừng"]
```

#### Giải phẫu

Resample rút hạt mới từ đám hạt cũ, xác suất tỉ lệ với $w$. `nav2_amcl` rút từng hạt độc lập (multinomial).

**Mệnh đề 2.** Resample $n$ hạt có trọng số bằng nhau làm phương sai của đám hạt giảm trung bình theo hệ số $1-\frac1n$.
*Chứng minh.* Hạt mới là $n$ mẫu độc lập từ phân bố rời rạc của hạt cũ, có phương sai $s^2$. Phương sai mẫu (chia cho $n$) của $n$ mẫu độc lập có kỳ vọng $(1-\frac1n)s^2$. ∎

Xe đứng yên mà vẫn resample thì đám hạt tự co lại dù không có thông tin mới: 500 hạt ở 4.8 Hz còn 56 % phương sai sau 60 s. Vì vậy AMCL chỉ cập nhật khi odometry dời quá `update_min_d` hoặc `update_min_a`.

**Cần bao nhiêu hạt?** Chia không gian $(x,y,\theta)$ thành ngăn 0.5 m x 0.5 m x 10° và gọi $k$ là số ngăn có hạt.

**Mệnh đề 3.** Để sai số $\mathrm{KL}(\hat p\,\Vert\,p)\le\varepsilon$ với xác suất $\Phi(z)$, cần khoảng

$$
\boxed{n=\frac{k-1}{2\varepsilon}\Big(1-\frac{2}{9(k-1)}+\sqrt{\frac{2}{9(k-1)}}\;z\Big)^3}
$$

*Chứng minh.* Gọi $\hat p$ là tần suất của $n$ mẫu trên $k$ ngăn. Đó là ước lượng hợp lý cực đại, và $2n\,\mathrm{KL}(\hat p\Vert p)$ chính là thống kê tỉ số hợp lý, hội tụ về phân bố $\chi^2_{k-1}$ khi $n$ lớn. Vậy $P(\mathrm{KL}\le\varepsilon)\approx P(\chi^2_{k-1}\le2n\varepsilon)$, và cần $2n\varepsilon=\chi^2_{k-1,\,\Phi(z)}$. Xấp xỉ Wilson-Hilferty cho $\chi^2_{\nu,\,\Phi(z)}\approx\nu\big(1-\frac2{9\nu}+z\sqrt{\frac2{9\nu}}\big)^3$ với $\nu=k-1$. ∎

$k$ chưa biết trước, nên AMCL vừa rút vừa đếm ngăn, dừng khi số hạt vượt $n(k)$, rồi kẹp trong $[n_{min},n_{max}]$.

!!! warning "`pf_z` là phân vị, không phải xác suất"
    `pf_z: 0.99` được đưa thẳng vào chỗ của $z$, tức xác suất chỉ là $\Phi(0.99)=83.9\ \%$. Muốn 99 % phải đặt 2.326. Đo trên 20000 lần rút với $k=50$: 82.6 % và 98.8 %, thấp hơn lý thuyết một chút vì $\chi^2$ chỉ đúng tiệm cận.

    Với repo A tham số này gần như vô hại: khi đang bám vị trí, $k$ nhỏ và `min_particles` quyết định.

#### Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Đưa 10 hạt vào ví dụ hành lang ở mục 4.3.1, mỗi ô 2 hạt. Sau lần thấy cửa đầu tiên và một lần resample, trung bình mỗi ô còn mấy hạt?</summary>

Trọng số mỗi hạt là 0.8 hoặc 0.1, tổng $6\cdot0.8+4\cdot0.1=5.2$. Ô có cửa: $10\cdot\frac{1.6}{5.2}=3.08$ hạt; ô không cửa: $10\cdot\frac{0.2}{5.2}=0.38$ hạt. Chia cho 10 ra đúng $0.308$ và $0.038$ của bảng Bayes. Đám hạt là **bản sao thô** của niềm tin.
</details>

<details markdown="1">
<summary markdown="span">2. Vẫn 10 hạt đó. Có thể xảy ra việc không còn hạt nào ở ô đúng không?</summary>

Có. Resample là bốc thăm nên có may rủi. Chạy 20 000 lần, 2.8 % số lần không còn hạt nào ở ô 1 sau hai lần thấy cửa, và khi đó bộ lọc không tự quay lại được. Nhiều hạt hơn thì hiếm gặp hơn: đó là lý do có `min_particles`.
</details>

<details markdown="1">
<summary markdown="span">3. Đám hạt chiếm 20 ngăn. Công thức cần bao nhiêu hạt? Repo A giữ bao nhiêu?</summary>

$n(20)=250$ với `pf_z` = 0.99. `min_particles` = 500 lớn hơn nên repo A giữ khoảng 500. Phải tới 43 ngăn thì công thức mới bắt đầu quyết định.
</details>

### 4.3.5. Phục hồi khi mất vị trí

#### Tại sao cần và hình dung

Ai đó bê xe sang phòng khác. Mọi hạt vẫn ở phòng cũ, và resample chỉ sao chép những hạt **đang có**. Không hạt nào ở phòng mới thì mãi mãi không có.

Dấu hiệu nhận biết: điểm trung bình của cả đám tụt đột ngột, vì vòng quét không còn khớp ở đâu. Cách chữa: rải thêm vài hạt ngẫu nhiên khắp bản đồ, mong một hạt rơi trúng chỗ.

```mermaid
flowchart LR
    OK["Bám đúng<br/>điểm trung bình cao"] -->|"xe bị<br/>nhấc đi"| LOST["Mất vị trí<br/>điểm trung bình tụt"]
    LOST --> Q{"Recovery<br/>bật?"}
    Q -->|"không (repo A)"| STUCK["Kẹt ở chỗ sai"]
    Q -->|"có"| INJ["Rải thêm hạt<br/>khắp bản đồ"]
    INJ --> HIT{"Có hạt<br/>rơi trúng?"}
    HIT -->|"có"| BACK["Đám hạt gom lại<br/>chỗ đúng"]
    HIT -->|"chưa"| INJ
```

#### Giải phẫu

Resample không sinh ra hạt ở chỗ mới. AMCL theo dõi trung bình trọng số $\bar w$ bằng hai bộ lọc nhanh, chậm và bơm hạt ngẫu nhiên khi trung bình nhanh tụt xuống:

$$
w_s\leftarrow w_s+\alpha_s(\bar w-w_s),\quad
w_f\leftarrow w_f+\alpha_f(\bar w-w_f),\quad
p_{rand}=\max\Big(0,\ 1-\frac{w_f}{w_s}\Big)
$$

**Mệnh đề 4.** Trong `nav2_amcl`, $\bar w$ tỉ lệ nghịch với số hạt $n$.
*Chứng minh.* Sau resample mỗi hạt có trọng số $1/n$. Bước đo nhân thêm $W^{[m]}$, rồi lấy trung bình trên $n$ hạt: $\bar w=\frac1n\sum_m\frac{W^{[m]}}n=\frac1n\,\overline W$. ∎

Vì KLD làm $n$ thay đổi, $\bar w$ thay đổi theo dù bản đồ khớp như cũ. Khi vừa bơm hạt ngẫu nhiên, $n$ tăng và cả hai trung bình bị xóa về 0. Lần sau $w_s$ khởi động ở mức thấp, rồi $n$ giảm làm $w_f$ tăng, nên $p_{rand}=0$ và việc bơm dừng lại. Đã đo trực tiếp trên thư viện: $\bar w\propto1/n$, hai trung bình bị xóa sau khi bơm, và không bơm khi $w_f>w_s$.

#### Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. w_s = 0.50, w_f = 0.40. Bao nhiêu phần trăm hạt mới được rải ngẫu nhiên?</summary>

$p_{rand}=1-\frac{0.40}{0.50}=20\ \%$. Nếu $w_f$ lên lại bằng hoặc hơn $w_s$ thì $p_{rand}=0$.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao cần hai trung bình, nhanh và chậm, thay vì so với một ngưỡng cố định?</summary>

Điểm trung bình phụ thuộc phòng, số tia, độ chính xác bản đồ. Ngưỡng đúng cho phòng này sai cho phòng khác. Trung bình chậm nhớ "bình thường ở đây là bao nhiêu", trung bình nhanh nói "ngay lúc này là bao nhiêu". So hai số đó thì không cần chọn ngưỡng.
</details>

### 4.3.6. Từ đám hạt đến `map → odom`

#### Tại sao cần và hình dung

Nav2 cần **một** vị trí, không cần 2000. Và vị trí đó phải tới Nav2 qua TF, trong khi TF `odom` → `base_footprint` đã do odometry giữ (một frame chỉ được có một cha, [mục 01.6](01_architecture_dds_tf2.md#tf2)).

Vì vậy AMCL không nói "xe ở đâu". Nó nói "**cả tấm bản đồ của odometry phải dời và xoay bao nhiêu** cho khớp bản đồ thật". Giống lát một tấm kính có vẽ đường đi của xe lên bản đồ giấy: odometry vẽ tiếp trên kính, AMCL chỉ chỉnh tấm kính.

```mermaid
flowchart LR
    A["Đám hạt"] --> B["Gom cụm<br/>chọn cụm nặng nhất"]
    B --> C["T_MB: xe trên bản đồ"]
    O["T_OB: xe theo odometry<br/>cùng thời điểm"] --> D["T_MO = T_MB · T_OB đảo"]
    C --> D
    D -->|"TF map → odom"| N["Nav2"]
```

#### Giải phẫu

Lấy trung bình cả đám là sai khi có hai cụm: kết quả rơi vào giữa. AMCL gom các ngăn kề nhau thành cụm, chọn cụm nặng nhất rồi lấy trung bình, góc tính bằng trung bình vòng tròn:

$$
\hat\theta=\operatorname{atan2}\Big(\sum_m\sin\theta^{[m]},\ \sum_m\cos\theta^{[m]}\Big),\qquad
\boxed{\mathbf T_{MO}=\hat{\mathbf T}_{MB}\,\mathbf T_{OB}(t)^{-1}}
$$

- $t$ là stamp của vòng quét, nên stamp sai (mục 3.4) làm $\mathbf T_{MO}$ sai.
- TF được phát với mốc giờ $t+$`transform_tolerance`, tức repo A cho phép dùng phần sửa cũ thêm 0.5 s.
- Giữa hai lần cập nhật, $\mathbf T_{MO}$ giữ nguyên và odometry lo phần chuyển động.
- Covariance trong `/amcl_pose` là của **toàn bộ** đám hạt, không phải của cụm được chọn. Đã đối chiếu message của node thật.

#### Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. 60 % hạt quanh x = 1 m, 40 % quanh x = 5 m. Trung bình cả đám là bao nhiêu? AMCL báo gì?</summary>

Trung bình cả đám là 2.6 m, nơi không có hạt nào. AMCL chọn cụm nặng hơn và báo $x\approx1$ m.
</details>

<details markdown="1">
<summary markdown="span">2. Ba hạt có hướng 179°, −179° và 177°. Hướng trung bình là bao nhiêu?</summary>

179°. Trung bình cộng thông thường ra 59°, sai hẳn, vì 179° và −179° thật ra chỉ cách nhau 2°. Cộng sin, cộng cos rồi lấy $\operatorname{atan2}$ thì đúng.
</details>

<details markdown="1">
<summary markdown="span">3. Odometry báo (2, 1, 0°), AMCL ước lượng (3, 1, 90°). map → odom là gì? Sau đó odometry báo xe tới (2.5, 1, 0°) thì xe ở đâu trên bản đồ?</summary>

Góc là 90°. Vị trí: $(3,1)-\mathbf R(90°)(2,1)=(3,1)-(-1,2)=(4,-1)$. Khi odometry báo $(2.5,1)$: $(4,-1)+\mathbf R(90°)(2.5,1)=(4,-1)+(-1,2.5)=(3,\ 1.5)$. Odometry tiến theo $x$ nhưng trên bản đồ xe tiến theo $y$, đúng vì mũi xe đang hướng 90°.
</details>

## 4.4. Mã giả

```text
function INIT(map, guess):
    D <- distance to the nearest occupied cell, for every cell
    particles <- n_max samples of guess, or uniform over the free cells

function ON_SCAN(points, t):
    odom <- T_OB(t)
    if not first scan and odom moved less than update_min_d and update_min_a:
        return                                          # map -> odom unchanged
    for each particle m:
        x[m] <- SAMPLE_MOTION(x[m], odom change)
        W[m] <- 1 + sum over selected rays of q(D at the endpoint)^3
    p_rand <- RECOVERY(average weight)
    new <- {}
    repeat
        add a random free pose with probability p_rand,
        otherwise particle m drawn with probability W[m] / sum(W)
        k <- number of histogram bins that contain particles
    until size(new) > clamp(n(k), n_min, n_max)
    pose <- mean of the heaviest cluster of new
    publish map -> odom = pose * inverse(odom), stamped t + transform_tolerance
```

## 4.5. Code chạy được

**Bảng khoảng cách và mô hình chuyển động:**

```python title="docs/scripts/ch04_amcl.py"
--8<-- "docs/scripts/ch04_amcl.py:field"


--8<-- "docs/scripts/ch04_amcl.py:motion"
```

**Mô hình đo.** `compose` và `invert` lấy từ `ch03_lidar.py`:

```python title="docs/scripts/ch04_amcl.py"
--8<-- "docs/scripts/ch04_amcl.py:sensor"
```

**Resample, số hạt KLD và ước lượng tư thế:**

```python title="docs/scripts/ch04_amcl.py"
--8<-- "docs/scripts/ch04_amcl.py:resample"
```

**Bộ lọc hoàn chỉnh:**

```python title="docs/scripts/ch04_amcl.py"
--8<-- "docs/scripts/ch04_amcl.py:filter"
```

**Chạy node `amcl` thật không cần robot** `[Đề xuất mới - chưa có trong repo gốc]`. `ch04_fake_robot.py` phát `/clock`, `/map`, `/scan`, TF, tự kích hoạt lifecycle của `/amcl` rồi in sai số so với vị trí thật. Terminal 1, từ thư mục gốc của sách:

```bash
ros2 run nav2_amcl amcl --ros-args --params-file _references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml -p use_sim_time:=true
```

Terminal 2:

```bash
python3 docs/scripts/ch04_fake_robot.py --stamp start
```

Có thể mở RViz2 với `use_sim_time:=true` để xem `/particle_cloud` (chưa thử). Thêm `--unknown-start` để thử định vị toàn cục, `--start 0.3 0.2 15` để đặt xe lệch vạch.

## 4.6. Phân tích

### 4.6.1. Độ phức tạp

- **Bảng khoảng cách**: tính một lần khi nhận bản đồ. Code của sách là $O\big(n_xn_y(n_x+n_y)\big)$.
- **Mỗi lần cập nhật**: $O(nN_b)$ lần tra bảng, cộng $O(n\log n)$ cho resample và gom cụm. Bộ nhớ $O(n+n_xn_y)$.
- **Đo trên node thật** (máy chủ của phiên này, không phải laptop chạy xe): 500 hạt dùng khoảng 1.5 % một nhân CPU, 2000 hạt khoảng 3.3 %.

### 4.6.2. Tham số chỉnh định

Quỹ đạo thử: hai vòng quanh phòng, 21.9 m trong 95 s. Odometry sai +2 % quãng đường và +3 % góc, nên tự nó kết thúc lệch 0.37 m và 21.6°. Mỗi dòng gộp 6 lần chạy; sai số đo ngay trước mỗi lần cập nhật.

| Cấu hình | RMS vị trí (mm) | RMS hướng (°) | Lớn nhất (mm) |
|---|---|---|---|
| **Repo A, scan đã khử méo** | **18.7** | **0.79** | 61 |
| Repo A, stamp đầu vòng, không khử méo | 32.8 | 1.66 | 80 |
| Repo A, stamp lúc nhận, không khử méo | 25.8 | 1.03 | 64 |
| `alpha` = 0.002 | 38.1 | 2.00 | 81 |
| `alpha` = 0.02 | 23.9 | 1.08 | 69 |
| `alpha` = 0.5 | 24.3 | 0.85 | 91 |
| `min_particles` = 100 (trung bình 152 hạt) | 33.7 | 1.13 | 99 |
| `min_particles` = 2000 | 13.0 | 0.62 | 32 |
| `sigma_hit` = 0.1 | 15.7 | 0.64 | 52 |
| **2000 hạt và `sigma_hit` = 0.1** | **10.0** | **0.49** | 31 |
| `update_min_d` = 0.25, `update_min_a` = 0.2 | 36.8 | 1.15 | 148 |
| `likelihood_field_prob` | 5.5 | 0.19 | 16 |

- **`alpha`**: nhỏ quá thì đám hạt không theo kịp odometry lệch, lớn quá thì đám hạt loãng. 0.2 là hợp lý ở đây.
- **Số hạt**: đòn bẩy rẻ nhất. `pf_z` = 2.33 cho kết quả giống hệt 0.99 vì `min_particles` đang quyết định.
- **Khử méo** (chương 3): giảm RMS 28 đến 43 %. Thứ hạng giữa hai kiểu stamp chưa khử không cố định: đổi dấu sai số góc của odometry thành −3 % thì RMS hướng là 0.83° với stamp đầu vòng và 2.04° với stamp lúc nhận.
- **`z_max`, `z_short`, `lambda_short`, `beam_skip_*`**: không có tác dụng với `likelihood_field`. Constructor của lớp này chỉ nhận `z_hit`, `z_rand`, `sigma_hit`, khoảng cách tối đa và số tia.

**Mô hình tích có nên dùng?** Khi phòng đúng như bản đồ, nó chính xác hơn 3 lần. Khi có người che 60 % số tia:

| Cấu hình, 60 % tia bị che | RMS (mm) | Lớn nhất (mm) |
|---|---|---|
| `likelihood_field` | 30.3 | 84 |
| `likelihood_field`, 2000 hạt, `sigma_hit` = 0.1 | **15.7** | 91 |
| `likelihood_field_prob` | 138.9 | **1095** |

Nên giữ `likelihood_field`. Đề xuất cho repo A `[Đề xuất mới - chưa có trong repo gốc]`, mới kiểm chứng bằng mô phỏng với bản đồ hoàn hảo:

```diff
# nav2_params.yaml, amcl
-    min_particles: 500
+    min_particles: 2000
-    sigma_hit: 0.2
+    sigma_hit: 0.1
-    scan_topic: scan
+    scan_topic: scan_deskewed      # node khử méo ở chương 3
```

Bản đồ thật có tường dày và méo hơn. Nếu `sigma_hit` = 0.1 làm định vị giật thì quay về 0.2.

### 4.6.3. So với node thật

Cùng quỹ đạo, node `amcl` với tham số repo A, mỗi dòng một lần chạy, bản đồ đã bù nửa ô (mục 4.6.5):

| Cấu hình | Code của sách (mm) | Node `amcl` (mm) |
|---|---|---|
| Repo A, đã khử méo | 18.7 | 19.1 |
| Repo A, stamp đầu vòng | 32.8 | 33.0 |
| 2000 hạt, `sigma_hit` = 0.1 | 10.0 | 9.6 |
| `likelihood_field_prob` | 5.5 | 5.6 |

Covariance trong `/amcl_pose` của node cho độ lệch chuẩn 12 cm, 9 cm và 7.2°, trong khi sai số thật chỉ 2 đến 4 cm. Đó là độ rộng của đám hạt do $W$ phân biệt kém, **không phải độ chính xác**. Đừng dùng nó làm nhiễu đo cho EKF mà không hiệu chỉnh lại.

### 4.6.4. Khởi tạo

!!! warning "`set_initial_pose: true` đặt mọi hạt vào đúng một điểm"
    Khi khởi tạo từ tham số, node thật phát ra 2000 hạt trùng nhau, độ lệch chuẩn bằng 0. Nút **2D Pose Estimate** của RViz thì gửi kèm covariance 0.25 m² và 0.0685 rad² (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/rviz/navigation.rviz:319-321`), tức 0.5 m và 15°.

Xe đặt lệch vạch, sau đó chạy một vòng tròn bán kính 0.5 m trong 15.7 s. Thời gian tới khi sai số giữ dưới 10 cm và 5°, trung vị của 12 lần:

| Lệch so với vạch | Hạt tại một điểm (repo A) | Hạt trải theo RViz |
|---|---|---|
| (0.1, 0.05) m, 5° | 2.0 s | 1.1 s |
| (0.3, 0.2) m, 15° | 4.9 s | **2.4 s** |
| (0.5, −0.3) m, 0° | 10.5 s | **2.8 s** |
| 60° tại chỗ | 11.8 s | 6.4 s |
| 90° tại chỗ | **0/12 lần thành công** | 1/12 lần thành công |

Node thật, một lần chạy với độ lệch (0.3, 0.2) m, 15°: 6.6 s và 3.2 s.

- Repo A yêu cầu đặt xe đúng vạch xuất phát (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/README.md:187`). Không chắc đúng vạch thì bấm **2D Pose Estimate** trước khi gửi đích, dù vị trí hiện ra trông gần đúng.
- Sau đó phải **lái xe đi một đoạn**: đứng yên thì AMCL không cập nhật. Repo A có dặn điều này (`_references/esp32-4wd-amr-ros2-humble/buoi/buoi11_nav2_tu_dan_duong.md:105`).
- Lệch 90° hội tụ vào một nghiệm sai cách chỗ thật 0.7 m, nơi chỉ 55 % số tia khớp tường. Đám hạt gom gọn nhưng không tự thoát ra được.

**Không biết vị trí** (`/reinitialize_global_localization`), sau hai vòng tròn, 20 lần:

| Số hạt tối đa | Đúng chỗ |
|---|---|
| 500 | 10/20 |
| 2000 (repo A) | 16/20 |
| 10000 | 18/20 |

Node thật với 2000 hạt, một lần chạy: đúng chỗ sau 5.7 s. Lần thất bại rơi vào tư thế xoay phòng 180°, cách chỗ thật khoảng 1.1 m. Phòng thử gần đối xứng, chỉ một chiếc hộp phá đối xứng; trọng số tại đó vẫn bằng 95 % chỗ đúng. Thêm hạt không giải quyết được đối xứng. Phải cho xe đi qua chỗ có hình dạng riêng, hoặc đặt thêm vật mốc.

### 4.6.5. Điều kiện thất bại

- **Robot bị nhấc đi.** Xe bị chuyển chỗ sau 16 s, rồi chạy tiếp gần 47 s:

    | `recovery_alpha_slow` / `fast` | Tìm lại được |
    |---|---|
    | 0 / 0 (repo A) | **0/16** |
    | 0.001 / 0.1 | 1/16 |
    | 0.001 / 0.1, cố định 2000 hạt | 8/16 |
    | 0.05 / 0.5, cố định 2000 hạt | 11/16 |

    Bật recovery mà để số hạt thay đổi thì gần như vô ích, đúng như Mệnh đề 4. Cách chắc chắn hơn: phát hiện mất vị trí rồi dừng xe và yêu cầu **2D Pose Estimate**. Bảng này đo bằng code của sách, chưa chạy trên node thật.

- **AMCL không tự báo sai.** Có thể theo dõi tỉ lệ tia rơi cách tường không quá 10 cm, hàm `match_ratio` `[Đề xuất mới - chưa có trong repo gốc]`:

    | Tình huống | `match_ratio` |
    |---|---|
    | Định vị đúng | 1.00 |
    | Bị nhấc đi, không tìm lại được | 0.53 |
    | Định vị đúng, 60 % tia bị người che | 0.63 |
    | Tường dời 0.4 m so với bản đồ | 0.81 |
    | Nghiệm xoay 180° | 0.95 |

    Chỉ số này bắt được trường hợp bị nhấc đi khi phòng vắng, nhưng không phân biệt được với đông người và không thấy nghiệm đối xứng.

- **Bản đồ cũ.** Một bức tường dài dời 0.4 m làm vị trí lệch RMS 241 mm, tối đa 430 mm; mô hình tích cũng lệch 208 mm. Đồ vật nhỏ thì gần như không sao: bỏ chiếc hộp 0.5 m x 0.4 m khỏi bản đồ, RMS chỉ tăng từ 18.7 lên 19.6 mm. Dời tường hoặc tủ lớn thì phải quét lại bản đồ.

- **Lệch nửa ô bản đồ.** Bản đồ ROS quy ước `origin` là góc dưới trái của ô (0, 0), tức tâm ô $i$ ở $\text{origin}+(i+\frac12)h$. `nav2_amcl` lại đặt tâm ô ở $\text{origin}+ih$. Node thật vì vậy lệch trung bình (−23, −25) mm với $h=50$ mm; dời `origin` thêm 25 mm thì còn (−6, −6) mm.

    Thử với bản đồ do slam_toolbox vẽ bằng cấu hình của repo A (3 lần, script phụ không nằm trong sách), độ lệch trung bình là (−13, −34) mm. Độ lệch này nhỏ so với `xy_goal_tolerance` 0.15 m (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:135`), nhưng đáng kể nếu cần cập bến chính xác.

- **Hướng quanh ±180°.** Ngăn histogram không nối $+\pi$ với $-\pi$. Sau khi định vị toàn cục, đám hạt quanh hướng đó bị tách thành hai cụm và chỉ một nửa được lấy trung bình. Thư viện thật cho hướng lệch 4.5° khi đám hạt rộng 5.7°.

- **Không có odometry.** Đứng yên theo `/odom` thì AMCL không bao giờ cập nhật. Repo A xử lý đúng: `encoders:=false` thì dùng slam_toolbox thay AMCL.

### 4.6.6. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra, cách sửa |
|---|---|---|
| Không có TF `map` → `odom` | AMCL chưa `active`, chưa nhận `/map`, hoặc chưa có vị trí ban đầu | `ros2 lifecycle get /amcl`, rồi `ros2 topic echo /map --qos-durability transient_local --once` |
| Bấm **2D Pose Estimate** xong vẫn lệch mãi | Xe đứng yên. Sau lần đầu, AMCL chỉ cập nhật khi odometry dời quá ngưỡng | Lái một đoạn, có cả xoay |
| Đám hạt gom gọn nhưng xe đi sai | Hội tụ vào chỗ sai | Nhìn `/scan` có trùng tường không, đừng chỉ nhìn đám hạt |
| Xe đang chạy bỗng nhảy vài cm trên bản đồ | Bình thường: `map` → `odom` vừa được sửa | Chỉ lo khi nhảy lớn hoặc nhảy liên tục |
| Giảm `alpha` cho "chính xác" thì xe lạc | Đám hạt quá hẹp, không trùm được độ lệch của odometry | Hiệu chỉnh $r$, $L$ trước ([mục 1.5](01_diff_drive_odometry.md#calibration)), rồi mới giảm từ từ |
| Tăng `max_particles` mà không khác gì | Khi đang bám, `min_particles` mới quyết định | Tăng `min_particles` |

## 4.7. Ví dụ tính số

**Chuyển động.** Odometry đi từ $(0,0,0)$ đến $(0.10,\ 0.004,\ 0.08)$:

$$
\delta_t=0.1001\ \text{m},\qquad \delta_{r1}=0.0400\ \text{rad},\qquad \delta_{r2}=0.0400\ \text{rad}
$$

$$
\sigma_{r1}=\sigma_{r2}=\sqrt{0.2\,(0.04^2+0.1001^2)}=0.0482\ \text{rad},\qquad
\sigma_t=\sqrt{0.2\,(0.1001^2+2\cdot0.04^2)}=0.0514\ \text{m}
$$

Đi 1 m theo bước 0.10 m cho $\sigma_S=\sqrt{0.2\cdot0.1\cdot1}=141$ mm. Bước 0.25 m cho 224 mm.

**Một tia.** Hạt tại $(1.0,\ 0.5)$ m, hướng 30°; tia 90° đo 2 m; LiDAR cách trục 0.128 m:

$$
\mathbf e=\begin{bmatrix}1+0.128\cos30°+2\cos120°\\ 0.5+0.128\sin30°+2\sin120°\end{bmatrix}=\begin{bmatrix}0.1109\\ 2.2961\end{bmatrix}\ \text{m}
$$

Tường trên ở $y=2.2$ m. Tâm ô chứa điểm này cách tâm ô tường 2 ô, nên $D=0.10$ m:

$$
q=0.5\,e^{-0.1^2/(2\cdot0.2^2)}+\frac{0.5}{8}=0.4412+0.0625=0.5037,\qquad q^3=0.1278
$$

**Số hạt.** $\varepsilon=0.05$, $z=0.99$, $k=50$:

$$
n=\frac{49}{0.1}\Big(1-\frac{2}{441}+0.99\sqrt{\tfrac{2}{441}}\Big)^3=490\cdot1.0621^3=587.1\ \rightarrow\ 588
$$

| $k$ | 10 | 42 | 50 | 100 | 183 |
|---|---|---|---|---|---|
| $n(k)$ | 131 | không quá 500 | 588 | 1129 | từ 2000 |
| Số hạt thật với giới hạn của repo A | 500 | 500 | 588 | 1129 | 2000 |

Riêng $k=1$ (mọi hạt trong một ngăn), `nav2_amcl` dùng `max_particles`: đó là lý do lần đầu có 2000 hạt. Node thật giữ nhiều hơn các số trên đúng 1 hạt, vì nó dừng khi số hạt đã **vượt** giới hạn.

**`map → odom`.** AMCL ước lượng $(2.10,\ 0.90,\ 95°)$, odometry báo $(2.05,\ 0.80,\ 92°)$. Góc lệch là 3°:

$$
\begin{bmatrix}2.10\\0.90\end{bmatrix}-\mathbf R(3°)\begin{bmatrix}2.05\\0.80\end{bmatrix}
=\begin{bmatrix}2.10-2.0053\\0.90-0.9062\end{bmatrix}=\begin{bmatrix}0.0947\\-0.0062\end{bmatrix}\ \text{m}
$$

Vị trí lệch 11 cm nhưng $\mathbf T_{MO}$ chỉ dời 9.5 cm, phần còn lại do xoay quanh gốc `odom`. Vì vậy không được cộng thẳng hiệu vị trí vào `map → odom`.

## 4.8. Đối chiếu với các repo

| Chủ đề | Repo A hiện tại | Đề xuất |
|---|---|---|
| Mô hình đo | `likelihood_field` | Giữ nguyên |
| Số hạt, `sigma_hit` | 500 đến 2000, 0.2 m | 2000 cố định, 0.1 m `[Đề xuất mới - chưa có trong repo gốc]` |
| Khởi tạo | Mọi hạt tại gốc bản đồ | Bấm **2D Pose Estimate** nếu không chắc đúng vạch |
| Recovery | Tắt | Vẫn tắt; theo dõi `match_ratio` rồi dừng xe `[Đề xuất mới - chưa có trong repo gốc]` |
| Scan | Chưa khử méo | `/scan_deskewed` `[Đề xuất mới - chưa có trong repo gốc]` |
| Chế độ không encoder | Dùng slam_toolbox | Giữ nguyên |

**Repo B** lấy thẳng tư thế thật của MuJoCo (`_references/sorting-robot-sim/controller/agv.py:49`), không có thuật toán định vị. **Repo C** là tay máy, không cần định vị kiểu này.

Website ros2-zero-to-robot (Pouya Mansournia, CC BY 4.0) giới thiệu AMCL ở mức khái niệm và nhắc phải chờ đám hạt hội tụ trước khi chạy Nav2 (`_references/ros2-zero-to-robot/11-navigation2.html:593`). Kết quả lệch 90° ở trên cho thấy hội tụ chưa đủ: đám hạt có thể gom gọn ở chỗ sai, nên phải nhìn cả `/scan` có trùng tường không.

## Nguồn

- `nav2_amcl` 1.1.20, gói `ros-humble-nav2-amcl` của RoboStack: đọc các header, đo hành vi của thư viện và node. Không đọc file `.cpp`.
- [Cấu hình AMCL của Nav2](https://docs.nav2.org/configuration/packages/configuring-amcl.html): ý nghĩa và giá trị mặc định của tham số. Chỉ đọc qua kết quả tìm kiếm.
- D. Fox, [KLD-Sampling: Adaptive Particle Filters](https://papers.nips.cc/paper_files/paper/2001/hash/c5b2cebf15b205503560c4e8e6d1ea78-Abstract.html), NIPS 2001. Chỉ đọc phần tóm tắt qua kết quả tìm kiếm; công thức ở mục 4.3.4 tự dẫn xuất và đối chiếu với thư viện.
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005: bộ lọc Bayes, mô hình odometry, likelihood field, Augmented MCL. Viết theo kiến thức chung, không mở sách để trích.
- [nav_msgs/MapMetaData (Humble)](https://docs.ros.org/en/ros2_packages/humble/api/nav_msgs/msg/MapMetaData.html): quy ước `origin`, đọc trực tiếp file `.msg` trong gói RoboStack.
