# AMR 2. Chuyển sang bánh Mecanum

!!! abstract "Bước 22/22 · Tầng 6: Nâng cấp và nghiên cứu"
    - **Cần có trước**: [Bước 21](01_algorithm_upgrades.md), phương trình bánh ([mục 02.8](../book/02_kinematics_dynamics.md#bases)), ba mô hình bánh Mecanum ([MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels)).
    - **Học xong làm được**: viết động học, phát hiện bánh hỏng, cấu hình Nav2 cho xe đi mọi hướng, và quyết định có nên đổi bánh không.
    - **Sau bước này**: hết lộ trình. Chọn đề tài ở [mục 7 của Lộ trình](../roadmap.md#thesis).

Bốn bánh, con lăn nghiêng 45°, xe đi được mọi hướng mà không cần quay đầu. Trang này trả lời ba câu: đổi được gì, mất gì, và phải sửa **chính xác** những dòng nào trong repo A.

!!! danger "Toàn bộ trang là `[Đề xuất mới - chưa có trong repo gốc]`"
    Repo A là xe hai bánh vi sai với một bánh tự lựa ([Repo 1](../repos/01_esp32_4wd_amr_deep_dive.md#architecture)). Chuyển sang Mecanum là làm lại khung, thêm hai động cơ và hai encoder. Cấu hình đề xuất: $r=0.05$ m, $l_x=0.10$ m, $l_y=0.1115$ m (nửa vệt bánh của repo, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:4`), 3.5 kg.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi số liệu, từ [`mecanum_lab.py`](../scripts/mecanum_lab.py). Header firmware [`mecanum_kinematics.h`](../scripts/mecanum_kinematics.h) đã biên dịch bằng g++ và khớp với bản Python. 23 test.
    - **Là mô phỏng**: vật rắn phẳng với ma sát Coulomb dọc trục con lăn. Các kết luận quan trọng được kiểm lại bằng MuJoCo với đủ 40 con lăn.
    - **Giả định**: $\mu=0.6$, hệ số cản con lăn $\mu_r=0.06$, độ mềm tiếp xúc $v_s=0.06$ m/s, tải dồn chéo do sàn 1.5 N.
    - **Chỉ đọc code**: Nav2, `mecanum_drive_controller`, Gazebo nhánh Humble. YAML chưa chạy với ROS 2 thật.

```bash
python3 docs/scripts/mecanum_lab.py kin layout fault scale load floor energy   # 5 giây
python3 docs/scripts/mecanum_lab.py odom ekf track                             # khoảng 25 giây
python3 docs/scripts/mecanum_lab.py mujoco truth                               # 10 giây, cần pip install mujoco
```

## N2.1. Khi nào đáng đổi {#when}

**Tại sao cần.** Mecanum không "tốt hơn". Nó đổi bậc tự do lấy độ bám, độ êm và độ chính xác odometry.

```mermaid
flowchart TB
    Q1{"Có phải dạt ngang hoặc giữ hướng<br/>trong khi di chuyển không?"}
    Q1 -->|"không"| D["giữ xe vi sai của repo A"]
    Q1 -->|"có"| Q2{"Sàn phẳng, cứng, sạch?"}
    Q2 -->|"không"| D2["vi sai + quay đầu,<br/>hoặc bánh lái độc lập"]
    Q2 -->|"có"| Q3{"Có IMU và LiDAR odometry?"}
    Q3 -->|"chưa"| F["làm phần fusion trước"]
    Q3 -->|"có"| M["Mecanum"]
```

**Ví dụ số: hành lang hẹp.** Quay tại chỗ cần vòng tròn chứa cả xe. Xe repo A có footprint từ −0.065 đến 0.245 m quanh trục bánh (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:211`), bán kính ngoại tiếp 0.273 m: cần **0.55 m**. Xe Mecanum 0.31 × 0.29 m, tâm quay ở giữa, bán kính 0.212 m: cần 0.42 m để quay, nhưng **0.31 m** là đủ để dạt ngang mà không quay.

Dạt ngang 0.5 m: xe 4WD phải quay 90°, chạy, quay lại, mất 4.8 s và khoảng 9 J. Mecanum mất 1.7 s và 1.5 J.

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung |
|---|---|
| [Mục 02.8](../book/02_kinematics_dynamics.md#bases) | Phương trình của một bánh bất kỳ, ma trận 4 × 3, công thức odometry |
| [MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels) | Ba cách dựng bánh Mecanum trong MJCF, rung theo số con lăn |
| [AMR 1](01_algorithm_upgrades.md) | EKF dự đoán bằng IMU, lớp NMPC, bù pin, ghép chéo, FreeRTOS |
| [Mục 05.5](../book/05_planning_control.md#tracking), [chương 4](../book/04_amcl.md) | MPPI, DWB, AMCL |

**Hai mốc.** Baseline kiểu khóa học: Nav2 cho xe vi sai như khóa [ROS 2 Nav2](https://www.udemy.com/course/ros2-nav2-stack/), và mô tả robot bằng URDF, TF như khóa [TF, URDF, RViz, Gazebo](https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/). Phần còn lại của trang nằm ngoài phạm vi hai khóa đó. Danh sách bài giảng chưa truy cập được nên không ghi số bài.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Xe giao hàng chạy hành lang 2 m, sàn gạch có ron, chở 30 kg. Có nên đổi sang Mecanum?</summary>

Không. Hành lang đủ rộng để quay, ron gạch làm con lăn rung, và lực bám tối đa chỉ còn 71 % (N2.2). Không có lợi ích nào được dùng tới.
</details>

## N2.2. Hình học: con lăn ±45° và hai cách lắp X, O {#geometry}

**Mốc**: vượt khóa học.

**Tại sao cần.** Bốn bánh giống hệt nhau có thể lắp theo hai cách. Cả hai đều chạy thẳng tốt. Một cách **không quay được**.

**Hình dung.** Mỗi bánh chỉ đẩy được dọc theo trục con lăn đang chạm đất. Bốn mũi tên lực quấn quanh tâm xe thì xoay được. Bốn mũi tên chĩa qua tâm thì không.

```mermaid
flowchart TB
    subgraph CAR["Nhìn từ trên xuống: mép trên là đầu xe (x), mép trái là bên trái xe (y)"]
        direction TB
        FL["FL: x dương, y dương<br/>trục bám −45°<br/>dấu: v_x +, v_y −, ω −"]
        FR["FR: x dương, y âm<br/>trục bám +45°<br/>dấu: v_x +, v_y +, ω +"]
        RL["RL: x âm, y dương<br/>trục bám +45°<br/>dấu: v_x +, v_y +, ω −"]
        RR["RR: x âm, y âm<br/>trục bám −45°<br/>dấu: v_x +, v_y −, ω +"]
        FL ---|"cùng bên trái"| RL
        FR ---|"cùng bên phải"| RR
    end
```

### Giải phẫu

Hệ `base_link` theo REP-103: $x$ tiến, $y$ trái, $z$ lên, $\omega>0$ là ngược chiều kim đồng hồ. Bánh $i$ ở $(x_i,y_i)=(\pm l_x,\pm l_y)$ (m), $r$ bán kính (m), $\omega_i>0$ (rad/s) là lăn tới. $\mathbf a_i$: vector đơn vị dọc trục con lăn **chạm đất**, là hướng duy nhất có lực bám. $\mathbf b_i\perp\mathbf a_i$: hướng con lăn quay tự do.

Lực bám $f_i\mathbf a_i$ (N) tạo mô-men quanh tâm với cánh tay đòn

$$
\ell_i=x_ia_{iy}-y_ia_{ix}
$$

- Trục chạm đất tạo hình thoi (con lăn **phía trên** tạo chữ X khi nhìn từ trên): $\mathbf a_{fl}=\frac{(1,-1)}{\sqrt2}$, nên $|\ell_i|=\dfrac{l_x+l_y}{\sqrt2}$ cho cả bốn bánh.
- Lắp ngược (nhìn từ trên thấy chữ O): $\mathbf a_{fl}=\frac{(1,1)}{\sqrt2}$, nên $|\ell_i|=\dfrac{|l_x-l_y|}{\sqrt2}$.

| Cách lắp (nhìn từ trên) | $l_x$, $l_y$ | Cánh tay đòn | Mô-men quay lớn nhất |
|---|---|---|---|
| **X** | 0.100, 0.1115 | 149.6 mm | 3.08 N·m |
| O | 0.100, 0.1115 | 8.1 mm | 0.17 N·m |
| O | 0.110, 0.110 (vuông) | **0** | **0** |
| O | 0.200, 0.110 (dài) | 63.6 mm | 1.31 N·m |

Đó là lý do cấu hình X phổ biến trên AMR: khung AMR thường gần vuông, và X giữ được cánh tay đòn với mọi tỉ lệ khung.

**Lực bám tối đa.** Mỗi bánh cho tối đa $\mu N_i$ dọc $\mathbf a_i$, chỉ $\frac1{\sqrt2}$ của nó là theo hướng đi. Cả bốn bánh: $a_{\max}=\frac{\mu g}{\sqrt2}=4.16$ m/s², so với 5.89 m/s² của bánh thường. Xe Mecanum leo dốc và phanh kém hơn 29 %.

!!! warning "Bẫy"
    - **Nói "X" mà không nói nhìn từ đâu.** Con lăn dưới đất nghiêng ngược với con lăn phía trên. Cách kiểm chắc nhất: lệnh dạt trái, bánh FL và RR phải quay **lùi**.
    - **Mua bốn bánh giống nhau.** Một bộ gồm 2 trái, 2 phải. Bánh cùng loại nằm trên **đường chéo**.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Xe chạy thẳng tốt, lệnh quay thì bốn bánh quay nhưng thân gần như đứng yên. Sai ở đâu?</summary>

Đang lắp kiểu O trên khung gần vuông: cánh tay đòn 8 mm, mô-men 0.17 N·m không thắng nổi cản con lăn. Đổi chỗ hai bánh trái phải trên mỗi trục là thành kiểu X.
</details>

## N2.3. Động học: IK, FK và hướng thứ tư bị bỏ quên {#kinematics}

**Mốc**: vượt khóa học.

**Tại sao cần.** Bốn bánh, ba bậc tự do. Phương trình thừa ra một. Phần thừa đó là cảm biến lỗi miễn phí, và cũng là chỗ bốn bánh có thể đánh nhau.

```mermaid
flowchart LR
    T["twist (v_x, v_y, ω)<br/>3 số"] -->|"J, 4×3"| W["tốc độ 4 bánh"]
    W -->|"J⁺, 3×4"| T2["twist ước lượng"]
    W -->|"n, 1×4"| E["e_null: bốn bánh<br/>có mâu thuẫn nhau không"]
```

### Dẫn xuất

**IK.** Phương trình của một bánh ([mục 02.8](../book/02_kinematics_dynamics.md#bases)): mặt lốp không trượt dọc $\mathbf a_i$. Vận tốc tâm bánh trừ vận tốc vành, chiếu lên $\mathbf a_i$, bằng 0:

$$
\mathbf a_i\cdot\begin{bmatrix}v_x-\omega y_i-r\omega_i\\v_y+\omega x_i\end{bmatrix}=0
$$

Bánh FL: $\mathbf a=\frac{(1,-1)}{\sqrt2}$, $(x,y)=(l_x,l_y)$. Thế vào: $v_x-\omega l_y-r\omega_{fl}-v_y-\omega l_x=0$, nên $r\omega_{fl}=v_x-v_y-(l_x+l_y)\omega$. Ba bánh kia tương tự. Với $k=l_x+l_y$ (m):

$$
\boldsymbol\omega=J\begin{bmatrix}v_x\\v_y\\\omega\end{bmatrix},\qquad
J=\frac1r\begin{bmatrix}1&-1&-k\\1&1&k\\1&1&-k\\1&-1&k\end{bmatrix}\quad
\begin{matrix}\text{FL}\\\text{FR}\\\text{RL}\\\text{RR}\end{matrix}
$$

**FK.** Bốn phương trình, ba ẩn. Tìm twist có tổng bình phương sai lệch nhỏ nhất: đạo hàm $\|J\mathbf t-\boldsymbol\omega\|^2$ theo $\mathbf t$ bằng 0 cho $J^\top J\,\mathbf t=J^\top\boldsymbol\omega$. Ba cột của $J$ vuông góc nhau, nên $J^\top J=\frac4{r^2}\operatorname{diag}(1,1,k^2)$ nghịch đảo ngay được:

$$
\boxed{\ J^+=(J^\top J)^{-1}J^\top=\frac r4\begin{bmatrix}1&1&1&1\\-1&1&1&-1\\-\frac1k&\frac1k&-\frac1k&\frac1k\end{bmatrix}\ }
$$

**Null-space trái.** Cần vector $\mathbf n$ vuông góc với cả ba cột: $n_1+n_2+n_3+n_4=0$, $-n_1+n_2+n_3-n_4=0$, $-n_1+n_2-n_3+n_4=0$. Cộng hai phương trình đầu: $n_3=-n_2$. Cộng phương trình đầu và cuối: $n_4=-n_2$. Suy ra $n_1=n_2$. Chuẩn hóa:

$$
\mathbf n=\tfrac12(1,\,1,\,-1,\,-1)^\top,\qquad \mathbf n^\top J=\mathbf 0,\qquad
\boxed{\,e_{null}=\mathbf n^\top\boldsymbol\omega=\tfrac12(\omega_{fl}+\omega_{fr}-\omega_{rl}-\omega_{rr})\,}
$$

Mọi bộ bốn tốc độ tách được thành hai phần vuông góc: $\boldsymbol\omega=JJ^+\boldsymbol\omega+\mathbf n\,e_{null}$. Phần đầu là chuyển động, phần sau là mâu thuẫn.

**Cùng vector đó ở phía lực.** Gọi $f_i$ (N) là lực bám dọc $\mathbf a_i$. Tổng lực và mô-men lên thân là $\frac r{\sqrt2}J^\top\mathbf f$. Nếu $\mathbf f\parallel\mathbf n$ thì tổng bằng 0: hai bánh trước đẩy tới, hai bánh sau đẩy lùi, xe đứng yên, động cơ nóng. Lệnh bánh có $e_{null}\ne0$ chính là ra lệnh cho xe **tự vật nhau**.

**Ba bánh cũng đủ.** Khi biết bánh $j$ sai, ép $e_{null}=0$ để tính lại nó (vế phải là ví dụ cho FL):

$$
\hat\omega_j=-\frac1{n_j}\sum_{i\ne j}n_i\omega_i,\qquad \hat\omega_{fl}=\omega_{rl}+\omega_{rr}-\omega_{fr}
$$

*Cái giá.* Phương sai nhiễu của cả ba thành phần tăng **đúng gấp đôi**. Chứng minh: bỏ hàng $\mathbf j_j$ khỏi $J$, dùng Sherman-Morrison với $\mathbf j_j^\top(J^\top J)^{-1}\mathbf j_j=1-n_j^2=\frac34$. Đường chéo của $(J^\top J-\mathbf j_j\mathbf j_j^\top)^{-1}$ là $\frac{r^2}4+\frac{(r/4)^2}{1-3/4}=2\cdot\frac{r^2}4$ cho $v_x$, và như vậy cho hai trục kia (chia $k^2$ với $\omega$). ∎ Mô phỏng: 1.94 đến 1.96 lần với 5000 mẫu.

```text
twist_from_wheels(w):            # chạy 50 lần mỗi giây trên ESP32
    e = (w_fl + w_fr - w_rl - w_rr) / 2
    nếu |e| nhỏ: trả J+ w
    ngược lại: hỏi gyro xem ai sai (mục N2.4)
```

```python title="docs/scripts/mecanum_lab.py"
--8<-- "docs/scripts/mecanum_lab.py:kin"
```

### Ví dụ số

$r=0.05$, $k=0.2115$ m, lệnh $(0.2,\ 0.1,\ 0.5)$:

1. $k\omega=0.1058$ m/s.
2. $r\boldsymbol\omega=(0.2-0.1-0.1058,\ 0.2+0.1+0.1058,\ 0.2+0.1-0.1058,\ 0.2-0.1+0.1058)=(-0.006,\,0.406,\,0.194,\,0.206)$ m/s.
3. Chia $r$: $(-0.115,\ 8.115,\ 3.885,\ 4.115)$ rad/s. Kiểm $e_{null}=\frac12(-0.115+8.115-3.885-4.115)=0$. ✓
4. Encoder RL đếm dư 1 rad/s: $e_{null}=-0.5$. $J^+$ cho $(0.2125,\ 0.1125,\ 0.441)$: sai cả ba thành phần. Ba bánh kia cho lại đúng $(0.2,\ 0.1,\ 0.5)$.

**Độ phức tạp**: 12 phép cộng, 3 phép nhân. **Thất bại khi** $k=0$ (lắp kiểu O trên khung vuông), hoặc bán kính bốn bánh khác nhau: khi đó $e_{null}$ tỉ lệ với tốc độ dù không trượt.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao mọi phần tử của $J^+$ có cùng độ lớn trong một hàng?</summary>

Bốn bánh đối xứng và cột của $J$ vuông góc nhau, nên mỗi bánh đóng góp như nhau, chỉ khác dấu.
</details>

<details markdown="1">
<summary markdown="span">Encoder báo $(5,5,5,3)$ rad/s. Nếu bánh RR sai thì tốc độ thật là bao nhiêu?</summary>

$\hat\omega_{rr}=\omega_{fl}+\omega_{fr}-\omega_{rl}=5$ rad/s: xe đi thẳng 0.25 m/s. Dùng $J^+$ thì ra 0.225 m/s kèm trôi ngang 0.025 m/s và quay −0.12 rad/s.
</details>

## N2.4. Bánh trượt, nhấc, hỏng encoder: $e_{null}$ thấy gì và mù chỗ nào {#null}

**Mốc**: vượt khóa học.

**Tại sao cần.** "$e_{null}=0$ thì không trượt" là câu sai phổ biến nhất về bánh Mecanum. Phần lớn sự cố thật **không** hiện lên $e_{null}$.

**Hình dung.** Bốn nhân chứng kể cùng một câu chuyện. $e_{null}$ chỉ kiểm tra lời khai có **khớp nhau** không, không kiểm tra câu chuyện có thật không. Muốn biết thật hay không phải hỏi người ngoài: gyro, gia tốc kế, LiDAR.

```mermaid
flowchart TB
    S["mỗi 20 ms"] --> A{"|e_null| trên 0.4 rad/s?"}
    A -->|"không"| B{"tốc độ quay bánh<br/>khớp gyro?"}
    B -->|"có"| OK["tin J⁺<br/>(vẫn mù trượt tịnh tiến)"]
    B -->|"không"| C["thân quay khác bánh:<br/>dùng gyro cho hướng"]
    A -->|"có"| D{"sai lệch với gyro bằng<br/>r/(2k)·|e_null|?"}
    D -->|"gần 0"| E["bốn bánh vật nhau:<br/>giữ J⁺, hạ tốc độ, báo lỗi"]
    D -->|"bằng"| F["một bánh đếm sai:<br/>recover_twist_3wheel"]
```

### Giải phẫu

**Điểm mù.** Nếu sai lệch của bốn bánh nằm trong không gian cột của $J$ thì $e_{null}=0$:

| Kiểu sai lệch | FL, FR, RL, RR | $e_{null}$ | Ai thấy |
|---|---|---|---|
| Cả bốn cùng quay trơn khi chạy thẳng | $(+,+,+,+)$ | **0** | gia tốc kế, LiDAR |
| Trượt đối xứng khi dạt ngang | $(-,+,+,-)$ | **0** | gia tốc kế, LiDAR |
| Trượt khi quay | $(-,+,-,+)$ | **0** | gyro |
| Trước nhanh, sau chậm | $(+,+,-,-)$ | khác 0 | chính nó |

Ba trong bốn hướng là mù.

**Điểm mù thứ hai: vòng PID.** Mỗi bánh có PID tốc độ. Bánh nào cũng bám lệnh, mà lệnh sinh từ $J$ nên có $e_{null}=0$. Bánh nhấc khỏi sàn vẫn quay đúng lệnh. Vậy $e_{null}$ chỉ khác 0 khi có bánh **không làm được theo lệnh**: kẹt, bão hòa, encoder chết.

**Gyro phân biệt được hai cặp bánh.** Giả sử chỉ bánh $j$ đếm sai $\delta$ (rad/s). Đặt $e_\omega=(J^+\boldsymbol\omega)_\omega-\omega_{gyro}$:

$$
e_{null}=n_j\delta,\qquad e_\omega=\frac{r\,s_j}{4k}\delta,\qquad s=(-,+,-,+)
\quad\Rightarrow\quad |e_\omega|=\frac{r}{2k}|e_{null}|
$$

Tích $e_{null}e_\omega$ dương thì nghi FR hoặc RL, âm thì nghi FL hoặc RR. Hai bánh trong một cặp cho sai số tịnh tiến **ngược chiều** nhau, nên so với vận tốc ngay trước đó là chọn được.

**Khi bốn bánh thật sự mâu thuẫn, thân xe đi theo ai?**

*Mệnh đề.* Với ma sát Coulomb, nếu bốn tốc độ không khớp ($e_{null}\ne0$) thì ở trạng thái đều, **toàn bộ** trượt dồn vào bánh có $\mu N$ nhỏ nhất, ba bánh kia lăn không trượt.

*Chứng minh.* Thân chọn twist có công suất ma sát $\sum\mu N_i|\sigma_i|$ nhỏ nhất ([mục 02.8](../book/02_kinematics_dynamics.md#bases)), với $\sigma_i=\frac{r}{\sqrt2}(J\mathbf t-\boldsymbol\omega)_i$ (m/s) là trượt dọc trục. Nhân với $\mathbf n^\top$: $\sum n_i\sigma_i=-\frac r{\sqrt2}e_{null}$, không đổi dù chọn $\mathbf t$ nào. Vì $|n_i|=\frac12$ nên $\sum|\sigma_i|\ge\sqrt2\,r|e_{null}|$. Do đó $\sum\mu N_i|\sigma_i|\ge\min_i(\mu N_i)\sqrt2\,r|e_{null}|$, và dấu bằng đạt được khi chỉ bánh nhẹ nhất trượt. ∎

Khi trượt **nhỏ** (vùng biến dạng của cao su, lực tỉ lệ với trượt) thì hàm mục tiêu thành $\sum N_i\sigma_i^2$ và nghiệm là bình phương tối thiểu: $J^+$ đúng. Thực tế nằm giữa hai cực.

*Kiểm bằng MuJoCo, đủ con lăn*, đi thẳng 0.25 m/s với RL chậm 3 rad/s:

| | $v_x$ | $v_y$ | $\omega$ |
|---|---|---|---|
| $J^+$ dự đoán | 0.212 | −0.037 | 0.114 |
| Bỏ RL dự đoán | 0.249 | 0 | 0 |
| **Đo, RL nhẹ nhất** | 0.238 | −0.016 | 0.074 |
| **Đo, bốn bánh tải đều** | 0.211 | −0.033 | 0.117 |
| **Đo, FR nhẹ nhất** | 0.184 | −0.060 | 0.071 |

Bánh nhẹ hơn bị bỏ qua nhiều hơn, đúng chiều của mệnh đề, nhưng chỉ đi được một phần quãng đường tới đó: khoảng 60 đến 80 % ở $v_x$, $v_y$ và gần 40 % ở $\omega$.

```python title="docs/scripts/mecanum_lab.py"
--8<-- "docs/scripts/mecanum_lab.py:diagnose"
```

### Ví dụ số: năm sự cố ở bánh RL

Xe đang chạy thẳng 0.25 m/s, bánh có PI tốc độ:

| Sự cố | $e_{null}$ | $\omega$ thật | $\omega$ từ $J^+$ | Xử lý đúng |
|---|---|---|---|---|
| Kẹt dây, mô-men cản 0.95 N·m | **1.10** | 0.125 | 0.130 | giữ $J^+$: ba bánh cho 0.001, **sai** |
| Encoder chết, firmware chuyển sang vòng hở | **2.50** | 0.000 | 0.296 | ba bánh: 0.000 |
| Encoder chết, PI vẫn đẩy tới duty 100 % | **2.50** | −0.226 | 0.296 | không gì đúng ngoài gyro. **Phải sửa firmware** |
| Encoder mất nửa số xung | 0.25 | −0.226 | 0.030 | gyro. PI đã giấu lỗi bằng cách quay bánh nhanh gấp đôi |
| Thân bị chặn, bốn bánh quay trơn | **0.00** | 0 | 0 | $v_x$ thật 0.095, $J^+$ báo 0.250. Chỉ gia tốc kế, LiDAR thấy |

Hàng đầu là lý do không được dùng ba bánh mỗi khi $e_{null}\ne0$.

**Nhấc một góc: tệ hơn vẻ ngoài.** Trên khung cứng có trọng tâm ở giữa, nhấc RL thì FR cũng hết tải: xe đứng trên đường chéo FL, RR. Hai bánh đó có **cùng** trục bám, nên chỉ còn ràng buộc được hai bậc tự do. MuJoCo, RL gắn cao 4 mm, lệnh dạt trái 0.3 m/s:

| Trọng tâm | Vận tốc thật | $e_{null}$ |
|---|---|---|
| Ở giữa | $(-0.107,\ 0.186)$: lệch hướng **30°** | −0.17 |
| Lệch để ba bánh còn lại có tải | $(0.000,\ 0.292)$ | 0.06 |

Phép đo từ encoder trông hoàn toàn bình thường ở cả hai hàng.

!!! warning "Bẫy"
    - **Ngưỡng quá nhỏ.** Một mẫu 20 ms có nhiễu lượng tử 0.16 rad/s mỗi bánh, $e_{null}$ cũng 0.16. Ngưỡng 0.4 là 2.5 lần nhiễu: lấy trung bình 5 mẫu trước khi báo động.
    - **PI tích phân vào encoder chết.** Firmware phải phát hiện "duty trên 50 % mà không có xung trong 100 ms" rồi chuyển sang vòng hở hoặc dừng.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">$e_{null}=1.0$ rad/s, $J^+$ cho $\omega=0.32$, gyro cho 0.20 rad/s. Kết luận?</summary>

$e_\omega=0.12$, đúng bằng $\frac{0.05}{2\cdot0.2115}\cdot1.0=0.118$. Một bánh đếm sai. Tích dương nên là FR hoặc RL.
</details>

<details markdown="1">
<summary markdown="span">Có cách nào phát hiện bánh nhấc khỏi sàn mà không thêm cảm biến?</summary>

Có: nhìn **duty** thay vì tốc độ. Bánh không tải cần ít điện hơn mức feedforward dự đoán, nhất là khi tăng tốc hoặc dạt ngang.
</details>

## N2.5. Giới hạn tốc độ: co cả vector, đừng cắt từng bánh {#scaling}

**Mốc**: vượt khóa học.

**Tại sao cần.** Người dùng đẩy cần điều khiển hết cỡ theo cả ba trục. Một bánh cần 14 rad/s, động cơ chỉ có 10. Cắt riêng bánh đó thì xe rẽ sang hướng khác.

```mermaid
flowchart LR
    T["twist muốn"] --> IK["J"] --> P{"bánh nhanh nhất<br/>vượt giới hạn?"}
    P -->|"không"| OUT["gửi xuống PID"]
    P -->|"có"| SC["nhân cả bốn với<br/>ω_max / ω_peak"] --> OUT
```

### Dẫn xuất

**Miền vận tốc cho phép.** Bốn hàng của $rJ$ là bốn tổ hợp dấu của $(v_x,\,v_y,\,k\omega)$. Cộng thêm dấu ± toàn cục là đủ tám tổ hợp, nên

$$
r\max_i|\omega_i|=|v_x|+|v_y|+k|\omega|\ \le\ r\,\omega_{\max}
$$

Đó là một hình **bát diện**, không phải hình hộp $(v_x^{\max},v_y^{\max},\omega^{\max})$ như Nav2 giả định. Đi thẳng được 0.50 m/s, đi chéo 45° chỉ được 0.354 m/s.

**Co đều.** Chọn $s=\min\Bigl(1,\ \dfrac{r\,\omega_{\max}}{|v_x|+|v_y|+k|\omega|}\Bigr)$ và gửi $s\,\mathbf t$.

*Định lý.* Nếu mọi lệnh $\mathbf t(\tau)$ được co bằng $s(\tau)>0$ tùy ý, xe đi **đúng đường cũ**, chỉ chậm hơn.

*Chứng minh.* Pose $g\in SE(2)$ thỏa $\dot g=g\,\hat{\mathbf t}$, với $\hat{\mathbf t}$ là dạng ma trận của twist. Gọi $g^\star(\sigma)$ là nghiệm khi không co, và đặt $\sigma(\tau)=\int_0^\tau s\,d\tau'$. Khi đó $g(\tau)=g^\star(\sigma(\tau))$ có $\dot g=\frac{dg^\star}{d\sigma}\dot\sigma=g\,\hat{\mathbf t}\,s$, đúng là phương trình của lệnh đã co. Nghiệm là duy nhất. ∎

*Hệ quả.* Hướng đi $\operatorname{atan2}(v_y,v_x)$ và độ cong $\omega/\sqrt{v_x^2+v_y^2}$ không đổi, vì $s$ triệt tiêu. Lệnh $s\,\mathbf t$ vẫn có $e_{null}=0$.

**Cắt từng bánh** thì khác: vector sau khi cắt không còn tỉ lệ với $J\mathbf t$, và thường rơi ra ngoài không gian cột.

```python title="docs/scripts/mecanum_lab.py"
--8<-- "docs/scripts/mecanum_lab.py:scale"
```

### Ví dụ số

$\omega_{\max}=10$ rad/s, lệnh $(0.3,\ 0.2,\ 1.0)$:

1. $J\mathbf t=(-2.23,\ 14.23,\ 5.77,\ 6.23)$ rad/s. FR vượt.
2. Cắt FR còn 10: $e_{null}=\frac12(-2.23+10-5.77-6.23)=-2.12$ rad/s. $J^+$ cho $(0.247,\ 0.147,\ 0.750)$.
3. Co đều: $s=10/14.23=0.703$, twist $(0.211,\ 0.141,\ 0.703)$.

| | Hướng đi | Độ cong | $e_{null}$ | Công suất mất vào trượt |
|---|---|---|---|---|
| Yêu cầu | 33.69° | 2.774 1/m | 0 | |
| Cắt từng bánh | 30.77° | 2.608 1/m | −2.12 | **0.43 W** |
| Co đều | **33.69°** | **2.774** 1/m | 0 | 0.03 W |

Trường hợp $(0.45,\ 0.20,\ 0)$: cắt làm lệch hướng **5.5°** dù $e_{null}=0$. Trường hợp chéo đúng 45°: cắt và co cho cùng kết quả, nên đừng thử nghiệm bằng đường chéo rồi kết luận "cắt cũng được".

**Bám đường hình số 8** ở 0.45 m/s trong khi hướng xe đổi liên tục, pose lý tưởng:

| Cách giới hạn | Lệch RMS | Lớn nhất | Sai hướng RMS | Thời gian |
|---|---|---|---|---|
| Cắt từng bánh | 15.4 mm | 39.5 mm | 2.29° | 13.8 s |
| Co đều | 9.0 | 22.4 | 0.43° | 15.1 s |
| Giữ $\omega$, chỉ co tịnh tiến | 9.5 | 23.5 | 1.86° | 15.0 s |
| NMPC, giới hạn bánh nằm trong bài toán | **2.2** | **4.7** | **0.18°** | 15.2 s |

Repo A đã co đều cho hai bánh (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:22-33`), nên đây chỉ là mở rộng sang bốn bánh. Bản cho ESP32 nằm trong [`mecanum_kinematics.h`](../scripts/mecanum_kinematics.h):

```cpp title="docs/scripts/mecanum_kinematics.h"
--8<-- "docs/scripts/mecanum_kinematics.h:inverse"
```

!!! warning "Bẫy"
    - **Giới hạn gia tốc từng trục** cũng bẻ hướng, y như cắt bánh. `velocity_smoother` có `scale_velocities`, mặc định `False` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:313`): phải bật.
    - **Co đều vẫn lệch 1 đến 3°** khi có dạt ngang, vì con lăn mất mát. Phần đó sửa bằng hệ số ở N2.7, không phải ở đây.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Khi nào nên dùng `scale_keep_yaw` thay vì co đều?</summary>

Khi hướng quan trọng hơn đường đi: camera phải nhìn vào vật, hoặc đang ghép vào trạm sạc. Hàm đó giữ nguyên $\omega$ và hướng tịnh tiến trong hệ thân xe, nhưng độ cong đổi (2.77 thành 4.81 1/m), nên đường đi trong thế giới bị bẻ.
</details>

## N2.6. Vì sao dạt ngang trôi, còn đi thẳng thì không {#load}

**Mốc**: vượt khóa học.

**Tại sao cần.** Lệnh dạt trái 1 m, xe đi 0.97 m và xoay 1.7°. Lặp lại vẫn đúng như vậy. Đó là vật lý, không phải nhiễu.

**Hình dung.** Đi thẳng: con lăn không quay, bánh Mecanum là bánh thường. Dạt ngang: mỗi con lăn quay nhanh hơn cả xe, và mỗi bánh phải kéo lê cản của chính con lăn đó.

### Dẫn xuất

Vận tốc trượt của vành bánh là $\mathbf s_i=\mathbf V_i-r\omega_i\hat{\mathbf x}$. Đi thẳng: $\mathbf V=(v,0)$, $r\omega_i=v$, nên $\mathbf s_i=\mathbf 0$. Dạt trái tốc độ $v$: $r\omega_{fl}=-v$, nên $\mathbf s_{fl}=(v,v)$, dài $\sqrt2v$, nằm trọn theo hướng tự do $\mathbf b_{fl}$. Con lăn quay với tốc độ mặt $\sqrt2v$ và cản lại bằng $\mu_rN_i$ (N).

Lực trên bánh FL gồm cản $-\frac{\mu_rN}{\sqrt2}(1,1)$ và lực bám dọc trục phải bù phần $y$, $\frac{\mu_rN}{\sqrt2}(-1,1)$. Cộng lại:

$$
\mathbf F_{fl}=-\sqrt2\,\mu_rN_{fl}\,\hat{\mathbf x},\quad
\mathbf F_{fr}=+\sqrt2\,\mu_rN_{fr}\,\hat{\mathbf x},\quad
\mathbf F_{rl}=+\sqrt2\,\mu_rN_{rl}\,\hat{\mathbf x},\quad
\mathbf F_{rr}=-\sqrt2\,\mu_rN_{rr}\,\hat{\mathbf x}
$$

Tổng lực theo từng trục bánh triệt tiêu, nhưng **mô-men** thì không. Hai bánh trước xoay xe sang trái, hai bánh sau xoay sang phải:

$$
M=\sqrt2\,\mu_r\,l_y\bigl[(N_{fl}+N_{fr})-(N_{rl}+N_{rr})\bigr]=\sqrt2\,\mu_r\,W\,\frac{l_y}{l_x}\,c_x
$$

$W$ (N) là trọng lượng, $c_x$ (m) là độ lệch trọng tâm về phía trước. Muốn sinh lực bám thì mặt lốp phải trượt nhẹ: $f=\mu N\sigma/v_s$ khi $\sigma\ll v_s$. Hai hệ quả, giải từ cân bằng:

$$
\boxed{\ \frac{v_y}{v}=1-\frac{\sqrt2\,\mu_rv_s}{\mu\,v},\qquad
\omega_{drift}=2\sqrt2\,\frac{\mu_r}{\mu}\,\frac{l_y}{l_x}\,\frac{v_s}{k^2}\,c_x\ }
$$

**Tải lệch trái phải ($c_y$) không gây xoay**, tải lệch trước sau thì có.

### Ví dụ số

$c_x=10$ mm, $\frac{\mu_r}\mu=0.1$, $v_s=0.06$ m/s:

1. $v_y/v=1-\frac{1.414\cdot0.1\cdot0.06}{0.3}=0.972$.
2. $\omega_{drift}=2.83\cdot0.1\cdot1.115\cdot\frac{0.06}{0.0447}\cdot0.01=0.0042$ rad/s, tức 0.83° mỗi mét.

| Trọng tâm $(c_x,c_y)$ | Đi thẳng: xoay | Dạt ngang: tốc độ | Dạt ngang: xoay |
|---|---|---|---|
| (0, 0) | 0 | 0.972 | 0 |
| (10, 0) mm | 0 | 0.971 | **0.86°/m** |
| (20, 0) mm | 0 | 0.970 | 1.76°/m |
| (40, 0) mm | 0 | 0.966 | 4.07°/m |
| (0, 20) mm | 0 | 0.972 | 0 |

*Kiểm bằng MuJoCo*, xe 8 kg, đủ con lăn: không có cản con lăn thì gần như không xoay (−0.06°/m ở 20 mm). Thêm cản lăn 6 %: **+0.78°/m** ở 20 mm, **+1.97°/m** ở 40 mm. Đúng dấu, tỉ lệ thuận với $c_x$ và chỉ có khi có cản, như công thức nói.

**Sàn không phẳng.** Bốn chân trên một mặt phẳng là thừa một chân. Một góc cao hơn $\delta$ (mm) thì phần không khớp là $\frac\delta4(1,-1,-1,1)$, và tải dồn sang một đường chéo $k_s\frac\delta4$, với $k_s$ (N/mm) là độ cứng ở mỗi bánh. Đường chéo kia nhấc lên khi $\delta=\frac W{k_s}$:

| Khung | $k_s$ (giả định) | Gờ làm nhấc bánh |
|---|---|---|
| Khung nhôm, con lăn cứng | 60 N/mm | **0.57 mm** |
| Con lăn cao su | 15 N/mm | 2.3 mm |
| Trục lắc hoặc lò xo | 2 N/mm | 17 mm |

Tải dồn càng lớn, dạt ngang càng tản mát (độ lệch chuẩn trên mỗi mét, cửa sổ 0.5 s):

| Tải dồn chéo | 0 | 1 N | 1.5 N | 2 N | 3 N | 4 N |
|---|---|---|---|---|---|---|
| Lệch dọc $x$ khi dạt ngang | 0.4 | 6.6 | 10.6 | 16 | **93** | 151 mm |

Từ 3 N, thỉnh thoảng một bánh mất hẳn tải (mỗi bánh chỉ gánh 7.7 đến 9.4 N): sai số nhảy vọt chứ không tăng dần. **Hệ treo quan trọng hơn mọi thuật toán trong trang này.**

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Xe dạt trái thì xoay trái 1°/m. Dạt phải thì xoay hướng nào?</summary>

Xoay phải. Mọi lực cản và lực bám đổi dấu khi đổi chiều dạt, nên $M$ đổi dấu theo. Vì vậy tính theo **mét đã dạt** (có dấu) thì hệ số là hằng số và hiệu chuẩn được. Nếu dạt hai chiều mà cùng xoay một phía thì nguyên nhân khác: bán kính bánh hoặc sàn nghiêng.
</details>

## N2.7. Odometry và hợp nhất cảm biến {#fusion}

**Mốc**: vượt khóa học.

**Tại sao cần.** Sai số odometry của Mecanum phụ thuộc **hướng đi**. Một ma trận covariance cố định không mô tả được điều đó.

```mermaid
flowchart TB
    IMU["gyro, gia tốc 2 trục"] --> P["dự đoán (x, y, θ, v_x, v_y)"]
    ENC["4 encoder"] --> JP["J⁺ rồi nhân η"]
    JP --> G{"NIS dưới 16.3?"}
    P --> G
    G -->|"có"| C["hiệu chỉnh"]
    G -->|"không"| I["thử bỏ từng bánh"]
    I -->|"một bánh giải thích được"| C
    I -->|"không"| D["bỏ mẫu"]
    L["LiDAR odometry"] --> C
    C --> P
```

### $R$ bất đẳng hướng lấy từ đâu

Chạy mỗi kiểu 10 s, 8 seed, trọng tâm lệch 10 mm, sàn dồn tải 1.5 N. Sai số trên mỗi mét:

| Chuyển động | Lệch hệ thống dọc $x$ | dọc $y$ | góc | Tản mát $x$ | $y$ | góc |
|---|---|---|---|---|---|---|
| Đi thẳng | 0.1 mm | 0.0 | 0.00° | 0.5 mm | 0.3 | 0.06° |
| Dạt ngang | −1.7 | **−30.8** | **0.90°** | **10.6** | 2.7 | 0.15° |
| Chéo 45° | −2.6 | −32.3 | 0.96° | 12.7 | 3.8 | 0.23° |

Hai loại sai số cần hai cách sửa:

- **Hệ thống**: hệ số $\eta=(0.997,\ 0.965,\ 1.002)$, là tỉ số quãng đường thật trên encoder của từng trục, đo bằng ba lần chạy.
- **Ngẫu nhiên**: vào $R$. Chú ý phần lớn là lệch **dọc $x$ khi dạt theo $y$**, nên $R$ không chỉ là "$\sigma_y$ lớn hơn $\sigma_x$". Viết theo ma trận:

$$
\sigma_i^2=\sum_j\varepsilon_{ij}^2\,t_j^2,\qquad
\varepsilon=\begin{bmatrix}0.003&0.012&0\\0.003&0.004&0\\0.002&0.020&0.010\end{bmatrix},\qquad
R=T\,\Sigma_{enc}T^\top+\operatorname{diag}(\sigma_x^2,\sigma_y^2,\sigma_\omega^2)
$$

$t=(v_x,v_y,\omega)$, $\Sigma_{enc}$ là nhiễu đếm xung của bốn bánh, $T$ là $J^+$ đã nhân $\eta$. Hướng null không mang thông tin về chuyển động nên không đi vào bộ lọc.

**Khi NIS vượt 16.3** ($\chi^2$ ba bậc tự do, 99.9 %), thử lần lượt bốn ma trận $T_j$ của `recover_twist_3wheel`, giữ cái có NIS nhỏ nhất nếu nó qua cổng. Gyro đi vào qua phần dự đoán của $\omega$, nên sai lệch yaw được kiểm ở cùng một chỗ.

```python title="docs/scripts/mecanum_lab.py"
--8<-- "docs/scripts/mecanum_lab.py:ekf"
```

### Kết quả

24 s chạy ngẫu nhiên, sự cố từ giây 8 đến giây 11, 8 seed, ATE ± độ lệch chuẩn (mm):

| Bộ ước lượng | Bình thường | Kẹt một bánh | Mất nửa xung | Encoder chết, vòng hở | Thân bị giữ 1 s |
|---|---|---|---|---|---|
| Chỉ bánh, $J^+$ | 39 ± 11 | 41 ± 9 | 219 ± 162 | 245 ± 172 | 120 ± 25 |
| + gyro cho hướng | 36 ± 9 | 35 ± 10 | 88 ± 42 | 101 ± 49 | 89 ± 37 |
| + hệ số $\eta$ | **21 ± 9** | 22 ± 8 | 87 ± 46 | 100 ± 56 | 80 ± 39 |
| + `robust_twist` | 21 ± 9 | 21 ± 8 | 94 ± 44 | 53 ± 64 | 80 ± 39 |
| EKF không cổng | 20 ± 10 | 22 ± 8 | 89 ± 43 | 120 ± 65 | 72 ± 41 |
| EKF, bỏ cả mẫu | 20 ± 10 | 22 ± 8 | 76 ± 34 | 64 ± 26 | 91 ± 84 |
| EKF, cô lập bánh | 20 ± 10 | 21 ± 8 | 47 ± 16 | 45 ± 45 | 95 ± 82 |
| EKF, cô lập bánh, LiDAR | 20 ± 10 | 21 ± 8 | **34 ± 14** | **42 ± 40** | **53 ± 44** |

Đọc bảng, kể cả những chỗ không như mong đợi:

- Nền bình thường: **gyro và một hệ số $\eta$** lấy gần hết lợi ích. EKF không thêm được gì.
- Cô lập bánh giúp khi lỗi nằm ở **phép đo** (89 → 47, 120 → 45). Với bánh kẹt nó không làm hại, vì cổng chỉ xét chuyển động, không xét $e_{null}$.
- Thân bị giữ: cổng không có LiDAR còn **tệ hơn** không cổng (95 so với 72). Gia tốc kế rẻ không đủ để tự đi 1 giây.
- $R$ đẳng hướng và bất đẳng hướng cho **cùng ATE** (chênh dưới 1 mm) trong bài này. Ở 50 Hz nhiễu đếm xung 7 mm/s lấn át phần mô hình. Bất đẳng hướng bắt đầu quan trọng khi gộp mẫu xuống 10 Hz hoặc khi gửi covariance cho Nav2.

Với `robot_localization`, tương đương là điền `twist.covariance` trong `/odom` theo công thức trên **mỗi lần gửi**, thay cho hằng số ở repo A ([A-04](../00_audit_inventory.md#a-weak)).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao không cho hẳn $\eta_y$ vào trạng thái EKF để tự học?</summary>

Chỉ với IMU và encoder thì nó gần như không quan sát được: gia tốc kế có bias, không cho vận tốc tuyệt đối. Bộ lọc sẽ đổ lỗi qua lại giữa $\eta_y$ và bias. Có LiDAR odometry thì làm được.
</details>

## N2.8. Nav2 và AMCL cho xe đi được mọi hướng (holonomic) {#nav2}

**Mốc**: chọn plugin và tham số thuộc khóa học, ở dạng vi sai. Mọi giá trị holonomic dưới đây là phần vượt.

**Tại sao cần.** Đổi bánh xong, chạy cấu hình cũ, xe vẫn chạy được, nhưng **không bao giờ dạt ngang**. Có bốn chỗ lặng lẽ xóa $v_y$:

| Chỗ xóa $v_y$ | Giá trị trong repo A | Phải đổi |
|---|---|---|
| Controller RPP chỉ xuất `linear.x` và `angular.z` | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:139` | MPPI `Omni` hoặc DWB có `vy` |
| `min_y_velocity_threshold: 0.5`: mọi $v_y$ đo được dưới 0.5 m/s bị coi là 0 | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:120` | 0.001 |
| `max_velocity: [0.30, 0.0, 0.4]` của smoother | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:315` | thành phần giữa khác 0 |
| Firmware bỏ `linear.y` | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:139-140` | đọc cả ba thành phần |

```mermaid
flowchart LR
    PL["planner<br/>đường (x, y)"] --> CT["MPPI Omni<br/>v_x, v_y, ω"] --> SM["velocity_smoother<br/>scale_velocities"] --> FW["ESP32<br/>J, co đều, PID"]
    OD["odom có v_y"] --> CT
    OD --> AM["AMCL<br/>OmniMotionModel"]
```

### AMCL

`OmniMotionModel` lấy mẫu ba nhiễu độc lập: dọc hướng đi, ngang hướng đi, và góc. Với bước đi $\delta_t$ (m) và $\delta_r$ (rad):

$$
\sigma_{trans}=\sqrt{\alpha_3\delta_t^2+\alpha_4\delta_r^2},\qquad
\sigma_{rot}=\sqrt{\alpha_1\delta_r^2+\alpha_2\delta_t^2},\qquad
\sigma_{strafe}=\sqrt{\alpha_4\delta_r^2+\alpha_5\delta_t^2}
$$

Hai điều rút từ công thức này:

- $\alpha=0.2$ mặc định nghĩa là độ lệch chuẩn $\sqrt{0.2}=45\,\%$ quãng đường, không phải 20 %.
- Nhiễu chỉ phụ thuộc $\delta_t$, **không** phụ thuộc xe đang tiến hay dạt. Không khai được "dạt ngang kém hơn", nên phải chọn $\alpha$ theo trường hợp dạt ngang.

*Tính.* Sau khi hiệu chuẩn $\eta$, sai số khi dạt khoảng 1 %, có sự cố trượt thì tới cỡ 20 %. Lấy $\alpha_3=\alpha_5=0.04$ (20 %), $\alpha_2=0.01$ (0.1 rad/m).

### Bộ bám đường (controller)

**Hộp nằm trong bát diện.** Nav2 giới hạn từng trục, bánh thì giới hạn tổng. Chọn hộp sao cho **góc xa nhất** vẫn hợp lệ:

$$
v_x^{\max}+v_y^{\max}+k\,\omega^{\max}\le r\,\omega_{\max}=0.50\ \text{m/s}
$$

$0.25+0.15+0.2115\cdot0.45=0.495$. ✓ MPPI có `ConstraintCritic`, nhưng nó chỉ phạt khi $\sqrt{v_x^2+v_y^2}$ vượt một hình tròn, không biết gì về giới hạn bánh.

**Linear-MPC.** Chọn đầu vào là vận tốc trong hệ thế giới $\mathbf w=(\dot x,\dot y,\omega)$. Mô hình **tuyến tính chính xác**: $\mathbf x_{k+1}=\mathbf x_k+T\mathbf w_k$. Phi tuyến dồn hết vào ràng buộc, $|rJR(\theta_k)^\top\mathbf w_k|\le r\omega_{\max}$. Thay $\theta_k$ bằng hướng tham chiếu đã biết thì ràng buộc cũng tuyến tính, và bài toán thành một QP duy nhất. Lớp `TreadMpc` ở [AMR 1](01_algorithm_upgrades.md#controllers) làm bản phi tuyến của việc này: twist là đầu vào, $E=rJ$ cho giới hạn bánh.

Điều kiện để NMPC đạt 2.2 mm ở N2.5 là **bảng thời gian** của đường tham chiếu cũng tôn trọng bát diện. Tham chiếu đi đều 0.45 m/s thì bộ điều khiển phải cắt góc để đuổi kịp, sai số RMS lên 42 mm, tệ hơn cả cách cắt từng bánh.

```python title="docs/scripts/mecanum_lab.py"
--8<-- "docs/scripts/mecanum_lab.py:profile"
```

**So sánh ba lựa chọn trong Nav2:**

| | MPPI `Omni` | DWB holonomic | NMPC tự viết |
|---|---|---|---|
| Có sẵn trong Humble | có | có | không |
| Tham số bật | `motion_model: "Omni"` | `max_vel_y`, `min_vel_y`, `acc_lim_y`, `vy_samples` | |
| Biết giới hạn bánh | không, chọn hộp | không, chọn hộp | có |
| Vật cản | tốt | trung bình, chỉ thử vận tốc hằng | phải tự thêm |

### Costmap và hình bao xe (footprint)

- Xe vi sai chỉ quét theo cung. Xe holonomic có thể dạt vào chỗ mà **góc xe** chạm trước. Phải dùng `footprint` đa giác, không dùng `robot_radius`, và `consider_footprint: true` trong `CostCritic`.
- `NavfnPlanner` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:258`) tìm đường cho một điểm. Hành lang hẹp hơn đường kính ngoại tiếp 0.42 m thì cần planner biết hướng: `SmacPlannerLattice` có bộ primitive `omni` sẵn trong Humble. `SmacPlannerHybrid` là cho xe có bán kính quay.
- Dạt ngang nghĩa là đi về phía LiDAR có thể bị che. Kiểm tra cột, dây trong vùng $\pm90°$.

```yaml title="ros2_ws/src/amr_bringup/config/nav2_params.yaml"
# [Đề xuất mới - chưa có trong repo gốc] chưa chạy với ROS 2 thật
amcl:
  ros__parameters:
    robot_model_type: "nav2_amcl::OmniMotionModel"
    alpha1: 0.05
    alpha2: 0.01
    alpha3: 0.04
    alpha4: 0.02
    alpha5: 0.04          # chỉ OmniMotionModel dùng

controller_server:
  ros__parameters:
    controller_frequency: 20.0
    min_y_velocity_threshold: 0.001
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      motion_model: "Omni"
      time_steps: 40
      model_dt: 0.05
      batch_size: 1000
      vx_max: 0.25        # 0.25 + 0.15 + 0.2115 * 0.45 <= 0.05 * 10
      vx_min: -0.25
      vy_max: 0.15
      wz_max: 0.45
      vx_std: 0.1
      vy_std: 0.08
      wz_std: 0.2
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "TwirlingCritic"]
      CostCritic:
        enabled: true
        consider_footprint: true

local_costmap:
  local_costmap:
    ros__parameters:
      footprint: "[[0.155, 0.145], [0.155, -0.145], [-0.155, -0.145], [-0.155, 0.145]]"

velocity_smoother:
  ros__parameters:
    scale_velocities: true
    max_velocity: [0.25, 0.15, 0.45]
    min_velocity: [-0.25, -0.15, -0.45]
    max_accel: [0.8, 0.6, 2.0]
    max_decel: [-0.8, -0.6, -2.0]
```

`TwirlingCritic` phạt việc vừa đi vừa xoay vô cớ, lỗi hay gặp nhất của MPPI trên xe holonomic.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Đặt `vx_max: 0.5`, `vy_max: 0.5`, `wz_max: 1.9` (mặc định MPPI). Bánh nhanh nhất cần bao nhiêu?</summary>

$(0.5+0.5+0.2115\cdot1.9)/0.05=28$ rad/s, gần gấp ba khả năng. Firmware co lại còn 36 %, MPPI tưởng xe đi nhanh gần ba lần thực tế, và quỹ đạo dự đoán không còn nghĩa gì.
</details>

## N2.9. Mô phỏng: MuJoCo và Gazebo {#simulation}

**Mốc**: Gazebo với xe vi sai thuộc khóa học. Bánh Mecanum là phần vượt.

**Tại sao cần.** Mỗi cách mô hình trả lời một câu hỏi khác. Chọn sai thì hoặc chậm vô ích, hoặc "chứng minh" được thứ đã bị bỏ khỏi mô hình.

Dẫn xuất và MJCF của từng cách đã có ở [MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels). Phần thêm là cách (c) và bài test bốn chuyển động.

| | (a) Đủ con lăn | (b) Bánh ảo, ma sát dị hướng | (c) Lực tổng quát |
|---|---|---|---|
| Ý tưởng | 10 ellipsoid mỗi bánh | capsule theo trục con lăn, `geom_surfacevel` | thân trượt trên sàn trơn, đẩy bằng $J^+$ |
| Rung | có, thật | không | không |
| Trượt, tải lệch | có | một phần, không có cản con lăn | **không** |
| Dùng để | odometry, IMU, hệ treo | lực bám, va chạm đẩy hàng | Nav2, planner |
| Bẫy | con lăn kẹt nhau nếu quên lọc va chạm | ma sát dị hướng trên **hình cầu** không chạy: trục bám theo thế giới | mọi odometry đều hoàn hảo |

**Cách (c).** Đặt lên thân lực $\mathbf F=m\bigl(\frac{\mathbf v^\star-\mathbf v}{\tau}+\boldsymbol\omega\times\mathbf v\bigr)$, với $\mathbf v^\star=J^+\boldsymbol\omega$ đo từ khớp bánh, giới hạn bởi lực bám. Bỏ số hạng $\boldsymbol\omega\times\mathbf v$ thì xe đi cung lệch 5.8 mm thay vì 0.3 mm.

```python title="docs/scripts/mecanum_lab.py"
--8<-- "docs/scripts/mecanum_lab.py:mujoco"
```

**Bốn chuyển động chuẩn**, 3 s, xe 8 kg:

| Chuyển động | Lệnh | (a) sai vị trí | (a) quãng đường | (b) | (c) |
|---|---|---|---|---|---|
| Thẳng | (0.3, 0, 0) | 12.4 mm | 98.6 % | 0.1 mm | 0.0 mm |
| Dạt 90° | (0, 0.3, 0) | 27.6 mm | 96.9 % | 0.0 | 0.0 |
| Chéo 45° | (0.2, 0.2, 0) | 11.9 mm | 98.6 % | 0.0 | 0.0 |
| Vừa đi vừa quay | (0.2, 0.1, 0.5) | 24.5 mm, −1.95° | 98.7 % | 6.6 mm, −0.46° | 0.3 |
| Thời gian mỗi bước | | 37 đến 63 µs | | khoảng 130 µs (vòng lặp Python) | 38 đến 57 µs |

**Gazebo (Humble).** Chưa chạy, chỉ đọc code:

- *Gazebo Fortress*: system `MecanumDrive` có sẵn, nhận `wheelbase`, `wheel_separation`, `wheel_radius`, biến twist thành tốc độ khớp. Lực bám do SDF lo: thế giới mẫu `mecanum_drive.sdf` đặt `mu` 1.0, `mu2` 0.0 và `fdir1` nghiêng 45° với `expressed_in` khung xe, FL là `1 -1 0`. Đó là cách (b), và trùng với quy ước dấu ở N2.2.
- *Gazebo Classic*: `gazebo_ros_planar_move` gán thẳng vận tốc cho thân. Đó là cách (c) không có giới hạn lực: xe đẩy được cả bức tường.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Muốn kiểm tra EKF có phát hiện bánh nhấc không. Chọn mô hình nào?</summary>

(a). Cách (c) không có bánh chạm đất nên không có gì để nhấc. Cách (b) giữ được tải từng bánh nhưng không có cản con lăn, thiếu một nửa nguyên nhân gây trôi.
</details>

## N2.10. Chuyển đổi phần cứng và firmware từ repo A {#hardware}

**Mốc**: vượt khóa học. Phần này dùng để lập danh sách việc, chưa làm trên xe thật.

```mermaid
flowchart TB
    subgraph KEEP["Giữ lại"]
        K1["LiDAR và amr_lidar_bridge"]
        K2["micro-ROS, đồng bộ giờ, failsafe"]
        K3["PID, feedforward, quadrature trong amr_core"]
        K4["SLAM Toolbox, bản đồ"]
    end
    subgraph CHANGE["Thay"]
        C1["khung, 4 bánh Mecanum, hệ treo"]
        C2["2 động cơ + encoder nữa, 2 driver"]
        C3["amr_diff_drive thành mecanum_kinematics"]
        C4["nav2_params: RPP, AMCL, smoother"]
    end
    subgraph ADD["Thêm"]
        A1["IMU 6 trục ở GPIO 21, 22"]
        A2["EKF"]
    end
    CHANGE --> ADD
```

| Hạng mục | Repo A | Mecanum | Lý do |
|---|---|---|---|
| Động cơ, encoder | 2, hộp số 1:34 (`_references/esp32-4wd-amr-ros2-humble/README.md:76`) | 4 cùng loại | Mỗi bánh phải bám tốc độ riêng |
| Driver | 1 L298N, 2 kênh | 4 kênh, nên dùng loại MOSFET | L298N sụt khoảng 2 V: mất 18 % điện áp ở 11.1 V |
| Chân GPIO | 4 PWM, 4 encoder, 2 LiDAR | thêm 4 + 4 | ESP32 DevKit gần cạn chân (36, 39 bị loại vì lỗi phần cứng, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/README.md:62`): cân nhắc ESP32-S3 |
| Đọc encoder | ngắt GPIO | PCNT, 4 bộ đếm | 4 bánh × 1273 cạnh/s; ngắt vẫn chịu được ([N1.6](01_algorithm_upgrades.md#rtos)) nhưng PCNT lọc nhiễu |
| Khung | cứng, 3 điểm chạm | trục trước **lắc** hoặc bánh có lò xo | gờ 0.6 mm đủ nhấc bánh khung cứng (N2.6) |
| Trọng tâm | dồn về trục bánh | **giữa** bốn bánh, lệch dọc dưới 5 mm | 0.86°/m cho mỗi 10 mm |

**Dòng động cơ khi dạt ngang có lớn không?** Tính trên cùng khung, $\mu_r=0.06$:

| | Mô-men mỗi bánh | Công suất cơ |
|---|---|---|
| Mecanum đi thẳng 0.3 m/s | gần 0 | 0.16 W |
| Mecanum dạt ngang 0.3 m/s | 0.036 N·m | **0.87 W** |
| Mecanum quay 1 rad/s | 0.018 N·m | 0.29 W |
| **4WD skid-steer quay 1 rad/s** | **0.172 N·m** | **2.77 W** |
| Mức bánh bắt đầu trượt (cần khi tăng tốc gắt) | 0.182 N·m | |

Dạt ngang tốn gấp 5 lần đi thẳng, nhưng vẫn bằng một phần năm mô-men mà skid-steer cần để quay. Câu "Mecanum cần động cơ khỏe hơn" đúng so với xe vi sai, **sai** so với 4WD. Trên thảm, $\mu_r$ có thể lớn gấp vài lần: phải đo dòng thật.

**Firmware tự viết hay `ros2_control`?**

| | micro-ROS như repo A | `mecanum_drive_controller` |
|---|---|---|
| Động học chạy ở | ESP32 | máy chủ |
| Lệnh qua mạng | 1 twist | 4 tốc độ bánh, 50 Hz trở lên |
| Mất Wi-Fi | failsafe 500 ms tại chỗ (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:37`) | phải tự thêm ở ESP32 |
| Giới hạn bánh | co đều trong firmware | không thấy tham số nào: phải co **trước** controller |
| Odometry | tự viết, thêm $\eta$ và covariance | có sẵn, dạng $J^+$ |
| Hợp với | Wi-Fi, như repo A | USB, CAN, EtherCAT |

Khuyến nghị: **giữ micro-ROS**, vì repo A chạy qua Wi-Fi. Nếu sau này nối dây thì dùng controller có sẵn:

```yaml title="config/mecanum_controllers.yaml"
# [Đề xuất mới - chưa có trong repo gốc] tên tham số theo nhánh humble của ros2_controllers, chưa chạy
controller_manager:
  ros__parameters:
    update_rate: 50
    mecanum_controller:
      type: mecanum_drive_controller/MecanumDriveController

mecanum_controller:
  ros__parameters:
    front_left_wheel_command_joint_name: "front_left_wheel_joint"
    front_right_wheel_command_joint_name: "front_right_wheel_joint"
    rear_left_wheel_command_joint_name: "rear_left_wheel_joint"
    rear_right_wheel_command_joint_name: "rear_right_wheel_joint"
    kinematics:
      wheels_radius: 0.05
      sum_of_robot_center_projection_on_X_Y_axis: 0.2115    # l_x + l_y, không nhân đôi
    reference_timeout: 0.5
    base_frame_id: "base_footprint"
    odom_frame_id: "odom"
    enable_odom_tf: false                                    # EKF phát odom -> base_footprint
```

**Các dòng phải sửa trong firmware:**

```diff title="firmware_esp32/include/robot_config.h"
-#define WHEEL_RADIUS_M          0.055f
-#define WHEEL_SEPARATION_M      0.223f
+#define WHEEL_RADIUS_M          0.050f
+#define MECANUM_K_M             0.2115f   // half wheelbase + half track
+#define MAX_WHEEL_SPEED_RAD_S   10.0f     // measured with a low battery, not the datasheet
```

- `control_task.cpp`: mảng 2 bánh thành 4, thay `toWheelSpeeds` và `limitWheelSpeeds` bằng `mecanumInverse`, thay `Odometry2D` bằng tích phân $SE(2)$ có $v_y$.
- `microros_task.cpp`: đọc `linear.y`, điền `twist.linear.y` và covariance, `joint_states` bốn khớp.
- Thứ tự bánh cố định FL, FR, RL, RR ở **mọi** chỗ. Test đầu tiên trên xe: kê cao bốn bánh, gửi $v_y=0.1$, FL và RR phải quay lùi.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao `MAX_WHEEL_SPEED_RAD_S 15` của repo A (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:22`) vô hại với xe vi sai mà nguy hiểm với Mecanum?</summary>

Động cơ chỉ đạt 10 rad/s. Xe vi sai trong giới hạn `/cmd_vel` của repo cần tối đa 13.35 rad/s và hiếm khi tới. Mecanum cộng ba thành phần nên vượt 10 thường xuyên. Đặt 15 thì phép co không kích hoạt, động cơ tự bão hòa: đúng là "cắt từng bánh" của N2.5.
</details>

## N2.11. So sánh định lượng và ma trận quyết định {#decision}

Hai cột **cùng là đề xuất**, trên cùng khung 0.20 × 0.223 m, 3.5 kg. Cột 4WD không phải xe hiện tại của repo A.

| Tiêu chí | 4WD skid-steer | Mecanum | Nguồn |
|---|---|---|---|
| Đi thẳng 0.3 m/s | 0.15 W | 0.16 W | mô phỏng |
| Quay 1 rad/s | 2.77 W | **0.29 W** | công thức 02.8, mô phỏng |
| Dạt 0.5 m | 4.8 s, 9 J (quay, chạy, quay) | **1.7 s, 1.5 J** | tính |
| Gia tốc tối đa | **5.89 m/s²** | 4.16 | lý thuyết |
| Tốc độ tối đa đi thẳng / chéo | 0.50 / không có | 0.50 / 0.35 m/s | lý thuyết |
| Odometry đi thẳng | tốt sau khi có $\chi$ | tốt (tản mát 0.5 mm/m) | mô phỏng |
| Odometry kiểu khó nhất | quay: sai 44 % nếu không có $\chi$ | dạt: 3 % dài, 0.9°/m nếu không có $\eta$, gyro | mô phỏng |
| Hành lang để quay đầu | 0.42 m | 0.42 m, hoặc 0.31 m nếu không quay | hình học |
| Gờ, ron, thảm | **chịu được** | kém: gờ 0.6 mm nhấc bánh khung cứng | tính |
| Tải | **cao**, lốp đặc | thấp hơn, tải dồn lên con lăn nhỏ | chưa đo |
| Nav2 | plugin mặc định | 4 chỗ phải sửa (N2.8) | đọc code |
| MuJoCo | cần tiếp xúc mềm | cần con lăn hoặc bánh ảo | đã chạy |
| Mua thêm so với repo A | 2 động cơ, 1 driver, 2 bánh, IMU | như trên, thêm 4 bánh Mecanum và hệ treo | đếm |

**Ma trận quyết định.** Chấm 1 đến 5, nhân trọng số theo công việc. Điểm là đánh giá của tôi từ bảng trên, hãy sửa trọng số theo việc của bạn:

| Tiêu chí | Vi sai (repo A) | 4WD | Mecanum | Kho hẹp | Hành lang tòa nhà | Đồ án thuật toán |
|---|---|---|---|---|---|---|
| Cơ động | 2 | 2 | 5 | 0.35 | 0.10 | 0.30 |
| Odometry | 5 | 2 | 3 | 0.15 | 0.25 | 0.15 |
| Chịu nền xấu | 3 | 5 | 1 | 0.10 | 0.35 | 0.05 |
| Năng lượng | 5 | 2 | 4 | 0.15 | 0.15 | 0.05 |
| Dễ làm | 5 | 3 | 2 | 0.25 | 0.15 | 0.15 |
| Nội dung để nghiên cứu | 2 | 3 | 5 | 0 | 0 | 0.30 |
| **Tổng: vi sai** | | | | **3.75** | **4.00** | 3.10 |
| **Tổng: 4WD** | | | | 2.55 | 3.20 | 2.60 |
| **Tổng: Mecanum** | | | | 3.40 | 2.50 | **4.00** |

Mecanum thắng khi mục tiêu là **học và nghiên cứu**. Trong kho hẹp nó chỉ vượt lên nếu dạt ngang là bắt buộc. 4WD skid-steer không thắng cột nào: chỉ chọn khi nền thật sự xấu.

**Thứ tự làm.** (1) MuJoCo cách (c), chạy trọn Nav2. (2) Cách (a), chỉnh EKF và $\eta$. (3) Khung thật có hệ treo, kiểm dấu bốn bánh. (4) Ba lần chạy hiệu chuẩn $\eta$. (5) Bảng sự cố N2.7 trên xe thật.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Trọng số nào phải đổi để Mecanum thắng trong kho hẹp?</summary>

Tăng "cơ động" từ 0.35 lên 0.50 và giảm "dễ làm" từ 0.25 xuống 0.10: vi sai còn 3.30, Mecanum lên 3.85. Kết quả đảo chiều vì hai con số chủ quan, nên hãy ghi trọng số **trước** khi chấm điểm.
</details>

## Nguồn

- Mã nguồn đã đọc, nhánh Humble: [`omni_motion_model.cpp`](https://github.com/ros-navigation/navigation2/blob/humble/nav2_amcl/src/motion_model/omni_motion_model.cpp), [`nav2_mppi_controller`](https://github.com/ros-navigation/navigation2/tree/humble/nav2_mppi_controller), [`velocity_smoother.cpp`](https://github.com/ros-navigation/navigation2/blob/humble/nav2_velocity_smoother/src/velocity_smoother.cpp), [`mecanum_drive_controller`](https://github.com/ros-controls/ros2_controllers/tree/humble/mecanum_drive_controller).
- Gazebo Fortress: [`mecanum_drive.sdf`](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/examples/worlds/mecanum_drive.sdf).
- P. F. Muir, C. P. Neuman, *Kinematic Modeling for Feedback Control of an Omnidirectional Wheeled Mobile Robot*, ICRA 1987.
- H. Taheri, B. Qiao, N. Ghaeminezhad, *Kinematic Model of a Four Mecanum Wheeled Mobile Robot*, IJCA 113(3), 2015.
- K. M. Lynch, F. C. Park, *Modern Robotics*, chương 13: động học xe bánh lăn tổng quát.
- Edouard Renard, [ROS 2 Nav2](https://www.udemy.com/course/ros2-nav2-stack/) và [TF, URDF, RViz, Gazebo](https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/), Udemy: chỉ dùng tên và chủ đề công khai.
