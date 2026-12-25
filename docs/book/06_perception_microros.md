# 06. Thị giác và micro-ROS

!!! abstract "Bước 13/22 · Tầng 3: Thuật toán tổng quát"
    - **Cần có trước**: Jacobian ([Bước 9](02_kinematics_dynamics.md)), bộ lọc Kalman ([Bước 10](03_estimation_localization.md)), QoS ([mục 01.2](01_architecture_dds_tf2.md#qos)).
    - **Học xong làm được**: hiệu chuẩn camera, tìm tư thế vật, điều khiển tay theo ảnh, viết firmware micro-ROS không rớt nhịp.
    - **Nối sang bước sau**: hết phần lý thuyết. Tầng 4 cho bạn chỗ thử mọi thứ mà không sợ hỏng robot.

Hai đầu của chuỗi điều khiển nằm ở đây. Một đầu biến **điểm ảnh** thành tư thế 6D mà cánh tay dùng được. Đầu kia đưa **xung encoder** từ một con chip vài trăm kB RAM lên ROS 2 đúng giờ và không rớt.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: các kết quả mô phỏng và ví dụ chính lấy từ [`handeye_axxb.py`](../scripts/handeye_axxb.py) và [`perception_microros.py`](../scripts/perception_microros.py), với 55 test. Các test đối chiếu với OpenCV: chiếu và khử méo, hiệu chuẩn Zhang, EPnP, P3P, hand-eye.
    - **Đã chạy, không kèm code trong sách**: biên dịch file C gốc `stream_framing_protocol.c` của Micro XRCE-DDS Client. Bộ đóng khung trong sách cho đúng từng byte trên 500 gói, bộ tách khung cho cùng kết quả trên 180 luồng có và không có lỗi bit. Kích thước message đo bằng `rclpy` Humble. Client Micro XRCE-DDS thật nối với `micro_ros_agent` Humble thật qua một đường UDP cố ý làm trễ và làm mất gói, cả hai trên Linux ([mục 06.6](#micro-ros)). Thời gian chạy của OpenCV ở [mục 06.8](#choose).
    - **Chỉ đọc**: firmware của repo A và C, node thị giác của repo C, mã nguồn `rmw_microxrcedds`, `rclc` (nhánh `humble`), `micro_ros_platformio` đúng commit repo A dùng.
    - **Chỉ tra qua trích đoạn**: các bài báo và tài liệu ESP-IDF ở mục Nguồn.
    - **Chưa chạy**: camera thật, cánh tay thật, ESP32 thật. Các giá trị thời gian ngắt trên ESP32 là giả định, có ghi rõ tại chỗ.

```bash
pip install numpy pytest
python3 docs/scripts/handeye_axxb.py              # khoảng 25 giây; từng mục: small solve noise degenerate gain setups
python3 docs/scripts/perception_microros.py       # khoảng 1.5 phút; từng mục: camera zhang pnp p3p flat servo filter moving link clock isr
python3 -m pytest -q docs/scripts/test_handeye_axxb.py docs/scripts/test_perception_microros.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Chương này thêm gì |
|---|---|---|
| [Kiến trúc, mục 01.5](01_architecture_dds_tf2.md#geometry) | $SO(3)$, $SE(3)$, $[\cdot]_\times$, exp và log | Dùng chúng để giải $\mathbf A\mathbf X=\mathbf X\mathbf B$ |
| [Kiến trúc, mục 01.1](01_architecture_dds_tf2.md#rmw) và [01.2](01_architecture_dds_tf2.md#qos) | DDS, QoS, message lớn bị cắt gói | Bên trong client XRCE, bộ nhớ và khung truyền |
| [Tay máy, mục 02.2](02_kinematics_dynamics.md#jacobian), [02.5](02_kinematics_dynamics.md#ik-numeric), [02.6](02_kinematics_dynamics.md#clik) | Jacobian, DLS, tránh giới hạn khớp | Ghép với ma trận tương tác của camera |
| [Bộ lọc, mục 03.2](03_estimation_localization.md#kf) và [03.5](03_estimation_localization.md#eskf) | Kalman, gating $\chi^2$, trạng thái sai số trên $SO(3)$ | Áp dụng cho pose vật, thêm khởi động lại |
| [Bộ lọc, mục 03.8](03_estimation_localization.md#scan-matching) | Khớp hai tập điểm bằng SVD | Bước cuối của EPnP, bước quay của Park–Martin |
| [LiDAR, mục 3.4](03_lidar_deskew.md#stamps) | Đồng bộ đồng hồ kiểu NTP và sai số của nó | Trôi đồng hồ, chỗ gắn mốc giờ |
| [LiDAR, mục 3.2](03_lidar_deskew.md#framing) | Tách khung UART và đồng bộ lại | Khung có byte stuffing và CRC |
| [PID, mục 2.3](02_wheel_speed_pid.md#speed) | Lượng tử hóa khi đo tốc độ từ encoder | Mất xung và jitter của chu kỳ |

**Ký hiệu chung** (đơn vị SI): $\mathbf T_{AB}$ đưa tọa độ từ frame $B$ sang $A$. Frame: $b$ là đế tay máy, $g$ là mặt bích (gripper), $c$ là **frame quang học** của camera ($x$ sang phải, $y$ xuống, $z$ ra trước), $t$ là bàn cờ hoặc marker, $o$ là vật. $(u,v)$ là tọa độ điểm ảnh (px), $(x,y)$ là tọa độ chuẩn hóa (không đơn vị). Trong chương này twist của camera viết theo thứ tự $(\mathbf v,\boldsymbol\omega)$, m/s và rad/s.

!!! tip "Công cụ có sẵn"
    `camera_calibration` (nút CALIBRATE), `easy_handeye2` và `cv2.aruco` là bộ công cụ nên thử trước khi đọc phần toán. `./scripts/calib_camera.sh` của repo C đã đóng gói bước đầu tiên (`_references/esp32-eye-in-hand-arm-ros2-humble/scripts/calib_camera.sh:9-11`).

## 06.1. Mô hình camera và hiệu chuẩn Zhang {#camera}

### 06.1.1. Tại sao cần

Một điểm ảnh không phải là một vị trí, nó là một **tia**. Đổi $(u,v)$ thành tia cần tiêu cự $f$, tâm ảnh và hệ số méo. File đã commit của repo C vẫn là số tạm $f=600$ px, ghi rõ `PLACEHOLDER` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/wrist_camera.yaml:1,9`). Nhật ký của tác giả ghi kết quả hiệu chuẩn thật là $f\approx764$ px (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:195`). Ở khoảng cách 0.176 m, vật lệch tâm 100 px nằm cách trục camera $100\cdot0.176/764=23.0$ mm, nhưng với $f=600$ sẽ tính ra 29.3 mm. Ngón kẹp lệch 6 mm chỉ vì một con số.

### 06.1.2. Hình dung

Hộp kín đục một lỗ kim: ánh sáng đi thẳng qua lỗ và vẽ ảnh lộn ngược lên thành sau. Vật xa gấp đôi thì ảnh nhỏ một nửa. Ống kính thật là cái lỗ kim có thêm "kính cong", bẻ các tia ở rìa.

```mermaid
flowchart LR
    P["Điểm trên vật<br/>(X, Y, Z) m"] -->|"T_co"| Q["Điểm trong<br/>frame camera"]
    Q -->|"chia cho Z"| N["(x, y)<br/>lý tưởng"]
    N -->|"k1 k2 p1 p2 k3"| D["(x, y)<br/>bị méo"]
    D -->|"K"| U["(u, v) px"]
    U -.->|"khử méo: lặp, không có<br/>công thức đóng"| N
```

### 06.1.3. Giải phẫu

**Bước 1: tam giác đồng dạng.** Điểm $(X,Y,Z)$ trong frame $c$, lỗ kim ở gốc, mặt phẳng ảnh đặt tại $z=1$. Tia từ gốc tới điểm cắt mặt phẳng này tại

$$
x=\frac XZ,\qquad y=\frac YZ
$$

Phép chia làm mất $Z$: mọi điểm trên cùng một tia cho cùng một $(x,y)$. Đó là lý do một camera đơn không đo được độ sâu.

**Bước 2: từ mặt phẳng $z=1$ sang điểm ảnh.** Cảm biến nằm ở khoảng cách $F$ mét, mỗi ô rộng $s_x$ mét, nên một đơn vị $x$ dài $f_x=F/s_x$ điểm ảnh. Gốc ảnh nằm ở góc trên trái, trục quang xuyên qua cảm biến tại $(c_x,c_y)$:

$$
\begin{bmatrix}u\\v\\1\end{bmatrix}=\underbrace{\begin{bmatrix}f_x&\gamma&c_x\\0&f_y&c_y\\0&0&1\end{bmatrix}}_{\mathbf K}\begin{bmatrix}x\\y\\1\end{bmatrix}
$$

$f_x,f_y$ (px): tiêu cự đo bằng điểm ảnh. $(c_x,c_y)$ (px): tâm ảnh. $\gamma$ (px): độ xiên của hai trục, bằng 0 với cảm biến hiện nay.

**Bước 3: méo.** Đặt $r^2=x^2+y^2$. Ống kính không đối xứng hoàn hảo nên có hai thành phần:

$$
\begin{aligned}
x_d&=x\,(1+k_1r^2+k_2r^4+k_3r^6)+2p_1xy+p_2(r^2+2x^2)\\
y_d&=y\,(1+k_1r^2+k_2r^4+k_3r^6)+p_1(r^2+2y^2)+2p_2xy
\end{aligned}
$$

- **Radial** ($k_1,k_2,k_3$): ống kính tròn nên độ bẻ tia chỉ phụ thuộc $r$, và phải là hàm chẵn của $r$. $k_1<0$ kéo rìa vào trong (méo thùng), $k_1>0$ đẩy ra (méo gối).
- **Tangential** ($p_1,p_2$): thấu kính đặt hơi nghiêng so với cảm biến.
- Cả năm hệ số không có đơn vị. Thứ tự lưu của OpenCV và `CameraInfo.d` là $(k_1,k_2,p_1,p_2,k_3)$, **không** phải $(k_1,k_2,k_3,\dots)$.

**Bước 4: khử méo.** Cần tìm $(x,y)$ từ $(x_d,y_d)$, tức giải một đa thức bậc 7 hai ẩn. Không có công thức đóng, nên lặp điểm bất động: gọi $\mathbf d(\cdot)$ là hàm méo,

$$
\mathbf x^{(i+1)}=\mathbf x^{(i)}+\big(\mathbf x_d-\mathbf d(\mathbf x^{(i)})\big)
$$

Gọi $\mathbf e^{(i)}$ là sai số. Khai triển bậc một: $\mathbf e^{(i+1)}\approx(\mathbf I-\partial\mathbf d/\partial\mathbf x)\,\mathbf e^{(i)}$. Méo càng nhẹ thì $\partial\mathbf d/\partial\mathbf x$ càng gần $\mathbf I$ và lặp càng nhanh. Với ống kính fisheye, ma trận này không còn nhỏ và phép lặp phân kỳ: phải dùng mô hình khác.

*Khi nào không thể khử méo.* Phần radial là $r_d=r(1+k_1r^2+k_2r^4+k_3r^6)$. Đảo ngược được khi $r_d$ còn tăng theo $r$. Nó quay đầu tại nghiệm dương nhỏ nhất của

$$
\boxed{\ \frac{dr_d}{dr}=1+3k_1r^2+5k_2r^4+7k_3r^6=0\ }
$$

Với $k_1=-0.30$ và các hệ số khác bằng 0: $r=\sqrt{1/0.9}=1.054$, tức tia lệch $46.5°$ khỏi trục quang. Vật nằm **ngoài** góc này được công thức chiếu ngược trở vào ảnh, thành những điểm ma. Với $k_1=-0.30$, $k_2=0.10$ phương trình $1-0.9r^2+0.5r^4=0$ vô nghiệm ($0.81-2<0$) nên không có nếp gấp. Hàm `fold_radius` tính con số này; trước khi chiếu điểm 3D lên ảnh, hãy bỏ mọi điểm có $\sqrt{x^2+y^2}$ lớn hơn nó.

**Bước 5: hiệu chuẩn bằng bàn cờ phẳng (Zhang).** Đặt $z=0$ trên mặt bàn cờ. Với pose $(\mathbf R,\mathbf t)$, cột $\mathbf r_3$ nhân với 0 nên biến mất:

$$
\lambda\begin{bmatrix}u\\v\\1\end{bmatrix}=\mathbf K\,[\mathbf r_1\ \ \mathbf r_2\ \ \mathbf t]\begin{bmatrix}X\\Y\\1\end{bmatrix}=\mathbf H\begin{bmatrix}X\\Y\\1\end{bmatrix}
$$

$\lambda$ là hệ số tỉ lệ. $\mathbf H=[\mathbf h_1\ \mathbf h_2\ \mathbf h_3]$ là **homography**, ma trận $3\times3$ chỉ biết tới một hệ số tỉ lệ nên có 8 ẩn. Mỗi góc cho 2 phương trình, nên 4 góc là đủ.

**Bước 6: hai ràng buộc cho mỗi ảnh.** $\mathbf r_1,\mathbf r_2$ tỉ lệ với $\mathbf K^{-1}\mathbf h_1,\mathbf K^{-1}\mathbf h_2$. Hai cột của ma trận quay vuông góc và dài bằng nhau. Đặt $\mathbf B=\mathbf K^{-\top}\mathbf K^{-1}$ (đối xứng, 6 số):

$$
\boxed{\ \mathbf h_1^\top\mathbf B\,\mathbf h_2=0,\qquad \mathbf h_1^\top\mathbf B\,\mathbf h_1=\mathbf h_2^\top\mathbf B\,\mathbf h_2\ }
$$

Cả hai **tuyến tính** theo 6 số của $\mathbf B$. Xếp mọi ảnh thành $\mathbf V\mathbf b=\mathbf 0$, nghiệm là vector kỳ dị phải ứng với giá trị kỳ dị nhỏ nhất. $\mathbf B$ chỉ biết tới một hệ số tỉ lệ nên có 5 ẩn: cần ít nhất **3 ảnh** (2 ảnh nếu ép $\gamma=0$). Khai triển $\mathbf B$ theo $\mathbf K$ rồi giải ngược:

$$
c_y=\frac{B_{12}B_{13}-B_{11}B_{23}}{B_{11}B_{22}-B_{12}^2},\qquad
\lambda=B_{33}-\frac{B_{13}^2+c_y(B_{12}B_{13}-B_{11}B_{23})}{B_{11}}
$$

$$
f_x=\sqrt{\frac\lambda{B_{11}}},\quad
f_y=\sqrt{\frac{\lambda B_{11}}{B_{11}B_{22}-B_{12}^2}}
$$

**Bước 7: ảnh nào không giúp gì.** Gộp hai ràng buộc thành một phương trình phức, với $\mathbf z=\mathbf h_1+i\,\mathbf h_2$: $\mathbf z^\top\mathbf B\mathbf z=0$. Xoay bàn cờ một góc $\alpha$ **trong mặt phẳng của nó** đổi $(\mathbf r_1,\mathbf r_2)$ thành tổ hợp $\cos\alpha,\sin\alpha$ của chúng, tức $\mathbf z'=e^{\mp i\alpha}\mathbf z$: phương trình y hệt cũ. Tịnh tiến chỉ đổi $\mathbf h_3$: cũng y hệt cũ. **Chỉ có nghiêng bàn cờ sang hướng khác mới thêm thông tin.**

**Bước 8: nghiêng bao nhiêu mới đủ.** Bàn cờ nửa cạnh $a$, cách camera $Z$, nghiêng $\theta$. Ảnh của nó chỉ cho ba con số: tỉ lệ $m=f/Z$, độ co $\cos\theta$, và độ hội tụ của hai cạnh song song $\kappa=a\sin\theta/Z$. Tìm $f$ thì phải tách $Z$ ra khỏi $m$, và chỉ $\kappa$ làm được:

$$
Z=\frac{a\sin\theta}{\kappa},\qquad f=mZ=\frac{m\,a\sin\theta}{\kappa}
$$

Lấy logarit rồi vi phân. $\theta$ lại suy từ độ co, $\delta\theta=-\delta(\cos\theta)/\sin\theta$:

$$
\frac{\delta f}f=\frac{\delta m}m-\frac{\cos\theta}{\sin^2\theta}\,\delta(\cos\theta)-\frac{Z}{a\sin\theta}\,\delta\kappa
$$

$\delta(\cdot)$ là sai số của từng con số đo. Số hạng giữa tăng theo $1/\theta^2$, số hạng cuối theo $1/\theta$. Nhìn thẳng ($\theta\to0$) thì $f$ hoàn toàn không xác định: vật to gấp đôi vì $f$ gấp đôi hay vì gần gấp đôi, ảnh y như nhau. Ở góc nhỏ, nghiêng gấp đôi có thể giảm sai số tới 4 lần, trong khi gấp đôi số ảnh chỉ giảm $\sqrt2$ lần. Bảng ở ví dụ số đo đúng điều này.

**Bước 9: tinh chỉnh.** Lời giải đóng bỏ qua méo, nên chỉ dùng làm điểm xuất phát. Kết quả cuối là bình phương tối thiểu trên sai số tính bằng điểm ảnh, ẩn gồm $\mathbf K$, méo và pose $\mathbf T_{ct,i}$ của mọi ảnh, $\pi$ là phép chiếu ở bước 1–3:

$$
\min\ \sum_{i}\sum_{j}\big\lVert \mathbf u_{ij}-\pi(\mathbf K,\mathbf k,\mathbf T_{ct,i},\mathbf X_j)\big\rVert^2
$$

Ở nghiệm, hiệp phương sai của tham số là $\sigma^2(\mathbf J^\top\mathbf J)^{-1}$. Con số này mới cho biết hiệu chuẩn tốt đến đâu.

### 06.1.4. Mã giả và code

```text
với mỗi ảnh:   H_i = DLT(góc bàn cờ, góc trong ảnh)         # đã chuẩn hóa tọa độ
V b = 0 từ mọi H_i  →  B  →  K0                             # cần >= 3 hướng nghiêng khác nhau
T_i = pose từ inv(K0) H_i ;  méo = 0
lặp Levenberg-Marquardt trên (K, k1 k2 p1 p2, mọi T_i) tới khi sai số chiếu lại ngừng giảm
báo cáo: rms, độ lệch chuẩn của từng tham số
```

=== "Chiếu và khử méo"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:camera"
    ```

=== "Homography"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:homography"
    ```

=== "Zhang + tinh chỉnh"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:zhang"
    ```

**Độ phức tạp.** $N$ ảnh, $n$ góc mỗi ảnh. Homography: $O(n)$ mỗi ảnh. Mỗi vòng lặp LM viết đặc như trên: $O(Nn\,(8+6N)^2)$. Thư viện tận dụng tính thưa (mỗi pose chỉ chạm ảnh của nó) để giảm còn tuyến tính theo $N$.

| Tham số | Gợi ý | Tác dụng |
|---|---|---|
| Số ảnh | 15 đến 30 | Độ lệch chuẩn giảm theo $1/\sqrt N$ |
| Góc nghiêng | 20° đến 45°, nhiều hướng | Quyết định $f$ có quan sát được không |
| Vị trí bàn cờ | Phủ cả bốn góc ảnh | Méo chỉ thấy rõ ở rìa |
| $k_3$ | Khóa bằng 0 với ống kính góc hẹp | Tránh hệ số bù trừ lẫn nhau |
| Khóa tâm ảnh, $f_x=f_y$, bỏ tangential | Khi vùng phủ kém | Repo C làm vậy vì gripper che một phần ảnh (`_references/esp32-eye-in-hand-arm-ros2-humble/scripts/calib_camera.sh:5-9`) |

**Điều kiện thất bại**: mọi ảnh cùng một độ nghiêng ($\mathbf B$ không xác định dương, lời giải đóng lấy căn số âm); bàn cờ dán không phẳng; ảnh nhòe do chuyển động; đổi độ phân giải hoặc lấy nét sau khi hiệu chuẩn.

### 06.1.5. Ví dụ số

**Chiếu một điểm** $(0.05,-0.03,0.30)$ m với $f=764$, $(c_x,c_y)=(319.5,239.5)$, $k_1=-0.30$, $k_2=0.10$, $p_1=0.001$, $p_2=-0.0005$ (hệ số méo là giả định):

1. $x=0.05/0.30=0.16667$, $y=-0.1$, $r^2=0.02778+0.01=0.03778$.
2. Radial: $1-0.30\cdot0.03778+0.10\cdot0.03778^2=0.98881$.
3. Tangential: $2p_1xy+p_2(r^2+2x^2)=-0.00003-0.00005=-0.00008$, và $p_1(r^2+2y^2)+2p_2xy=+0.00007$.
4. $x_d=0.16667\cdot0.98881-0.00008=0.16472$, $y_d=-0.09888+0.00007=-0.09881$.
5. $u=764\cdot0.16472+319.5=445.35$, $v=764\cdot(-0.09881)+239.5=164.01$.

Không có méo thì điểm ở $(446.83,163.10)$: lệch 1.74 px. Ở góc ảnh độ lệch lên tới 38.6 px. Khử méo góc ảnh bằng phép lặp cho $x=-0.4182\to-0.4493\to-0.4562\to-0.4578\to-0.4582\to-0.4583$: mỗi vòng sai số giảm khoảng 4 lần.

**Hiệu chuẩn** bàn cờ 9×6 góc, ô 25 mm, nhiễu góc 0.2 px mỗi trục. Giá trị đúng: $f=764$, tâm $(319.5,239.5)$:

| Ảnh | $f_x$ lời giải đóng | $f_x,f_y$ sau tinh chỉnh | Tâm ảnh | $\sigma_f$, $\sigma_{c_x}$ (px) | rms (px) |
|---|---|---|---|---|---|
| 3, nghiêng tới 34° | 731.9 | 762.9, 763.6 | 319.1, 233.6 | 3.50, 4.24 | **0.252** |
| 10, nghiêng tới 34° | 738.8 | 763.0, 763.3 | 323.7, 240.7 | 1.67, 2.10 | 0.274 |
| 25, nghiêng tới 34° | 687.1 | 765.8, 765.6 | 320.4, 240.1 | 1.00, 1.39 | 0.273 |
| 10, nghiêng tới 6° | không có nghiệm | | | | |

Lời giải đóng sai 3 đến 10 % vì bỏ qua méo. Bộ 3 ảnh có rms **thấp nhất** nhưng $\sigma$ lớn nhất: ít dữ liệu thì khớp dễ hơn, không phải đúng hơn.

**Góc nghiêng quyết định $f$.** 10 ảnh, 12 bộ mỗi dòng, xuất phát từ $\mathbf K$ đúng để chỉ đo lượng thông tin trong ảnh:

| Nghiêng tối đa | $\sigma_f$ dự đoán | Sai số thật (rms) | Lệch độ sâu ở 0.3 m |
|---|---|---|---|
| 6° | 25.3 px | 19.5 px | 9.9 mm |
| 11° | 7.5 px | 6.1 px | 2.9 mm |
| 17° | 4.0 px | 3.2 px | 1.6 mm |
| 34° | 1.9 px | 2.3 px | 0.7 mm |
| 46° | 1.4 px | 1.6 px | 0.5 mm |

Từ 6° lên 11° sai số giảm 3.4 lần, gần mức $1/\theta^2$ của bước 8. Từ 17° lên 34° chỉ còn 2.2 lần, đúng vùng $1/\theta$.

### 06.1.6. Bẫy hay gặp

- **Lấy rms làm thước đo.** Xem bảng trên. Hãy nhìn $\sigma$, hoặc hiệu chuẩn hai lần với hai bộ ảnh rồi so.
- **Tâm ảnh trôi.** Repo C từng ra tâm $(469,34)$ trên ảnh 640×480 vì vùng phủ thiếu, sửa bằng cách khóa tâm ảnh (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:207`). Khóa là cách chống cháy; cách đúng là phủ đủ ảnh.
- **Hai nơi giữ hai bộ số.** Chạy `save_calib` trên máy mình nhưng quên commit thì người clone về dùng $f=600$. Node nên từ chối chạy khi $\mathbf D$ toàn số 0.
- **Khử méo hai lần.** Topic `image_rect` đã khử méo: dùng ma trận $\mathbf P$ và $\mathbf D=0$. Topic `image_raw`: dùng $\mathbf K$ và $\mathbf D$.

### 06.1.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Thu ảnh 640×480 xuống 320×240. $f_x$, $c_x$, $k_1$ đổi thế nào?</summary>

$f_x$ và $c_x$ đo bằng px nên chia đôi (chính xác hơn: $c_x'=(c_x+0.5)/2-0.5$). $k_1$ tác động lên tọa độ chuẩn hóa nên **không đổi**.

</details>

<details markdown="1">
<summary markdown="span">2. Đặt bàn cờ nằm yên trên bàn, chụp 30 ảnh và mỗi lần xoay nó 12° quanh trục thẳng đứng. Camera nhìn thẳng xuống. Hiệu chuẩn được không?</summary>

Không. Đây là phép xoay trong mặt phẳng bàn cờ: 30 ảnh cho cùng hai ràng buộc (bước 7), trong khi cần 5.

</details>

<details markdown="1">
<summary markdown="span">3. Vật cách 0.30 m, sai 1 px thì lệch bao nhiêu mm? Muốn lệch dưới 0.2 mm thì làm gì?</summary>

$0.30/764=0.39$ mm. Lại gần còn 0.15 m, hoặc dùng ống kính $f$ gấp đôi, hoặc đo dưới một điểm ảnh bằng cách khớp nhiều điểm.

</details>

## 06.2. PnP: từ điểm ảnh ra tư thế {#pnp}

### 06.2.1. Tại sao cần

Biết trước hình dạng vật (bàn cờ, marker, mô hình CAD) và thấy $n$ điểm của nó trên ảnh, hãy tìm $\mathbf T_{co}$. Đây là bước đứng sau ArUco, sau bàn cờ của hand-eye, và sau mọi bộ nhận dạng keypoint. Hai khó khăn: cần nhanh, và một vài cặp điểm **sai** đủ phá hỏng bình phương tối thiểu.

### 06.2.2. Hình dung

Mỗi điểm ảnh là một sợi dây căng từ mắt ra ngoài. Vật cứng có $n$ cái móc phải nằm trên $n$ sợi dây. Lắc vật tới khi mọi móc chạm dây: đó là pose. Nếu có dây buộc nhầm móc, tốt hơn là tìm ra và cắt nó, đừng kéo cả vật theo.

```mermaid
flowchart LR
    M["Cặp điểm<br/>3D - 2D"] --> U["Khử méo"] --> S["Lấy ngẫu nhiên<br/>6 cặp"]
    S --> E["EPnP"] --> C["Đếm inlier<br/>sai số < ngưỡng"]
    C -->|"chưa đủ số lần thử"| S
    C --> R["EPnP + Gauss-Newton<br/>trên mọi inlier"] --> T["T_co và<br/>hiệp phương sai"]
```

### 06.2.3. Giải phẫu

**Bước 1: bốn điểm đại diện.** Thay vì tìm tọa độ camera của cả $n$ điểm, EPnP viết mỗi điểm theo 4 **điểm điều khiển** $\mathbf c_1,\dots,\mathbf c_4$ (trọng tâm và ba trục chính của đám mây):

$$
\mathbf X_i=\sum_{j=1}^4\alpha_{ij}\mathbf c_j,\qquad \sum_{j=1}^4\alpha_{ij}=1
$$

Vật cứng nên $\alpha_{ij}$ **giữ nguyên** khi đổi sang frame camera: $\mathbf X_i^c=\sum_j\alpha_{ij}\mathbf c_j^c$. Ẩn số chỉ còn 12 số của $\mathbf c_j^c$, dù $n$ lớn đến đâu.

**Bước 2: phương trình tuyến tính.** $\mathbf c_j^c=(a_j,b_j,d_j)$. Từ $x_i=X_i^c/Z_i^c$, nhân chéo để bỏ mẫu số:

$$
\sum_j\alpha_{ij}(a_j-x_id_j)=0,\qquad \sum_j\alpha_{ij}(b_j-y_id_j)=0
$$

Xếp $n$ điểm thành $\mathbf M\mathbf m=\mathbf 0$, $\mathbf M$ cỡ $2n\times12$. Lập $\mathbf M^\top\mathbf M$ tốn $O(n)$, phần còn lại không phụ thuộc $n$.

**Bước 3: không gian null.** $\mathbf m=\mathbf 0$ cũng là nghiệm, và phóng to cả vật cùng khoảng cách cho cùng ảnh, nên nghiệm chỉ xác định tới tỉ lệ:

$$
\mathbf m=\sum_{k=1}^N\beta_k\mathbf v_k
$$

$\mathbf v_k$ là các vector riêng ứng với trị riêng nhỏ nhất của $\mathbf M^\top\mathbf M$. Bình thường $N=1$. Khi tiêu cự rất dài so với độ sâu của vật, phối cảnh gần như mất và $N$ có thể tới 4. Vì không biết trước, thử $N=1,2,3$ rồi giữ kết quả có sai số chiếu nhỏ nhất.

**Bước 4: tìm $\beta$ bằng khoảng cách.** Vật cứng nên 6 khoảng cách giữa 4 điểm điều khiển phải giữ nguyên:

$$
\Big\lVert\sum_k\beta_k(\mathbf v_k^{[a]}-\mathbf v_k^{[b]})\Big\rVert^2=\lVert\mathbf c_a-\mathbf c_b\rVert^2
$$

$\mathbf v^{[a]}$ là 3 số của $\mathbf v$ thuộc điểm điều khiển $a$. Vế trái bậc hai theo $\beta$, nên đặt ẩn mới là các tích $\beta_i\beta_j$ để giải tuyến tính lần đầu, rồi Gauss–Newton trên cả 4 giá trị $\beta$. Có $\beta$ thì có $\mathbf X_i^c$, và pose là phép [khớp hai tập điểm bằng SVD](03_estimation_localization.md#scan-matching).

**Bước 5: tinh chỉnh.** Bước 2 nhân chéo nên tối ưu một đại lượng **không phải** điểm ảnh. Vài vòng Gauss–Newton trên sai số chiếu lại sửa điều đó. Jacobian của một điểm $\mathbf P=(X,Y,Z)$ trong frame $c$, với nhiễu $(\delta\boldsymbol\theta,\delta\mathbf t)$ đặt tại tâm vật ($\mathbf q=\mathbf P-\mathbf t$):

$$
\delta\begin{bmatrix}x\\y\end{bmatrix}=\begin{bmatrix}1/Z&0&-X/Z^2\\0&1/Z&-Y/Z^2\end{bmatrix}\big(\delta\mathbf t-[\mathbf q]_\times\,\delta\boldsymbol\theta\big)
$$

**Bước 6: RANSAC.** Tỉ lệ cặp đúng là $w$. Một mẫu $s$ cặp sạch hoàn toàn với xác suất $w^s$; cả $k$ mẫu đều bẩn với xác suất $(1-w^s)^k$. Muốn xác suất thành công $p$:

$$
\boxed{k=\frac{\ln(1-p)}{\ln(1-w^s)}}
$$

$k$ tăng theo hàm mũ của $s$, nên mẫu càng nhỏ càng tốt. EPnP không đồng phẳng cần $s=6$. Bước 7 cho cách chỉ dùng $s=3$. $w$ không biết trước thì cập nhật từ mẫu tốt nhất hiện có.

**Bước 7: P3P, pose từ đúng ba điểm.** Mỗi điểm ảnh cho một tia đơn vị $\mathbf j_i\propto(x_i,y_i,1)$. Ẩn là ba khoảng cách $s_1,s_2,s_3$ (m) từ tâm camera tới ba điểm. Biết trước ba cạnh của tam giác vật: $a=\lVert\mathbf X_2-\mathbf X_3\rVert$, $b=\lVert\mathbf X_1-\mathbf X_3\rVert$, $c=\lVert\mathbf X_1-\mathbf X_2\rVert$, và ba góc giữa các tia: $\cos\alpha=\mathbf j_2\cdot\mathbf j_3$, $\cos\beta=\mathbf j_1\cdot\mathbf j_3$, $\cos\gamma=\mathbf j_1\cdot\mathbf j_2$. Định lý cosin cho ba tam giác có đỉnh ở camera:

$$
\begin{aligned}
s_2^2+s_3^2-2s_2s_3\cos\alpha&=a^2\\
s_1^2+s_3^2-2s_1s_3\cos\beta&=b^2\\
s_1^2+s_2^2-2s_1s_2\cos\gamma&=c^2
\end{aligned}
$$

Đặt $u=s_2/s_1$, $v=s_3/s_1$, rồi chia phương trình thứ nhất và thứ ba cho phương trình thứ hai để bỏ $s_1$. Viết gọn $q(v)=1+v^2-2v\cos\beta$:

$$
u^2+v^2-2uv\cos\alpha=\frac{a^2}{b^2}\,q(v),\qquad 1+u^2-2u\cos\gamma=\frac{c^2}{b^2}\,q(v)
$$

Trừ hai phương trình, $u^2$ biến mất và $u$ còn **bậc một**:

$$
u=\frac{N(v)}{D(v)},\qquad N=\frac{a^2-c^2}{b^2}\,q(v)-v^2+1,\qquad D=2(\cos\gamma-v\cos\alpha)
$$

Thay vào phương trình thứ hai rồi nhân với $D^2$:

$$
\boxed{\ D^2+N^2-2\cos\gamma\,ND-\frac{c^2}{b^2}\,q\,D^2=0\ }
$$

$q$ và $N$ bậc 2, $D$ bậc 1, nên đây là đa thức **bậc 4** theo $v$: nhiều nhất 4 nghiệm. Mỗi nghiệm thực dương cho $s_1=b/\sqrt{q(v)}$, $s_2=us_1$, $s_3=vs_1$, tức tọa độ ba điểm trong frame camera, và pose là phép khớp hai tập ba điểm. Ba điểm không phân biệt được các nghiệm này. RANSAC phân biệt hộ: nghiệm nào được nhiều điểm khác ủng hộ thì giữ.

**Bước 8: vật phẳng có hai nghiệm.** Lật pháp tuyến của marker qua tia nhìn thì bốn góc gần như không đổi chỗ trên ảnh. Tính xem "gần như" là bao nhiêu. Marker vuông cạnh $a$, cách $Z$, nghiêng $\varphi$ quanh trục $y$, bốn góc có dấu $(\epsilon_x,\epsilon_y)=(\pm1,\pm1)$. Độ sâu của góc là $Z+\epsilon_x\frac a2\sin\varphi$. Khai triển $1/(Z+\cdot)$ tới bậc một:

$$
x\approx\epsilon_x\frac{a\cos\varphi}{2Z}-\frac{a^2\sin\varphi\cos\varphi}{4Z^2},\qquad
y\approx\epsilon_y\frac a{2Z}-\epsilon_x\epsilon_y\frac{a^2\sin\varphi}{4Z^2}
$$

Lật là đổi $\varphi\to-\varphi$. Phần đổi dấu của $x$ **giống nhau ở cả bốn góc**: chỉ là tịnh tiến ảnh, một pose dịch đi chút ít che được. Phần đổi dấu của $y$ có dấu $\epsilon_x\epsilon_y$, tức một cạnh dài ra còn cạnh kia ngắn lại (hình thang), không gì che được. Đó là bằng chứng duy nhất, đo bằng px:

$$
\boxed{\ \Delta=\frac{f\,a^2\sin\varphi}{2Z^2}\ }
$$

Bốn góc cộng lại dài $2\Delta$. Nghiệm sai khớp hơn khi nhiễu, chiếu lên hướng này, vượt quá nửa quãng đường, tức $\Delta$. Nhiễu góc có độ lệch chuẩn $\sigma$ px mỗi trục nên xác suất chọn nhầm $P_{flip}$ là

$$
P_{flip}\approx Q\Big(\frac\Delta\sigma\Big),\qquad Q(z)=P(\mathcal N(0,1)>z)
$$

Muốn nhầm dưới 0.13 % thì cần $\Delta\ge3\sigma$, tức $a\ge Z\sqrt{6\sigma/(f\sin\varphi)}$. Kích thước marker cần tăng **tỉ lệ** với khoảng cách. Dưới ngưỡng, trục của marker nhấp nháy lật qua lật lại trên màn hình.

**Bước 9: sai số của pose nằm ở đâu.** Có $n$ điểm, nhiễu $\sigma$ px, $\rho$ (m) là khoảng cách rms từ các điểm tới tâm vật, đo **ngang** tia nhìn. Dịch ngang $\delta t_x$ làm mọi điểm ảnh trôi như nhau $\delta t_x/Z$: trung bình của $n$ phép đo. Dịch dọc $\delta Z$ làm mỗi điểm trôi $-x_i\,\delta Z/Z$, chỉ thấy được nhờ các điểm xa tâm:

$$
\boxed{\ \sigma_\perp=\frac{Z\,\sigma}{f\sqrt n},\qquad \sigma_Z=\frac{Z^2\,\sigma}{f\,\rho\,\sqrt n}=\frac Z\rho\,\sigma_\perp\ }
$$

Độ sâu kém hơn hướng ngang $Z/\rho$ lần, và tăng theo **bình phương** khoảng cách. Đây là hiệp phương sai nên đưa cho bộ lọc ở [mục 06.5](#pose6d), thay vì một $\sigma$ chung.

### 06.2.4. Mã giả và code

```text
EPnP(X, xy):   c = trọng tâm + trục chính ;  alpha = tọa độ barycentric ;  M (2n x 12)
               v = 4 vector riêng nhỏ nhất của M'M
               với N = 1, 2, 3:  beta từ 6 khoảng cách ; Gauss-Newton ; R, t bằng SVD ; ghi sai số chiếu
               trả về pose có sai số nhỏ nhất
P3P(3 cặp):    cosin giữa ba tia, ba cạnh -> đa thức bậc 4 theo v = s3/s1 -> tối đa 4 pose
RANSAC:        k_cần = vô cùng
               lặp tới k_cần:  các pose = P3P(3 cặp ngẫu nhiên), hoặc EPnP(6 cặp)
                               với mỗi pose: inlier = sai số < ngưỡng và Z > 0
                               nếu nhiều inlier hơn: giữ lại, tính lại k_cần
               trả về tinh_chỉnh(EPnP(inlier))
```

=== "EPnP + tinh chỉnh"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:epnp"
    ```

=== "P3P"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:p3p"
    ```

=== "RANSAC"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:ransac"
    ```

=== "Dự đoán sai số"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:pnpnoise"
    ```

**Độ phức tạp.** EPnP $O(n)$. RANSAC $O(kn)$. Trên cùng 100 bộ dữ liệu có nhiễu, bản trong sách và `cv2.SOLVEPNP_EPNP` có sai số trung vị tương đương (20 điểm: 0.152° và 0.38 mm so với 0.158° và 0.42 mm).

| Tham số | Gợi ý | Khi sai |
|---|---|---|
| Ngưỡng inlier | 3 đến 5 lần độ lệch chuẩn của điểm ảnh | Nhỏ: loại cả điểm đúng. Lớn: nhận điểm sai |
| $p$ | 0.99 | Thấp: thỉnh thoảng trượt hẳn |
| Số inlier tối thiểu | $\ge2s$ | Đúng 6 inlier trong 50 điểm là trùng hợp, không phải pose |
| Số lần thử tối đa | 1000 đến 2000 | Chặn thời gian xấu nhất |

**Điều kiện thất bại**: điểm đồng phẳng đưa vào bản 4 điểm điều khiển (cần bản 3 điểm hoặc homography); dưới 40 % cặp đúng với mẫu 6 điểm, dưới 20 % với P3P; ba điểm thẳng hàng trong mẫu P3P; điểm dồn vào một góc nhỏ của vật.

### 06.2.5. Ví dụ số

Vật 10 cm ở 0.35 m, nhiễu 0.5 px, trung vị 60 lần:

| Số điểm | EPnP | Sau Gauss–Newton |
|---|---|---|
| 6 | 0.32°, 0.77 mm | 0.30°, 0.58 mm |
| 10 | 0.22°, 0.71 mm | 0.21°, 0.51 mm |
| 30 | 0.12°, 0.27 mm | 0.11°, 0.19 mm |
| 100 | 0.07°, 0.13 mm | 0.06°, 0.16 mm |

50 điểm, một phần là cặp sai, $p=0.99$, $s=6$:

| Cặp sai | Dùng mọi điểm | RANSAC | Số lần thử | Công thức |
|---|---|---|---|---|
| 0 % | 0.10°, 0.2 mm | 0.10°, 0.20 mm | 1 | 1 |
| 20 % | 19°, 67 mm | 0.11°, 0.26 mm | 14 | 15 |
| 40 % | 28°, 97 mm | 0.11°, 0.26 mm | 72 | 96 |
| 60 % | 60°, 322 mm | 0.10°, 0.25 mm | 735 | 1122 |

Tính tay dòng 40 %: $w^s=0.6^6=0.04666$, $k=\ln0.01/\ln0.95334=4.605/0.04778=96$. Ở 60 %, 1 trong 20 lần chạy không ra pose vì chạm trần 2000 lần thử: lần đó tỉ lệ cặp sai thật cao hơn 60 %.

**Đổi mẫu 6 điểm thành P3P**, cùng loại dữ liệu, số cặp sai đúng bằng tỉ lệ ghi trong bảng, thời gian của bản Python:

| Cặp sai | P3P: số lần thử (công thức) | Thời gian | EPnP 6 điểm: số lần thử (công thức) | Thời gian |
|---|---|---|---|---|
| 20 % | 7 (6) | 15 ms | 16 (15) | 34 ms |
| 40 % | 19 (19) | 33 ms | 97 (96) | 161 ms |
| 60 % | 70 (70) | 68 ms | 1123 (1122) | 1880 ms |
| 80 % | 574 (573) | 558 ms, đủ 20/20 lần đúng | cần 71 953 | 19/20 lần trượt ở trần 2000 |

Sai số cuối cùng như nhau (0.15 đến 0.41 mm), vì cả hai đều kết thúc bằng EPnP và Gauss–Newton trên mọi inlier. Trên 2000 bộ ba điểm ngẫu nhiên, P3P trả hai pose ở 97.7 % số bộ và bốn pose ở 2.2 %; pose đúng luôn có mặt.

**Độ sâu kém hơn bao nhiêu.** 30 điểm trong khối 10 cm ở 0.35 m, 0.5 px, 400 lần. Đo được $\sigma$ theo ba trục: 0.047, 0.043 và **0.336** mm. Công thức bước 9 với $\rho=0.041$ m: $\sigma_\perp=0.35\cdot0.5/(764\sqrt{30})=0.042$ mm, $\sigma_Z=0.042\cdot0.35/0.041=0.36$ mm.

**Marker phẳng**, 4 góc, nhiễu 0.3 px, thử cả hai nghiệm rồi lấy cái khớp tốt hơn:

| Marker | Nghiêng | $\Delta$ | Chọn nhầm, dự đoán | Chọn nhầm, đo được | Sai số nghiệm nhì / nghiệm nhất |
|---|---|---|---|---|---|
| 40 mm ở 0.5 m | 10° | 0.42 px | 7.9 % | **10.5 %** số ảnh | 1.5 |
| 40 mm ở 0.5 m | 20° | 0.84 px | 0.3 % | 0 % | 4.5 |
| 40 mm ở 0.5 m | 40° | 1.57 px | 0 % | 0 % | 8.5 |
| 40 mm ở 0.8 m | 20° | 0.33 px | 13.8 % | **15.0 %** số ảnh | 2.3 |
| 80 mm ở 0.3 m | 10° | 4.72 px | 0 % | 0 % | 1.0 (hai điểm xuất phát về cùng một nghiệm) |
| 80 mm ở 0.3 m | 40° | 17.5 px | 0 % | 0 % | 88 |

Tính tay dòng đầu: $\Delta=764\cdot0.04^2\cdot\sin10°/(2\cdot0.5^2)=0.424$ px, $\Delta/\sigma=1.41$, $Q(1.41)=7.9$ %. Để nhầm dưới 0.13 % ở 0.5 m và 10° cần cạnh $0.5\sqrt{6\cdot0.3/(764\cdot0.1736)}=58$ mm.

### 06.2.6. Bẫy hay gặp

- **Quên khử méo.** Đưa điểm ảnh thô vào công thức pinhole thì ở rìa ảnh sai cả chục px, RANSAC loại hết điểm rìa và pose vẫn "ra" nhưng lệch.
- **Tin marker nhỏ nhìn thẳng.** Chọn góc nghiêng trên 20°, dùng bảng nhiều marker (ChArUco), hoặc lọc theo thời gian ([mục 06.5](#pose6d)).
- **Sai cỡ marker.** In ở tỉ lệ 96 % thì khoảng cách sai đúng 4 %. Đo lại bằng thước cặp.
- **Bỏ hiệp phương sai.** Camera đơn đo dọc trục quang kém hơn hẳn hai trục kia. Đưa một $\sigma$ chung cho cả ba trục vào bộ lọc là nói dối bộ lọc.

### 06.2.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Đổi EPnP 6 cặp bằng P3P 4 cặp, 60 % cặp sai. Số lần thử còn bao nhiêu?</summary>

$w^s=0.4^4=0.0256$, $k=4.605/0.02593=178$ thay vì 1122. Cặp thứ tư ở đây chỉ để chọn nghiệm. Code trong sách để mọi điểm còn lại chọn hộ nên chỉ cần 3 cặp: 70 lần.

</details>

<details markdown="1">
<summary markdown="span">2. Vì sao trọng số $\alpha_{ij}$ không đổi khi chuyển frame?</summary>

$\mathbf X^c=\mathbf R\mathbf X+\mathbf t=\mathbf R\sum\alpha_j\mathbf c_j+\mathbf t$. Vì $\sum\alpha_j=1$, viết $\mathbf t=\sum\alpha_j\mathbf t$ rồi gộp: $\sum\alpha_j(\mathbf R\mathbf c_j+\mathbf t)=\sum\alpha_j\mathbf c_j^c$. Không có điều kiện tổng bằng 1 thì $\mathbf t$ không gộp được.

</details>

<details markdown="1">
<summary markdown="span">3. Marker nhấp nháy giữa hai hướng, sai số chiếu của cả hai đều 0.2 px. Tăng số vòng lặp tối ưu có giúp không?</summary>

Không. Cả hai đều là cực tiểu cục bộ hợp lệ với mức nhiễu này. Cần thêm thông tin: marker to hơn, lại gần, nghiêng hơn, thêm marker không đồng phẳng, hoặc pose của khung trước.

</details>

## 06.3. Hiệu chuẩn tay và mắt (hand-eye): AX = XB {#hand-eye}

### 06.3.1. Tại sao cần

PnP cho vật trong frame **camera**. Cánh tay cần vật trong frame **đế**. Mắt xích còn thiếu là $\mathbf T_{gc}$: camera nằm ở đâu trên mặt bích. Repo C lấy con số này từ ảnh chụp: `ESTIMATED from photos - measure on the real arm` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:32`), với `cam_x` "~4.5-5 cm" (dòng 38). README của repo hướng dẫn đo tay, nâng cao thì dùng `easy_handeye2` (`_references/esp32-eye-in-hand-arm-ros2-humble/README.md:129`). Trong code của repo chưa có bước hiệu chuẩn nào.

Sai góc nguy hiểm hơn sai vị trí: lệch $\delta$ rad ở khoảng cách $Z$ đẩy vật đi $Z\delta$. Camera nghiêng thêm 3° mà không biết, ở 0.176 m là 9 mm, ở 0.4 m là 21 mm.

### 06.3.2. Hình dung

Hai hành khách ngồi trên cùng một xe, mỗi người tự ghi lại chuyển động của mình: "xe tiến 10 m rồi rẽ trái 90°". Hai bản ghi khác nhau chỉ vì hai người ngồi **khác chỗ và quay mặt khác hướng**. So hai bản ghi thì suy ra được người này ngồi ở đâu so với người kia, không cần thước.

```mermaid
flowchart TB
    subgraph ih["Eye-in-hand: camera trên tay, bàn cờ đứng yên"]
        direction LR
        B1["đế b"] -->|"T_bg (đo)"| G1["tay g"] -->|"X = T_gc ?"| C1["camera c"] -->|"T_ct (PnP)"| T1["bàn cờ t"]
        B1 -.->|"Y = T_bt, không đổi"| T1
    end
    subgraph th["Eye-to-hand: camera đứng yên, bàn cờ trên tay"]
        direction LR
        G2["tay g"] -->|"T_gb = nghịch đảo của T_bg"| B2["đế b"] -->|"X = T_bc ?"| C2["camera c"] -->|"T_ct (PnP)"| T2["bàn cờ t"]
        G2 -.->|"T_gt, không đổi"| T2
    end
    ih ~~~ th
```

### 06.3.3. Giải phẫu

**Bước 1: chuỗi khép kín.** Bàn cờ đứng yên nên ở mọi trạm $i$:

$$
\mathbf T_{bg,i}\,\mathbf X\,\mathbf T_{ct,i}=\mathbf T_{bt}=\text{const}
$$

**Bước 2: khử hằng số.** Viết cho trạm $i$ và $j$ rồi cho bằng nhau. Nhân trái với $\mathbf T_{bg,j}^{-1}$, nhân phải với $\mathbf T_{ct,i}^{-1}$:

$$
\boxed{\ \underbrace{\mathbf T_{bg,j}^{-1}\mathbf T_{bg,i}}_{\mathbf A}\ \mathbf X=\mathbf X\ \underbrace{\mathbf T_{ct,j}\mathbf T_{ct,i}^{-1}}_{\mathbf B}\ }
$$

$\mathbf A$ là chuyển động của tay giữa hai trạm, đo bằng khớp. $\mathbf B$ là cùng chuyển động đó nhưng camera nhìn thấy. $n$ trạm cho $n(n-1)/2$ cặp.

**Bước 3: eye-to-hand.** Bàn cờ gắn vào tay, camera cố định. Đại lượng không đổi là $\mathbf T_{gt}=\mathbf T_{bg,i}^{-1}\,\mathbf T_{bc}\,\mathbf T_{ct,i}$. Phương trình **y hệt** bước 1, chỉ thay $\mathbf T_{bg}$ bằng nghịch đảo của nó, và $\mathbf X=\mathbf T_{bc}$. Cùng một hàm giải được cả hai cách lắp.

**Bước 4: tách quay và tịnh tiến.** Nhân khối hai vế:

$$
\mathbf R_A\mathbf R_X=\mathbf R_X\mathbf R_B,\qquad
(\mathbf R_A-\mathbf I)\,\mathbf t_X=\mathbf R_X\mathbf t_B-\mathbf t_A
$$

Phương trình đầu chỉ chứa $\mathbf R_X$. Có $\mathbf R_X$ rồi thì phương trình sau tuyến tính theo $\mathbf t_X$. Vì vậy mọi phương pháp cổ điển đều đi hai bước.

**Bước 5: hai trục quay chỉ khác nhau một phép quay.** Từ $\mathbf R_A=\mathbf R_X\mathbf R_B\mathbf R_X^\top$ và $\mathbf R\,e^{[\boldsymbol\beta]_\times}\mathbf R^\top=e^{[\mathbf R\boldsymbol\beta]_\times}$:

$$
\boxed{\ \boldsymbol\alpha=\mathbf R_X\,\boldsymbol\beta\ },\qquad \boldsymbol\alpha=\log\mathbf R_A,\quad\boldsymbol\beta=\log\mathbf R_B
$$

*Hai con số không cần biết $\mathbf X$.* Mọi chuyển động cứng là một **đường vít**: quay góc $\theta$ quanh một trục và trượt một đoạn $d$ dọc trục đó. $\mathbf A$ và $\mathbf B$ là cùng một đường vít nhìn từ hai frame gắn cứng với nhau, nên $\theta$ và $d$ phải bằng nhau. Chứng minh cho $d$: gọi $\mathbf a,\mathbf b$ là hai trục đơn vị, $\mathbf a=\mathbf R_X\mathbf b$. Nhân $\mathbf a^\top$ vào phương trình tịnh tiến. Vế trái $\mathbf a^\top(\mathbf R_A-\mathbf I)\mathbf t_X=0$ vì $\mathbf R_A^\top\mathbf a=\mathbf a$. Còn lại $\mathbf a^\top\mathbf R_X\mathbf t_B=\mathbf a^\top\mathbf t_A$, mà $\mathbf a^\top\mathbf R_X=\mathbf b^\top$. ∎

$$
\boxed{\ \lVert\boldsymbol\alpha\rVert=\lVert\boldsymbol\beta\rVert,\qquad \mathbf a^\top\mathbf t_A=\mathbf b^\top\mathbf t_B\ }
$$

Kiểm tra được trên từng cặp trước khi giải gì cả. Trạm nào lệch với hầu hết các trạm khác là trạm hỏng: ghép nhầm ảnh, PnP lật mặt, tay còn rung lúc chụp. `drop_bad_stations` làm việc này.

**Bước 6: Tsai–Lenz.** Tìm trục và góc của $\mathbf R_X$ qua vector $\mathbf p=\tan(\theta/2)\,\mathbf n$. Công thức Cayley viết phép quay theo $\mathbf p$:

$$
\mathbf R_X=(\mathbf I-[\mathbf p]_\times)^{-1}(\mathbf I+[\mathbf p]_\times)
$$

Gọi $\mathbf P_A,\mathbf P_B$ là hai vector cùng hướng, cùng tỉ lệ với $\boldsymbol\alpha,\boldsymbol\beta$, nên $\mathbf P_A=\mathbf R_X\mathbf P_B$. Tsai và Lenz chọn độ dài $2\sin(\lVert\boldsymbol\alpha\rVert/2)$ để không có số vô cùng tại 180°. Nhân $(\mathbf I-[\mathbf p]_\times)$ vào hai vế:

$$
\mathbf P_A-\mathbf p\times\mathbf P_A=\mathbf P_B+\mathbf p\times\mathbf P_B
\ \Longrightarrow\
\boxed{\ [\mathbf P_A+\mathbf P_B]_\times\,\mathbf p=\mathbf P_B-\mathbf P_A\ }
$$

*Vì sao công thức Cayley đúng.* Vector dọc $\mathbf n$ bị $[\mathbf p]_\times$ biến thành 0 nên giữ nguyên, đúng như phép quay quanh $\mathbf n$. Trong mặt phẳng vuông góc với $\mathbf n$, $[\mathbf n]_\times$ là phép xoay 90°, tức phép nhân với $i$ nếu coi mặt phẳng đó là mặt phẳng phức. Đặt $\tau=\tan(\theta/2)$:

$$
\frac{1+i\tau}{1-i\tau}=\frac{\cos\frac\theta2+i\sin\frac\theta2}{\cos\frac\theta2-i\sin\frac\theta2}=e^{i\theta}
$$

đúng là xoay góc $\theta$. ∎ Phương trình trong khung luôn có nghiệm khi không có nhiễu: $\lVert\mathbf P_A\rVert=\lVert\mathbf P_B\rVert$ nên $(\mathbf P_A+\mathbf P_B)\cdot(\mathbf P_B-\mathbf P_A)=0$, vế phải nằm đúng trong tập giá trị của $[\mathbf P_A+\mathbf P_B]_\times$.

Phương trình này **tuyến tính** theo $\mathbf p$. Ma trận phản đối xứng chỉ có hạng 2 nên một cặp là chưa đủ; xếp từ hai cặp trở lên rồi giải bình phương tối thiểu. Đổi về ma trận quay với $\mathbf P=2\mathbf p/\sqrt{1+\lVert\mathbf p\rVert^2}$:

$$
\mathbf R_X=\Big(1-\tfrac{\lVert\mathbf P\rVert^2}2\Big)\mathbf I+\tfrac12\Big(\mathbf P\mathbf P^\top+\sqrt{4-\lVert\mathbf P\rVert^2}\,[\mathbf P]_\times\Big)
$$

Điểm yếu: $\mathbf p\to\infty$ khi $\mathbf R_X$ quay gần 180°.

**Bước 7: Park–Martin.** Giải thẳng $\boldsymbol\alpha=\mathbf R_X\boldsymbol\beta$ trên $SO(3)$:

$$
\min_{\mathbf R\in SO(3)}\sum_i\lVert\boldsymbol\alpha_i-\mathbf R\boldsymbol\beta_i\rVert^2
=\text{const}-2\max_{\mathbf R}\operatorname{tr}(\mathbf R^\top\mathbf M),\qquad
\mathbf M=\sum_i\boldsymbol\alpha_i\boldsymbol\beta_i^\top
$$

Phân tích $\mathbf M=\mathbf U\boldsymbol\Sigma\mathbf V^\top$, đáp số là ma trận quay gần $\mathbf M$ nhất:

$$
\boxed{\ \mathbf R_X=\mathbf U\operatorname{diag}(1,1,\det\mathbf U\mathbf V^\top)\,\mathbf V^\top\ }
$$

*Chứng minh.* Đặt $\mathbf W=\mathbf V^\top\mathbf R^\top\mathbf U$, một ma trận trực giao. Khi đó $\operatorname{tr}(\mathbf R^\top\mathbf M)=\operatorname{tr}(\mathbf R^\top\mathbf U\boldsymbol\Sigma\mathbf V^\top)=\sum_i\sigma_iW_{ii}$ với $\sigma_1\ge\sigma_2\ge\sigma_3\ge0$. Mọi phần tử của ma trận trực giao đều không quá 1. $\det\mathbf W=\det\mathbf U\mathbf V^\top$ cố định, nên có hai trường hợp:

- $\det=+1$: tổng nhỏ hơn hoặc bằng $\sigma_1+\sigma_2+\sigma_3$, đạt được khi $\mathbf W=\mathbf I$, tức $\mathbf R=\mathbf U\mathbf V^\top$.
- $\det=-1$: $-\mathbf W$ là phép quay, vết của phép quay là $1+2\cos\psi\ge-1$, nên $\operatorname{tr}\mathbf W\le1$. Tách tổng ra:

    $$
    \sum_i\sigma_iW_{ii}=\sigma_3\operatorname{tr}\mathbf W+(\sigma_1-\sigma_3)W_{11}+(\sigma_2-\sigma_3)W_{22}\le\sigma_1+\sigma_2-\sigma_3
    $$

    đạt được khi $\mathbf W=\operatorname{diag}(1,1,-1)$: hy sinh đúng hướng ít thông tin nhất. ∎

Đây cũng là chứng minh còn thiếu của bước khớp hai tập điểm 3D ở [mục 03.8](03_estimation_localization.md#scan-matching): cùng một $\mathbf M$, chỉ thay $\boldsymbol\alpha_i,\boldsymbol\beta_i$ bằng tọa độ điểm đã trừ trọng tâm.

Bài báo gốc viết dạng $(\mathbf M^\top\mathbf M)^{-1/2}\mathbf M^\top$ (với $\mathbf M$ của họ là chuyển vị của $\mathbf M$ ở đây). Dạng SVD tương đương và vẫn chạy khi $\mathbf M$ có hạng 2, tức khi chỉ có đúng hai cặp. Không có tham số hóa nào bị vô cùng, nên không có góc $\mathbf R_X$ nào là xấu.

**Bước 8: điều kiện đủ hạng.** Tính từng phương trình một:

- **Quay.** Một cặp $(\boldsymbol\alpha,\boldsymbol\beta)$ khóa 2 trong 3 bậc của $\mathbf R_X$: còn quay tự do quanh $\boldsymbol\alpha$. Cặp thứ hai có trục **không song song** khóa nốt bậc còn lại.
- **Tịnh tiến.** $(\mathbf R_A-\mathbf I)\mathbf v=\mathbf 0$ khi và chỉ khi $\mathbf v$ nằm dọc trục quay $\mathbf a$. Vậy một cặp cho hạng 2, và phần của $\mathbf t_X$ dọc $\mathbf a$ không xuất hiện trong phương trình. Hai trục không song song: giao của hai không gian null là $\{\mathbf 0\}$, đủ hạng 3.

$$
\boxed{\ \operatorname{rank}\begin{bmatrix}\mathbf R_{A,1}-\mathbf I\\\vdots\\\mathbf R_{A,n}-\mathbf I\end{bmatrix}=3\iff\exists\,i,j:\ \boldsymbol\alpha_i\times\boldsymbol\alpha_j\ne\mathbf 0\ }
$$

Nói bằng lời: cần ít nhất hai chuyển động **quay** có trục không song song.

Tối thiểu 3 trạm. Tịnh tiến thuần cho $\mathbf R_A=\mathbf I$: hữu ích cho phép quay nhưng vô dụng với $\mathbf t_X$.

**Bước 9: khi mọi trục song song, mất đúng một bậc.** Trượt camera một đoạn $s$ dọc trục chung $\mathbf a$: $\mathbf X'=\operatorname{Trans}(s\mathbf a)\,\mathbf X$. Vì $\mathbf R_A\mathbf a=\mathbf a$ nên $\mathbf A\operatorname{Trans}(s\mathbf a)=\operatorname{Trans}(s\mathbf a)\mathbf A$, do đó

$$
\mathbf A\mathbf X'=\operatorname{Trans}(s\mathbf a)\,\mathbf A\mathbf X=\operatorname{Trans}(s\mathbf a)\,\mathbf X\mathbf B=\mathbf X'\mathbf B\qquad\forall s
$$

$\mathbf X'$ thỏa **mọi** phương trình: không thuật toán nào tìm được $s$. Đây là lý do robot chạy trên sàn phẳng không thể tự hiệu chuẩn độ cao của cảm biến. Còn quay thêm quanh $\mathbf a$ thì vẫn thỏa phương trình quay nhưng phá phương trình tịnh tiến: phương pháp hai bước mất cả bậc này, phương pháp giải chung thì không.

**Bước 10: đo mức kích thích.** Hai số, càng gần 0 càng suy biến, $n$ là số cặp:

$$
\sigma_2\Big(\tfrac1{\sqrt n}\,[\boldsymbol\alpha_1\cdots\boldsymbol\alpha_n]\Big),\qquad
\sigma_{min}\Big(\tfrac1{\sqrt n}\,[\mathbf R_{A,1}-\mathbf I;\ \dots;\ \mathbf R_{A,n}-\mathbf I]\Big)
$$

$\sigma_2$ là giá trị kỳ dị **thứ hai** (hai trục đủ khóa phép quay nên không cần thứ ba).

**Bước 11: chuyển động nào tốt nhất.** Xét đúng hai chuyển động, cùng góc quay $\theta$, hai trục đơn vị $\mathbf a_1,\mathbf a_2$ lệch nhau góc $\varphi$. Từ $\mathbf R+\mathbf R^\top=2\cos\theta\,\mathbf I+2(1-\cos\theta)\,\mathbf a\mathbf a^\top$:

$$
(\mathbf R_A-\mathbf I)^\top(\mathbf R_A-\mathbf I)=2\mathbf I-\mathbf R_A-\mathbf R_A^\top=4\sin^2\tfrac\theta2\,(\mathbf I-\mathbf a\mathbf a^\top)
$$

Cộng hai chuyển động, ma trận thông tin của $\mathbf t_X$ là $4\sin^2\frac\theta2\,(2\mathbf I-\mathbf a_1\mathbf a_1^\top-\mathbf a_2\mathbf a_2^\top)$. Ma trận trong ngoặc có ba trị riêng $2$, $1-\cos\varphi$, $1+\cos\varphi$. Vết của nghịch đảo là $\frac12+\frac1{1-\cos\varphi}+\frac1{1+\cos\varphi}=\frac12+\frac2{\sin^2\varphi}$. Vậy nhiễu $\sigma$ mỗi trục trên phép đo chuyển động trở thành sai số rms của $\mathbf X$ bằng $g\,\sigma$ với

$$
\boxed{\ g(\theta,\varphi)=\frac{1}{2\sin(\theta/2)}\sqrt{\frac2{\sin^2\varphi}+\frac12}\ }
$$

Phép quay $\mathbf R_X$ cho **cùng** hệ số: nhiễu quay $\sigma$ trên $\mathbf R_B$ làm $\boldsymbol\beta$ lệch ngang $\sigma\frac{\theta/2}{\sin(\theta/2)}$, chia cho độ dài $\theta$ còn đúng $\sigma/(2\sin\frac\theta2)$. Ba kết luận:

- **Quay thật nhiều**: $1/(2\sin\frac\theta2)$ giảm tới tận 180°. Từ 10° lên 60° lợi 5.7 lần.
- **Hai trục vuông góc**: $\varphi=90°$ là tốt nhất. Lệch 30° thì tệ gấp 1.8 lần, lệch 10° thì 5.2 lần.
- **Dịch thật ít**: sai số quay $\delta$ của $\mathbf R_X$ nhân với cánh tay đòn $\lVert\mathbf t_B\rVert$ rồi cộng vào phương trình tịnh tiến. Quay camera quanh bàn cờ mà vẫn ở gần nó.

**Bước 12: tinh chỉnh chung.** Hai bước đẩy sai số quay sang tịnh tiến, và các cặp dùng chung trạm nên nhiễu của chúng tương quan. Tối ưu trực tiếp trên từng **trạm**, với hai ẩn $\mathbf X$ và $\mathbf Y=\mathbf T_{bt}$:

$$
\min_{\mathbf X,\mathbf Y}\sum_i\Big\lVert\log\big(\mathbf T_{ct,i}^{-1}\,\mathbf X^{-1}\,\mathbf T_{bg,i}^{-1}\,\mathbf Y\big)\Big\rVert^2_{\boldsymbol\Sigma_i^{-1}}
$$

$\boldsymbol\Sigma_i$ là hiệp phương sai của PnP. Trong code, phần quay và phần tịnh tiến của sai lệch được chia cho $\sigma$ riêng. Được thêm hai thứ: hiệp phương sai của $\mathbf X$, và $\chi^2$ trên bậc tự do, phải gần 1 nếu mô hình nhiễu đúng.

### 06.3.4. Mã giả và code

```text
di chuyển tay tới n >= 10 trạm, nghiêng camera quanh ít nhất hai trục, dừng hẳn rồi mới chụp
với mỗi trạm:  ghi T_bg (khớp), T_ct (PnP)              # eye-to-hand: dùng nghịch đảo của T_bg
với mỗi cặp (i, j):  A = inv(T_bg_j) T_bg_i ;  B = T_ct_j inv(T_ct_i)
bỏ trạm có góc hoặc bước trượt của A và B lệch quá 4 sigma với đa số trạm khác
nếu mức kích thích < 0.2: dừng, báo thiếu chuyển động
R_X = SVD của tổng log(A) log(B)'                       # Park-Martin
t_X = bình phương tối thiểu (R_A - I) t = R_X t_B - t_A
tinh chỉnh X, Y trên mọi trạm ; báo sigma và chi2
kiểm tra bằng các trạm KHÔNG dùng để giải
```

=== "Ghép cặp"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:pairs"
    ```

=== "Tsai–Lenz"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:tsai"
    ```

=== "Park–Martin"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:park"
    ```

=== "Tinh chỉnh X, Y"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:refine"
    ```

=== "Mức kích thích"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:excite"
    ```

=== "Hệ số nhiễu, loại trạm hỏng"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:gain"
    ```

=== "Dữ liệu giả"

    ```python title="docs/scripts/handeye_axxb.py"
    --8<-- "docs/scripts/handeye_axxb.py:synth"
    ```

**Đối chiếu.** Park–Martin ở trên trùng với `cv2.CALIB_HAND_EYE_PARK` tới $10^{-13}$ mm. Bản Tsai lệch `CALIB_HAND_EYE_TSAI` 0.01 đến 0.06° và 0.08 đến 0.33 mm vì OpenCV cài biến thể khác, sai số so với giá trị đúng thì ngang nhau.

**Độ phức tạp.** $n$ trạm: $O(n^2)$ cặp, mỗi cặp $O(1)$. Tinh chỉnh: $O(n)$ mỗi vòng lặp. Mọi thứ chạy trong mili giây, chi phí thật là thời gian di chuyển tay.

| Tham số | Gợi ý | Ghi chú |
|---|---|---|
| Số trạm | 10 đến 20 | Dưới 5 thì sai số tịnh tiến gấp đôi trở lên |
| Góc nghiêng | 25° đến 45° về nhiều phía | Quan trọng hơn số trạm |
| Khoảng cách tới bàn cờ | Gần nhất mà vẫn thấy đủ góc | Sai số tịnh tiến của PnP tăng theo khoảng cách |
| Mức kích thích | $\ge0.3$ cho cả hai số | Tính trước khi giải |
| $\chi^2$ trên bậc tự do | 0.7 đến 1.5 | Lớn hẳn: động học cánh tay sai, không phải camera |

**Điều kiện thất bại**: mọi trục song song; góc quay dưới 5°; chụp khi tay còn rung; động học của tay sai (độ dài link, offset khớp, trễ servo).

### 06.3.5. Ví dụ số

**Tính tay với hai chuyển động.** Đáp số biết trước: $\mathbf R_X$ quay 90° quanh $z$, $\mathbf t_X=(0.05,0,0.03)$ m.

| | $\log\mathbf R_A$ | $\mathbf t_A$ (m) | $\log\mathbf R_B$ | $\mathbf t_B$ (m) |
|---|---|---|---|---|
| Cặp 1 | $(90°,0,0)$ | $(0,0,0.10)$ | $(0,-90°,0)$ | $(-0.03,0,0.07)$ |
| Cặp 2 | $(0,90°,0)$ | $(0.10,0,0)$ | $(90°,0,0)$ | $(0,-0.08,-0.08)$ |

*Tsai–Lenz.* Mọi góc 90° nên độ dài là $2\sin45°=\sqrt2$, chia bỏ thừa số chung này:

1. Cặp 1: $(1,-1,0)\times\mathbf p=(0,-1,0)-(1,0,0)$, tức $(-p_3,-p_3,p_1+p_2)=(-1,-1,0)$. Vậy $p_3=1$, $p_1=-p_2$.
2. Cặp 2: $(1,1,0)\times\mathbf p=(1,-1,0)$, tức $(p_3,-p_3,p_2-p_1)=(1,-1,0)$. Vậy $p_1=p_2$, kết hợp lại $p_1=p_2=0$.
3. $\mathbf p=(0,0,1)=\tan(\theta/2)\,\hat{\mathbf z}$, $\theta=90°$. Đúng.

*Park–Martin.* $\mathbf M/(\pi/2)^2=\hat{\mathbf x}(-\hat{\mathbf y})^\top+\hat{\mathbf y}\hat{\mathbf x}^\top$:

$$
\frac{\mathbf M}{(\pi/2)^2}=\begin{bmatrix}0&-1&0\\1&0&0\\0&0&0\end{bmatrix}\ \xrightarrow{\ \text{SVD}\ }\ \mathbf R_X=\begin{bmatrix}0&-1&0\\1&0&0\\0&0&1\end{bmatrix}
$$

Số 1 ở góc dưới phải do $\det$ quyết định. Đó là chỗ hạng 2 vẫn đủ.

*Tịnh tiến.* $\mathbf R_X$ đổi $(x,y,z)$ thành $(-y,x,z)$. Cặp 1: vế phải $(0,-0.03,0.07)-(0,0,0.10)=(0,-0.03,-0.03)$. Cặp 2: $(0.08,0,-0.08)-(0.10,0,0)=(-0.02,0,-0.08)$:

$$
\begin{cases}-t_y-t_z=-0.03\\ \ \ \,t_y-t_z=-0.03\end{cases}\qquad\qquad
\begin{cases}-t_x+t_z=-0.02\\-t_x-t_z=-0.08\end{cases}
$$

Cặp 1 cho $t_y=0$, $t_z=0.03$ và **không nói gì về $t_x$**, đúng là trục quay của nó. Cặp 2 cho $t_x=0.05$.

**Dữ liệu giả có nhiễu**: mỗi pose của bàn cờ nhiễu 0.3° và 1 mm trên mỗi trục, trung vị 40 lần thử:

| Trạm | Nghiêng tối đa | Tsai–Lenz | Park–Martin | Tinh chỉnh | Kích thích |
|---|---|---|---|---|---|
| 3 | 29° | 1.08°, 7.5 mm | 1.00°, 7.2 mm | 0.86°, 6.0 mm | 0.30, 0.30 |
| 5 | 29° | 0.63°, 3.5 mm | 0.63°, 3.5 mm | 0.53°, 3.0 mm | 0.37, 0.41 |
| 10 | 29° | 0.40°, 2.5 mm | 0.35°, 2.5 mm | 0.34°, 1.8 mm | 0.40, 0.46 |
| 20 | 29° | 0.20°, 1.6 mm | 0.20°, 1.5 mm | 0.20°, 1.2 mm | 0.40, 0.50 |
| 10 | **6°** | 1.90°, 13.8 mm | 1.71°, 13.6 mm | 0.90°, 8.9 mm | 0.08, 0.09 |
| 10 | 14° | 0.76°, 5.2 mm | 0.68°, 5.0 mm | 0.57°, 3.6 mm | 0.20, 0.23 |
| 10 | 46° | 0.26°, 1.6 mm | 0.23°, 1.6 mm | 0.24°, 1.2 mm | 0.63, 0.71 |

- Tăng góc nghiêng từ 29° lên 46° có lợi ngang tăng gấp đôi số trạm.
- Tsai và Park gần như ngang nhau khi dữ liệu tốt. Khác biệt lớn nằm ở bước tinh chỉnh.
- Cho cánh tay thêm nhiễu 0.5° và 2 mm: sai số chỉ tăng lên 0.8°, 3.9 mm nhưng $\chi^2$ nhảy từ 0.9 lên **6.3**. Con số này tố cáo cánh tay.

**Kiểm tra hệ số $g$** của bước 11, hai chuyển động, 400 lần, chỉ gây nhiễu trên $\mathbf B$:

| Góc quay $\theta$ | Hai trục lệch $\varphi$ | Công thức | Đo: quay | Đo: tịnh tiến |
|---|---|---|---|---|
| 10° | 90° | 9.07 | 9.26 | 8.79 |
| 30° | 90° | 3.05 | 3.10 | 2.94 |
| 60° | 90° | 1.58 | 1.60 | 1.52 |
| 90° | 90° | 1.12 | 1.13 | 1.08 |
| 60° | 30° | 2.92 | 2.98 | 2.81 |
| 60° | 10° | 8.17 | 8.41 | 7.90 |

Tính tay dòng 3: $\sin30°=0.5$, $\sqrt{2+0.5}=1.58$, chia cho $2\cdot0.5$ được 1.58. $\mathbf B$ nhiễu 0.3° mỗi trục thì $\mathbf R_X$ sai 0.47° (rms) chỉ với hai chuyển động.

**Trạm hỏng.** 12 trạm, trong đó 2 trạm tay đã nhúc nhích 5° và 10 mm trước khi chụp, trung vị 40 lần. Giải thẳng: 1.61°, 4.8 mm. Loại trạm bằng phép thử đường vít rồi mới giải: **0.40°, 2.1 mm**, cả 40 lần đều tìm ra đúng hai trạm hỏng.

**Năm phương pháp của OpenCV** trên cùng 100 bộ dữ liệu, 12 trạm, nhiễu 0.3° và 1 mm:

| Phương pháp | Trung vị | 95 % số lần dưới | Thời gian |
|---|---|---|---|
| `TSAI` | 0.39°, 2.1 mm | 0.77°, 4.0 mm | 1.3 ms |
| `PARK` | 0.36°, 2.1 mm | 0.66°, 3.8 mm | 1.8 ms |
| `HORAUD` (quaternion) | 0.36°, 2.1 mm | 0.66°, 3.8 mm | 1.5 ms |
| `ANDREFF` (tuyến tính, giải chung) | 0.36°, **25 mm** | 0.66°, 41 mm | 4.2 ms |
| `DANIILIDIS` (dual quaternion, giải chung) | 0.39°, 2.3 mm | 0.76°, 4.3 mm | 1.7 ms |
| Park rồi tinh chỉnh theo trạm (bản Python trong sách) | **0.33°, 1.5 mm** | 0.62°, 2.9 mm | 33 ms |

Chọn phương pháp đóng nào gần như không quan trọng, trừ `ANDREFF` trong bản OpenCV này (5.1.0) sai tịnh tiến gấp mười lần. Bước tinh chỉnh thì đáng: tịnh tiến tốt hơn 30 %.

**Suy biến**, 10 trạm, cùng mức nhiễu:

| Chuyển động | Tsai–Lenz | Park–Martin | Tinh chỉnh | Kích thích |
|---|---|---|---|---|
| Chỉ xoay quanh một trục của camera | 13°, 56 mm | 78°, 304 mm | 0.69°, 17 mm | 0.000, 0.000 |
| Gần như chỉ tịnh tiến (quay 0.06°) | 92°, 13 m | 130°, 15 m | 1.08°, 673 mm | 0.001, 0.001 |

Dòng đầu, tinh chỉnh ra 0.69° vì phương trình tịnh tiến giữ được góc quanh trục chung. 17 mm còn lại nằm **dọc trục**, đúng bậc tự do của bước 9: với dữ liệu không nhiễu, trượt $\mathbf X$ đi 20 mm dọc trục vẫn thỏa mọi phương trình tới $10^{-13}$ mm.

**Repo C.** `joint2`, `joint3`, `joint5` cùng trục $y$ trong URDF (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:169,174,184`), và IBVS khóa `joint4` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:4`). Nếu chỉ gật vai, khuỷu, cổ tay để chụp bàn cờ thì mọi trục song song: rơi đúng vào dòng suy biến đầu tiên. Phải dùng thêm `joint4` (xoay cổ tay) và `joint1` `[Đề xuất mới - chưa có trong repo gốc]`. File cấu hình của repo cũng ghi vai thật bị võng 2°, thấp đi 8 mm (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:37`): chờ đợi $\chi^2$ lớn hơn 1.

### 06.3.6. Bẫy hay gặp

- **Quên nghịch đảo ở eye-to-hand.** Hàm không báo lỗi, chỉ trả số vô nghĩa: trong thử nghiệm là 177° và 759 mm.
- **Nhầm chiều $\mathbf T_{ct}$.** `solvePnP` trả $\mathbf T_{ct}$ (bàn cờ → camera). TF `lookup_transform("camera", "marker")` cũng là $\mathbf T_{ct}$. Đảo nhầm một trong hai thì cả hai bất biến của đường vít vẫn đúng (chuyển động đảo chỉ là cùng đường vít nhìn từ frame khác, đi ngược chiều), nên phép kiểm tra trước khi giải **không** bắt được lỗi này. $\chi^2$ thì có: cùng bộ dữ liệu, đảo nhầm cho $\chi^2$ trên bậc tự do khoảng 1700.
- **Frame mặt bích lạ.** $\mathbf X$ đo từ đúng link đã đưa vào $\mathbf T_{bg}$. Repo C gắn camera vào `link5` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:220-222`), không phải đầu kẹp.
- **Frame quang học.** Kết quả là pose của `camera_optical_frame`. Muốn điền vào URDF thì nhân thêm nghịch đảo của phép xoay `camera_optical_joint` (dòng 225-227).
- **Kiểm tra bằng chính dữ liệu đã giải.** Giữ lại vài trạm. Hoặc chạm đầu kẹp vào một góc bàn cờ và so với dự đoán.

### 06.3.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Ba trạm, hai chuyển động quay cùng quanh trục z của tay, góc 40° và −70°. Biết được những gì về X?</summary>

Trục song song (dấu và độ lớn không quan trọng) nên hạng thiếu. Phương trình chung cho $\mathbf R_X$ và hai thành phần của $\mathbf t_X$ vuông góc với $z$. Thành phần dọc $z$ không xác định: cần đo bằng thước hoặc thêm một chuyển động nghiêng.

</details>

<details markdown="1">
<summary markdown="span">2. χ² trên bậc tự do bằng 0.1. Hiệu chuẩn rất tốt?</summary>

Chưa chắc. Sai lệch nhỏ hơn nhiều so với $\sigma$ đã khai: hoặc khai $\sigma$ của PnP quá lớn, hoặc các trạm gần như trùng nhau. Sửa $\sigma$ rồi xem lại hiệp phương sai.

</details>

<details markdown="1">
<summary markdown="span">3. Vì sao nhiều cặp có góc quay nhỏ kéo kết quả xấu đi, và xử lý thế nào?</summary>

Trục của phép quay nhỏ rất nhiễu: hướng sai cỡ $\sigma/\theta$. Tsai–Lenz và Park–Martin đã tự giảm trọng số theo góc vì độ dài vector tỉ lệ với góc. Có thể lọc hẳn bằng `min_angle` trong `motion_pairs`, hoặc dùng bước tinh chỉnh theo trạm.

</details>

<details markdown="1">
<summary markdown="span">4. Kế hoạch A: hai chuyển động quay 20°, trục vuông góc. Kế hoạch B: quay 60°, hai trục chỉ lệch 30°. Chọn kế hoạch nào?</summary>

Hệ số $g$ của bước 11. A: $1.58/(2\sin10°)=4.55$. B: $\sqrt{2/0.25+0.5}/(2\sin30°)=2.92$. Chọn B: góc quay lớn bù được trục chưa vuông góc. Tốt nhất vẫn là quay 60° với trục vuông góc, $g=1.58$.

</details>

## 06.4. Điều khiển theo ảnh (visual servoing): IBVS và PBVS {#servoing}

### 06.4.1. Tại sao cần

"Nhìn một lần, tính pose, đi mù tới đó" cộng dồn mọi sai số: hiệu chuẩn, động học, vai võng. Visual servoing đóng vòng lặp: vừa đi vừa nhìn, sai bao nhiêu sửa bấy nhiêu. Câu hỏi là sai số nên đo **trên ảnh** (IBVS) hay **trong không gian** (PBVS). Repo C chọn IBVS với một điểm và độ sâu.

### 06.4.2. Hình dung

- **IBVS** là xỏ kim: nhìn đầu chỉ và lỗ kim, di tay sao cho hai thứ trùng nhau trong mắt. Không cần biết lỗ kim cách bao nhiêu mm.
- **PBVS** là đọc tọa độ rồi lái tới đó: đường đi đẹp trong không gian, nhưng tọa độ sai thì tới sai chỗ.

```mermaid
flowchart TB
    subgraph ib["IBVS"]
        direction LR
        I1["ảnh"] --> F1["đặc trưng s"] --> E1["e = s - s*"] --> L1["v = -λ L⁺ e"] --> R1["q̇ = J⁺ v"]
    end
    subgraph pb["PBVS"]
        direction LR
        I2["ảnh"] --> F2["đặc trưng s"] --> P2["PnP: pose"] --> E2["e = (t, θu)"] --> R2["v, ω = -λ e"]
    end
    ib ~~~ pb
```

### 06.4.3. Giải phẫu

**Bước 1: vật đứng yên, camera chạy.** Camera có twist $(\mathbf v,\boldsymbol\omega)$ viết trong frame quang học. Nhìn từ camera, điểm $\mathbf P=(X,Y,Z)$ chạy ngược lại:

$$
\dot{\mathbf P}=-\mathbf v-\boldsymbol\omega\times\mathbf P
\ \Rightarrow\
\begin{cases}\dot X=-v_x-\omega_yZ+\omega_zY\\ \dot Y=-v_y-\omega_zX+\omega_xZ\\ \dot Z=-v_z-\omega_xY+\omega_yX\end{cases}
$$

**Bước 2: đạo hàm của $x=X/Z$.** $\dot x=\dot X/Z-x\,\dot Z/Z$. Thay vào và gom theo từng thành phần của twist, tương tự cho $y$:

$$
\boxed{\ \begin{bmatrix}\dot x\\ \dot y\end{bmatrix}=\underbrace{\begin{bmatrix}-\frac1Z&0&\frac xZ&xy&-(1+x^2)&y\\[2pt]0&-\frac1Z&\frac yZ&1+y^2&-xy&-x\end{bmatrix}}_{\mathbf L(x,y,Z)}\begin{bmatrix}\mathbf v\\ \boldsymbol\omega\end{bmatrix}\ }
$$

$\mathbf L$ là **ma trận tương tác**. Ba cột tịnh tiến chia cho $Z$: vật càng gần, ảnh càng nhạy. Ba cột quay không chứa $Z$: xoay camera làm ảnh trôi như nhau dù vật gần hay xa.

**Bước 3: luật điều khiển.** Muốn sai số $\mathbf e=\mathbf s-\mathbf s^*$ giảm theo $\dot{\mathbf e}=-\lambda\mathbf e$, $\lambda$ (1/s). Vì $\dot{\mathbf e}=\mathbf L\,(\mathbf v,\boldsymbol\omega)$:

$$
\begin{bmatrix}\mathbf v\\ \boldsymbol\omega\end{bmatrix}=-\lambda\,\hat{\mathbf L}^+\mathbf e
$$

Mũ trên $\hat{\mathbf L}$ nhắc rằng $Z$ phải ước lượng. Một điểm cho 2 phương trình, cần ít nhất 3 điểm cho 6 bậc tự do, thực tế dùng 4. Gắn vào tay máy thì thay bằng $\dot{\mathbf q}=-\lambda(\hat{\mathbf L}\mathbf J_c)^+\mathbf e$, với $\mathbf J_c$ là [Jacobian](02_kinematics_dynamics.md#jacobian) của camera viết trong frame quang học.

**Bước 4: sai độ sâu có làm mất ổn định không?** Gọi $\boldsymbol\delta\in\mathbb R^6$ là lệch nhỏ của camera so với đích (3 số tịnh tiến, 3 số quay, trong frame camera). Gần đích $\mathbf e\approx\mathbf L\boldsymbol\delta$ và $\dot{\boldsymbol\delta}$ chính là twist của camera, nên vòng kín là

$$
\dot{\boldsymbol\delta}=-\lambda\,\hat{\mathbf L}^+\mathbf L\,\boldsymbol\delta
$$

Mọi điểm bị ước lượng $\hat Z=\eta Z$ thì ba cột tịnh tiến của $\hat{\mathbf L}$ chia cho $\eta$, ba cột quay giữ nguyên: $\hat{\mathbf L}=\mathbf L\,\mathbf D$ với $\mathbf D=\operatorname{diag}(\frac1\eta\mathbf I_3,\mathbf I_3)$. $\mathbf L$ đủ hạng cột nên $\hat{\mathbf L}^+=\mathbf D^{-1}\mathbf L^+$, suy ra

$$
\boxed{\ \hat{\mathbf L}^+\mathbf L=\operatorname{diag}(\eta,\eta,\eta,1,1,1)\ }
$$

Mọi trị riêng đều dương với **mọi** $\eta>0$: luôn ổn định, phần tịnh tiến hội tụ với tốc độ $\eta\lambda$, phần quay với tốc độ $\lambda$. ∎ Đích cũng không đổi, vì $\mathbf e=\mathbf 0$ cho lệnh bằng 0 dù $\hat Z$ là gì. Đây là sức mạnh của IBVS. Chứng minh này chỉ đúng **quanh đích**. Ở xa thì yếu hơn. Dù độ sâu đúng hoàn toàn, với 4 điểm $\mathbf L\mathbf L^+$ chỉ là phép chiếu cỡ $8\times8$ có hạng 6, nên $\frac{d}{dt}\frac12\lVert\mathbf e\rVert^2=-\lambda\lVert\mathbf L\mathbf L^+\mathbf e\rVert^2\le0$: sai số không tăng, nhưng có thể dừng lại ở $\mathbf e\ne\mathbf 0$ (bước 7).

**Bước 5: vì sao IBVS lùi camera khi phải xoay.** Đặt camera đúng khoảng cách, chỉ bị xoay thừa góc $\theta$ quanh trục quang. Khi đó $\mathbf s_i-\mathbf s_i^*=(1-\cos\theta)\,\mathbf s_i+\sin\theta\,(y_i,-x_i)^\top$. So với $\mathbf L$: cột $v_z$ là $\mathbf s_i/Z$ và cột $\omega_z$ đúng là $(y_i,-x_i)^\top$. Với bốn góc của hình vuông, các cột còn lại trực giao với hai trường vector này, nên

$$
\boxed{\ v_z=-\lambda Z(1-\cos\theta),\qquad \omega_z=-\lambda\sin\theta\ }
$$

- Mọi $\theta\ne0$ đều cho $v_z<0$: camera **luôn lùi**, dù chỉ cần xoay tại chỗ.
- Tại $\theta=180°$: $\omega_z=0$, $v_z=-2\lambda Z$. Camera chỉ lùi thẳng ra xa và không hề xoay. Bốn góc muốn đổi chỗ theo đường thẳng, tức đi qua tâm ảnh, mà cách duy nhất là lùi ra vô cùng.

*Cách chữa: lấy trung bình hai ma trận.* $\mathbf L$ ở vị trí hiện tại chỉ biết hướng tiếp tuyến lúc này, $\mathbf L^*$ chỉ biết hướng lúc tới đích. Dùng $\frac12(\mathbf L+\mathbf L^*)$. Gọi $\mathbf m_i=\frac12(\mathbf s_i+\mathbf s_i^*)$ và $\mathbf J(x,y)=(y,-x)$. Từ công thức của $\mathbf s_i-\mathbf s_i^*$ viết theo $\mathbf s_i^*$ (là $(\cos\theta-1)\mathbf s_i^*+\sin\theta\,\mathbf J\mathbf s_i^*$) và $\tan\frac\theta2\sin\theta=1-\cos\theta$:

$$
2\tan\tfrac\theta2\,\mathbf J\mathbf m_i=\tan\tfrac\theta2\big[(1+\cos\theta)\mathbf J\mathbf s_i^*-\sin\theta\,\mathbf s_i^*\big]=\sin\theta\,\mathbf J\mathbf s_i^*-(1-\cos\theta)\mathbf s_i^*=\mathbf s_i-\mathbf s_i^*
$$

Vế trái là đúng cột $\omega_z$ của ma trận trung bình nhân với $2\tan\frac\theta2$. Sai số nằm trọn trong một cột, nên

$$
\boxed{\ v_z=0,\qquad \omega_z=-2\lambda\tan\tfrac\theta2\ }
$$

Camera xoay tại chỗ, không lùi. ∎ Cái giá: cần độ sâu **hiện tại** của từng điểm, và lệnh tiến ra vô cùng khi $\theta\to180°$, nên phải chặn tốc độ.

**Bước 6: PBVS.** Gọi $(\mathbf R,\mathbf t)$ là pose của camera hiện tại trong frame camera **đích**, $\theta\mathbf u=\log\mathbf R$:

$$
\mathbf v=-\lambda\,\mathbf R^\top\mathbf t,\qquad \boldsymbol\omega=-\lambda\,\theta\mathbf u
$$

Khi đó $\dot{\mathbf t}=\mathbf R\mathbf v=-\lambda\mathbf t$: gốc camera đi **đường thẳng**. Quay với $\boldsymbol\omega$ dọc theo chính trục $\mathbf u$ không làm trục đổi hướng, chỉ làm góc giảm: $\dot\theta=-\lambda\theta$. Lấy $V=\frac12(\lVert\mathbf t\rVert^2+\theta^2)$ thì

$$
\dot V=-\lambda(\lVert\mathbf t\rVert^2+\theta^2)=-2\lambda V\ \Rightarrow\ V(t)=V(0)\,e^{-2\lambda t}
$$

Hội tụ mũ từ **mọi** vị trí có $\theta<180°$, không chỉ quanh đích. ∎ Điều kiện là pose đúng. Cái giá: không có gì trong công thức nhắc tới ảnh, nên vật có thể ra khỏi khung hình giữa đường.

**Bước 7: kỳ dị của IBVS.** Ba điểm cho $\mathbf L$ cỡ $6\times6$, nhưng $\det\mathbf L=0$ khi tâm camera nằm trên **mặt trụ** đi qua ba điểm và vuông góc với mặt phẳng của chúng. Thêm điểm thứ tư thì mất kỳ dị này, đổi lại 8 phương trình cho 6 ẩn: có thể tồn tại cực tiểu cục bộ $\mathbf L^+\mathbf e=\mathbf 0$ với $\mathbf e\ne\mathbf 0$. Ngoài ra còn kỳ dị của chính cánh tay ([mục 02.3](02_kinematics_dynamics.md#singularity)).

**Bước 8: 2½D, lấy phần tốt của cả hai.** Góc quay lấy từ pose như PBVS, $\boldsymbol\omega=-\lambda\,\theta\mathbf u$. Vị trí lấy từ **một** điểm ảnh $(x,y)$ của vật và tỉ số độ sâu $\zeta=\ln(Z/Z^*)$. Đạo hàm của $\zeta$ là $\dot Z/Z$, đã có ở bước 1: $\dot\zeta=-v_z/Z-y\,\omega_x+x\,\omega_y$. Xếp ba hàng:

$$
\begin{bmatrix}\dot x\\ \dot y\\ \dot\zeta\end{bmatrix}=\underbrace{\frac1Z\begin{bmatrix}-1&0&x\\0&-1&y\\0&0&-1\end{bmatrix}}_{\mathbf L_v}\mathbf v+\underbrace{\begin{bmatrix}xy&-(1+x^2)&y\\1+y^2&-xy&-x\\-y&x&0\end{bmatrix}}_{\mathbf L_\omega}\boldsymbol\omega
$$

Đặt đạo hàm của $\mathbf e_v=(x-x^*,\,y-y^*,\,\zeta)$ bằng $-\lambda\mathbf e_v$ rồi giải cho $\mathbf v$:

$$
\boxed{\ \mathbf v=-\mathbf L_v^{-1}(\lambda\,\mathbf e_v+\mathbf L_\omega\boldsymbol\omega),\qquad \det\mathbf L_v=-\frac1{Z^3}\ne0\ }
$$

$\mathbf L_v$ là tam giác nên **không bao giờ** kỳ dị. Điểm đã chọn đi thẳng trên ảnh và không ra khỏi khung, camera không bỏ chạy khi phải xoay. Các điểm khác của vật thì không được bảo đảm, nên chọn điểm ở giữa vật.

**Bước 9: trễ giới hạn $\lambda$.** Ảnh chụp, nén, nhận dạng, truyền lệnh mất tổng cộng $\tau$ giây. Vòng kín trở thành $\dot e(t)=-\lambda\,e(t-\tau)$, phương trình đặc trưng $s+\lambda e^{-s\tau}=0$:

- Biên ổn định: đặt $s=j\Omega$, được $\Omega=\lambda$, $\Omega\tau=\pi/2$. Ổn định khi $\lambda\tau<\pi/2$.
- Không vọt lố: cần nghiệm thực, $\lambda=-s\,e^{s\tau}$ có giá trị lớn nhất $1/(e\tau)$ tại $s=-1/\tau$.

$$
\boxed{\ \lambda\le\frac1{e\,\tau}\approx\frac{0.37}{\tau}\ }
$$

**So sánh:**

| | IBVS | PBVS |
|---|---|---|
| Sai số đo ở | Ảnh | Không gian 3D |
| Sai $f$, sai mô hình vật | Vẫn dừng đúng chỗ (ảnh đích được **dạy** bằng cùng camera) | Dừng sai chỗ |
| Đường đi của điểm trên ảnh | Gần thẳng, khó mất vật | Không kiểm soát, dễ ra khỏi FOV |
| Đường đi của camera | Có thể lùi xa, vòng vèo | Thẳng |
| Kỳ dị | $\mathbf L$ mất hạng, cực tiểu cục bộ | Chỉ tại $\theta=180°$; nhưng pose từ PnP có thể lật |
| Cần | Độ sâu thô | Pose 6D đầy đủ, mô hình vật, hiệu chuẩn tốt |

Cách lai: **2½D** ở bước 8, IBVS với ma trận trung bình ở bước 5, hoặc tách $\omega_z$ và $v_z$ ra khỏi IBVS và điều khiển riêng bằng góc và diện tích của vật.

### 06.4.4. Mã giả và code

```text
dạy đích: đặt tay ở vị trí mong muốn, ghi s*                 # IBVS
lặp ở tần số camera:
    s = đặc trưng từ ảnh mới nhất ; không có ảnh mới trong 0.7 s thì dừng
    Z = độ sâu ước lượng (động học, mô hình, hoặc Z*)
    v = -lambda * pinv(L(s, Z)) * (s - s*)                   # PBVS: v = -lambda (R' t, log R)
    qdot = DLS(J_c) v ; loại khớp sắp chạm giới hạn ; co toàn vector nếu vượt tốc độ
    ||s - s*|| < ngưỡng trong N khung liên tiếp thì xong
```

```python title="docs/scripts/perception_microros.py"
--8<-- "docs/scripts/perception_microros.py:servo"
```

**Repo C làm gì.** Đặc trưng là $(x,y,Z)$ của **một** vật, nên $\mathbf L$ có hàng thứ ba $\dot Z=(0,0,-1,-yZ,xZ,0)$ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:22-28`). Ba phương trình cho bốn khớp vì `joint4` bị khóa. Các chi tiết đáng học:

- Hàng $Z$ được tắt khi đang căn tâm và bật khi tiến vào (trọng số $\mathbf W$, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:496`). Căn xong mới tiến thì khó mất vật hơn.
- Khớp nào sắp chạm giới hạn mà còn đẩy thêm thì bị loại, các khớp còn lại gánh thay (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:31-48`).
- Vượt tốc độ thì co cả vector để giữ hướng (dòng 69-71).
- Độ sâu lấy từ giao của tia nhìn với mặt bàn, không lấy từ sonar, vì sonar nhìn xiên từng nhảy 0.19 → 1.1 m làm pha tiến vào phân kỳ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:226-246`).

**Độ phức tạp.** $n$ điểm: $O(n)$ để lập $\mathbf L$ và $\mathbf L^\top\mathbf L$, cộng một phép giải $6\times6$. Không đáng kể so với nhận dạng.

| Tham số | Gợi ý | Khi tăng |
|---|---|---|
| $\lambda$ | $\le0.37/\tau$; repo C dùng 0.5 | Nhanh hơn, vọt lố khi trễ lớn |
| Hệ số hãm DLS | 0.02 đến 0.05 | Êm gần kỳ dị, bám kém hơn |
| Ngưỡng xong | 0.01 đến 0.03 (chuẩn hóa) | Xong sớm, kém chính xác |
| Thời gian mất vật | 0.3 đến 0.7 s | Chịu được nhấp nháy, nhưng chạy mù lâu hơn |

**Điều kiện thất bại**: đích có $\mathbf L$ kém điều kiện; xoay quanh trục quang quá 90° với IBVS; vật ra khỏi khung hình; $Z\to0$ vì $1/Z$ nổ.

### 06.4.5. Ví dụ số

**Ma trận tương tác** tại $x=0.1$, $y=-0.05$, $Z=0.30$ m:

$$
\mathbf L=\begin{bmatrix}-3.333&0&0.333&-0.005&-1.010&-0.050\\0&-3.333&-0.167&1.0025&0.005&-0.100\end{bmatrix}
$$

Tịnh tiến 1 cm/s theo $x$ làm ảnh trôi $0.01\cdot3.333\cdot764=25$ px/s. Quay 1°/s quanh $y$ làm trôi $0.01745\cdot1.01\cdot764=13$ px/s. Vì vậy camera cổ tay rung rất nhẹ đã làm ảnh nhảy.

**Mô phỏng**: bốn góc hình vuông 80 mm, đích cách 0.30 m, $\lambda=0.8$. Cột "rìa" là tọa độ lớn nhất trên ảnh chia cho nửa khung hình, quá 1 là mất vật:

| Xuất phát | Luật | Rìa lớn nhất | Xa đích nhất | Kết quả |
|---|---|---|---|---|
| Lệch 24 cm, nghiêng 30° | IBVS | 0.75 | 0.24 m | tới đích |
| | PBVS | 0.75 | 0.24 m | tới đích |
| | IBVS trung bình, 2½D | 0.75 | 0.24 m | tới đích |
| Xoay 120° quanh trục quang | IBVS | 0.58 | **0.23 m**, phải lùi | tới đích |
| | PBVS, 2½D, IBVS trung bình | 0.60 | 0 | tới đích |
| Xoay 180° quanh trục quang | IBVS | 0.42 | **5.57 m** | chạy trốn, chỉ quay lại nhờ sai số làm tròn |
| | PBVS, 2½D | 0.60 | 0 | tới đích |
| | IBVS trung bình | | | lệnh xoay vô cùng lớn, không chạy |
| Nhìn xiên từ góc, xoay 98° | IBVS | 0.93 | 0.37 m | tới đích |
| | IBVS trung bình | 0.68 | 0.35 m | tới đích |
| | 2½D | **0.56** | 0.35 m | tới đích |
| | PBVS | **1.33** | 0.35 m | mô phỏng tới đích, camera thật đã mất vật |

Kiểm tra công thức lùi ở 120°: $v_z=-0.8\cdot0.3\cdot1.5=-0.36$ m/s, $\omega_z=-0.8\cdot0.866=-0.693$ rad/s. `ibvs()` cho đúng hai số này, bốn thành phần kia bằng 0. Với ma trận trung bình: $\omega_z=-2\cdot0.8\cdot\tan60°=-2.77$ rad/s, nhanh gấp bốn và không lùi, nhưng khớp cổ tay thật khó quay nhanh như vậy.

**Sai mô hình**, cùng điểm xuất phát đầu tiên:

| Sai gì | IBVS dừng cách đích | PBVS dừng cách đích |
|---|---|---|
| Không sai gì | 0.0 mm, dưới 2 px sau 6.0 s | 0.0 mm |
| $f$ lớn hơn 5 % | 0.0 mm, dưới 2 px sau 6.2 s | **14.3 mm** |
| Độ sâu lớn gấp đôi | 0.0 mm, dưới 2 px sau 7.0 s | không áp dụng |
| Độ sâu nhỏ một nửa | đang về 0, dưới 2 px sau 13.8 s | không áp dụng |

Hai dòng cuối khớp với bước 4: $\eta=\frac12$ làm phần tịnh tiến chậm một nửa, nên thời gian tăng gần gấp đôi. $\eta=2$ làm phần tịnh tiến nhanh gấp đôi, nhưng phần quay vẫn theo $\lambda$ và quyết định thời gian.

PnP với $f$ lớn hơn 5 % tưởng vật xa hơn 5 %, nên dừng khi khoảng cách thật là $0.30/1.05=0.2857$ m: đúng 14.3 mm. IBVS không dùng khoảng cách làm đích nên không bị.

**Trễ cho phép ở repo C.** $\lambda=0.5$ cho $\tau<0.74$ s. Camera chạy khoảng 18.5 Hz và nhận dạng 13 ms mỗi khung theo nhật ký của tác giả, nên dư xa. Giới hạn thật của repo là MoveIt Servo tự lọc thêm một lần nữa: cánh tay chỉ đi khoảng 1/4 tốc độ yêu cầu, phải bù bằng `jog_scale: 3.5` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:11`).

### 06.4.6. Bẫy hay gặp

- **Dạy $\mathbf s^*$ bằng camera này, chạy bằng camera khác.** Tính "miễn nhiễm hiệu chuẩn" của IBVS chỉ đúng khi ảnh đích và ảnh chạy cùng một camera, cùng một $f$ trong phần mềm.
- **Tăng $\lambda$ khi thấy chậm ở đoạn cuối.** Đoạn cuối chậm vì $e$ nhỏ. Dùng $\lambda$ thích nghi (lớn khi $e$ nhỏ), đừng tăng đều.
- **Đổi qua lại giữa $Z$ và $Z^*$.** Dùng $Z$ hiện tại thì lệnh co lại khi tới gần, dùng $Z^*$ thì lệnh lớn hơn cần thiết khi còn xa. Cả hai đều hội tụ, nhưng quỹ đạo khác nhau.
- **Để PBVS chạy với FOV hẹp.** Camera repo C chỉ nhìn 45.5°×34.9°. Thêm ràng buộc giữ vật trong khung, hoặc dùng IBVS.
- **Báo xong ngay ở khung hình đầu tiên đạt ngưỡng.** Đòi hỏi nhiều khung liên tiếp đạt ngưỡng (`align_cycles: 10` ở `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:19`).

### 06.4.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vật nằm đúng tâm ảnh (x = y = 0). Chỉ dùng một điểm, có thể biết camera cần tiến hay lùi không?</summary>

Không. Tại $x=y=0$ cột $v_z$ của $\mathbf L$ bằng 0: tiến lùi không làm điểm nhúc nhích. Vì vậy repo C phải thêm hàng $Z$.

</details>

<details markdown="1">
<summary markdown="span">2. Phải xoay camera 170° quanh trục quang bằng IBVS. Làm sao tránh lùi xa?</summary>

Chia nhỏ: đặt các đích trung gian cách nhau 30° đến 45°. Tốc độ lùi ban đầu của mỗi chặng chỉ còn $\lambda Z(1-\cos45°)=0.29\lambda Z$, so với $1.98\lambda Z$ khi xoay một lần. Hoặc điều khiển $\omega_z$ riêng theo góc đo được trên ảnh.

</details>

<details markdown="1">
<summary markdown="span">3. Trễ 0.2 s, đang dùng λ = 5. Điều gì xảy ra? Chọn lại λ.</summary>

$\lambda\tau=1.0$: nhỏ hơn $\pi/2$ nên chưa phân kỳ, nhưng vọt lố tới 50 % rồi dao động tắt dần (đã tích phân số). Muốn không vọt lố: $\lambda\le0.37/0.2=1.8$.

</details>

## 06.5. Từ phát hiện vật đến tư thế 6D ổn định {#pose6d}

### 06.5.1. Tại sao cần

Mạng nhận dạng trả về một hộp hoặc một mask **mỗi khung hình**, độc lập với khung trước. Hộp rung vài px, đôi khi nhảy sang vật khác, đôi khi trục dài đảo 180°, đôi khi mất hẳn. Đưa thẳng vào điều khiển thì tay giật. Cần một chuỗi lọc biến dòng số liệu thô thành một tư thế mượt, và **biết nói "tôi không chắc"**.

### 06.5.2. Hình dung

Nghe nhiều nhân chứng kể về một vụ việc. Bước 1: xác định họ đang nói về cùng một người (gán ID). Bước 2: bỏ lời khai vô lý (ngoại lai). Bước 3: trung bình các lời còn lại, tin người mới kể hơn (lọc). Bước 4: nếu tất cả nhân chứng cùng kể khác đi, chính **mình** đã nhớ sai (khởi động lại).

```mermaid
flowchart TB
    subgraph one["Mỗi khung hình"]
        direction LR
        D["Detection<br/>hộp + lớp"] --> T["Bám ID<br/>ByteTrack"] --> M["Mask"] --> Z["Độ sâu trong mask<br/>trung vị + MAD"] --> P["Tâm + trục chính<br/>(PCA)"]
    end
    subgraph many["Qua nhiều khung hình"]
        direction LR
        SG["Chọn dấu trục<br/>theo khung trước"] --> G{"χ² gate"}
        G -->|"trong ngưỡng"| K["Kalman<br/>trên (θ, p)"]
        G -->|"ngoài ngưỡng"| R["Đếm; quá 8 lần<br/>thì khởi động lại"]
    end
    subgraph out["Sang frame đế"]
        direction LR
        J["Góc khớp tại<br/>giờ CHỤP ảnh"] --> O["T_bo + covariance"]
    end
    one --> many --> out
```

### 06.5.3. Giải phẫu

**Bước 1: gán ID.** Trước khi lọc phải chắc chắn đang lọc **cùng một vật**. Repo C dùng ByteTrack rồi thêm một lớp giữ khóa: ID đang khóa biến mất thì ID **mới** xuất hiện gần chỗ cũ được kế thừa, còn vật từng xuất hiện **cùng lúc** với vật đang khóa thì chắc chắn là vật khác và không được kế thừa (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/target_selector.py:31-39,67-77`). YOLO đổi lớp chai ↔ bình trên cùng một ID thì giữ lớp đầu tiên (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:169-173`).

**Bước 2: độ sâu bền vững.** Mask luôn tràn ra ngoài vật một chút, và ở rìa cảm biến độ sâu trộn lẫn vật với nền. Trung bình bị kéo đi rất xa, trung vị thì không. Độ lệch chuẩn cũng phải ước lượng bền vững, bằng MAD:

$$
\text{MAD}=\operatorname{med}_i\lvert z_i-\operatorname{med}z\rvert,\qquad \hat\sigma=1.4826\,\text{MAD}
$$

Với phân phối Gauss, một nửa mẫu nằm trong $\pm0.6745\sigma$, nên $\text{MAD}=0.6745\sigma$ và hệ số là $1/0.6745=1.4826$. Giữ các điểm lệch dưới $3\hat\sigma$.

Camera độ sâu kiểu stereo có $Z=fB/d$, $B$ là khoảng cách hai mắt (m), $d$ là độ lệch hai ảnh (px). Đạo hàm: $\delta Z=\frac{Z^2}{fB}\,\delta d$. Sai số tăng theo **bình phương** khoảng cách.

**Bước 3: tâm và trục.** Đổi mỗi điểm ảnh thành $\mathbf P_i=(xZ,yZ,Z)$. Trọng tâm $\bar{\mathbf P}$ là vị trí. Vector riêng của ma trận hiệp phương sai $\sum(\mathbf P_i-\bar{\mathbf P})(\mathbf P_i-\bar{\mathbf P})^\top$ là các trục: lớn nhất là trục dài, nhỏ nhất là pháp tuyến của mặt. Bản 2D trên ảnh chỉ cần momen: phương sai dọc hướng $\theta$ là

$$
\mu_{20}\cos^2\theta+2\mu_{11}\sin\theta\cos\theta+\mu_{02}\sin^2\theta
=\frac{\mu_{20}+\mu_{02}}2+\frac{\mu_{20}-\mu_{02}}2\cos2\theta+\mu_{11}\sin2\theta
$$

lớn nhất khi

$$
\boxed{\ \theta=\tfrac12\operatorname{atan2}(2\mu_{11},\ \mu_{20}-\mu_{02})\ }
$$

Đây đúng là công thức của repo C (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/shape.py:18-23`). Tỉ lệ dài/rộng dưới 1.35 thì trả `nan`: quả cam không có trục dài, và thú nhận điều đó tốt hơn trả một góc ngẫu nhiên.

**Bước 4: trục không có dấu.** $\mathbf x$ và $-\mathbf x$ là cùng một trục. Trung bình 1° và 179° bằng 90° là sai hoàn toàn. Hai cách:

- 3D: chọn dấu sao cho tích vô hướng với trục khung trước dương.
- 2D: nhân đôi góc rồi trung bình trên vòng tròn, $\bar\theta=\frac12\arg\sum e^{2i\theta_k}$. $\big\lvert\frac1n\sum e^{2i\theta_k}\big\rvert$ gần 1 là các phép đo đồng ý nhau. Repo C làm cách này (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:88-91`).

**Bước 5: lọc trên $SO(3)\times\mathbb R^3$.** Vật đứng yên hoặc trôi chậm: mô hình bước ngẫu nhiên. Sai lệch viết bằng 6 số, đúng tinh thần [ESKF](03_estimation_localization.md#eskf):

$$
\mathbf e=\begin{bmatrix}\log(\mathbf R_{z}\hat{\mathbf R}^\top)\\ \mathbf p_z-\hat{\mathbf p}\end{bmatrix},\quad
\mathbf P^-=\mathbf P+\mathbf Q\,\Delta t,\quad
\mathbf S=\mathbf P^-+\mathbf R_n,\quad
\mathbf G=\mathbf P^-\mathbf S^{-1}
$$

$(\mathbf R_z,\mathbf p_z)$ là phép đo, $(\hat{\mathbf R},\hat{\mathbf p})$ là ước lượng, $\mathbf R_n$ là hiệp phương sai nhiễu đo, $\mathbf Q$ là phương sai trôi mỗi giây. Cập nhật $\hat{\mathbf R}\leftarrow e^{[\mathbf G\mathbf e]_\theta}\hat{\mathbf R}$, $\hat{\mathbf p}\leftarrow\hat{\mathbf p}+[\mathbf G\mathbf e]_p$, $\mathbf P\leftarrow(\mathbf I-\mathbf G)\mathbf P^-$.

**Bước 6: hệ số lọc ở trạng thái ổn định.** Xét một trục, $q=Q\Delta t$, $r$ là phương sai đo, $\rho=q/r$. Ổn định nghĩa là $P$ lặp lại sau mỗi bước: $P=(1-G)(P+q)$ và $G=(P+q)/(P+q+r)$. Từ hai điều này $P=Gr$, suy ra $G^2=\rho(1-G)$:

$$
\boxed{\ G=\frac{-\rho+\sqrt{\rho^2+4\rho}}2\ },\qquad
\frac{\sigma_{out}}{\sigma_{in}}=\sqrt{\frac{G}{2-G}},\qquad
T_f\approx\frac{\Delta t}{G}
$$

$\sigma_{in},\sigma_{out}$ là độ lệch chuẩn của nhiễu trước và sau lọc, $T_f$ (s) là hằng số thời gian: vật đổi chỗ thì ước lượng đi được 63 % quãng đường sau $T_f$.

Bộ lọc này chính là low-pass bậc một có hệ số $G$, nhưng $G$ được **suy ra** từ nhiễu và tốc độ trôi, và tự lớn lên khi mất vài khung hình.

**Bước 7: gate và khởi động lại.** Khi mô hình đúng, $\mathbf e^\top\mathbf S^{-1}\mathbf e\sim\chi^2_6$ ([mục 03.2](03_estimation_localization.md#kf)), 99 % dưới 16.8. Vượt thì bỏ. Nhưng nếu vật **thật sự** bị đẩy đi, mọi phép đo đúng đều bị bỏ mãi mãi. Vì vậy phải đếm: bỏ liên tiếp $m$ lần thì tin phép đo. Độ trễ phát hiện là $m\,\Delta t$.

**Bước 8: vật chuyển động.** Mô hình đứng yên bám theo một vật chạy đều $v$ thì trễ bao nhiêu? Trước khi cập nhật, sai lệch bằng sai lệch cũ cộng quãng đường $v\Delta t$ vật vừa đi. Cập nhật giữ lại phần $(1-G)$ của nó. Ở trạng thái ổn định $\epsilon=(1-G)(\epsilon+v\Delta t)$, nên

$$
\boxed{\ \epsilon=\frac{1-G}{G}\,v\,\Delta t\ }
$$

$\epsilon$ (m) là khoảng vật luôn chạy trước ước lượng. Tăng $G$ thì hết trễ nhưng mất tác dụng lọc. Cách đúng là thêm vận tốc vào trạng thái, $\mathbf x=(p,\dot p)$ cho từng trục, theo [bộ lọc Kalman ở mục 03.2](03_estimation_localization.md#kf). Gia tốc là nhiễu trắng có mật độ $q$ (m²/s³). Trong khoảng $\Delta t$, một cú giật tại thời điểm cách cuối khoảng $s$ giây cộng $1$ vào vận tốc và $s$ vào vị trí, nên

$$
\mathbf F=\begin{bmatrix}1&\Delta t\\0&1\end{bmatrix},\qquad
\mathbf Q=q\int_0^{\Delta t}\begin{bmatrix}s\\1\end{bmatrix}\begin{bmatrix}s&1\end{bmatrix}ds=q\begin{bmatrix}\Delta t^3/3&\Delta t^2/2\\ \Delta t^2/2&\Delta t\end{bmatrix}
$$

Có vận tốc rồi thì bù luôn được trễ $\tau$ của ảnh: vị trí **bây giờ** là $p+\tau\dot p$.

**Bước 9: vật đối xứng.** Hộp xoay 180° quanh trục dài vẫn là hộp đó. Hai pose khác nhau 180° nhưng phải coi là **không** sai lệch. Gọi $\mathbf a$ là trục đối xứng trong frame vật, $N$ là số lần lặp lại trong một vòng (hộp: 2, marker vuông không mã: 4). Trong $N$ cách ghi cùng một pose, lấy cách gần ước lượng nhất:

$$
\mathbf e_\theta=\mathbf e^{(k^*)},\qquad \mathbf e^{(k)}=\log\big(\mathbf R_z\,e^{\frac{2\pi k}{N}[\mathbf a]_\times}\hat{\mathbf R}^\top\big),\qquad k^*=\arg\min_{0\le k<N}\lVert\mathbf e^{(k)}\rVert
$$

Chai tròn có $N=\infty$: góc quanh trục không quan sát được. Chỉ còn hướng của trục là có nghĩa. Lấy phép quay **ngắn nhất** đưa $\hat{\mathbf p}=\hat{\mathbf R}\mathbf a$ tới $\mathbf p_z=\mathbf R_z\mathbf a$: trục $\hat{\mathbf p}\times\mathbf p_z$, góc $\operatorname{atan2}(\lVert\hat{\mathbf p}\times\mathbf p_z\rVert,\hat{\mathbf p}\cdot\mathbf p_z)$. Vector này luôn vuông góc với $\hat{\mathbf p}$ nên bộ lọc không bao giờ bị kéo quanh trục chai. Làm vậy thì khung bị lật được **dùng**, không bị gate vứt đi.

**Bước 10: đúng giờ.** Pose trong frame đế:

$$
\mathbf T_{bo}(t_{img})=\mathbf T_{bg}(\mathbf q(t_{img}))\,\mathbf X\,\mathbf T_{co}(t_{img})
$$

$t_{img}$ là giờ **chụp**. Nếu dùng góc khớp lúc nhận được kết quả, muộn hơn $\tau$, camera quay với $\omega$ thì vật bị đặt sai $\omega\tau\cdot d$ với $d$ là khoảng cách từ trục quay tới vật. Repo C ghi giờ **nhận** (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:190`) và dùng góc khớp mới nhất (dòng 236), dù header của ảnh đã được giữ nguyên qua node nhận dạng (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:187-192`). Với IBVS chạy chậm thì chấp nhận được; với pose 6D dùng để gắp thì nên tra TF tại `header.stamp` ([mục 01.6](01_architecture_dds_tf2.md#tf2)) `[Đề xuất mới - chưa có trong repo gốc]`.

### 06.5.4. Mã giả và code

```text
với mỗi ảnh (giờ chụp t):
    vật = detection có ID đang khóa ; không thấy: giữ pose cũ, tăng covariance, quá hạn thì báo mất
    mask -> co lại 2 px -> bỏ độ sâu 0 -> lọc 3 sigma quanh trung vị
    tâm, trục = trung bình, vector riêng ; dấu trục theo khung trước
    e = (log(R_đo R^T), p_đo - p) ; S = P + Q dt + R
    e' S^-1 e > 16.8 : bỏ, đếm ; đếm = 8 : khởi động lại từ phép đo
    ngược lại : cập nhật Kalman
    phát T_bg(q tại t) X T_co kèm covariance và stamp = t
```

=== "Mask + depth → pose"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:depthpose"
    ```

=== "Bộ lọc pose"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:posefilter"
    ```

=== "Vật chuyển động, vật đối xứng"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:moving"
    ```

**Độ phức tạp.** Mask có $n$ px: PCA $O(n)$, trung vị $O(n)$ đến $O(n\log n)$. Bộ lọc $O(1)$.

| Tham số | Giá trị dùng | Khi tăng |
|---|---|---|
| `sigma_rot`, `sigma_pos` | 2°, 4 mm (đo khi vật đứng yên) | Mượt hơn, gate rộng hơn |
| `drift_rot`, `drift_pos` | 0.02 rad/√s, 5 mm/√s | Bám nhanh hơn, nhiễu hơn |
| `gate` | 16.8 ($\chi^2_6$, 99 %) | Nhận nhiều hơn, cả ngoại lai |
| `max_reject` | 8 khung | Chịu được chuỗi sai dài hơn, phản ứng chậm hơn |

**Điều kiện thất bại**: vật đối xứng mà vẫn dùng sai lệch thường (dùng `symmetric_residual` của bước 9); vật chạy nhanh hơn mức trôi đã khai (dùng `MovingPoint` của bước 8); vật bóng hoặc trong suốt làm mất độ sâu; ngoại lai **nhất quán** hơn $m$ khung liền (bám nhầm vật).

### 06.5.5. Ví dụ số

**Mask + depth**, hộp 100×40 mm ở 0.35 m, nền ở 0.60 m, nhiễu độ sâu 3 mm, trung vị 20 lần:

| Cách | Sai tâm |
|---|---|
| Trung bình mọi độ sâu trong mask | 23.9 mm |
| Trung vị + MAD | **1.4 mm** (pháp tuyến lệch 1.8°) |

Khoảng một phần tám số điểm (ở rìa) bị trộn nền là đủ để trung bình sai 24 mm.

**Tính hệ số lọc** cho vị trí, $\Delta t=1/30$ s: $q=0.005^2/30=8.33\cdot10^{-7}$, $r=0.004^2=1.6\cdot10^{-5}$, $\rho=0.0521$.

$$
G=\frac{-0.0521+\sqrt{0.00271+0.2083}}2=0.204,\qquad
\sqrt{\frac{0.204}{1.796}}=0.337
$$

Nhiễu giảm còn 34 %, hằng số thời gian $0.033/0.204=0.16$ s.

**Chạy 20 chuỗi 10 s**, nhiễu 2° và 4 mm mỗi trục, 5 % khung bị lật trục 180°, 3 % khung sai hẳn:

| | Trung vị | Tệ nhất |
|---|---|---|
| Thô | 3.27°, 6.24 mm | 180°, 380 mm |
| Low-pass hệ số 0.1 (chỉ vị trí) | 2.38 mm | 49.9 mm |
| Kalman + gate | 0.73°, 2.09 mm | **2.0°, 6.4 mm** |

Tỉ số đo được $2.09/6.24=0.335$, khớp với 0.337 tính ở trên. Low-pass có trung vị tương đương nhưng một khung sai hẳn vẫn kéo nó đi 5 cm: lọc không thay được loại ngoại lai.

**Vật trên băng tải**, 30 Hz, nhiễu 4 mm mỗi trục, 20 chuỗi 10 s, sai số dọc băng tải:

| Tốc độ | Trễ của mô hình đứng yên (công thức) | Khung bị gate bỏ | rms, đứng yên | rms, có vận tốc | rms so với vị trí bây giờ, ảnh cũ 60 ms: đứng yên / có vận tốc |
|---|---|---|---|---|---|
| 0.02 m/s | 2.6 mm (2.6) | 1 % | 3.0 mm | 1.6 mm | 4.1 / 1.9 mm |
| 0.10 m/s | 14.8 mm (13.0) | **46 %** | 18.6 mm | 1.6 mm | 23.6 / 1.9 mm |
| 0.30 m/s | 37.0 mm (39.1) | **72 %** | 45.6 mm | 1.6 mm | 61.1 / 1.9 mm |

Tính tay dòng 2 với $G=0.204$: $\frac{0.796}{0.204}\cdot0.1\cdot0.0333=13.0$ mm. Trễ thật lệch khỏi công thức vì gate bắt đầu loại phép đo đúng rồi khởi động lại liên tục: bộ lọc nói rằng mô hình của nó sai. Tỉ lệ bị bỏ tăng cao mà vật vẫn được nhìn rõ là dấu hiệu cần thêm vận tốc.

**Vật đối xứng**, pose thật lệch 1°: hộp bị lật cho sai lệch thường 180°, sai lệch có đối xứng 1.00°. Marker xoay một phần tư vòng: 90° và 1.00°. Chai xoay 73° quanh trục: 73° và 1.00°.

**Đẩy vật đi 5 cm**: bộ lọc về trong 10 mm sau 0.23 s (trung vị), chậm nhất 0.50 s. Con số 0.23 s chính là 8 khung bị bỏ.

**Giờ chụp.** Khớp quay 0.4 rad/s (`max_joint_vel` của repo C, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:10`), trễ 0.1 s (giả định), vật cách trục 0.25 m: lệch $0.4\cdot0.1\cdot0.25=10$ mm.

### 06.5.6. Bẫy hay gặp

- **Lọc quaternion từng thành phần.** $q$ và $-q$ là cùng một phép quay, trung bình ra gần 0. Lọc trên vector quay của **sai lệch** như ở đây.
- **Lọc hai lần.** Low-pass pose, rồi low-pass lệnh, rồi Servo lọc nữa: trễ cộng dồn và $\lambda$ phải hạ theo [mục 06.4](#servoing).
- **Gate mà không có lối thoát.** Xem bước 7. Luôn đếm số lần bỏ liên tiếp.
- **Đưa pose đã lọc cho một bộ lọc khác.** Nhiễu đầu ra tương quan theo thời gian, bộ lọc sau sẽ quá tự tin.
- **Xếp hàng ảnh.** Xử lý mọi khung khi máy không kịp thì trễ tăng dần. Repo C chỉ giữ khung mới nhất (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:139-145`).

### 06.5.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Hai phép đo góc trục dài: 5° và 175°. Trung bình đúng là bao nhiêu?</summary>

Nhân đôi: 10° và 350°, trung bình trên vòng tròn là 0°, chia đôi còn 0°. Trung bình thường cho 90°, vuông góc với sự thật.

</details>

<details markdown="1">
<summary markdown="span">2. Camera tụt từ 30 xuống 10 Hz. Hệ số Kalman G tăng hay giảm?</summary>

Tăng: $q=Q\Delta t$ lớn gấp 3, $\rho=0.156$, $G=0.324$. Mỗi phép đo được tin nhiều hơn vì thời gian để vật trôi dài hơn. Low-pass hệ số cố định không tự làm được điều này.

</details>

<details markdown="1">
<summary markdown="span">3. Vì sao không đặt max_reject = 1 để phản ứng nhanh?</summary>

Khi đó mỗi khung sai hẳn đều khởi động lại bộ lọc về đúng giá trị sai. Gate mất tác dụng.

</details>

## 06.6. Kiến trúc micro-ROS trên ESP32 {#micro-ros}

### 06.6.1. Tại sao cần

Một participant DDS cần discovery, luồng nền và bộ nhớ động: quá lớn cho vi điều khiển. micro-ROS giữ API của ROS 2 (`rcl`) nhưng thay DDS bằng một **client gầy**, phần nặng chuyển sang một **agent** chạy trên máy tính. Đổi lại, mọi giới hạn (số publisher, kích thước message, số gói chờ) bị đóng cứng **lúc biên dịch**. Không hiểu các giới hạn này thì lỗi hiện ra rất khó đoán: `rcl_publish` trả lỗi trong im lặng, hoặc thiết bị treo sau vài giờ.

### 06.6.2. Hình dung

Client giống khách gọi điện cho thư ký (agent): "mở giúp tôi một hộp thư tên `/odom`", "gửi lá này", "có thư cho tôi không?". Thư ký là người thật sự có mặt trong văn phòng DDS. Cúp máy thì thư ký dọn hết hộp thư. Gọi lại thì phải mở lại từ đầu.

```mermaid
flowchart TB
    subgraph mcu["ESP32"]
        direction LR
        A["task điều khiển<br/>PID 50 Hz"] <-->|"struct +<br/>critical section"| B["task<br/>micro-ROS"] --> C["rclc<br/>rcl"] --> E["rmw_microxrcedds<br/>pool tĩnh"] --> F["XRCE client<br/>MTU 512"]
    end
    subgraph pc["Máy tính"]
        direction LR
        G["micro_ros_agent"] <--> H["Fast DDS<br/>participant thật"] <--> N["Nav2, RViz, ..."]
    end
    mcu <-->|"UDP, hoặc UART có khung"| pc
```

### 06.6.3. Giải phẫu

**Bước 1: session và entity.** Client mở session bằng một **client key** 32 bit. Rồi nhờ agent tạo participant, topic, publisher, datawriter. Agent nhận hai client cùng key thì coi là một. Repo A suy key từ địa chỉ MAC nên mỗi chip một key, và giữ nguyên sau khi khởi động lại (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:400-402`).

**Bước 2: hai loại stream.** Mọi submessage đi trong stream, có số thứ tự:

| | Best effort | Reliable |
|---|---|---|
| Bộ đệm | 1 gói MTU | MTU × history |
| Message lớn hơn MTU | **Không gửi được**, trả lỗi | Cắt thành nhiều mảnh |
| `rcl_publish` | Gửi rồi về ngay | **Chặn** tới khi agent xác nhận hoặc hết giờ |

Hành vi này đọc trực tiếp từ `rmw_publish.c` và `write_access.c`. Thời gian chờ mặc định là 1000 ms; repo A hạ xuống 30 ms cho `/odom` và `/tf` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:36,212-217`).

*Giá của reliable.* `rcl_publish` chờ xác nhận từng message, nên mỗi lần tốn ít nhất một RTT và tốc độ dữ liệu trần là (kích thước message)/RTT, không phải băng thông của đường truyền. Khi mất gói thì tệ hơn. Client chỉ gửi lại sau khi agent báo thiếu, và agent chỉ biết mình thiếu khi có gì đó đến **sau** chỗ thiếu: mảnh kế tiếp, message kế tiếp, hoặc một gói *heartbeat*. Mất đúng gói cuối của message, hoặc mất gói xác nhận của nó, thì cả hai bên im lặng tới heartbeat. Mã nguồn đặt heartbeat đầu tiên sau `UCLIENT_MIN_HEARTBEAT_TIME_INTERVAL`, mặc định **100 ms** (`output_reliable_stream.c`, hàm `uxr_update_output_stream_heartbeat_timestamp`). Với xác suất mất gói $p$ mỗi chiều, $T_{out}$ là timeout và $T_{hb}$ là chu kỳ heartbeat, xác suất $P_{stall}$ để một lần publish bị kẹt và thời gian kẹt $t_{stall}$ là

$$
\boxed{\ P_{stall}\approx1-(1-p)^2,\qquad t_{stall}=\min(T_{out},\ T_{hb}+\text{RTT})\ }
$$

Repo A chờ 30 ms, ngắn hơn 100 ms, nên khi kẹt thì `rcl_publish` luôn trả lỗi trước lúc heartbeat đi. Lỗi đó **không** có nghĩa là mất message: gói vẫn nằm trong bộ đệm, và lần publish sau làm agent phát hiện chỗ thiếu. Phép đo ở ví dụ số xác nhận điều này.

**Bước 3: số gói của một message.** Đầu gói 4 byte (session, stream, số thứ tự), submessage thêm 4 byte, WRITE_DATA thêm 4 byte ID. Message $S$ byte (CDR, đã bỏ 4 byte encapsulation không truyền) vừa một gói khi $S+12\le\text{MTU}$, tức $S\le500$. Lớn hơn thì mỗi mảnh mang $\text{MTU}-8=504$ byte:

$$
m=\Big\lceil\frac{S+8}{\text{MTU}-8}\Big\rceil
$$

**Bước 4: khung cho UART.** UDP giữ ranh giới gói, UART thì không. Khung của XRCE:

$$
\underbrace{\texttt{7E}}_{1}\ \underbrace{\text{src}\ \ \text{dst}}_{2}\ \underbrace{\text{len}_L\ \ \text{len}_H}_{2}\ \underbrace{\text{payload}}_{n}\ \underbrace{\text{crc}_L\ \ \text{crc}_H}_{2}
$$

Số bên dưới là số byte: cờ mở khung, địa chỉ nguồn và đích, độ dài, dữ liệu $n$ byte, CRC của dữ liệu. Chỉ số $L$ là byte thấp, đi trước.

- **Byte stuffing**: trừ cờ đầu tiên, mọi byte `7E` hoặc `7D` được thay bằng `7D` rồi byte đó XOR `20`. Nhờ vậy `7E` **chỉ** xuất hiện ở đầu khung: mất đồng bộ thì chờ `7E` kế tiếp, thiệt hại tối đa một khung. So với [LDS-006](03_lidar_deskew.md#framing), nơi byte đầu khung có thể xuất hiện trong dữ liệu và phải dò lại.
- **Chi phí**: mỗi byte ngẫu nhiên có xác suất $2/256$ phải nhân đôi, tức thêm 0.8 %. Tệ nhất là gấp đôi.
- **CRC-16**: coi payload là đa thức nhị phân, CRC là phần dư khi chia cho $x^{16}+x^{15}+x^2+1$. Lỗi bit là cộng thêm một đa thức $e(x)$, và lỗi lọt qua khi và chỉ khi $g(x)$ chia hết $e(x)$. Ba loại lỗi **chắc chắn** bị bắt:

    - *Lỗi dồn cục tới 16 bit*: $e=x^i\,b(x)$ với $b$ có bậc dưới 16. $g(0)=1$ nên $g$ không có nhân tử $x$, còn $b$ có bậc nhỏ hơn $g$ nên không chia hết.
    - *Số bit sai là số lẻ*: $g(1)=1+1+1+1=0$ trong số học nhị phân, nên $(x+1)$ là nhân tử của $g$. Số lẻ số hạng cho $e(1)=1$, không chia hết cho $(x+1)$.
    - *Hai bit sai bất kỳ*: $e=x^i(1+x^k)$. Số $k$ nhỏ nhất để $g$ chia hết $1+x^k$ là 32 767 (`crc_period` tính ra), trong khi payload dài nhất chỉ có $512\cdot8=4096$ bit. ∎

    Các lỗi ngẫu nhiên khác lọt qua với xác suất $2^{-16}$.

**Bước 5: bộ nhớ.** `rmw_microxrcedds` không gọi `malloc` cho entity. Mỗi loại là một mảng tĩnh cùng hai danh sách liên kết *rảnh* và *đang dùng*: lấy và trả $O(1)$, hết thì trả `NULL`. Kích thước đặt trong `colcon.meta` lúc biên dịch thư viện. Phiên bản repo A dùng (`micro_ros_platformio` ở commit ghi tại `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/platformio.ini:17`): 1 node, 10 publisher, 5 subscription, 1 service, 1 client, history 4. Riêng bộ đệm truyền:

$$
\underbrace{512\cdot4}_{\text{in, reliable}}+\underbrace{512\cdot4}_{\text{out, reliable}}+\underbrace{512}_{\text{out, best effort}}+\underbrace{4\cdot(512\cdot4)}_{\text{input pool}}=12\,800\ \text{B}
$$

Số hạng cuối là hàng đợi nhận, dùng **chung** cho mọi subscription, service và client. Mỗi entity chiếm nhiều nhất `depth` chỗ (KEEP_LAST), nên một topic dày khai `depth` ≥ 4 có thể chiếm hết.

**Bước 6: chỗ vẫn cấp phát động.** "micro-ROS cấp phát tĩnh" chỉ đúng một phần. Đọc mã nguồn thấy:

| Lúc nào | Cái gì |
|---|---|
| `rclc_executor_init` | Mảng handle, đúng `number_of_handles` phần tử |
| Lần `spin` **đầu tiên** | Wait set (qua `rclc_executor_prepare`) |
| `rcl_*_init` | Tên topic, cấu trúc của `rcl` |
| Message có chuỗi hoặc mảng | Người dùng tự lo |

Vậy quy tắc là: cấp phát hết ở giai đoạn khởi tạo, sau đó không cấp phát nữa. Gọi `rclc_executor_prepare` trước vòng lặp để lần spin đầu không chạm heap. Repo A trỏ mọi chuỗi và mảng của message vào vùng tĩnh (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:72-122`) nhưng dùng allocator mặc định (dòng 163) và **tạo lại toàn bộ** entity mỗi khi mất agent (dòng 146-159, 319-337). Mất kết nối hàng trăm lần thì heap có thể phân mảnh.

**Bước 7: `rclc` executor.** Khác `rclcpp` ở ba điểm:

- Không có thread, không có callback group: chạy đúng trong task gọi nó.
- **Thứ tự xác định**: handle được xét theo thứ tự `add`, không theo loại như [`rclcpp`](01_architecture_dds_tf2.md#executor).
- Mỗi subscription có **một** bản message do người dùng cấp. Chế độ `ON_NEW_DATA` chỉ gọi khi có dữ liệu mới, `ALWAYS` gọi mỗi chu kỳ (kiểu PLC).

**Bước 8: vòng đời kết nối.** Client phải tự phát hiện agent chết. Repo A dùng máy trạng thái (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:283-391`):

```mermaid
stateDiagram-v2
    direction LR
    [*] --> WaitingWifi
    WaitingWifi --> WaitingAgent: có Wi-Fi
    WaitingAgent --> Creating: ping OK (mỗi 500 ms)
    Creating --> Connected: tạo đủ entity
    Creating --> WaitingAgent: lỗi
    Connected --> Destroying: im lặng 1.5 s hoặc 3 lần đồng bộ giờ hỏng
    Destroying --> WaitingAgent
    Connected --> WaitingWifi: mất Wi-Fi
```

"Agent còn sống" được suy từ **mọi byte nhận được** (dòng 130-135), chỉ ping khi im lặng quá 100 ms (dòng 371-374). Không tốn băng thông khi đang có dữ liệu.

**Bước 9: phân chia task FreeRTOS** của repo A (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:74-79`):

| Task | Core | Ưu tiên | Stack (byte) | Khi mạng treo |
|---|---|---|---|---|
| `control`, 50 Hz | 1 | 10 | 6144 | Vẫn chạy, tự ngắt động cơ sau 500 ms |
| `microros` | 1 | 5 | 12 288 | Bị chặn tới 60 ms mỗi vòng |
| `lidar` | 0 | 4 | 6144 | Độc lập |

Điểm mấu chốt: vòng điều khiển **không bao giờ gọi** hàm micro-ROS. Hai task chỉ trao đổi qua một struct trong critical section ngắn (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/shared_state.cpp:67-78`). Trên ESP-IDF, kích thước stack tính bằng **byte**, không phải word như FreeRTOS gốc.

### 06.6.4. Mã giả và code

```text
setup:   control_task (ưu tiên cao, không đụng mạng) ; microros_task
microros_task:
    trỏ mọi chuỗi / mảng của message vào vùng tĩnh
    lặp:  chờ agent (ping) -> tạo entity, kiểm tra TỪNG mã trả về -> đồng bộ giờ
          khi còn kết nối:
              executor_spin_some(min(tới lần phát kế, 20 ms))
              đến giờ phát: chép state (critical section) -> gắn stamp lúc ĐO -> publish
              im lặng > 100 ms: ping ;  > 1.5 s: hủy entity, chờ agent lại
```

=== "Đóng khung, CRC, tách khung"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:framing"
    ```

**Đối chiếu với code gốc.** Biên dịch `stream_framing_protocol.c`: hàm `frame` cho đúng từng byte trên 500 payload chứa nhiều `7E`, `7D`. Lật bit ngẫu nhiên ở mức $10^{-3}$ và $10^{-2}$ mỗi byte: `Deframer` và code C giao đúng cùng danh sách payload trên cả 180 luồng, mất lần lượt 9 % và 51 % số khung, **không khung sai nào lọt qua**.

**Độ phức tạp.** Đóng và tách khung $O(n)$. CRC từng bit như trên tốn 8 vòng mỗi byte; bản C dùng bảng 512 byte để còn 1 phép tra.

| Tham số | Mặc định / repo A | Khi đổi |
|---|---|---|
| MTU | 512 | Lớn: ít mảnh, tốn RAM nhân với history |
| `RMW_UXRCE_STREAM_HISTORY` | 4, phải là lũy thừa của 2 | Lớn: chịu trễ mạng tốt hơn, tốn RAM |
| `RMW_UXRCE_MAX_HISTORY` | 4 | Hàng đợi nhận chung |
| Timeout publish reliable | 1000 → 30 ms | Ngắn: ít chặn, nhiều lần trả lỗi hơn nhưng message vẫn được gửi lại ở lần sau |
| `UCLIENT_MIN_HEARTBEAT_TIME_INTERVAL` | 100 ms | Ngắn: hồi phục nhanh khi mất gói. Dưới RTT: gửi thừa |
| `number_of_handles` | 1 | Phải bằng số sub + timer + service + client |

**Điều kiện thất bại**: quá số entity trong pool (`create` trả lỗi, thường bị bỏ qua); message nhận lớn hơn 2048 byte; stack thiếu; RTT quá lớn cho publish reliable.

### 06.6.5. Ví dụ số

**Đóng khung bằng tay.** Payload `80 00 7E 7D`, địa chỉ client `81`, agent `00`:

1. Trước stuffing: `7E | 81 00 | 04 00 | 80 00 7E 7D | C8 41` (CRC = `0x41C8`, byte thấp trước).
2. Payload có `7E` → `7D 5E`, `7D` → `7D 5D`.
3. Trên dây: `7E 81 00 04 00 80 00 7D 5E 7D 5D C8 41`, 13 byte cho 4 byte dữ liệu.

**Kích thước thật** (CDR đo bằng `rclpy`, gồm 4 byte encapsulation; thời gian đã tính khung và stuffing):

| Message | CDR (byte) | Số gói | Vừa best effort | 115200 baud | 921600 baud |
|---|---|---|---|---|---|
| `Odometry` | 724 | 2 | **Không** | 66.3 ms | 8.3 ms |
| `JointState`, 2 khớp | 124 | 1 | Có | 12.2 ms | 1.5 ms |
| `TFMessage`, 1 transform | 108 | 1 | Có | 10.8 ms | 1.3 ms |
| `Twist` | 52 | 1 | Có | 5.9 ms | 0.7 ms |
| `LaserScan`, 360 tia + intensity | 2944 | 6 | **Không** | 266 ms | 33 ms |

- `Odometry` nặng vì hai ma trận covariance: $2\cdot36\cdot8=576$ trong 724 byte. Repo A để `/odom` reliable vì **không còn cách nào khác** với MTU 512. Đổi sang best effort thì `rcl_publish` trả lỗi, mà code đang bỏ qua mã trả về (`ignoreResult`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:247`): topic im lặng không lời giải thích.
- `LaserScan` 6 gói > history 4: publisher reliable vẫn gửi được nhờ chờ xác nhận rồi nạp tiếp, nhưng chiếm session rất lâu. Repo A đẩy LiDAR ra một kênh UDP riêng (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:65`).
- Dữ liệu của repo A ở 30 Hz: 30.8 kB/s. Đi UART thì cần $30.8\cdot10=308$ kbaud: **268 %** của 115200, 33 % của 921600.

**Publish reliable và RTT.** Mỗi vòng phát `/odom` rồi `/tf`, mỗi lần chờ ít nhất một RTT. Để giữ 30 Hz: $2\,\text{RTT}<33$ ms, RTT < 16 ms. Khi agent im, mỗi vòng bị chặn $2\cdot30=60$ ms, lệnh `/cmd_vel` xử lý muộn chừng đó, vẫn xa mức failsafe 500 ms.

**Mất gói, đo với client và agent thật.** Client Micro XRCE-DDS (MTU 512, history 4) phát như repo A: 720 byte rồi 104 byte, 30 Hz, reliable, 900 chu kỳ, tới `micro_ros_agent` Humble. Ở giữa là một chương trình làm trễ mỗi chiều 2 ms cộng phần ngẫu nhiên trung bình 1 ms, và vứt ngẫu nhiên $p$ số gói. Chạy trên Linux, chưa phải ESP32 và Wi-Fi thật:

| $p$ | Timeout | Heartbeat | Nhịp đạt được | Publish trả lỗi (công thức) | Mỗi chu kỳ bị chặn: trung vị / 99 % / lớn nhất | `/odom` ngừng tới lâu nhất |
|---|---|---|---|---|---|---|
| 0 | 30 ms | 100 ms | 30.0 Hz | 0 % (0) | 14 / 21 / 25 ms | 39 ms |
| 1 % | 30 ms | 100 ms | 28.7 Hz | 1.9 % (2.0) | 15 / 44 / 52 ms | 85 ms |
| 5 % | 30 ms | 100 ms | 25.0 Hz | 8.2 % (9.8) | 16 / 50 / 62 ms | 172 ms |
| 1 % | 1000 ms | 100 ms | 26.4 Hz | 0 % | 15 / 128 / 237 ms | 377 ms |
| 5 % | 1000 ms | 100 ms | **16.6 Hz** | 0 % | 15 / 231 / 431 ms | 481 ms |
| 1 % | 30 ms | 10 ms | 29.4 Hz | 0.4 % | 15 / 37 / 62 ms | 76 ms |
| 5 % | 30 ms | 10 ms | 27.0 Hz | 2.8 % | 15 / 42 / 59 ms | 92 ms |

- Ở cả bảy dòng, **900/900** message của mỗi topic đều tới nơi, không trùng. "Publish trả lỗi" chỉ nghĩa là "chưa kịp xác nhận".
- Timeout 30 ms của repo A là lựa chọn đúng. Mặc định 1000 ms không trả lỗi lần nào nhưng chặn vòng lặp gần nửa giây, và `/cmd_vel` cũng phải chờ theo.
- Hạ heartbeat xuống 10 ms, vẫn lớn hơn RTT khoảng 7 ms, đưa nhịp từ 25 lên 27 Hz. Thêm `-DUCLIENT_MIN_HEARTBEAT_TIME_INTERVAL=10` vào `cmake-args` của `microxrcedds_client` trong file meta rồi build lại thư viện `[Đề xuất mới - chưa có trong repo gốc]`. Đặt thấp hơn RTT thì sinh ra gói gửi lại thừa.

**Bảo vệ bậc thang** khi mất mạng ở $t=0$: ngắt động cơ ở 0.5 s (task điều khiển), hủy session ở 1.5 s (task micro-ROS). Hai cơ chế độc lập, cái sau hỏng thì cái trước vẫn cứu được xe.

### 06.6.6. Bẫy hay gặp

- **Đổi `/tf` sang best effort cho nhẹ.** Listener của tf2 đăng ký reliable, nên publisher best effort **không khớp QoS** ([mục 01.2](01_architecture_dds_tf2.md#qos)) và không ai nhận được. Muốn nhẹ thì bỏ phát TF từ ESP32, để máy tính phát từ `/odom`.
- **`rclc_executor_init` thiếu handle.** Khai 1, thêm 2: `add` thứ hai trả lỗi. Không kiểm tra mã trả về thì callback thứ hai không bao giờ chạy.
- **Đổi `colcon.meta` nhưng không build lại thư viện.** Pool nằm trong `libmicroros.a`. Phải xóa bản đã build.
- **Nghe chuỗi mà không cấp chỗ.** `std_msgs/String` có `data.capacity = 0` thì chuỗi nhận về không có chỗ chứa. Cấp mảng tĩnh và khai `capacity` trước khi `add_subscription`.
- **Dùng chung UART với `Serial.print`.** Chữ log chen vào giữa khung. Nhờ CRC nó chỉ gây mất khung, nhưng mất rất nhiều. Đưa log sang UART khác.
- **Coi mã lỗi của `rcl_publish` là mất message rồi gửi lại.** Message cũ vẫn còn trong stream, gửi lại là gửi hai lần. Đếm số lỗi để theo dõi chất lượng mạng, đừng dùng nó để gửi lại.
- **Tin bảng mô tả CRC.** Trang tài liệu micro-ROS ghi CCITT; code dùng đa thức `0x8005` phản xạ, khởi tạo 0 (CRC-16/ARC, giá trị kiểm tra `0xBB3D`). Viết agent hoặc bộ giải mã riêng thì theo code.

### 06.6.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Muốn phát Odometry best effort qua micro-ROS. Có những cách nào?</summary>

(a) Tăng MTU lên 1024 và build lại thư viện: thêm $512\cdot(4+4+1+16)=12\,800$ byte RAM. (b) Phát message nhỏ hơn, ví dụ một `Float32MultiArray` hoặc message tự định nghĩa không có covariance, rồi ghép lại trên máy tính.

</details>

<details markdown="1">
<summary markdown="span">2. Đường UART nhiễu làm mất 1 byte ở giữa khung thứ 10. Khung 11 có nhận được không?</summary>

Có. Khung 10 thiếu 1 byte nên bộ nhận còn đang chờ khi gặp `7E` của khung 11, nó bỏ khung 10 và bắt đầu lại. Đây là lý do `7E` không được phép xuất hiện bên trong.

</details>

<details markdown="1">
<summary markdown="span">3. Vì sao không gọi rcl_publish ngay trong vòng PID cho đơn giản?</summary>

Publish reliable chặn tới 30 ms (mặc định 1000 ms) khi mạng xấu, trong khi chu kỳ PID là 20 ms. Mất Wi-Fi lúc xe đang chạy thì PID đứng, động cơ giữ duty cuối cùng.

</details>

<details markdown="1">
<summary markdown="span">4. Wi-Fi mất 3 % gói mỗi chiều, RTT 8 ms, timeout 200 ms, heartbeat 100 ms. Hai publish reliable mỗi chu kỳ 50 ms. Giữ được 20 Hz không?</summary>

Mỗi publish kẹt với xác suất $1-0.97^2=5.9$ %, mỗi lần kẹt $\min(200,\,100+8)=108$ ms. Trung bình mỗi chu kỳ chỉ bị chặn $2(0.941\cdot8+0.059\cdot108)=27.8$ ms, trông vẫn đủ. Nhưng $1-0.941^2=11.5$ % số chu kỳ có ít nhất một lần kẹt và dài hơn 108 ms: những chu kỳ đó trễ nhịp. Hạ timeout xuống 30 ms thì lần kẹt dài nhất là 60 ms, hạ thêm heartbeat thì ít trả lỗi hơn.

</details>

## 06.7. Đồng bộ giờ, encoder và PWM đều nhịp {#timing}

### 06.7.1. Tại sao cần

ESP32 bật lên với đồng hồ bằng 0, máy tính ở giờ Unix. Message mang giờ sai vài chục ms là đủ để TF nội suy sai và SLAM nhòe. Ở tầng dưới, xung encoder tới bất cứ lúc nào và vòng PID phải chạy đều. Cả ba việc đều là một câu hỏi: **con số này đo lúc nào, và sai bao nhiêu giây**.

### 06.7.2. Hình dung

Người ghi chép có đồng hồ chạy lệch. Cứ 10 s gọi điện hỏi giờ chuẩn để tính lại **độ lệch**, không vặn kim. Ghi việc gì thì ghi giờ lúc việc **xảy ra**, không phải lúc gửi thư.

```mermaid
flowchart LR
    subgraph hw["Phần cứng"]
        direction TB
        EN["xung encoder"] --> IS["ISR hoặc PCNT<br/>đếm"]
        PW["LEDC<br/>PWM 20 kHz"]
    end
    IS --> CT["task 50 Hz<br/>đọc count + esp_timer"]
    CT -->|"duty"| PW
    CT -->|"state + stamp_us"| MR["task micro-ROS"]
    OF["offset = giờ ROS - giờ ESP<br/>đo lại mỗi 10 s"] --> MR
    MR -->|"header.stamp"| R["ROS 2"]
```

### 06.7.3. Giải phẫu

**Bước 1: đo độ lệch.** Kế thừa dẫn xuất ở [mục 3.4.2 của chương LiDAR](03_lidar_deskew.md#stamps): bốn mốc thời gian, sai số bằng nửa hiệu hai chiều trễ, tối đa nửa RTT. Client XRCE lưu $\delta=\frac{(t_0+t_3)-(t_1+t_2)}2$ (giờ client trừ giờ agent) và trả $t_{ROS}=t_{ESP}-\delta$. Repo A gọi `rmw_uros_sync_session`, rồi đọc hai đồng hồ liền nhau để lưu một độ lệch duy nhất (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:221-229`).

**Bước 2: trôi.** Thạch anh lệch $d$ phần triệu thì sau $T_s$ giây từ lần đồng bộ cuối, giờ sai thêm $d\cdot10^{-6}\,T_s$. Tổng sai số:

$$
\boxed{\ \lvert\varepsilon\rvert\le\frac{\text{RTT}}2+d\cdot10^{-6}\,T_s\ }
$$

Đồng bộ dày hơn chỉ giảm số hạng sau. Khi số hạng đầu lớn hơn, đồng bộ nhiều lần rồi **chọn lần có RTT nhỏ nhất**. Đây cũng là cách bộ lọc đồng hồ của NTP làm. Lý do: gọi $d_u,d_d$ là trễ chiều lên và chiều về, không chiều nào nhanh hơn mức sàn $d_{min}$. Sai số của một lần là $\varepsilon=\frac{d_u-d_d}2$. Vì $d_u=\text{RTT}-d_d\le\text{RTT}-d_{min}$ và $d_d\ge d_{min}$, cộng thêm trường hợp đổi vai hai chiều:

$$
\boxed{\ \lvert\varepsilon\rvert\le\frac{\text{RTT}-2d_{min}}2\ }
$$

Sai số bị chặn bởi nửa phần **thừa** của RTT, không phải nửa RTT. Lần đo có RTT chạm sàn thì gần như chính xác. ∎ Trung bình thì ngược lại: nó trộn các lần tốt với những lần bị kẹt trong hàng đợi. Nếu bản thân hai mức sàn khác nhau (lên 2 ms, về 12 ms) thì còn lại sai số hệ thống $\frac12(d_{min,u}-d_{min,d})$ mà không cách chọn nào khử được.

*Khử luôn phần trôi.* Sau vài lần đồng bộ, nối các độ lệch $\delta_k$ tại giờ $t_k$ bằng một đường thẳng $\delta(t)=a+b\,t$, bình phương tối thiểu với trọng số lớn cho lần có RTT sát sàn. $b$ chính là độ trôi của thạch anh, và giữa hai lần đồng bộ thì ngoại suy theo $b$ thay vì giữ nguyên `[Đề xuất mới - chưa có trong repo gốc]`. `rmw_uros_sync_session` không trả RTT, nhưng thời gian của chính lời gọi đó, đo bằng `esp_timer_get_time`, là một ước lượng dùng được.

**Bước 3: gắn giờ ở đâu.** Giờ phải lấy ngay lúc đo. Repo A ghi `stamp_us` trong task điều khiển, cùng dòng thời gian với phép đọc encoder (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:93,245`), rồi mới đổi sang giờ ROS lúc phát (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:232`). Nhờ vậy publish bị chặn 30 ms cũng không làm stamp sai. Chưa đồng bộ thì không phát gì cả (dòng 364): đúng, vì giờ 1970 còn tệ hơn không có dữ liệu.

**Bước 4: đếm xung bằng ngắt.** Mỗi cạnh gây một ngắt, ISR đọc hai chân và tra bảng 16 ô (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/encoders.cpp:18-32`). Các điều kiện để không mất xung:

- ISR nằm trong IRAM (`IRAM_ATTR`), đọc thanh ghi trực tiếp (dòng 11-14), không gọi hàm nằm trong flash.
- Phần cứng GPIO chỉ nhớ **một** ngắt chờ cho mỗi chân. Ngắt bị che lâu hơn **một khoảng** giữa hai cạnh thì bắt đầu mất xung.
- `count_` là `int32_t` căn thẳng hàng: CPU 32 bit đọc nó trong một lệnh, không cần khóa. Số 64 bit hoặc struct thì **cần**.
- Hiệu tính bằng số học không dấu nên bộ đếm tràn vẫn đúng (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_quadrature.h:51-53`).

**Bước 5: để phần cứng đếm.** ESP32 có khối **PCNT**: đếm cạnh theo mức của chân kia, tức tự giải mã quadrature, có lọc xung nhiễu, không tốn CPU và không mất xung khi ngắt bị che. Bộ đếm chỉ 16 bit và về 0 khi chạm giới hạn, nên phải bật `accum_count` hoặc tự cộng dồn. `[Đề xuất mới - chưa có trong repo gốc]`: cả repo A dùng ngắt GPIO.

**Bước 6: jitter của chu kỳ và phép chia cho $T$.** Tốc độ $\omega=\frac{2\pi\,\Delta n}{N\,T}$. Vòng lặp thức dậy muộn $\delta T$ thì $\Delta n$ tăng theo đúng tỉ lệ. Nếu vẫn chia cho $T$ danh định:

$$
\frac{\hat\omega-\omega}\omega=\frac{\delta T}T
$$

Chia cho thời gian **đo được** thì sai số này biến mất. Repo A làm đúng: `vTaskDelayUntil` giữ nhịp trung bình, `esp_timer_get_time` cho $T$ thật (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:91-108`). `vTaskDelay` thì không: nó cộng thêm thời gian tính vào mỗi chu kỳ và trôi dần. Sai số lượng tử của encoder là chuyện khác, xem [mục 2.3](02_wheel_speed_pid.md#speed).

**Bước 7: PWM bằng LEDC.** Bộ đếm $b$ bit chạy từ 0 tới $2^b-1$ trong mỗi chu kỳ PWM, xung nhịp nguồn 80 MHz:

$$
\boxed{\ f_{pwm}\cdot2^b\le80\ \text{MHz}\ },\qquad \Delta_{duty}=2^{-b}
$$

$f_{pwm}$ (Hz) là tần số PWM, $\Delta_{duty}$ là bước nhỏ nhất của duty (0 đến 1).

Phần cứng tự tạo xung, nên jitter của CPU chỉ làm **duty mới có hiệu lực muộn**, không làm méo dạng xung. Repo A chặn cấu hình sai ngay lúc biên dịch bằng `static_assert` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/motor_driver.cpp:10-11`), kẹp duty, và đổi `NaN` thành 0 (dòng 48-60).

**Bước 8: thời gian đáp ứng xấu nhất.** Task điều khiển có thời gian tính $C$, bị chặn tối đa $B$ bởi critical section dài nhất, bị ngắt $j$ (chu kỳ nhỏ nhất $T_j$, dài $C_j$) chen vào:

$$
R=C+B+\sum_j\Big\lceil\frac R{T_j}\Big\rceil C_j
$$

Giải bằng lặp từ $R=C$. Cần $R$ nhỏ hơn chu kỳ. Công thức chỉ ra hai việc nên làm: giữ critical section ngắn ($B$) và ISR ngắn ($C_j$).

### 06.7.4. Mã giả và code

```text
ISR (IRAM):     đọc A, B từ thanh ghi ; count += bảng[prev, curr] ; không log, không float, không khóa
task 50 Hz:     vTaskDelayUntil ; now = esp_timer ; dt = now - prev
                delta = int32(count - prev_count) ; w = delta * 2 pi / (N dt)
                PID ; ledcWrite ; state.stamp_us = now ; critical section { shared = state }
task micro-ROS: mỗi 10 s: sync ; offset = epoch_nanos - esp_timer * 1000
                header.stamp = state.stamp_us * 1000 + offset
```

=== "Lọc đồng hồ"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:clock"
    ```

=== "Mất xung khi ngắt bị che"

    ```python title="docs/scripts/perception_microros.py"
    --8<-- "docs/scripts/perception_microros.py:isr"
    ```

| Tham số | Repo A | Ghi chú |
|---|---|---|
| Chu kỳ đồng bộ giờ | 10 s; 1 s khi vừa hỏng | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:63` |
| Tần số PID | 50 Hz | Phải nhanh hơn 5 đến 10 lần động cơ |
| PWM | 20 kHz, 10 bit | Trên ngưỡng nghe, bước 0.1 % |
| Ưu tiên | điều khiển 10, micro-ROS 5, LiDAR 4 | Càng cần đúng giờ càng cao |
| Tiết kiệm điện Wi-Fi | tắt (`WiFi.setSleep(false)`) | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/main.cpp:128`; bật thì gói đến bị giữ lại chờ lần thức kế tiếp |

**Độ phức tạp.** ISR $O(1)$; tải CPU bằng số cạnh mỗi giây nhân thời gian mỗi ngắt.

**Điều kiện thất bại**: encoder độ phân giải cao trên trục động cơ (chưa qua hộp số) đếm bằng ngắt; ghi flash khi đang chạy (che ngắt hàng ms); đường mạng bất đối xứng.

### 06.7.5. Ví dụ số

**Sai giờ.** RTT 6 ms (giả định), thạch anh 50 ppm, đồng bộ mỗi 10 s: $\lvert\varepsilon\rvert\le3+0.5=3.5$ ms. RTT áp đảo, nên đồng bộ mỗi 1 s chỉ cải thiện còn 3.05 ms. Xe quay 0.4 rad/s, tia LiDAR 3 m:

| Stamp muộn | Lệch góc | Lệch ở 3 m |
|---|---|---|
| 5 ms | 0.11° | 6 mm |
| 30 ms (gắn giờ sau khi publish bị chặn) | 0.69° | 36 mm |
| 100 ms | 2.29° | 120 mm |

**Bốn cách ước lượng độ lệch giờ.** Mô phỏng 20 lần, mỗi lần 10 phút: trễ mỗi chiều 1 ms cộng phần mũ trung bình 2 ms, 5 % số gói bị kẹt thêm 20 đến 80 ms, thạch anh trôi 30 ppm, đồng bộ mỗi 10 s. Sai số tính ngay **trước** lần đồng bộ kế tiếp, lúc tệ nhất:

| Cách | Trung vị | 95 % dưới | Tệ nhất |
|---|---|---|---|
| Một lần trao đổi (repo A) | 0.82 ms | **22.2 ms** | 39.7 ms |
| Trung bình 8 lần | 1.24 ms | 5.9 ms | 12.8 ms |
| Chọn RTT nhỏ nhất trong 8 | 0.33 ms | 0.9 ms | 1.6 ms |
| Như trên, thêm đường thẳng qua 8 lần đồng bộ | **0.13 ms** | 0.4 ms | 0.9 ms |

Trung vị của cách đầu trông ổn. Nhưng cứ 20 lần đồng bộ thì một lần để lại sai số hơn 20 ms suốt 10 giây, và trong 10 giây đó mọi stamp của `/odom` đều lệch. Tám lần trao đổi tốn khoảng $8\cdot7=56$ ms mỗi 10 s.

**Tải ngắt của repo A.** 200 xung mỗi vòng bánh, một kênh, ngắt cả hai cạnh: 400 cạnh/vòng. Ở 0.2 m/s: $\omega=0.2/0.055=3.64$ rad/s, $3.64/2\pi\cdot400=232$ ngắt/s mỗi bánh. Ở tốc độ lớn nhất 15 rad/s, dùng đủ hai kênh và hai bánh: 3820 ngắt/s. Giả định 3 µs mỗi ngắt (chưa đo): 1.1 % CPU.

**Khi nào mất xung** (mô phỏng, ngắt bị che ngẫu nhiên 0.1 % số lần):

| Encoder | Khoảng giữa hai cạnh | Che 100 µs | Che 2 ms |
|---|---|---|---|
| Bánh, 143 vòng/phút, 200 xung ×4 | 524 µs | 0 % | 0.2 % |
| Trục động cơ, 6000 vòng/phút, 500 xung ×4 | 5 µs | 1.8 % | **32 %** |

Hàng đầu: ngắt GPIO là đủ, repo A chọn đúng. Hàng sau: bắt buộc PCNT.

**Jitter.** PID 50 Hz, thức muộn 1 ms, chia cho $T$ danh định: tốc độ sai 5 %. PID tưởng xe chạy nhanh hơn và giảm ga sai. Muộn 50 µs: 0.25 %, không đáng kể.

**LEDC.** 20 kHz × $2^{10}$ = 20.5 MHz, đạt. 11 bit: 41 MHz, đạt. 12 bit: 81.9 MHz, **không thể**. 1 kHz cho phép 16 bit.

**Đáp ứng xấu nhất**, số giả định: $C=200$ µs, $B=10$ µs, ngắt encoder 3 µs mỗi 262 µs. Lặp: $R=210\to210+\lceil210/262\rceil\cdot3=213\to213$. Task xong sau 0.21 ms trong chu kỳ 20 ms.

### 06.7.6. Bẫy hay gặp

- **Dùng `rmw_uros_epoch_nanos()` lúc publish làm stamp.** Đó là giờ gửi, không phải giờ đo.
- **Quên `header.stamp` khi chưa đồng bộ.** Giờ bằng 0: TF, `message_filters` và Nav2 lặng lẽ bỏ mọi message.
- **Đếm số lần ISR gặp chuyển trạng thái cấm rồi không nhìn.** Repo A đếm `errors_` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/encoders.cpp:29-31`) và in ra: số này tăng là đang mất xung hoặc dây nhiễu.
- **Chế độ một kênh.** Chiều quay lấy từ **lệnh**, không phải từ encoder. Bị đẩy lùi khi lệnh tiến thì odometry cộng sai dấu.
- **Critical section dài.** `portENTER_CRITICAL` tắt ngắt trên core đó. Không `printf`, không tính toán bên trong.
- **`pulseIn` trong vòng chính.** Firmware repo C chờ sonar tới 15 ms (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:85-89`). Tác giả bù bằng cách tính bước servo theo thời gian thật. Với PID thì không chấp nhận được.

### 06.7.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Mạng có chiều lên 2 ms, chiều về 12 ms. Độ lệch giờ ước lượng sai bao nhiêu? Trung bình 100 lần có hết sai không?</summary>

Sai $(d_u-d_d)/2=-5$ ms. Không: đây là sai số hệ thống, trung bình chỉ khử phần ngẫu nhiên.

</details>

<details markdown="1">
<summary markdown="span">2. Muốn PWM 25 kHz. Độ phân giải lớn nhất?</summary>

$80\cdot10^6/25\cdot10^3=3200$, $\log_2 3200=11.6$: 11 bit, bước 0.05 %.

</details>

<details markdown="1">
<summary markdown="span">3. PCNT 16 bit, encoder 2000 xung/vòng ×4, động cơ 3000 vòng/phút. Phải đọc nhanh nhất bao lâu một lần để hiệu 16 bit có dấu không nhập nhằng?</summary>

$2000\cdot4\cdot50=400\,000$ đếm/s. Hiệu có dấu tới 32 767: $32767/400000=82$ ms. Vòng 50 Hz (20 ms) là đủ.

</details>

<details markdown="1">
<summary markdown="span">4. Bốn lần trao đổi giờ có RTT 6, 31, 5 và 12 ms. Mỗi chiều không thể nhanh hơn 2 ms. Dùng lần nào, sai tối đa bao nhiêu?</summary>

Lần thứ ba: $\lvert\varepsilon\rvert\le(5-2\cdot2)/2=0.5$ ms. Lần 31 ms có thể sai tới 13.5 ms. Lấy trung bình cả bốn là để lần tệ nhất kéo kết quả đi.

</details>

## 06.8. Chọn thuật toán và giao thức {#choose}

### 06.8.1. Tại sao cần

Phần lớn dự án thất bại không vì chọn thuật toán kém, mà vì chọn thứ cần dữ kiện mình không có: PBVS khi chưa hiệu chuẩn, reliable khi mạng hay rớt.

### 06.8.2. Hình dung

```mermaid
flowchart LR
    Q1{"Có mô hình 3D<br/>hoặc marker?"}
    Q1 -->|có| Q2{"Đã hiệu chuẩn<br/>camera, hand-eye?"}
    Q1 -->|"không,<br/>có depth"| D["Mask + depth + PCA<br/>+ lọc pose"]
    Q1 -->|"không,<br/>chỉ RGB"| I["IBVS một điểm<br/>+ Z từ động học"]
    Q2 -->|"tốt"| P["PnP + RANSAC<br/>rồi PBVS hoặc MoveIt"]
    Q2 -->|"kém"| H["IBVS 4 điểm<br/>dạy đích bằng tay"]
    H -->|"xoay quanh trục<br/>quang trên 90°"| L["Lai 2½D hoặc<br/>chia đích trung gian"]
```

### 06.8.3. Giải phẫu

**Thị giác:**

| Bài toán | Chọn | Khi nào đổi |
|---|---|---|
| Hiệu chuẩn camera | Zhang + LM, 15 đến 30 ảnh | Góc rộng trên 120°: mô hình fisheye |
| Pose từ marker phẳng | Homography hoặc IPPE, so hai nghiệm | Marker nhỏ, xa: bảng nhiều marker |
| Pose từ nhiều điểm 3D | RANSAC với P3P, rồi EPnP + Gauss–Newton | Trên 60 % cặp sai: cải thiện khâu ghép cặp trước |
| Hand-eye | Park–Martin, rồi tinh chỉnh theo trạm | $\chi^2\gg1$: hiệu chuẩn động học tay cùng lúc |
| Điều khiển, hiệu chuẩn kém | IBVS | Xoay lớn quanh trục quang: ma trận trung bình hoặc 2½D |
| Điều khiển, cần đường thẳng | PBVS | FOV hẹp: 2½D |
| Vật không có mô hình | Mask + depth + PCA | Vật tròn: bỏ bậc quay không quan sát được |
| Pose rung | Kalman + gate + đếm | Vật chạy trên 2 cm/s: thêm vận tốc vào trạng thái |

**Tốn bao nhiêu CPU.** Đo trên một nhân Xeon 2.8 GHz, OpenCV 5.1 một luồng, ảnh 640×480, trung vị. Cột cuối là số lần mỗi giây ở camera 30 Hz:

| Khối | OpenCV | Python trong sách | Chạy lúc nào |
|---|---|---|---|
| Giải nén JPEG 70 kB | 1.8 ms | | 30 Hz |
| Khử méo cả ảnh màu (bảng tra sẵn) | 1.4 ms | | 30 Hz, bỏ được nếu chỉ khử méo điểm |
| Tìm marker ArUco (một marker, nền trơn) | 2.2 ms | | 30 Hz |
| Pose marker, IPPE 4 góc | 0.02 ms | | 30 Hz |
| EPnP 50 điểm | 0.05 ms | 1.5 ms | 30 Hz |
| RANSAC 50 điểm, 20 / 40 / 60 % sai | 0.8 / 3.2 / 23 ms | 15 / 33 / 68 ms | 30 Hz |
| Mask 4400 px + depth → pose | | 0.9 ms | 30 Hz |
| Một bước lọc pose | | 0.06 ms | 30 Hz |
| Một bước IBVS, 4 điểm | | 0.06 ms | 30 Hz |
| Hiệu chuẩn camera, 10 / 25 ảnh | 16 / 37 ms | 162 / 532 ms | Một lần |
| Hand-eye 12 trạm, tinh chỉnh | 1.3 đến 4.2 ms | 33 ms | Một lần |
| YOLO, GPU | 13 ms (lời tác giả repo C) | | 18.5 Hz |

Chuỗi marker trọn vẹn (giải nén, tìm, IPPE, lọc, IBVS) khoảng 4 ms, tức 12 % một nhân ở 30 Hz. Chỉ mạng nhận dạng mới cần GPU. Hiệu chuẩn không bao giờ là vấn đề tốc độ. RANSAC thì có: thời gian của nó phụ thuộc chất lượng ghép cặp, nên phải đặt trần số lần thử.

**Theo phần cứng:**

| Phần cứng | RAM | Đặt ở đó | Không đặt ở đó |
|---|---|---|---|
| ESP32 không PSRAM | 520 kB SRAM; micro-ROS cần từ 25 kB | Encoder, PWM, PID 50 Hz đến 1 kHz, failsafe, đồng bộ giờ | Ảnh: một khung 640×480 xám đã 307 kB, màu 922 kB |
| ESP32 có camera và PSRAM | vài MB PSRAM | Chụp và phát JPEG (khoảng 70 kB mỗi khung), gắn giờ chụp | Nhận dạng, PnP |
| Máy tính nhúng ARM (Pi, Jetson Nano) | Tiến trình Python + OpenCV tìm marker chiếm 54 MB (đo trên x86, chưa tính ROS 2) | Marker, PnP, IBVS, lọc pose, agent. Chậm hơn bảng trên vài lần (ước lượng, chưa đo) | YOLO cỡ lớn trên CPU |
| PC có GPU | trên 4 GB, tính cả mạng | YOLO, segmentation, độ sâu, MoveIt | Vòng khớp cần nhịp cứng |

**Theo môi trường thật:**

| Môi trường | Hỏng cái gì | Làm gì |
|---|---|---|
| Vật bóng, trong suốt | Độ sâu có lỗ hoặc sai có hệ thống | Bỏ depth ở vùng đó: marker, hoặc PnP trên mô hình |
| Marker xa hoặc nhỏ | Lật pháp tuyến | Cạnh $a\ge Z\sqrt{6\sigma/(f\sin\varphi)}$ ([mục 06.2](#pnp)) |
| Băng tải 0.1 m/s | Bộ lọc trễ 15 mm, gate bỏ gần nửa số khung | Vận tốc trong trạng thái, bù trễ ảnh ([mục 06.5](#pose6d)) |
| Đèn yếu, camera di chuyển | Ảnh nhòe, góc sai có hướng | Giảm thời gian phơi sáng, tăng đèn; dừng rồi mới chụp khi hiệu chuẩn |
| Camera lắp trên tay rung, va chạm | $\mathbf X$ đổi mà không ai biết | Chạy lại phép thử đường vít và $\chi^2$ định kỳ ([mục 06.3](#hand-eye)) |
| Wi-Fi đông, mất 5 % gói | Publish reliable còn 25 Hz, giờ lệch hơn 20 ms | Timeout 30 ms, heartbeat 10 ms, lọc RTT nhỏ nhất; quá 5 % thì đi dây |
| Dây UART dài, động cơ gần | Lỗi bit | Khung có CRC-16; giao thức ASCII phải thêm checksum |

**Giao thức giữa vi điều khiển và ROS 2:**

| | micro-ROS qua UDP (repo A) | micro-ROS qua UART | Serial tự định nghĩa + `ros2_control` (repo C) | UDP tự định nghĩa (LiDAR repo A) |
|---|---|---|---|---|
| Hợp với | Robot di động không dây | Bo mạch cắm USB cạnh máy tính | Vòng khớp có `hardware_interface` | Dữ liệu dày, một chiều |
| Trễ | Theo Wi-Fi, có đuôi dài | Đều, theo baud | Đều, theo baud | Theo Wi-Fi |
| Kiểm lỗi | UDP checksum, stream reliable | CRC-16, stream reliable | Repo C **không có** | UDP checksum |
| Đồng bộ giờ | Có sẵn | Có sẵn | Tự làm | Tự làm |
| RAM trên MCU | Từ 25 kB: đệm 12.8 kB và stack 12 kB | Như bên trái | Một dòng ký tự | Một gói |
| Rủi ro chính | Mất Wi-Fi: cần failsafe cục bộ | Log chen vào khung | Bit lật thành số khác mà vẫn hợp lệ | Mất gói |

**QoS cho từng loại topic trên MCU:** cảm biến nhỏ và dày → best effort. Message trên 500 byte → reliable (bắt buộc với MTU 512) kèm timeout ngắn. Lệnh vận tốc → best effort **và** timeout ở phía nhận. Lệnh phải tới nơi (đổi chế độ, xóa lỗi) → service.

### 06.8.4. Quy trình chọn

1. Viết ra sai số cho phép tại đầu kẹp (mm, độ) và trễ cho phép (ms).
2. Tính ngân sách: $Z/f$ mm mỗi px, $Z\delta$ do hand-eye, $\omega\tau d$ do trễ. Cái lớn nhất là cái phải sửa trước.
3. Tính số byte mỗi giây của mọi topic trên MCU, so với baud hoặc với RTT.
4. Rút dây mạng khi robot đang chạy trên giá đỡ. Bánh phải dừng.

### 06.8.5. Ví dụ số

**Ngân sách sai số cho repo C**, gắp ở $Z=0.176$ m:

| Nguồn | Tính | Sai số |
|---|---|---|
| Hộp YOLO rung 3 px (giả định) | $3\cdot0.176/764$ | 0.7 mm |
| Dùng $f=600$ thay vì 764, vật lệch tâm 100 px | mục 06.1 | 6.3 mm |
| Camera nghiêng sai 3° (đo từ ảnh) | $0.176\cdot0.0524$ | 9.2 mm |
| Vai võng 2° | ghi trong cấu hình của repo | 8 mm |

IBVS với ảnh đích được dạy tại chỗ khử được dòng 2 và 3 ở mặt phẳng ngang. Suy ra IBVS là lựa chọn hợp lý khi camera chưa hiệu chuẩn hand-eye. Muốn chuyển sang MoveIt với pose 6D thì phải trả món nợ 9 mm trước, theo [mục 06.3](#hand-eye).

**Lật một bit trong giao thức ASCII** của repo C: `J,0.50,...` thành `J,4.50,...` chỉ cần đảo 1 bit (`0`=`0x30` thành `4`=`0x34`). Dòng vẫn đủ 6 số nên được chấp nhận (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:173-187`). Thêm 2 ký tự checksum ở cuối dòng là đủ chặn `[Đề xuất mới - chưa có trong repo gốc]`.

### 06.8.6. Bẫy hay gặp

- **Chuyển repo C sang micro-ROS "cho hiện đại".** Vòng khớp qua `ros2_control` cần đọc và ghi đồng bộ trong một chu kỳ. micro-ROS thêm agent và DDS vào giữa. Thứ repo C thiếu là checksum, không phải DDS.
- **Đo trễ bằng trung bình.** Đuôi phân phối mới làm robot giật. Ghi lại giá trị ở mức 99 % và lớn nhất.
- **Sửa thuật toán trước khi sửa hình học.** Bộ lọc không cứu được một camera nghiêng sai 3°.

### 06.8.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Cánh tay công nghiệp chính xác 0.05 mm, camera cố định trên trần, vật có mô hình CAD. Chọn gì?</summary>

Eye-to-hand: hiệu chuẩn $\mathbf T_{bc}$ với bàn cờ gắn trên tay (nhớ nghịch đảo $\mathbf T_{bg}$). PnP + RANSAC, đi bằng MoveIt. Không cần servoing vì camera không lại gần hơn khi tay tiến tới.

</details>

<details markdown="1">
<summary markdown="span">2. Bo ESP32 phát IMU 200 Hz (message 324 byte CDR) qua UART 460800 baud. Đủ không?</summary>

Mỗi message: $324-4+8+4+7=339$ byte, cộng 0.8 % stuffing là 342 byte. $200\cdot342\cdot10=684$ kbaud > 460.8. Không đủ. Dùng 921600 (74 %), hoặc bỏ covariance (72 byte ×3), hoặc hạ xuống 100 Hz.

</details>

## Nguồn

**Code và cấu hình đã đọc hoặc chạy**

- Repo A: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:30-406`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:19-172`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/encoders.cpp:11-79`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/motor_driver.cpp:10-68`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:34-79`.
- Repo C: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:1-91`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:182-264`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/target_selector.py:31-103`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/shape.py:8-23`, `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:1-205`.
- [Micro XRCE-DDS Client](https://github.com/eProsima/Micro-XRCE-DDS-Client) commit `6fe3511`: biên dịch cả thư viện với MTU 512 cho phép đo mất gói; đọc `stream_framing_protocol.c`, `output_reliable_stream.c`, `write_access.c`, `session.c`. [rmw_microxrcedds](https://github.com/micro-ROS/rmw_microxrcedds) nhánh `humble`: đọc `rmw_publish.c`, `memory.c`, `types.h`. [rclc](https://github.com/ros2/rclc) nhánh `humble`: đọc `executor.c`. [micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio) đúng commit repo A dùng: đọc `colcon.meta` và lớp transport.
- Phép đo mất gói: image `microros/micro-ros-agent:humble`. Nhánh `ros2` của client, nhánh mà `micro_ros_platformio` tải về, cũng có heartbeat mặc định 100 ms.
- Thư viện đối chiếu: [OpenCV](https://opencv.org/) 5.1.

**Bài báo và tài liệu, chỉ tra qua trích đoạn, chưa đọc toàn văn.** Công thức trong chương được dẫn xuất lại và kiểm tra bằng test:

- Z. Zhang, [A Flexible New Technique for Camera Calibration](https://www.microsoft.com/en-us/research/?p=145334), IEEE TPAMI 22, 2000.
- V. Lepetit, F. Moreno-Noguer, P. Fua, [EPnP: An Accurate O(n) Solution to the PnP Problem](https://link.springer.com/doi/10.1007/s11263-008-0152-6), IJCV 81, 2009. T. Collins, A. Bartoli, [IPPE](https://github.com/tobycollins/IPPE).
- R. Haralick, C. Lee, K. Ottenberg, M. Nölle, [Review and analysis of solutions of the three point perspective pose estimation problem](https://www.haralick.org/journals/three_point_perspective.pdf), IJCV 13, 1994: tổng quan các lời giải P3P từ Grunert 1841.
- R. Tsai, R. Lenz, *A new technique for fully autonomous and efficient 3D robotics hand/eye calibration*, IEEE T-RA 5, 1989. F. Park, B. Martin, *Robot sensor calibration: solving AX = XB on the Euclidean group*, IEEE T-RA 10, 1994. Cả hai tra qua các bài viết sau: [Strobl, Hirzinger 2006](https://www.robotic.dlr.de/fileadmin/robotic/stroblk/publications/strobl_2006iros.pdf), [arXiv 2311.12655](https://arxiv.org/pdf/2311.12655).
- H. Chen, [A screw motion approach to uniqueness analysis of head-eye geometry](https://mlanthology.org/cvpr/1991/chen1991cvpr-screw), CVPR 1991: hai bất biến của đường vít.
- E. Malis, F. Chaumette, S. Boudet, [2½D visual servoing](https://www.irisa.fr/lagadic/publi/publi/Malis99a-eng.html), IEEE T-RA 15(2), 1999. E. Malis, [Improving vision-based control using efficient second-order minimization techniques](https://researchr.org/publication/Malis04), ICRA 2004: ma trận tương tác trung bình.
- F. Chaumette, S. Hutchinson, [Visual servo control, Part I: Basic approaches](https://hal.archives-ouvertes.fr/inria-00350283), IEEE RAM 13(4), 2006. F. Chaumette, [Potential problems of stability and convergence in image-based and position-based visual servoing](https://www.irisa.fr/lagadic/publi/publi/Chaumette97a-eng.html), 1998. H. Michel, P. Rives, [Singularities in the determination of the situation of a robot effector from the perspective view of 3 points](https://hal.archives-ouvertes.fr/inria-00074822), 1993.
- [Micro XRCE-DDS: transport](https://micro-xrce-dds.readthedocs.io/en/v2.2.1/transport.html), [micro-ROS: cấu hình RMW](https://micro.ros.org/docs/tutorials/advanced/microxrcedds_rmw_configuration), [micro-ROS: executor](https://micro.ros.org/docs/tutorials/programming_rcl_rclc/executor).
- D. Mills, [Clock Filter Algorithm](https://www.eecis.udel.edu/~mills/ntp/html/filter.html), tài liệu NTP: chọn mẫu có trễ nhỏ nhất.
- Espressif, [PCNT](https://docs.espressif.com/projects/esp-idf/en/v5.1.1/esp32/api-reference/peripherals/pcnt.html), [LEDC](https://docs.espressif.com/projects/esp-idf/en/v5.2.4/esp32/api-reference/peripherals/ledc.html), tài liệu ESP-IDF.
