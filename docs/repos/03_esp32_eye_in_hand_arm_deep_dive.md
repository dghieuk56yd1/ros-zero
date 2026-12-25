# Repo 3. Tay máy có camera ở cổ tay (`esp32-eye-in-hand-arm-ros2-humble`)

!!! abstract "Bước 19/21 · Tầng 5: Ba robot thật"
    - **Cần có trước**: động học tay máy ([Bước 8](../book/02_kinematics_dynamics.md)), camera và IBVS ([Bước 12](../book/06_perception_microros.md)).
    - **Học xong làm được**: đi theo một điểm ảnh từ camera tới góc servo và tính sai số từng khâu.
    - **Nối sang bước sau**: đã biết điểm yếu của cả ba robot. Tầng 6 lấy chiếc xe ở Bước 17 ra nâng cấp.

Tay 5 trục servo hobby, camera USB gắn ở cổ tay, YOLO tìm vật, IBVS kéo vật về đúng pixel rồi hạ xuống gắp. Robot thật đã gắp được chai nằm (nhật ký của tác giả), dù file URDF đặt camera lệch cỡ 3 cm và tiêu cự trong repo sai 21 %. Trang này giải thích **vì sao nó vẫn chạy**, chỗ nào sai số tự triệt tiêu, và chỗ nào không.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: `kinematics.py`, `ibvs.py`, `planner.py` gốc của repo, nối vào mô hình của MoveIt Servo, `joint_trajectory_controller`, firmware và servo, qua [`repo_c_ibvs_lab.py`](../scripts/repo_c_ibvs_lab.py). `motion.h` của firmware được biên dịch bằng g++ để đối chiếu.
    - **Chỉ đọc code**: firmware, `ros2_control`, mã nguồn MoveIt Servo nhánh `humble`, thư viện `ESP32Servo` 3.0.5.
    - **Lời tác giả repo**: mọi số đo trên robot thật (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md`). Repo không có thống kê tỉ lệ gắp.
    - **Giả định của tôi**: trễ camera 90 ms, hằng số thời gian servo 40 ms, nhiễu tâm vật 0.7 px, servo hoàn hảo ngoài nấc PWM. Chưa đo.

```bash
python3 docs/scripts/repo_c_ibvs_lab.py          # khoảng 40 giây; hoặc từng mục: servo budget pwm frames focal singular range gain grasp handeye
python3 -m pytest -q docs/scripts/test_repo_c_ibvs_lab.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [Bản kiểm kê, mục 4](../00_audit_inventory.md#c-weak) | C-01 đến C-09 | Hệ quả định lượng, độ phân giải PWM, nguyên nhân "Servo chạy 1/4 tốc độ" |
| [Mục 02.1 đến 02.6](../book/02_kinematics_dynamics.md#fk) | FK, Jacobian, DLS, IK giải tích của chính tay này | Cách repo dùng chúng |
| [Mục 06.3](../book/06_perception_microros.md#hand-eye) | $AX=XB$, Tsai-Lenz, Park-Martin | Áp cho tay 5 trục với servo 10 bit |
| [Mục 06.4](../book/06_perception_microros.md#servoing) | Ma trận tương tác, IBVS và PBVS | Vòng kín thật, có Servo và firmware |
| [MuJoCo 04](../mujoco/04_sim_to_real_sysid.md#delay) | Trễ và ổn định | Trễ của chuỗi này |

**Ký hiệu chung**: $\mathbf q\in\mathbb R^5$ (rad) góc khớp, $f$ (px) tiêu cự, $Z$ (m) độ sâu dọc trục quang, $(x,y)$ tọa độ ảnh chuẩn hóa (không đơn vị), ${}^A\mathbf T_B$ pose của khung $B$ trong khung $A$.

## R3.1. Kiến trúc hệ thống thực tế {#architecture}

**Tại sao cần.** Trong repo có **hai đường điều khiển** cùng tới servo: MoveIt Servo cho chuyển động theo ảnh, và quỹ đạo cho chuyển động theo kế hoạch. Biết lúc nào dùng đường nào mới biết giới hạn nào đang có hiệu lực.

```mermaid
flowchart TB
    CAM["Camera USB<br/>640×480 MJPEG"] -->|/camera/image_raw/compressed| YT["yolo_tracker_node<br/>YOLOv8s + ByteTrack"]
    YT -->|"/vision/target, khoảng 18 Hz"| IB["ibvs_node, 30 Hz<br/>máy trạng thái"]
    US["HC-SR04"] -->|"R, 20 Hz"| HW
    IB -->|"JointJog, đã nhân 3.5"| SV["MoveIt Servo<br/>34 ms"]
    SV -->|JointTrajectory| JTC["joint_trajectory_controller<br/>50 Hz"]
    IB -->|"quỹ đạo: SEARCH, REACH, LIFT, PLACE"| JTC
    JTC --> HW["ArmSerialHardware"]
    HW -->|"J, 50 byte × 50 Hz"| FW["ESP32<br/>smooth_step 100 Hz"]
    FW -->|"S: góc đã LỆNH, không phải góc thật"| HW
    FW -->|"PWM 50 Hz, 10 bit"| SRV["6 servo hobby"]
    HW -->|"/joint_states = chính lệnh vừa gửi"| IB
    HW -->|/joint_states| SV
```

Chuỗi khung tọa độ, tất cả đều **tĩnh** trừ 5 khớp:

```mermaid
flowchart TB
    b["base_link"] -->|j1 yaw| l1 -->|j2 pitch| l2 -->|j3 pitch| l3 -->|j4 roll| l4 -->|j5 pitch| l5["link5"]
    l5 -->|"z +0.100"| t["tool0"]
    l5 -->|"(−0.045, 0, 0.031)<br/>ước lượng từ ảnh chụp"| c["camera_link"]
    c -->|"rpy(−π/2, 0, −π/2)"| o["camera_optical_frame"]
```

Đích của một chu kỳ gắp (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:29-41`):

```mermaid
stateDiagram-v2
    direction TB
    [*] --> SEARCH_GOTO
    SEARCH_GOTO --> SEARCH_SWEEP: tới nơi, chưa thấy vật
    SEARCH_GOTO --> ALIGN: thấy vật
    SEARCH_SWEEP --> ALIGN: thấy vật
    ALIGN --> APPROACH: lệch dưới 0.03 trong 10 nhịp
    APPROACH --> TWIST: đúng độ sâu
    TWIST --> REACH: xoay cổ tay theo vật
    REACH --> GRASP: hạ mù 11 cm
    GRASP --> LIFT: chờ 1 s
    LIFT --> PLACE
    PLACE --> SEARCH_GOTO: mở kẹp
```

**Chỗ code lệch chú thích**: `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/include/config.h:40-48` ghi joint4 là pitch, joint5 là roll. URDF ngược lại (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:178-186`). Test `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/test/test_ibvs.py` dùng cấu hình cũ này nên xanh mà không kiểm robot hiện tại.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Trên sơ đồ, `/joint_states` cho biết tay thật đang ở đâu không?</summary>

Không. Khi controller đang chạy, `read()` chép **chính lệnh vừa gửi** vào trạng thái (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:315-326`). Dòng `S` từ ESP32 cũng chỉ là góc nó đang ra lệnh (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:224-232`) và chỉ được dùng trước khi kích hoạt. Servo hobby không báo vị trí. Servo kẹt, võng hay tuột bánh răng đều không hiện trên topic này.
</details>

## R3.2. Giải phẫu thuật toán từng module {#modules}

| Module | File | Code làm gì | Sai số so với lý thuyết hoặc thực tế |
|---|---|---|---|
| FK | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:70-82` | nhân ma trận theo URDF | $10^{-17}$ về số học, cm về tham số |
| Jacobian | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:84-99` | sai phân tiến, $\varepsilon=10^{-6}$ | cỡ $10^{-6}$, đủ dùng |
| Ma trận tương tác | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:22-28` | đúng công thức chuẩn | phụ thuộc $Z$ ước lượng |
| Luật IBVS | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:51-72` | DLS, trọng số, co theo khớp nhanh nhất | dùng $\mathbf L$ hiện tại |
| Độ sâu | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:226-246` | tia cắt mặt bàn | sai theo $f$, võng, trễ |
| REACH | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:35-72` | đường thẳng 4 mm, DLS 8 vòng | chạy hở, không nhìn ảnh |
| Hiệu chuẩn hand-eye | **không có** | số ước từ ảnh chụp trong URDF | xem [R3.2.1](#handeye) |
| Làm mượt | `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/include/motion.h:7-24` | hình thang vận tốc | đúng |
| PWM | `ESP32Servo` | 10 bit mặc định | **1.76° mỗi nấc**, xem [R3.2.5](#pwm) |

### R3.2.1. Chuỗi eye-in-hand: transform tĩnh, chưa hiệu chuẩn {#handeye}

**Tại sao cần.** Muốn đổi "vật ở pixel (405, 335)" ra "vật ở đâu trên bàn", phải biết camera gắn vào `link5` ở đâu. Sai ở đây cộng thẳng vào mọi phép đo.

**Giải phẫu.** Repo không giải $AX=XB$. URDF ghi hằng số `cam_x`, `cam_z` với chú thích là ước từ ảnh (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:32-40`). README đặt hiệu chuẩn vào mục "Nâng cao". Khi mọi góc bằng 0:

$$
{}^{tool0}\mathbf T_{cam}=\begin{bmatrix}0&1&0&-0.045\\-1&0&0&0\\0&0&1&-0.069\\0&0&0&1\end{bmatrix}
$$

Trục quang song song với trục kẹp ($z$ trùng $z$), camera nằm sau 45 mm và cao hơn đầu kẹp 69 mm.

**Bằng chứng ngay trong repo rằng con số này sai.** Tác giả đặt kẹp 11 cm thẳng trên chai rồi đọc pixel: $(405,335)$, tức lệch tâm ảnh $(85.7,\,95.4)$ px (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:13`). Vật nằm trên trục kẹp, cách `tool0` 0.11 m, nên trong khung quang theo URDF nó phải ở

$$
\mathbf p_{\text{URDF}}=(0,\ 0.045,\ 0.100+0.110-0.031)=(0,\ 0.045,\ 0.179)\ \text{m}
$$

còn theo pixel dạy với $f=764$:

$$
\mathbf p_{\text{pixel}}=\frac{0.179}{764}(85.7,\ 95.4,\ 764)=(0.020,\ 0.022,\ 0.179)\ \text{m}
$$

Hai điểm này phải trùng nhau. Chúng lệch **20 mm sang ngang và 23 mm theo trục còn lại**. Nói theo góc: camera thật xoay cỡ 6.4° và 7.0° so với URDF, hoặc dịch từng ấy mm, hoặc cả hai. Một phép dạy không tách được hai khả năng, cần $AX=XB$.

```python title="docs/scripts/repo_c_ibvs_lab.py"
--8<-- "docs/scripts/repo_c_ibvs_lab.py:taught"
```

**Vì sao robot vẫn gắp trúng?** Vì IBVS không dùng ${}^{tool0}\mathbf T_{cam}$ để tính **đích**. Đích là pixel đã dạy, mà pixel đó đã chứa sẵn mọi sai lệch lắp ráp. ${}^{tool0}\mathbf T_{cam}$ chỉ vào Jacobian (hướng đi, không phải điểm dừng) và vào độ sâu. Đổi lại, dạy một điểm chỉ đúng cho **một** chiều cao và **một** loại vật.

**Nếu làm $AX=XB$ trên tay này thì được bao nhiêu?** Đã chạy: 15 ảnh bàn cờ quanh tư thế tìm, nhiễu bàn cờ 0.3° và 1 mm, $\mathbf A$ tính từ góc **ra lệnh**, camera thấy góc **thật**:

| Điều kiện | Sai số xoay | Sai số tịnh tiến |
|---|---|---|
| PWM 16 bit, không võng | 0.60° | 2.9 mm |
| như trên, khóa joint4 ở 0 | 0.90° | 4.5 mm |
| như trên, 30 ảnh, có joint4 | 0.42° | 1.9 mm |
| PWM 10 bit (firmware hiện tại) | **2.33°** | 5.2 mm |
| PWM 10 bit, vai võng 2° | 2.06° | 5.9 mm |

Đọc bảng này theo hai ý. Một: ngay cả hiệu chuẩn tệ nhất (5.9 mm) vẫn tốt hơn hiện trạng (30 mm) năm lần. Hai: **sửa PWM trước rồi hãy hiệu chuẩn**, vì nấc 1.76° đi thẳng vào $\mathbf A$. Cho joint4 xoay trong lúc chụp, vì các trục còn lại đều là pitch hoặc yaw và chỉ kích thích được hai hướng quay.

```python title="docs/scripts/repo_c_ibvs_lab.py"
--8<-- "docs/scripts/repo_c_ibvs_lab.py:handeye"
```

### R3.2.2. Từ pixel tới độ sâu {#depth}

**Tại sao cần.** Ảnh một camera không cho độ sâu. Code thay bằng hiểu biết: vật nằm trên bàn, ở cao độ đã biết $h$.

**Giải phẫu.** Tia qua pixel $(u,v)$ trong khung quang là $\mathbf r=\bigl(\frac{u-c_x}{f},\frac{v-c_y}{f},1\bigr)$. Đổi sang `base_link` bằng ${}^{b}\mathbf R_c(\mathbf q)$, cắt mặt phẳng $z=h$:

$$
Z=\frac{h-p_{c,z}}{\bigl[{}^{b}\mathbf R_c\,\mathbf r\bigr]_z}
$$

$p_{c,z}$ là độ cao camera (m). Thành phần thứ ba của $\mathbf r$ bằng 1 nên nghiệm chính là độ sâu dọc trục quang.

**Sai số do $f$** (đã chạy, tư thế tìm, camera cao 221 mm):

| Pixel | $f=764$ (đã hiệu chuẩn) | $f=600$ (đang commit) | Lệch |
|---|---|---|---|
| tâm ảnh | 211.6 mm | 211.6 mm | 0 |
| (405.7, 335.4), điểm dạy | 203.5 mm | 201.3 mm | −1.0 % |
| (320, 100), mép trên | 224.9 mm | 228.8 mm | +1.7 % |

$f$ sai 21 % chỉ làm độ sâu sai 1 %, vì camera nhìn gần thẳng xuống. Nếu dùng cách đo theo bề rộng vật (`fx * object_width / w`, nhánh dự phòng) thì sai số sẽ là đúng 21 %.

**Sai số do trễ**: code ghép pixel **cũ** với $\mathbf q$ **hiện tại** (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:182-190`, dùng giờ nhận chứ không dùng `header.stamp`). Header của ảnh có sẵn trong message (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:187-192`) nhưng bị bỏ qua.

### R3.2.3. Luật điều khiển IBVS {#ibvs}

**Hình dung.** Nhìn vật lệch phải thì đẩy camera sang phải cho tới khi vật về đúng chỗ. Ma trận tương tác nói "camera nhích thế này thì pixel chạy thế kia", Jacobian nói "khớp quay thế này thì camera nhích thế kia". Nhân lại rồi đảo ngược.

**Giải phẫu**, đúng như `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:51-72`:

$$
\dot{\mathbf q}=-\lambda\,\bigl(\mathbf W\mathbf L\mathbf J_c\bigr)^{+}_{\mu}\,\mathbf W\,\mathbf e,\qquad
\mathbf A^{+}_{\mu}=\mathbf A^\top(\mathbf A\mathbf A^\top+\mu^2\mathbf I)^{-1}
$$

$\mathbf e=(x-x^\star,\,y-y^\star,\,Z-Z^\star)$, $\lambda=0.5$ s⁻¹, $\mu=0.03$, $\mathbf W=\operatorname{diag}(1,1,0)$ khi ALIGN và $\mathbf I$ khi APPROACH, $\mathbf J_c\in\mathbb R^{6\times4}$ vì joint4 bị khóa. Đích có dịch 25 mm về phía đế:

$$
y^\star=\frac{95.4}{f}-\frac{0.025}{0.176}
$$

Số hạng thứ hai **không** chia cho $f$, nên khi $f$ sai, đích lệch đi: với $f=600$, $y^\star=0.017$, với $f=764$, $y^\star=-0.017$. Đổi ra mm trên bàn: $0.034\cdot0.176=6$ mm. Đó là phần không tự triệt tiêu.

**Có gần kỳ dị không?** Giá trị kỳ dị (singular values) của $\mathbf W\mathbf L\mathbf J_c$, đã chạy:

| Tư thế | $\sigma_1$ | $\sigma_2$ | $\sigma_3$ | Tỉ lệ giữ lại sau DLS ở $\sigma_3$ |
|---|---|---|---|---|
| Tìm vật | 1.72 | 1.08 | 0.161 | 96.7 % |
| Trước khi gắp, 0.23 m | 1.74 | 1.63 | 0.207 | 97.9 % |

$\sigma_3$ nhỏ vì hàng $Z$ có đơn vị mét còn hai hàng kia không đơn vị, không phải vì tay gần kỳ dị. $\mu=0.03$ gần như không ảnh hưởng. An toàn trong vùng làm việc này.

**Giới hạn khớp mới là vấn đề.** Tư thế tìm có joint5 ở 1.45 rad, giới hạn 1.571 rad. Đã chạy với vật đặt ở các khoảng cách khác nhau:

| Khoảng cách tới đế | Kết quả | joint5 cách giới hạn | Kẹp nghiêng khỏi phương đứng |
|---|---|---|---|
| 0.17 m | **không hội tụ, đứng mãi** | 4.3° | |
| 0.19 m | được, 3.0 s | 4.5° | 9.5° |
| 0.23 m | được, 2.7 s | 13.8° | 15.7° |
| 0.27 m | được, 6.6 s | 25.6° | 22.9° |

Ở 0.17 m, `avoid_limits` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:31-48`) loại joint5 ra, ba khớp còn lại không đủ giảm sai số độ sâu. ALIGN và APPROACH **không có thời gian chờ tối đa** (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:478-517`), nên tay đứng yên vô hạn trên một vật vẫn nhìn thấy rõ.

### R3.2.4. Vì sao Servo chỉ chạy một phần tư tốc độ {#servo-ratio}

**Tại sao cần.** Tác giả đo thấy tay chạy chậm khoảng 4 lần so với lệnh, ghi đúng nguyên nhân là "Servo lọc và đọc lại bước của chính nó", rồi chữa bằng `jog_scale: 3.5` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:11`). Chú thích đó chưa cho biết con số 4 từ đâu ra. Không tính được thì không biết khi nào nó đổi.

**Hình dung.** Mỗi 34 ms, Servo hỏi "tay đang ở đâu", cộng một bước nhỏ rồi ra lệnh. Câu trả lời tới trễ nên luôn là vị trí cũ. Bước tiếp theo vì vậy đè lên một phần bước trước.

**Giải phẫu.** Trong mã Humble, `internalServoUpdate` bắt đầu mỗi chu kỳ từ **trạng thái đo được**, cộng $\delta=\dot q\,T_s$, rồi cho qua bộ lọc Butterworth bậc nhất hệ số $c=1.5$:

$$
x_k=y_{k-1-n}+\delta,\qquad y_k=\frac{x_k+x_{k-1}-(1-c)\,y_{k-1}}{1+c}
$$

$n$ là độ trễ của `/joint_states` tính bằng chu kỳ. Ở tốc độ đều, mỗi chu kỳ $y$ tăng $p$. Thay $y_{k-1}=y-p$, $x_k=y-(1+n)p+\delta$, $x_{k-1}=x_k-p$ vào:

$$
(1+c)y=2y-2(1+n)p+2\delta-p-(1-c)(y-p)
$$

Các số hạng $y$ triệt tiêu, còn $p\,(2+2n+c)=2\delta$. Vậy

$$
\boxed{\ \frac{p}{\delta}=\frac{1}{1+n+c/2}=\frac{1}{1.75+n}\ }
$$

**Ví dụ số** (đã chạy với đủ lịch của controller 50 Hz, Servo 34 ms):

| Trễ `/joint_states` | Tốc độ thật / lệnh | Nhân 3.5 thành |
|---|---|---|
| 0 | 1/2.97 | 1.18 |
| 20 ms | 1/3.41 | 1.03 |
| 30 ms | **1/3.80** | 0.92 |
| 50 ms | 1/4.22 | 0.83 |

Khớp với "khoảng 1/4" tác giả đo. Hệ quả: **hệ số khuếch đại vòng kín phụ thuộc vào độ trễ của một topic**. Máy bận hơn thì tay chậm hơn, máy nhanh hơn thì tay nhanh hơn 18 %.

```python title="docs/scripts/repo_c_ibvs_lab.py"
--8<-- "docs/scripts/repo_c_ibvs_lab.py:servo_ratio"
```

!!! note "Singularity threshold không có tác dụng ở đây"
    `servo.yaml` đặt ngưỡng kỳ dị 17 và 30 (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/servo.yaml:30-31`). Trong `servo_calcs.cpp` nhánh `humble`, phép giảm tốc gần kỳ dị chỉ có trong nhánh Twist. IBVS gửi `JointJog`, đi nhánh khác. Hai con số này không bảo vệ gì. Giới hạn khớp và vận tốc thì vẫn có hiệu lực.

### R3.2.5. Từ góc ra PWM: nấc 1.76° {#pwm}

**Tại sao cần.** Đây là giới hạn chính xác lớn nhất của tay, và nó nằm trong một hằng số mặc định của thư viện.

**Giải phẫu.** `write_servo` tính micro giây rồi cắt thành số nguyên (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:79-83`), tức nấc 1 µs hay 0.09°. Nhưng `ESP32Servo` 3.0.5 mặc định bộ đếm **10 bit** cho chu kỳ 20 ms (`DEFAULT_TIMER_WIDTH 10`), và firmware không gọi `setTimerWidth`:

$$
\Delta t=\frac{20\,000}{2^{10}}=19.53\ \mu\text{s},\qquad
\Delta\theta=\frac{19.53}{2000/180}=1.758°
$$

**Ví dụ số** (đã chạy): một nấc của joint2 ở tư thế gắp dịch đầu kẹp $0.0307\ \text{rad}\cdot0.238\ \text{m}=7.3$ mm.

| Độ rộng bộ đếm | Nấc góc | 95 % sai số đầu kẹp dưới |
|---|---|---|
| 10 bit (hiện tại) | 1.758° | 14.5 mm |
| 12 bit | 0.440° | |
| 16 bit | 0.027° | **0.85 mm** |

Con số 14.5 mm gồm cả phần lệch trung bình do cắt xuống (floor), phần này được hấp thụ một phần khi hiệu chuẩn điểm 0. Độ phân tán còn lại 1.7 đến 2.6 mm mỗi trục thì không.

```diff title="firmware/esp32_arm_controller/src/main.cpp"
+    servos[i].setTimerWidth(16);          // trước attach(); 0.027° mỗi nấc thay cho 1.76°
     servos[i].attach(SERVOS[i].pin, ...);
```

Diff này là `[Đề xuất mới - chưa có trong repo gốc]`, suy từ mã nguồn thư viện, **chưa** nạp vào ESP32. Servo hobby có vùng chết riêng cỡ 2 đến 5 µs (0.2° đến 0.5°), nên lợi ích thật dừng ở đó.

```python title="docs/scripts/repo_c_ibvs_lab.py"
--8<-- "docs/scripts/repo_c_ibvs_lab.py:pwm"
```

### R3.2.6. Hạ mù và gắp {#reach}

`plan_line` chia 11 cm thành đoạn 4 mm, mỗi đoạn lặp DLS 8 lần với ràng buộc vị trí và một ràng buộc mềm giữ góc chúc (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:35-72`). `time_path` gán thời gian theo $s(\tau)=3\tau^2-2\tau^3$, vận tốc đỉnh $1.5\,d/T$ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:132-151`). Cả đoạn này chạy **hở**: không nhìn ảnh, không biết servo có theo kịp không.

Sau đó kẹp đóng theo góc cho trước của từng loại vật và chờ 1 s (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:527`). Không dòng điện, không công tắc, không kiểm tra lại bằng ảnh. Gắp trượt thì robot vẫn mang không khí tới chỗ thả.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Camera bị va, lệch thêm 5°. IBVS còn gắp trúng không?</summary>

Không: pixel đã dạy không còn ứng với vị trí cũ. Vòng kín vẫn hội tụ đẹp, về **sai chỗ**. Phải dạy lại hoặc hiệu chuẩn lại.
</details>

<details markdown="1">
<summary markdown="span">`jog_scale` bằng 3.5 đúng trên laptop A. Chuyển sang Raspberry Pi chậm hơn thì sao?</summary>

Trễ `/joint_states` tăng, tỉ số giảm, tay chậm hơn. Không nguy hiểm nhưng `align_cycles` và thời gian chu kỳ đổi theo.
</details>

<details markdown="1">
<summary markdown="span">Vì sao tăng độ phân giải ảnh không cải thiện độ chính xác gắp?</summary>

Một pixel ở $Z=0.18$ m là 0.24 mm. Sai số PWM là 7 mm mỗi nấc, sai số lắp camera 20 đến 30 mm. Pixel không phải nút thắt.
</details>

## R3.3. Hệ tọa độ, QoS, tần số và đồng bộ thời gian {#frames-time}

**Quy ước**

| Kiểm tra | Kết quả |
|---|---|
| REP-103: khung quang $z$ ra trước, $x$ phải, $y$ xuống | đúng, qua `rpy(−π/2, 0, −π/2)` |
| Hậu tố `_optical_frame` | đúng |
| Đơn vị rad, m trên topic; độ chỉ ở giao thức serial nội bộ | đúng |
| TF do `robot_state_publisher` phát | đúng, nhưng `ibvs_node` **không dùng TF**, tự tính FK từ URDF |
| `header.stamp` của ảnh | có, bị bỏ qua ở `ibvs_node` |
| Bàn trong planning scene | không có |

Tự tính FK thay vì hỏi TF tránh được lỗi `ExtrapolationException`, đổi lại mất khả năng tra "tay ở đâu **lúc chụp ảnh**". Đó chính là thứ cần để bù trễ.

**QoS**: ảnh, `camera_info` và `/ultrasonic/range` dùng `sensor_data` (best effort), mất khung thì lấy khung sau, đúng. `/vision/target` và `/joint_states` reliable depth 10. `/robot_description` latched. `yolo_tracker_node` chỉ xử lý **khung mới nhất** (timer 5 ms), nên GPU chậm không làm hàng đợi dài ra. Đây là thiết kế tốt.

**Chuỗi trễ** từ lúc vật dịch tới lúc servo quay:

| Khâu | Nhịp | Trễ trung bình | Nguồn |
|---|---|---|---|
| Phơi sáng, USB, giải nén MJPEG | 18.5 Hz thực | 27 ms chờ khung + khoảng 60 ms | nhật ký (nhịp), giả định (60) |
| YOLO và ByteTrack | | 13 ms | nhật ký |
| `ibvs_node` | 30 Hz | 17 ms | đọc code |
| Lọc jog EMA 0.35 | 30 Hz | 62 ms | $T(1-\alpha)/\alpha$ |
| MoveIt Servo | 34 ms | 17 ms | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/servo.yaml:13` |
| Controller và serial | 50 Hz, dòng J 4.3 ms | 14 ms | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml` |
| `smooth_step` | 100 Hz | 5 ms | `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:208-222` |
| Khung PWM kế tiếp | 50 Hz | 10 ms | phần cứng |
| Servo | $\tau\approx40$ ms | 40 ms | giả định |
| **Tổng** | | **khoảng 265 ms** | |

**Trễ này có đáng ngại không?** Vòng kín gần như một bộ tích phân $\lambda_e/s$ với $\lambda_e=0.5\cdot3.5\cdot0.263=0.46$ s⁻¹. Dự trữ pha với trễ $T_d$ là $90°-\lambda_eT_d\cdot57.3°=90°-7°=83°$. Dư rất nhiều: tay đang chạy **chậm hơn cần thiết** cỡ 4 lần. Đã chạy, vật cách 0.25 m, lệch ngang 5 cm:

| `jog_scale` | ALIGN + APPROACH | Vọt lố |
|---|---|---|
| 3.5 (hiện tại) | 6.7 s | 0 |
| 7 | 3.3 s | 0.3 % |
| 14 | 2.6 s | 30 % |
| 14, có bù trễ bằng `header.stamp` | **1.8 s** | 5 % |

**Băng thông serial**: dòng `J` 50 byte × 50 Hz = 2500 B/s, chiều về 2660 B/s, trên 11 520 B/s của 115 200 baud. Dùng 23 %. Không nghẽn. Trong 15 ms `pulseIn` chặn, tối đa 173 byte dồn vào bộ đệm 256 byte, không tràn.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao bù trễ cần lưu lịch sử góc khớp chứ không chỉ cần biết độ trễ?</summary>

Pixel ứng với pose camera **lúc chụp**. Phải lấy $\mathbf q$ tại thời điểm đó để dựng điểm trên bàn, rồi chiếu điểm ấy về camera hiện tại. Biết trễ 200 ms mà không có $\mathbf q(t-0.2)$ thì không làm được bước đầu. Trong ROS 2, việc này là `lookup_transform("base_link", "camera_optical_frame", msg.header.stamp)`.
</details>

## R3.4. Lỗi tiềm ẩn, nút thắt và trường hợp biên {#faults}

| # | Lỗi | Vị trí | Hậu quả | Loại |
|---|---|---|---|---|
| 1 | PWM 10 bit mặc định | `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:79-83`, `ESP32Servo` | 7 mm mỗi nấc ở vai | đã chạy mô hình |
| 2 | ALIGN, APPROACH không có timeout | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:478-517` | vật gần hơn 0.18 m: tay đứng mãi | đã chạy |
| 3 | Camera pose ước lượng | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:32-40` | lệch 20 và 23 mm | tính từ số liệu repo |
| 4 | $f=600$ thay vì 764 đang commit | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/wrist_camera.yaml` | lệch thêm khoảng 6 mm hướng kính | đã chạy |
| 5 | Vai võng 2° | `_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:253` | đầu kẹp thấp 7.7 mm | lời tác giả |
| 6 | Không xác nhận đã gắp | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:527` | mang không khí đi thả | đọc code |
| 7 | Rút cáp serial, `read()` vẫn trả OK | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:309-333` | controller chạy tiếp, chỉ có log | đọc code |
| 8 | Gói `J` không checksum, dùng `atof` | `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:165-188` | một ký tự hỏng thành một góc khác | đọc code |
| 9 | Watchdog chỉ canh `controller_manager` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:336-358` | `ibvs_node` chết, tay giữ lệnh cuối | đọc code |
| 10 | Bàn không có trong planning scene | C-06 | chỉ còn `min_tool_z` bảo vệ | đọc code |
| 11 | Camera và tấm xanh không có collision | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:219-228` | MoveIt cho phép camera đâm vào tay hoặc bàn | đọc code |
| 12 | `rot_log` kỳ dị ở 180° | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:24-31` | chỉ ảnh hưởng nếu dùng lại cho hand-eye | đọc code |

**Hai lỗi bù nhau.** Đã chạy 10 vật ngẫu nhiên từ 0.215 đến 0.25 m, camera đặt đúng chỗ đã dạy:

| Cấu hình | Sai hướng kính | Sai ngang | Cao độ đầu kẹp |
|---|---|---|---|
| Như repo: $f=600$, 10 bit, võng 2° | +3.9 ± 2.0 mm | +2.9 ± 2.6 mm | 18.0 ± 1.1 mm |
| $f=764$, 10 bit, võng 2° | −4.0 ± 2.6 mm | +3.2 ± 2.8 mm | 17.2 ± 1.3 mm |
| $f=764$, **16 bit**, võng 2° | +2.3 ± 1.5 mm | −0.6 ± 0.5 mm | **13.2 ± 0.4 mm** |
| $f=764$, 16 bit, đã bù võng | +1.0 ± 2.6 mm | +0.3 ± 0.6 mm | 20.6 ± 0.3 mm |

Cao độ mong muốn là 20 mm. PWM 10 bit cắt xuống làm mọi góc nhỏ đi trung bình 0.88°, **nâng** đầu kẹp khoảng 4 mm (17.2 so với 13.2), che bớt 7.7 mm võng. Nâng PWM lên 16 bit mà không bù võng thì đầu kẹp hạ từ 17 xuống 13 mm, gần mặt bàn hơn. **Phải sửa hai thứ cùng lúc.** Trên robot thật, phần lệch trung bình có thể đã nằm trong hiệu chuẩn điểm 0, nên hãy đo lại cao độ sau mỗi bước.

**Đã kiểm tra, không phải lỗi**: tràn bộ đệm UART (173 < 256 byte); `millis()` tràn sau 49.7 ngày (trừ kiểu không dấu); giật khi khởi động lại (NVS và RTC lưu tư thế, `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:123-159`); vượt giới hạn khớp ở ESP32 (kẹp lại ở `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:51-59`).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Bạn nạp firmware 16 bit và ngay lần chạy đầu kẹp chạm bàn. Firmware mới sai chỗ nào?</summary>

Không sai. Nó bỏ đi một sai số có hướng nâng tay lên, làm lộ sai số võng. Đặt `min_tool_z` lên 0.028 tạm thời, đo lại điểm 0 của từng servo, rồi thêm bù võng.
</details>

## R3.5. Lộ trình nâng cấp 3 cấp độ {#roadmap}

Mọi mục V1, V2 là `[Đề xuất mới - chưa có trong repo gốc]`.

| Mảng | Baseline | V1, sửa nhanh | V2, chuyên sâu |
|---|---|---|---|
| PWM | 10 bit | `setTimerWidth(16)` | servo bus có phản hồi vị trí (STS3215) |
| Võng | không bù | cộng $\delta_2=k\,\cos(\cdot)$ theo mô-men tĩnh | mô hình trọng lực đầy đủ ([mục 02.7](../book/02_kinematics_dynamics.md#dynamics)) |
| Nội tham số | $f=600$ | commit file đã hiệu chuẩn, `image_proc` khử méo | tự hiệu chuẩn định kỳ |
| Hand-eye | ước từ ảnh chụp | `easy_handeye2` với ChArUco, 20 đến 30 ảnh có joint4 | tối ưu đồng thời hand-eye và điểm 0 khớp |
| Trễ | bỏ qua | TF tại `header.stamp`, `jog_scale` 14 | dự đoán bằng Kalman trên vật chuyển động |
| Servo | chia 4 rồi nhân 3.5 | tự tích phân lệnh, gửi thẳng JTC | MPC trên khớp với giới hạn cứng |
| Dừng khi kẹt | không | timeout 15 s ở ALIGN và APPROACH | chọn lại tư thế tìm theo vùng làm việc |
| Xác nhận gắp | không | nhìn lại sau LIFT: vật còn ở vị trí cũ là trượt | đo dòng servo kẹp |

### R3.5.1. V1, bù trễ ảnh

**Toán thay đổi.** Với $t_0$ là `header.stamp`:

$$
{}^b\mathbf p={}^b\mathbf T_c(\mathbf q(t_0))\,Z\,\mathbf r(u,v),\qquad
{}^c\mathbf p(t)={}^b\mathbf T_c(\mathbf q(t))^{-1}\,{}^b\mathbf p
$$

rồi dùng ${}^c\mathbf p(t)$ thay cho pixel đo. Mô phỏng tra $\mathbf q$ sớm hơn `header.stamp` thêm 50 ms, vì tay thật chạy sau lệnh cỡ đó và servo không báo vị trí. Con số này phải đo trên robot. **File**: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:182-190` và `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:254-264`. **Lợi ích đo trong mô phỏng**: 6.7 → 1.8 s cho ALIGN và APPROACH. **Chi phí**: một lần FK và một deque 1 s.

### R3.5.2. V1, bỏ vòng đọc lại của Servo

Tự tích phân $\mathbf q^{cmd}_{k+1}=\mathbf q^{cmd}_k+\dot{\mathbf q}\,T$ và gửi `JointTrajectory` một điểm, giống cách `follow_path` đang làm. Tỉ số tốc độ thành đúng 1, `jog_scale` về 1. **Mất gì**: kiểm tra va chạm 10 Hz và giới hạn khớp của Servo. Phải tự kẹp giới hạn (đã có `avoid_limits`) và giữ bàn, camera trong một bộ kiểm tra khác. Nếu chưa làm được phần đó thì giữ Servo.

### R3.5.3. V1, bù võng

Mô-men tĩnh ở vai $\tau_2=g\sum_i m_i\,x_i(\mathbf q)$, với $x_i$ (m) là khoảng cách ngang từ trục vai tới trọng tâm khâu $i$. Servo hobby có độ cứng $K_s$, góc võng $\delta_2=\tau_2/K_s$. Chỉ cần **một** hằng số $k$ khớp từ 3 đến 5 tư thế:

$$
q_2^{cmd}=q_2-k\,x_{\text{tool}}(\mathbf q)
$$

**Ví dụ số**: võng 2° ở $x_{\text{tool}}=0.22$ m cho $k=0.0349/0.22=0.159$ rad/m. Ở 0.15 m phải bù 1.36°.

### R3.5.4. V2, tối ưu đồng thời

Gộp sai lệch điểm 0 của 5 khớp $\boldsymbol\delta$ và $\mathbf X$ vào một bài toán bình phương tối thiểu:

$$
\min_{\mathbf X,\mathbf Y,\boldsymbol\delta}\sum_i\bigl\lVert\log\bigl(\mathbf Y^{-1}\,\mathbf T_{fk}(\mathbf q_i+\boldsymbol\delta)\,\mathbf X\,\mathbf B_i\bigr)\bigr\rVert^2_{\boldsymbol\Sigma}
$$

17 ẩn, mỗi ảnh cho 6 phương trình. $\delta_1$ không quan sát được (xoay cả đế lẫn bàn cờ cho cùng ảnh), phải cố định. Cách giải từng bước có ở [mục 06.3](../book/06_perception_microros.md#hand-eye). Chi phí: vài giây trên laptop, làm một lần sau mỗi lần tháo lắp.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Thứ tự nào đúng: hand-eye trước hay PWM 16 bit trước?</summary>

PWM trước. Hand-eye lấy $\mathbf A$ từ góc ra lệnh, nấc 1.76° làm sai số xoay tăng từ 0.60° lên 2.33°.
</details>

<details markdown="1">
<summary markdown="span">Vì sao tăng `jog_scale` lên 14 mà không bù trễ là ý tồi?</summary>

Vọt lố 30 %. Vòng kín vẫn hội tụ nhưng vật có thể ra khỏi khung hình lúc camera đang ở thấp, và trạng thái máy quay về SEARCH_GOTO.
</details>

## R3.6. Giao thức đo và so sánh {#benchmark}

**Tại sao cần.** Repo chưa có con số tỉ lệ gắp nào. Không có mốc thì không biết một bản sửa làm tốt lên hay chỉ đổi sang một kiểu trượt khác.

| Metric | Định nghĩa | Bài chạy | Hiện có |
|---|---|---|---|
| Tỉ lệ gắp | số lần vật còn trong kẹp ở PLACE chia số lần thử, kèm khoảng Wilson 95 % | 5 vị trí × 3 hướng × 4 lần = 60 | chưa có trong repo |
| Sai số đặt đầu kẹp | thước cặp từ tâm vật tới tâm kẹp trước khi đóng | cùng 60 lần | mô phỏng: 2 đến 5 mm |
| Cao độ đầu kẹp | thước lá dưới ngón kẹp | 5 vị trí | mô phỏng: 18 mm |
| Cycle time | SEARCH_GOTO tới SEARCH_GOTO | trung vị | khoảng 30 s, trong mô phỏng của tác giả (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:258`) |
| Vọt lố và settling của $e_x$, $e_y$ | `step_metrics` trên `/ibvs/state` và log | bước 5 cm | bảng ở [R3.3](#frames-time) |
| Lặp lại | độ lệch chuẩn vị trí kẹp khi về cùng một pose từ hai phía | 20 lần | |
| Hz, jitter của `/vision/target`, `/joint_states` | `bench_metrics.py jitter` | 5 phút | 18.5 Hz, 50 Hz |
| Trễ đầu cuối | LED sáng trong khung hình, đo tới lúc servo quay, quay 240 fps | 20 lần | ước 265 ms |

**Cách chạy lặp lại được:**

1. In một tờ giấy lưới A3, dán lên bàn, đánh dấu 5 vị trí từ 0.19 đến 0.27 m và 3 hướng 0°, 45°, 90°.
2. Trộn thứ tự ngẫu nhiên bằng một seed cố định, ghi seed vào log.
3. Ghi bag, để chạy lại phần nhận dạng mà không cần robot:

    ```bash
    ros2 bag record -o grasp01 /camera/image_raw/compressed /camera/camera_info /vision/target /joint_states /ibvs/state /tf /tf_static
    ```

4. Mỗi lần ghi một dòng CSV: vị trí, hướng, thành công, sai số, thời gian.
5. Báo cáo `success_interval(ok, n)`. Ví dụ 52 trên 60 là 87 %, khoảng 76 đến 93 %.

!!! warning "Bẫy"
    Kiểm tra "thấy vật ở PLACE" bằng chính bộ YOLO đang cần đánh giá sẽ đếm sót lỗi của nó. Chấm bằng mắt hoặc bằng cân đặt ở chỗ thả.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Bản cũ gắp 17/20, bản mới 19/20. Đã đủ để nói bản mới tốt hơn chưa?</summary>

Chưa. Khoảng Wilson 95 % của 17/20 là 64 đến 95 %, của 19/20 là 76 đến 99 %, chồng lên nhau gần hết. Hãy so sai số liên tục (mm) trước: nó cần ít lần thử hơn nhiều so với đếm trúng trượt.
</details>

## R3.7. Kiểm chứng chéo trên MuJoCo {#mujoco}

[`mujoco_robots.py`](../scripts/mujoco_robots.py) đã dựng cảnh từ chính URDF này, kèm camera ở `camera_optical_frame` ([MuJoCo 01.9](../mujoco/01_mjcf_modeling_urdf2mjcf.md#robots)). Riêng cho robot này cần thêm:

| Chi tiết của robot thật | Cách mô phỏng | Sai nếu bỏ qua |
|---|---|---|
| PWM 10 bit | cho góc lệnh qua `through_pwm` trước khi ghi `ctrl` | sai số 0, kết luận IBVS đủ chính xác |
| Quán tính trong URDF là số giả $10^{-4}$ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:78`) | cân từng khâu, hoặc `repair_inertia` | võng và rung không có nghĩa |
| Servo không phản hồi | `/joint_states` lấy từ **lệnh**, không lấy từ `qpos` | twin biết võng, robot thật thì không |
| Võng vai 2° | giảm `kp` của joint2 tới khi võng đúng 2° ở 0.22 m | đầu kẹp đúng 20 mm trong mô phỏng, chạm bàn ngoài đời |
| Camera thật lệch URDF | dịch site camera theo (−20, +23, 0) mm, giữ URDF gốc cho bộ điều khiển | không thấy sai số hand-eye |
| $f=764$ | `fovy = 2·atan(240/764) = 34.9°`, trong script hiện dùng 600 | ảnh rộng hơn thật |
| Trễ 265 ms | hàng đợi ảnh, `delay` của actuator ([MuJoCo 04.3](../mujoco/04_sim_to_real_sysid.md#delay)) | tăng gain tùy ý vẫn ổn định |
| Ngón kẹp và vật | `condim=4`, `solref`, `impratio` như [MuJoCo 02.5](../mujoco/02_physics_contacts_solvers.md#friction) | vật trượt khỏi kẹp |

**Nguyên tắc quan trọng nhất**: twin phải có **hai mô hình**. Bộ điều khiển dùng URDF của repo (sai). Vật lý dùng tham số thật (đúng). Dùng chung một mô hình thì mọi sai số hiệu chuẩn biến mất và mô phỏng luôn thành công. Lớp `Robot` trong script làm đúng việc này: `cam` là mô hình của bộ điều khiển, `true_camera` là thế giới.

**Thứ tự kiểm chứng:**

1. Chạy `repo_c_ibvs_lab.py grasp`, lấy phân bố sai số.
2. Dựng cùng cảnh trong MuJoCo với các chi tiết ở bảng trên. Phân bố phải khớp trong 2 mm.
3. Đo robot thật 20 lần. Sai số hướng kính lệch thì xem hand-eye, sai số cao độ lệch thì xem võng, sai số ngang lệch thì xem điểm 0 của joint1.
4. Chỉ sau khi ba bên khớp mới thử `jog_scale` 14 trong twin rồi mới lên robot.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Twin gắp thành công 100 %, robot thật 60 %. Liệt kê ba thứ twin đang làm hộ bạn.</summary>

Biết đúng vị trí camera, có góc khớp thật thay vì góc lệnh, và phát hiện vật không bao giờ trượt. Tắt từng cái một, cái nào làm tỉ lệ rơi nhiều nhất là việc phải làm trước trên robot thật.
</details>

## Nguồn

- F. Chaumette, S. Hutchinson, *Visual Servo Control, Part I*, IEEE RAM, 2006.
- F. Park, B. Martin, *Robot Sensor Calibration: Solving AX = XB on the Euclidean Group*, IEEE TRA, 1994.
- MoveIt Servo, nhánh `humble`, `servo_calcs.cpp`: <https://github.com/moveit/moveit2/blob/humble/moveit_ros/moveit_servo/src/servo_calcs.cpp>
- ESP32Servo 3.0.5, `ESP32Servo.h`: <https://github.com/madhephaestus/ESP32Servo/blob/3.0.5/src/ESP32Servo.h>
- `easy_handeye2`: <https://github.com/marcoesposito1988/easy_handeye2>
