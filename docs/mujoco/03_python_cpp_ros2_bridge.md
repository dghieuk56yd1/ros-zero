# MuJoCo 03. Python, C++ và cầu nối ROS 2

!!! abstract "Bước 15/21 · Tầng 4: Mô phỏng"
    - **Cần có trước**: [Bước 13](01_mjcf_modeling_urdf2mjcf.md), executor và QoS ([mục 01.3](../book/01_architecture_dds_tf2.md#executor)).
    - **Học xong làm được**: phát `/scan`, `/odom`, `/clock` từ MuJoCo để RViz và SLAM Toolbox đọc như robot thật.
    - **Nối sang bước sau**: mô phỏng đã nói tiếng ROS 2. Bước 16 hỏi: tin nó được tới đâu?

SLAM Toolbox của repo A không biết và không cần biết phía sau `/scan` là LDS-006 hay `mj_multiRay`. Trang này biến một file MJCF thành thứ mà phần mềm ROS 2 có sẵn không phân biệt được với robot thật: đúng topic, đúng đơn vị, đúng frame, và quan trọng nhất là **đúng mốc thời gian**.

!!! info "Mức kiểm chứng"
    - **Đã chạy trên ROS 2 Humble, Ubuntu 22.04, Python 3.10, MuJoCo 3.17.0** (container, card đồ họa giả lập bằng phần mềm): [`mujoco_ros2_bridge_template.py`](../scripts/mujoco_ros2_bridge_template.py) với xe mẫu, URDF repo A, URDF repo C; `mujoco_ros2_control` build từ nguồn (commit `1a86b19`, MuJoCo 4.2.0) với `controllers.yaml` **nguyên bản** của repo C và với [`mujoco_diff_drive.yaml`](../scripts/mujoco_diff_drive.yaml) cho repo A; [`mujoco_min.cpp`](../scripts/mujoco_min.cpp).
    - **16 test** trong `test_mujoco_ros2_bridge.py`, chạy được trên máy không có ROS.
    - Cửa sổ `viewer` mở được dưới màn hình ảo Xvfb, nhưng tiến trình báo lỗi bộ nhớ khi thoát. **Chưa thử trên màn hình thật.**
    - **Chưa làm**: `apt install ros-humble-mujoco-ros2-control` (máy thử không tới được kho apt của ROS), chạy Nav2 trên bridge này, đo trên GPU.

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [QoS, mục 01.2](../book/01_architecture_dds_tf2.md#qos) | Reliable, best effort, durability | Ảnh 0.9 MB qua best effort mất một nửa |
| [Executor, mục 01.3](../book/01_architecture_dds_tf2.md#executor) | Callback và luồng | Thêm luồng vật lý và luồng vẽ |
| [ROS 2 CLI](../02_ros2_cli_from_zero.md) | `use_sim_time` khi phát bag | Tự làm nguồn phát `/clock` |
| [LiDAR, mục 3.4–3.5](../book/03_lidar_deskew.md#stamps) | Mốc giờ của vòng quét, khử méo | Sinh ra đúng độ méo đó trong mô phỏng |
| [Camera, mục 06.1](../book/06_perception_microros.md#camera) | Ma trận $\mathbf K$ | Lấy $\mathbf K$ từ `fovy` |
| [MJCF, trang 01](01_mjcf_modeling_urdf2mjcf.md) | URDF sang MJCF | Cảnh hoàn chỉnh cho repo A và C |

## 03.1. Cài đặt không phá ROS 2 {#install}

### 03.1.1. Tại sao cần

Humble đi với Python 3.10 và numpy 1.21 của Ubuntu. `pip install mujoco` kéo numpy 2 về. Cài thẳng vào hệ thống thì `cv_bridge` chết ngay lần chạy sau, và lỗi hiện ra ở một gói không liên quan gì tới MuJoCo.

### 03.1.2. Hình dung

Venv là căn phòng riêng có cửa thông sang kho chung. `source setup.bash` mở cánh cửa đó bằng biến `PYTHONPATH`, nên `rclpy` dùng được trong venv mà không cần `--system-site-packages`. Đồ trong phòng được lấy trước đồ trong kho, **trừ** những thứ `PYTHONPATH` đặt lên đầu.

```mermaid
flowchart LR
    subgraph V["venv ~/mj"]
      M["mujoco 3.17<br/>numpy < 2"]
    end
    subgraph R["/opt/ros/humble"]
      C["rclpy, tf2_ros,<br/>sensor_msgs, cv_bridge"]
    end
    R -->|"PYTHONPATH"| P["python của venv"]
    M --> P
    P --> B["bridge node"]
```

### 03.1.3. Giải phẫu

```bash
sudo apt install python3-venv libegl1 libegl-mesa0 libgl1-mesa-dri
```

```bash
python3 -m venv ~/mj
```

```bash
source /opt/ros/humble/setup.bash && source ~/mj/bin/activate && pip install "mujoco==3.17.0" "numpy<2"
```

```bash
python3 -c "import rclpy, tf2_ros, mujoco, numpy; print(mujoco.__version__, numpy.__version__)"
```

| Mảnh | Lý do |
|---|---|
| `mujoco==3.17.0` | bản cuối cùng còn wheel cho Python 3.10. Từ 4.0 cần Python 3.11 |
| `numpy<2` | `cv_bridge` của Humble biên dịch với numpy 1. `rclpy` và các message thì chạy được với cả hai |
| `libegl*`, `libgl1-mesa-dri` | vẽ không cần màn hình |
| `MUJOCO_GL=egl` | chọn cách tạo OpenGL: `glfw` cần màn hình, `egl` không cần, `osmesa` thuần CPU |

Biến `MUJOCO_GL` được đọc **lúc `import mujoco`**. Đặt nó sau đó không có tác dụng.

**Viewer** có hai kiểu:

- `python3 -m mujoco.viewer --mjcf=robot.xml`: cửa sổ tự chạy vật lý, kéo thả bằng chuột, chỉnh `solref` trực tiếp. Dùng khi dựng mô hình.
- `mujoco.viewer.launch_passive(m, d)`: **bạn** chạy vật lý, cửa sổ chỉ vẽ khi gọi `v.sync()`. Dùng trong bridge. `sync()` tốn khoảng 0.06 ms vì chỉ sao chép trạng thái.

### 03.1.4. Ví dụ: cài sai thì thấy gì

| Triệu chứng đã gặp thật | Nguyên nhân | Sửa |
|---|---|---|
| `ensurepip is not available` | thiếu `python3-venv` | cài gói đó |
| `_ARRAY_API not found` khi nạp `cv_bridge` | numpy 2 trong venv | `pip install "numpy<2"` |
| `No module named 'cv2'` | venv không thấy gói apt | `pip install opencv-python-headless` (chưa thử cùng `cv_bridge`) |
| `PyOpenGL found no EGL library` | thiếu `libegl1` | cài gói EGL |

### 03.1.5. Bẫy hay gặp

- **`ros2 run` dùng Python nào?** Dòng shebang của file cài bằng `colcon` trỏ `/usr/bin/python3`, không phải venv. Chạy node bằng `python3 file.py`, hoặc gọi `colcon build` khi venv đang bật.
- **Hai bản MuJoCo trong một máy**: Python dùng 3.17.0, `mujoco_ros2_control` tự mang 4.2.0. File XML xuất từ bản mới có thể chứa thuộc tính bản cũ không hiểu. Cả hai file cảnh trong sách đã nạp được trên cả hai bản.
- **`--system-site-packages`** cũng chạy được, nhưng kéo theo mọi gói apt và làm khó đoán bản numpy nào thắng.

### 03.1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Vì sao `import rclpy` thành công trong venv sạch mà `import cv2` thì không, dù cả hai đều cài bằng apt?</summary>

`rclpy` nằm trong `/opt/ros/humble/...`, được `setup.bash` thêm vào `PYTHONPATH`. `cv2` nằm trong `/usr/lib/python3/dist-packages`, venv sạch cố ý bỏ qua chỗ này.
</details>

## 03.2. Vòng mô phỏng: dữ liệu nào đang tươi {#api}

### 03.2.1. Tại sao cần

`mj_step` trả về, bạn đọc `d.qpos` và `d.xpos`, hai con số **không cùng thời điểm**. Lệch một bước 2 ms, đủ để hiệu chuẩn hand-eye trong mô phỏng ra sai 2 mm ở 1 m/s mà không ai hiểu vì sao.

### 03.2.2. Hình dung

`mj_step` là "chụp ảnh rồi bước đi". Tấm ảnh (`xpos`, `sensordata`) chụp ở chỗ đứng cũ, bàn chân (`qpos`) đã ở chỗ mới.

```mermaid
flowchart LR
    A["qpos, qvel<br/>tại t"] --> S1["mj_step1<br/>vị trí, vận tốc, va chạm"]
    S1 --> U["đọc cảm biến,<br/>ghi ctrl"] --> S2["mj_step2<br/>lực, bộ giải, tích phân"]
    S2 --> B["qpos, qvel<br/>tại t + h"]
    S1 -.->|"xpos, sensordata<br/>vẫn của t"| B
```

### 03.2.3. Giải phẫu

| Hàm | Làm gì | Dùng khi |
|---|---|---|
| `mj_step(m, d, nstep=1)` | cả vòng, tiến $h$ mỗi bước | vòng lặp chính |
| `mj_step1`, `mj_step2` | chia đôi vòng trên | bộ điều khiển cần giá trị tươi trước khi ra lệnh |
| `mj_forward(m, d)` | tính mọi thứ tại $t$, **không** tích phân | sau khi tự đặt `qpos` |
| `mj_kinematics` | chỉ pose | cần `xpos` khớp `qpos`, rẻ |
| `mj_inverse` | lực cần để sinh ra `qacc` | nhận dạng, feedforward |
| `mj_resetData`, `mj_resetDataKeyframe` | về đầu hoặc về `keyframe` | bắt đầu lại |

Độ lệch sau `mj_step`: $q(t+h)-x(t)\approx h\,v$.

```python title="docs/scripts/mujoco_api_lab.py"
--8<-- "docs/scripts/mujoco_api_lab.py:stale"
```

**Truy cập theo tên**: `d.joint("q1").qpos`, `d.site("tool0").xpos`, `d.sensor("imu_gyro").data` là các **view**, sửa vào đó là sửa `mjData`. Trong vòng lặp nóng nên lấy sẵn chỉ số, vì tra tên mỗi bước tốn hơn chính `mj_step` với mô hình nhỏ.

### 03.2.4. Ví dụ số

- Vật trôi 1 m/s, $h=2$ ms: sau `mj_step`, `qpos` đi trước `xpos` đúng $0.002\cdot1=2.000$ mm. Gọi `mj_kinematics` thì còn 0.
- Số bước mỗi giây, tay 3 khớp, MuJoCo 3.17.0 trên máy Humble thử nghiệm:

| Cách gọi | Bước/s |
|---|---|
| `mj_step(m, d)`, mỗi lần 1 bước | 331 000 |
| `mj_step(m, d, 50)` | 413 000 |
| 4 luồng, mỗi luồng một `MjData` riêng, `nstep=50` | 1 269 000 |

Luồng Python tăng tốc được gần 4 lần vì `mj_step` **thả GIL** khi chạy. `MjModel` dùng chung được, `MjData` thì không.

### 03.2.5. Bẫy hay gặp

- **`a = d.qpos`** rồi lưu vào danh sách: mọi phần tử trỏ cùng một vùng nhớ. Dùng `d.qpos.copy()`.
- **Đặt `qpos` xong đọc `xpos`** mà quên `mj_kinematics`: nhận pose cũ.
- **`d.time` là `float` cộng dồn.** So sánh `d.time == 0.1` không bao giờ nên dùng. Bridge ở mục 03.7 trừ dung sai $10^{-6}$ khi chia khoang thời gian.
- **So `enum` với số của numpy**: `m.jnt_type[j] in (mujoco.mjtJoint.mjJNT_HINGE,)` trả về `False` **không báo lỗi**. Ép `int(...)` trước. Lỗi này từng làm `/joint_states` của bridge rỗng khi viết trang này.

### 03.2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Message IMU nên mang mốc giờ `d.time` hay `d.time - h`?</summary>

`d.time - h`, vì `sensordata` được tính ở đầu bước. Bridge dùng `before` cho IMU và `now` cho góc khớp.
</details>

## 03.3. Jacobian và tia: `mj_jac`, `mj_ray` {#jac-ray}

### 03.3.1. Tại sao cần

Hai hàm này thay được hàng trăm dòng code tự viết: Jacobian cho mọi điểm trên robot, và khoảng cách tới vật cản theo hướng bất kỳ. Cả hai đều có một điều kiện đi kèm mà nếu quên sẽ cho số sai chứ không báo lỗi.

### 03.3.2. Hình dung

Jacobian là **bảng tỉ giá** đổi vận tốc khớp ra vận tốc tay, lý thuyết ở [mục 02.2](../book/02_kinematics_dynamics.md#jacobian). Tia là cây gậy dò đường vô hình, `mj_multiRay` là một bó gậy cầm chung một tay.

```mermaid
flowchart LR
    Q["qpos"] --> K["mj_kinematics"] --> C["mj_comPos"] --> J["mj_jacSite<br/>3 × nv, 3 × nv"]
    K --> R["mj_multiRay<br/>khoảng cách, id geom"]
```

### 03.3.3. Giải phẫu

- `mj_jacSite(m, d, jacp, jacr, id)`: `jacp` ($3\times n_v$, m/rad) cho vận tốc dài, `jacr` cho vận tốc góc. **Trục thế giới**, điểm đặt là site. Cột đánh theo `dof`, không theo `qpos`. Truyền `None` cho phần không cần.
- Cần `mj_kinematics` **và** `mj_comPos` trước đó. `mj_forward` hoặc `mj_step` đã gồm cả hai.
- Lực đầu tay sang mô-men khớp: $\boldsymbol\tau=\mathbf J_p^\top\mathbf F$ (N·m), $\mathbf F$ (N) trong trục thế giới.
- `mj_ray(m, d, pnt, vec, geomgroup, flg_static, bodyexclude, geomid)`: trả về $x$ sao cho $\mathbf p+x\,\mathbf v$ chạm mặt đầu tiên, $-1$ nếu không chạm. $x$ tính theo **đơn vị của `vec`**, nên phải chuẩn hóa `vec` thì mới ra mét.
- `geomgroup`: mảng 6 số 0/1 chọn nhóm geom nhìn thấy. Sách dùng quy ước nhóm 0 là thế giới, 2 là hình hiển thị của robot, 3 là hình va chạm của robot. LiDAR chỉ nhìn nhóm 0 nên không tự thấy mình.
- `bodyexclude` chỉ loại được **một** body. Robot có bánh và khung là nhiều body, nên cách chia nhóm chắc hơn.

```python title="docs/scripts/mujoco_api_lab.py"
--8<-- "docs/scripts/mujoco_api_lab.py:jac"
```

```python title="docs/scripts/mujoco_api_lab.py"
--8<-- "docs/scripts/mujoco_api_lab.py:ray"
```

### 03.3.4. Ví dụ số

- Tay 3 khớp, $q=(0.3,0.6,0.9)$: Jacobian lệch sai phân hữu hạn $1.4\cdot10^{-7}$. Đẩy bàn 5 N xuống cần $\boldsymbol\tau=(0,\ 1.486,\ 1.147)$ N·m, trong khi giữ trọng lượng bản thân chỉ cần $(0,-0.137,-0.051)$. Dòng $z$ của Jacobian là $(0,-0.2972,-0.2294)$, nhân $-5$ ra đúng hai số đó.
- Phòng có tường ở $x=2$, $y=1.5$ m: tia 0° ra 2.0000, tia 45° ra $1.5\sqrt2=2.1213$, tia 180° không có tường ra $-1$.

### 03.3.5. Bẫy hay gặp

- **Quên đổi $-1$ thành `inf`**: theo REP 117, không có vật cản là `+inf`. Để $-1$ thì costmap của Nav2 bỏ tia, để 0 thì có thể hiểu thành vật cản ngay mặt.
- **Tia thấy cả hình hiển thị trong suốt?** Geom có alpha bằng 0 bị bỏ qua, alpha 0.1 thì không.
- **Tia bắn từ trong một geom ra** vẫn chạm mặt trong của nó. LiDAR nằm trong vỏ sẽ đọc 3 cm ở mọi hướng nếu không lọc nhóm.
- **`mj_ray` với mesh** cắt từng tam giác thật của mesh, không phải vỏ lồi. Chính xác, và chậm hơn va chạm.

### 03.3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Với xe có `freejoint`, `jacp` của một điểm trên khung có bao nhiêu cột khác 0?</summary>

Tối đa 6: ba cột tịnh tiến (ma trận đơn vị) và ba cột quay. Hai cột bánh bằng 0 vì bánh quay không làm khung dịch chuyển **về mặt hình học**. Quan hệ lăn không trượt là việc của ma sát, không nằm trong Jacobian này.
</details>

## 03.4. Vẽ không cần màn hình: RGB, depth, segmentation {#render}

### 03.4.1. Tại sao cần

Repo C gắn camera ở cổ tay để chạy IBVS. Muốn thử thuật toán mà không có tay máy thì cần ảnh đúng hình học, kèm **độ sâu thật** và **nhãn từng pixel** mà camera thật không bao giờ cho.

### 03.4.2. Hình dung

`Renderer` là một studio nhỏ: `update_scene` xếp đạo cụ, `render` bấm máy. Cùng một cảnh bấm ba lần với ba loại phim: màu, độ sâu, nhãn.

```mermaid
flowchart LR
    D["mjData"] --> U["update_scene<br/>camera=…"] --> R1["RGB<br/>uint8 H×W×3"]
    U --> R2["depth<br/>float32 H×W, mét"]
    U --> R3["segmentation<br/>int32 H×W×2: id, loại"]
```

### 03.4.3. Giải phẫu

**Hướng nhìn.** Camera MuJoCo nhìn dọc $-z$, trục $y$ hướng **lên**. Frame quang học của ROS nhìn dọc $+z$, trục $y$ hướng **xuống**. Quan hệ là nửa vòng quanh trục $x$:

$$
\mathbf R_\text{cam}=\mathbf R_\text{optical}\begin{bmatrix}1&0&0\\0&-1&0\\0&0&-1\end{bmatrix}
$$

**Nội tham số.** `fovy` là góc nhìn **dọc** (độ), $H$ là chiều cao ảnh (px):

$$
f_x=f_y=\frac{H/2}{\tan(\text{fovy}/2)},\qquad c_x=\frac{W-1}2,\qquad c_y=\frac{H-1}2
$$

$c_x=319.5$ chứ không phải 320, vì OpenCV và ROS đặt tọa độ nguyên ở **tâm** pixel. Quên nửa pixel này làm lệch 0.4 mm ở 0.5 m với $f=600$ px, đủ thấy trong hiệu chuẩn hand-eye.

**Độ sâu** là khoảng cách **dọc trục quang**, không phải chiều dài tia. Đúng quy ước `32FC1` của ROS. Chỗ không có gì trả về `zfar`, phải đổi thành `inf`.

**`znear`, `zfar`** tính theo **tỉ lệ** của `statistic extent`, không phải mét. Cảnh kho 40 m với `znear` mặc định 0.01 thì mọi vật gần hơn 0.4 m bị cắt mất. Đặt `<statistic extent="1"/>` cho dễ nghĩ.

**Kích thước ảnh** bị chặn bởi `<visual><global offwidth offheight/>`, mặc định $640\times480$.

```python title="docs/scripts/mujoco_api_lab.py"
--8<-- "docs/scripts/mujoco_api_lab.py:pixels"
```

### 03.4.4. Ví dụ số

Quả bóng bán kính 0.1 m ở $(1,-0.3,0.3)$, camera ở $(0,0,0.3)$ nhìn theo $+x$, `fovy` 43.6028° ứng với $f=600$ px:

1. Trong frame camera: phải 0.3 m, sâu 1 m.
2. $u=319.5+600\cdot\frac{0.3}1=499.5$, $v=239.5$.
3. Trọng tâm các pixel mang nhãn `ball` đo được: $u=501.3$, **lệch 1.8 px**.
4. Không phải lỗi. Quả cầu ngoài trục hiện thành elip, mép ở góc $\alpha\pm\beta$ với $\alpha=\arctan0.3=16.70°$, $\beta=\arcsin\frac{0.1}{1.044}=5.50°$. Tâm elip: $319.5+600\cdot\frac{\tan22.20°+\tan11.20°}2=501.3$. Khớp.

Đây là sai số có thật của mọi thuật toán lấy tâm bounding box làm tâm vật, kể cả với camera thật. Trong mô phỏng ta nhìn thấy nó vì mọi thứ khác đều chính xác.

### 03.4.5. Bẫy hay gặp

- **Tạo `Renderer` ở luồng này, `render` ở luồng khác**: ngữ cảnh OpenGL thuộc về luồng tạo ra nó. Kết quả là ảnh đen hoặc sập.
- **Không đóng `Renderer`**: lỗi `eglGetCurrentContext` in ra lúc thoát. Dùng `with`.
- **Vẽ bằng CPU rất chậm**: một cặp RGB và depth $640\times480$ mất khoảng 35 ms trên máy thử. Xem mục 03.7 để không kéo vật lý xuống theo.
- **Ảnh quá sạch**: không nhiễu, không nhòe, không méo ống kính. Trang 04 xử lý việc này.

### 03.4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Camera repo C khai báo ảnh 640×480 với $f=600$ px (số giữ chỗ trong `wrist_camera.yaml`). `fovy` là bao nhiêu? Đổi sang 320×240 thì sao?</summary>

$2\arctan\frac{240}{600}=43.6°$. Đổi độ phân giải thì `fovy` **giữ nguyên**, $f$ giảm còn 300 px. Vì vậy MJCF lưu góc, không lưu tiêu cự.
</details>

## 03.5. C API và C++ {#cpp}

### 03.5.1. Tại sao cần

Python đủ cho gần hết công việc. C++ cần khi: viết plugin `ros2_control`, vòng điều khiển trên 1 kHz không chấp nhận GIL, hoặc chạy hàng nghìn mô phỏng song song.

### 03.5.2. Hình dung

Thư viện là **C thuần**: hai con trỏ, một họ hàm `mj_*`. Python chỉ là lớp vỏ mỏng, tên hàm giữ nguyên. Học một bên là biết cả hai.

```mermaid
flowchart LR
    X["mj_loadXML"] --> M["mjModel*"] --> D["mj_makeData<br/>mjData*"] --> L["mj_step1<br/>đọc, ghi ctrl<br/>mj_step2"]
    L --> L
    L --> E["mj_deleteData<br/>mj_deleteModel"]
```

### 03.5.3. Giải phẫu

| Python | C | Ghi chú |
|---|---|---|
| `MjModel.from_xml_path(p)` | `mj_loadXML(p, nullptr, err, n)` | trả `nullptr` khi lỗi, đọc `err` |
| `MjData(m)` | `mj_makeData(m)` | tự giải phóng bằng `mj_deleteData` |
| `d.joint("j").qpos` | `d->qpos[m->jnt_qposadr[id]]` | `id = mj_name2id(...)`, $-1$ nếu sai tên |
| `MjSpec` | `mjSpec`, `mjs_*` | sửa mô hình bằng code |
| `mujoco.Renderer` | `mjv_updateScene`, `mjr_render` | tự tạo ngữ cảnh OpenGL |

Mảng trong C là row-major, `mjtNum` là `double`. Không có kiểm tra biên: chỉ số $-1$ ghi đè bộ nhớ hàng xóm.

```cpp title="docs/scripts/mujoco_min.cpp"
--8<-- "docs/scripts/mujoco_min.cpp"
```

**Mẹo**: wheel của pip đã chứa sẵn header và `libmujoco.so`. Biên dịch thẳng vào đó, không cần tải bản C++ riêng, và chắc chắn cùng phiên bản với Python.

### 03.5.4. Ví dụ số

Xe repo A dựng từ URDF, lệnh bánh trái 5 rad/s trong 2 s:

```text
mujoco 3017000  t 2.000  q 9.833072  v 4.956573  RTF 105
```

Tốc độ thiếu 0.9 % vì servo tỉ lệ: $\omega=\frac{k_v\omega_\text{cmd}-\tau_\text{fric}}{k_v+b}=\frac{2\cdot5-0.03}{2.01}=4.960$ rad/s, phần còn lại là lực kéo bi đỡ. Test so kết quả C++ với Python, khớp dưới $10^{-6}$.

### 03.5.5. Bẫy hay gặp

- **Header một bản, thư viện một bản**: struct lệch, giá trị rác. In `mj_version()` và so với `mjVERSION_HEADER`.
- **`-lmujoco` không tìm thấy**: wheel chỉ có `libmujoco.so.3.17.0`. Dùng `-l:tên_đầy_đủ` như trong file.
- **Chia sẻ `mjData` giữa hai luồng** không khóa: hỏng ngẫu nhiên. `mjModel` chỉ đọc thì chia sẻ thoải mái.

### 03.5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Vì sao chương trình trên dùng `mj_step1`, `mj_step2` thay cho `mj_step`?</summary>

Để bộ điều khiển đọc `qpos`, `xpos`, cảm biến vị trí **đúng thời điểm hiện tại** rồi mới ghi `ctrl`, không bị trễ một bước. Với RK4 không tách được như vậy, vì RK4 gọi động lực học 4 lần trong một bước.
</details>

## 03.6. Cách (a): `mujoco_ros2_control` {#ros2-control}

### 03.6.1. Tại sao cần

Repo C đã viết xong phần khó: `ros2_control`, `joint_trajectory_controller`, MoveIt 2. Mọi thứ phía trên chỉ nói chuyện với **hardware interface**. Thay đúng một dòng `<plugin>`, cả hệ thống tưởng MuJoCo là tay máy.

### 03.6.2. Hình dung

`ros2_control` là ổ cắm tiêu chuẩn. Repo C đã có hai phích: `arm_hardware/ArmSerialHardware` cho robot thật và `mock_components/GenericSystem` cho robot giả. `mujoco_ros2_control/MujocoSystemInterface` là phích thứ ba.

```mermaid
flowchart TB
    MI["MoveIt 2 / IBVS"] --> JTC["arm_controller<br/>joint_trajectory_controller"]
    JTC --> HI{"hardware interface"}
    HI -->|"robot thật"| S["ArmSerialHardware<br/>ESP32"]
    HI -->|"giả"| G["GenericSystem"]
    HI -->|"mô phỏng"| M["MujocoSystemInterface<br/>arm.xml"]
    M -->|"/clock"| JTC
```

### 03.6.3. Giải phẫu

**Hai dự án cùng tên**, đừng nhầm:

| | `ros-controls/mujoco_ros2_control` | `moveit/mujoco_ros2_control` |
|---|---|---|
| Tình trạng | đang phát triển, 12/2026 | nhánh `humble` dừng từ 8/2024 |
| Plugin | `mujoco_ros2_control/MujocoSystemInterface` | tên khác, cấu hình khác |
| MuJoCo | tự mang theo (`mujoco_vendor`) | tự tải, đặt `MUJOCO_DIR` |
| IMU, camera, LiDAR | có | chỉ lực, pose, camera |

Sách dùng cột trái.

**Chế độ lệnh** quyết định bởi loại actuator trong MJCF, ghép theo **tên** khớp:

| Lệnh ROS | `position` | `velocity` | `motor` / `general` |
|---|---|---|---|
| `position` | dùng thẳng | qua PID | qua PID |
| `velocity` | không hỗ trợ | dùng thẳng | qua PID |
| `effort` | không | không | dùng thẳng |

**Tham số trong `<hardware>`**: `mujoco_model` (đường dẫn tuyệt đối), `headless`, `sim_speed_factor`, `initial_keyframe`, `pids_config_file`, `odom_free_joint_name`.

**Cảm biến**: khai báo `<sensor name="imu"><param name="mujoco_type">imu</param>…`, plugin tìm ba cảm biến MJCF có hậu tố `_quat`, `_gyro`, `_accel`. File cảnh trong sách đặt đúng tên này. Thuộc tính `noise` được plugin cộng vào, còn MuJoCo thuần thì **không**.

**Camera và LiDAR** không nằm trong hardware interface, mà là plugin riêng khai báo trong YAML: `mujoco_ros2_control_plugins/CameraPlugin`, và plugin LiDAR 3D dựa trên `mj_multiRay`.

**Thời gian**: node riêng `ros2_control_node` của gói này chạy vật lý trong một luồng và vòng `read → update → write` trong luồng khác. Vòng điều khiển ngủ theo **giờ mô phỏng**. Hai luồng không khóa bước với nhau, nên hai lần chạy không giống nhau từng bit.

Launch file dưới đây dùng được cho cả hai robot. Phần cốt lõi là một phép thay thế trong URDF:

```python title="docs/scripts/mujoco_ros2_control.launch.py"
--8<-- "docs/scripts/mujoco_ros2_control.launch.py:swap"
```

```yaml title="docs/scripts/mujoco_diff_drive.yaml"
--8<-- "docs/scripts/mujoco_diff_drive.yaml"
```

### 03.6.4. Ví dụ: chạy tay máy repo C

Tạo cảnh từ URDF của chính repo (cần `arm_description` đã `colcon build` và `source`):

```bash
xacro $(ros2 pkg prefix arm_description)/share/arm_description/urdf/arm.urdf.xacro use_mock_hardware:=true > arm.urdf
```

```bash
python3 docs/scripts/mujoco_robots.py arm arm.urdf $PWD/arm.xml
```

```bash
ros2 launch docs/scripts/mujoco_ros2_control.launch.py urdf:=arm.urdf mjcf:=$PWD/arm.xml controllers:=$(ros2 pkg prefix arm_bringup)/share/arm_bringup/config/controllers.yaml spawn:="joint_state_broadcaster arm_controller gripper_controller"
```

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint2, joint3], points: [{positions: [0.5, 0.8], time_from_start: {sec: 1}}]}"
```

Kết quả đo được, với `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml` không sửa một chữ:

- Cả ba controller ở trạng thái `active`, mỗi khớp in `Using MuJoCo position actuator`.
- `/joint_states` 48 Hz, `/clock` 413 Hz, RTF 0.997.
- Khớp dừng ở `joint2` 0.5132, `joint3` 0.8075 rad thay vì 0.5 và 0.8. Lệch vì servo `kp=20` không có khâu tích phân phải gánh trọng lực, giống hệt [mục 01.4](01_mjcf_modeling_urdf2mjcf.md#actuators) và giống servo thật.

Xe repo A: thay `urdf`, `mjcf`, `controllers:=docs/scripts/mujoco_diff_drive.yaml`, `spawn:="joint_state_broadcaster diff_drive_controller"`. Gửi `/cmd_vel` là xe chạy, có `/odom` và TF. `[Đề xuất mới - chưa có trong repo gốc]`

### 03.6.5. Bẫy hay gặp

- **`no matching actuator in the MuJoCo model`**: tên khớp trong `<ros2_control>` không trùng tên khớp có actuator trong MJCF.
- **Dùng `ros2_control_node` của `controller_manager`**: bản đó đợi giờ tường. Phải dùng bản của `mujoco_ros2_control` với `use_sim_time: true`.
- **Build từ nguồn trên Humble** cần thêm gói `libexpected-dev` và `libcap-dev`. Thiếu thì lỗi báo `tl-expected` hoặc `-lcap`.
- **`joint_trajectory_controller` không báo lỗi khi vật bị kẹt**: repo C đặt `open_loop_control: true` vì servo thật không có phản hồi. Trong mô phỏng nên đổi thành `false` để thấy sai lệch thật.

### 03.6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Muốn điều khiển mô-men tay máy (computed torque) qua plugin này, phải đổi gì ở MJCF và URDF?</summary>

MJCF: đổi `position` thành `motor` cho các khớp. URDF: đổi `command_interface` thành `effort`. YAML: dùng controller xuất `effort`. Mỗi khớp chỉ được một loại actuator, nên không thể vừa có `position` vừa có `effort` thật.
</details>

<details markdown="1">
<summary markdown="span">Repo A không dùng `ros2_control` trên robot thật. Mô phỏng nó bằng cách (a) che mất lỗi nào?</summary>

Mọi lỗi của firmware: PID 50 Hz trên ESP32, trễ Wi-Fi, encoder một kênh, watchdog. `diff_drive_controller` thay hết phần đó bằng code khác. Cách (b) thay ở **đúng ranh giới topic** của robot thật.
</details>

## 03.7. Cách (b): tự viết bridge node {#bridge}

### 03.7.1. Bài toán

Cho một MJCF. Phải phát ra các topic của robot thật, sao cho:

1. Mọi mốc giờ thuộc **một** đồng hồ là `/clock`, không bao giờ chạy lùi.
2. Giờ mô phỏng bám giờ tường với hệ số $s$ chọn trước (RTF $=s$).
3. LiDAR quay thật: tia thứ $k$ đo ở thời điểm của nó, không phải cả vòng cùng lúc.
4. Camera chậm không làm chậm vật lý.
5. Mất lệnh thì xe dừng, như firmware.

Repo B đã có một bridge là `sim_bridge.py`. So với các yêu cầu trên, nó gọi `mj_step` trong timer của rclpy (`_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:137-141`), đóng mốc bằng giờ tường (`:143`), không phát `/clock`, và vẽ ngay trong cùng luồng (`:157`). Đủ để xem trên RViz, chưa đủ để chạy SLAM.

### 03.7.2. Mô hình toán

**Hình dung.** Ba nhân viên, một quyển sổ. Người **vật lý** là người duy nhất được viết vào sổ `mjData`. Người **nhận lệnh** chỉ để lại giấy nhắn. Người **chụp ảnh** cầm bản photo, chụp xong mới xin bản mới, lỡ vài bản không sao.

```mermaid
flowchart LR
    subgraph E["Luồng executor"]
      C["/cmd_vel<br/>/joint_commands<br/>~/reset"]
    end
    subgraph P["Luồng vật lý, 100 Hz"]
      T["tick: 5 bước mj_step<br/>odometry, tia LiDAR"] --> O["phát /clock trước,<br/>rồi các topic khác"] --> W["Pacer: ngủ"]
      W --> T
    end
    subgraph V["Luồng vẽ"]
      R["RGB + depth"] --> I["/camera/…"]
    end
    C -->|"giấy nhắn, có khóa"| T
    O -->|"bản sao qpos"| R
```

**a) Giữ nhịp.** Gọi $t_w$ giờ tường, $t_s$ giờ mô phỏng, $(t_{w0},t_{s0})$ là gốc. Thời gian phải ngủ:

$$
\Delta=\frac{t_s-t_{s0}}s-(t_w-t_{w0})
$$

*Vì sao tính từ gốc mà không tính từng chu kỳ.* `sleep` luôn dậy muộn $\epsilon>0$. Ngủ cố định $T$ mỗi vòng thì sau $n$ vòng muộn $n\epsilon$. Tính từ gốc thì phần muộn của vòng này được trừ vào giấc ngủ vòng sau, sai số luôn dưới một $\epsilon$. ∎

Khi $\Delta<-\Delta_\text{max}$, tức máy không theo kịp, đặt lại gốc. Nếu không, lúc máy rảnh lại vật lý sẽ **chạy vọt** để trả nợ, và robot trong RViz phóng nhanh gấp nhiều lần.

**b) Ngân sách thời gian.** Mỗi giây mô phỏng tốn

$$
C=\frac{c_\text{step}}h+f_\text{tick}\,c_\text{py}+f_\text{cam}\,c_\text{render},\qquad \text{RTF}_\text{max}=\frac1C
$$

với $c_\text{step}$ thời gian một `mj_step`, $c_\text{py}$ phần Python và phát topic mỗi tick, $c_\text{render}$ một khung hình (đều là s). Tách luồng vẽ thì số hạng cuối biến khỏi $C$ của vật lý.

**c) LiDAR quay.** Vòng quét bắt đầu lúc $t_0$, chu kỳ $T$, $N$ tia. Tia $k$ có góc $\frac{2\pi k}N$ và thời điểm $t_0+\frac kNT$. Mỗi tick chỉ bắn các tia đã tới giờ:

$$
k<\frac{t_s-t_0}TN
$$

Pose lấy lúc bắn, nên xe đang quay thì vòng quét **tự méo** đúng như LDS-006. `header.stamp` là $t_0$ và `time_increment` $=T/N$, khớp quy ước ở [mục 3.4](../book/03_lidar_deskew.md#stamps). Tia trong cùng tick dùng chung một pose, sai lệch góc tối đa $\omega\cdot10$ ms.

**d) Odometry** cộng dồn từ encoder đã lượng tử hóa 800 xung/vòng (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:7`), công thức ở [chương 1](../book/01_diff_drive_odometry.md). Phát cả `/ground_truth` để so.

### 03.7.3. Mã giả

$$
\begin{array}{l}
\textbf{physics thread:}\\
\quad \textbf{loop}\\
\qquad \text{lock: } \mathbf u\leftarrow\text{latest commands}\\
\qquad \textbf{if } t_s-t_\text{cmd}>0.5\ \text{s: } \mathbf u_\text{wheels}\leftarrow0\\
\qquad \texttt{mj_step}(m,d,n)\\
\qquad \text{integrate ticks};\ \text{cast rays } k_\text{prev}..k(t_s)\\
\qquad \text{publish } /\text{clock}=t_s\\
\qquad \text{publish sensors stamped } t_s-h,\ \text{joints stamped } t_s\\
\qquad \textbf{if camera due: } \text{snapshot}\leftarrow(t_s,\mathbf q)\ \text{(overwrite)}\\
\qquad \text{sleep}(\Delta)\ \textbf{or } \text{re-anchor}\\[4pt]
\textbf{render thread:}\\
\quad \textbf{loop } \text{wait for a snapshot};\ \text{own mjData}\leftarrow\mathbf q\\
\qquad \text{render};\ \text{publish with the stamp of the snapshot}
\end{array}
$$

### 03.7.4. Code

Phần vật lý, không có dòng ROS nào nên test được trên mọi máy:

```python title="docs/scripts/mujoco_ros2_bridge_template.py"
--8<-- "docs/scripts/mujoco_ros2_bridge_template.py:world"
```

```python title="docs/scripts/mujoco_ros2_bridge_template.py"
--8<-- "docs/scripts/mujoco_ros2_bridge_template.py:sensors"
```

```python title="docs/scripts/mujoco_ros2_bridge_template.py"
--8<-- "docs/scripts/mujoco_ros2_bridge_template.py:pace"
```

```python title="docs/scripts/mujoco_ros2_bridge_template.py"
--8<-- "docs/scripts/mujoco_ros2_bridge_template.py:camera"
```

Phần ROS 2:

<details markdown="1">
<summary markdown="span">Lớp `Bridge`, gần 200 dòng, phần lớn là điền message</summary>

```python title="docs/scripts/mujoco_ros2_bridge_template.py"
--8<-- "docs/scripts/mujoco_ros2_bridge_template.py:node"
```

</details>

Chạy với xe repo A:

```bash
python3 docs/scripts/mujoco_robots.py amr amr.urdf amr.xml
```

```bash
MUJOCO_GL=egl python3 docs/scripts/mujoco_ros2_bridge_template.py --ros-args -p model:=amr.xml
```

```bash
ros2 run robot_state_publisher robot_state_publisher amr.urdf --ros-args -p use_sim_time:=true
```

Mọi node phía sau (SLAM, Nav2, RViz) phải chạy với `use_sim_time:=true`. Riêng bridge thì **không**: nó là người phát giờ.

### 03.7.5. Phân tích

**Độ phức tạp mỗi tick**: $n$ bước vật lý, $\frac{N f_\text{scan}}{f_\text{tick}}=18$ tia, mỗi tia xét nhiều nhất toàn bộ geom của thế giới, phần lớn bị loại sớm nhờ khối bao. Bộ nhớ không đổi.

| Tham số | Mặc định | Chỉnh khi |
|---|---|---|
| `tick` | 10 ms | cần `/clock`, IMU trên 100 Hz |
| `speed` | 1.0 | 0 là chạy nhanh nhất, để test tự động |
| `camera_rate` | 15 Hz | vẽ bằng CPU thì hạ xuống |
| `max_debt` | 0.1 s | máy hay khựng thì tăng |

**Điều kiện thất bại**:

- `speed` khác 1 mà có node dùng giờ tường (driver, `ros2 topic pub -r`): lệnh tới thưa đi theo giờ mô phỏng, watchdog 0.5 s cắt lệnh.
- Vật lý quá nặng: RTF tụt, **mọi thứ vẫn đúng** vì ai cũng theo `/clock`, chỉ chậm. Theo dõi `/sim/rtf`.
- Hai node cùng phát `/clock` (bridge và `ros2 bag play --clock`): giờ nhảy tới nhảy lui.
- `~/reset` mà đưa giờ về 0: TF xóa bộ đệm, SLAM Toolbox và Nav2 báo lỗi giờ lùi. Bridge giữ giờ chạy tiếp, chỉ đưa robot về chỗ cũ.

### 03.7.6. Ví dụ tính số

**a) Tần số đo được trên Humble**, lệnh $v=0.3$, $\omega=0.5$:

| Topic | Thiết kế | Đo |
|---|---|---|
| `/clock`, `/imu/data` | 100 Hz | 101 Hz |
| `/joint_states`, `/odom` | 50 Hz | 51 Hz |
| `/scan` | 5 Hz | 5.3 Hz |
| ảnh RGB, depth (reliable) | 14.3 Hz | 14.6 Hz |
| `/sim/rtf` | 1.0 | 0.997–1.000 |

Phần dư 1–2 % là sai số của cửa sổ đo 5 s.

**b) Odometry so với sự thật** sau 5 s: $(0.388,1.067,2.454)$ so với $(0.398,1.066,2.443)$. Lệch 1 cm và 0.6° trên quãng đường 1.5 m, do bánh lún và trượt nhẹ. Đây là sai số odometry **thật sự có** của mô phỏng, không phải nhiễu cộng thêm.

**c) Vì sao phải tách luồng vẽ.** Máy thử vẽ bằng CPU, RGB và depth $640\times480$:

| | RTF | Khung/s | Tick dài nhất |
|---|---|---|---|
| vẽ trong luồng vật lý | **0.78** | 26 | 50 ms |
| vẽ ở luồng riêng | **1.00** | 28.5 | 13 ms |

Kiểm lại bằng công thức: yêu cầu 33 khung/s, RTF 0.78 nên $C=1.28$ s, chia ra $c_\text{render}\approx\frac{1.28}{33}=38$ ms mỗi khung. Ở luồng riêng, 38 ms chỉ làm **rơi khung**, không làm chậm giờ.

**d) Message ảnh: `bytes` hay `array.array`?** Gán 921 600 byte vào `Image.data` trong rclpy Humble:

| Kiểu gán | Thời gian |
|---|---|
| `msg.data = x.tobytes()` | 76.5 ms |
| `msg.data = x.ravel().tolist()` | 102 ms |
| `msg.data = array.array("B", x.tobytes())` | **0.09 ms** |

Setter của rclpy kiểm tra từng phần tử, trừ khi nhận đúng kiểu `array.array`. Một dòng nhanh hơn 850 lần.

**e) Ảnh qua best effort.** Cùng máy, cùng 15 Hz: subscriber best effort nhận 5.8–7.8 khung/s, reliable nhận 14.6. Ảnh 0.9 MB bị cắt thành khoảng 15 gói UDP, bộ đệm nhận mặc định của kernel (212 992 byte) không chứa nổi một ảnh, mất một gói là mất cả khung. Bridge phát ảnh **reliable**, vẫn tương thích với bên nhận best effort. Cách nới bộ đệm ở [mục 01.2](../book/01_architecture_dds_tf2.md#qos).

**f) Hai cách cho cùng kết quả.** Tay repo C nhận lệnh `joint2` 0.5, `joint3` 0.8: cách (a) qua `ros2_control` và cách (b) qua `/joint_commands` cùng dừng ở 0.5132 và 0.8075 rad.

### 03.7.7. Bẫy hay gặp

- **Đóng mốc bằng `node.get_clock().now()`** trong bridge: đó là giờ tường. Trộn với `/clock` thì TF báo `extrapolation into the future`.
- **Phát dữ liệu trước `/clock`**: bên nhận thấy message từ "tương lai" 10 ms và TF từ chối. Luôn phát `/clock` đầu tiên trong tick.
- **Bộ định thời 200 Hz ở node khác** khi `/clock` chỉ 100 Hz: chạy tối đa 100 Hz, vì giờ chỉ nhảy khi có message mới.
- **Quaternion**: MuJoCo $(w,x,y,z)$, ROS $(x,y,z,w)$. Chép thẳng tư thế không xoay $(1,0,0,0)$ sang ROS thành $x=1$, $w=0$: robot lật ngửa 180° quanh trục $x$.
- **Dùng `mj_data` trong callback ROS**: đọc giữa lúc `mj_step` đang ghi. Chỉ luồng vật lý được đụng vào.
- **Frame thế giới của `/ground_truth`** là `world`, tách khỏi cây TF. Phát nó vào TF với cha `odom` là tạo hai cha cho `base_footprint`.

### 03.7.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Xe quay tại chỗ 3 rad/s, LiDAR 5 Hz. Một vòng quét méo bao nhiêu độ? Bridge có tạo lại được không?</summary>

$3\cdot0.2=0.6$ rad $=34°$. Có, vì mỗi tia dùng pose lúc nó được bắn. Test `test_scan_is_exact_when_standing_and_skewed_when_turning` kiểm tra xe quay hơn 0.4 rad trong một vòng quét. Bắn cả 360 tia cùng lúc thì mô phỏng **giấu** lỗi này, và de-skew ở chương 3 trông như vô dụng.
</details>

<details markdown="1">
<summary markdown="span">Chạy với `speed:=3.0` mà vật lý chỉ đạt RTF 2. Chuyện gì xảy ra?</summary>

$\Delta$ âm dần, quá 0.1 s thì đặt lại gốc. Mô phỏng chạy đều ở RTF 2, `/sim/rtf` báo 2. Không có cú phóng nhanh nào về sau.
</details>

<details markdown="1">
<summary markdown="span">`/imu/data` lúc đứng yên có $a_z=+9.81$. Có phải trừ trọng lực trước khi phát?</summary>

Không. Gia tốc kế thật đo **lực riêng** (specific force), đứng yên ra $+9.81$ trên trục hướng lên, và REP 145 quy định `imu/data` giữ nguyên như vậy. Trừ đi thì bộ lọc ở [mục 03.6](../book/03_estimation_localization.md#imu) mất mốc phương đứng.
</details>

## 03.8. Chọn cách nào {#choose}

| | (a) `mujoco_ros2_control` | (b) Bridge tự viết |
|---|---|---|
| Ranh giới thay thế | hardware interface | topic |
| Hợp với | **repo C**: đã có `ros2_control`, MoveIt 2 | **repo A**: firmware micro-ROS; **repo B**: nhiều robot, băng tải |
| Viết thêm | 1 launch file | vài trăm dòng |
| Vòng điều khiển | C++, trên 400 Hz | Python, khoảng 100 Hz |
| LiDAR méo, nhiễu, trễ riêng | hạn chế trong những gì plugin cho | tùy ý |
| Đổi mô hình lúc chạy (domain randomization) | khó | sửa thẳng `mjModel` |
| Lặp lại từng bit | không, hai luồng tự do | có, với `World.tick()` và không có ROS |
| Phụ thuộc | nhiều gói, đổi API theo bản | `mujoco`, `rclpy` |

Dùng cả hai cũng được: (a) để thử controller và MoveIt, (b) để thử thuật toán và chạy hàng loạt.

## Nguồn

- MuJoCo 4.2.0, tài liệu [Python bindings](https://mujoco.readthedocs.io/en/stable/python.html), [API reference](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html), [Programming](https://mujoco.readthedocs.io/en/stable/programming/index.html).
- [ros-controls/mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control), commit `1a86b19`, giấy phép Apache-2.0: `docs/hardware_interface.rst`, `doc/plugins.rst`, `src/mujoco_ros2_control_node.cpp`.
- [moveit/mujoco_ros2_control](https://github.com/moveit/mujoco_ros2_control/tree/humble), nhánh `humble`, giấy phép MIT.
- [REP 103](https://www.ros.org/reps/rep-0103.html) (trục, đơn vị), [REP 117](https://www.ros.org/reps/rep-0117.html) (khoảng cách không hợp lệ), [REP 118](https://www.ros.org/reps/rep-0118.html) (ảnh độ sâu), [REP 145](https://www.ros.org/reps/rep-0145.html) (IMU).
- Code các repo trong `_references/`, đường dẫn ghi tại chỗ.
