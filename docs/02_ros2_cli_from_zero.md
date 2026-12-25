# Dòng lệnh ROS 2 Humble từ số 0

!!! abstract "Bước 2/22 · Tầng 1: Công cụ và nền ROS 2"
    - **Cần có trước**: [Bước 1](01_linux_ubuntu_from_zero.md): terminal, quyền, biến môi trường.
    - **Học xong làm được**: build workspace của repo A, xem, gửi và ghi lại mọi topic của một robot giả.
    - **Nối sang bước sau**: bạn đã thấy topic, QoS, TF từ **bên ngoài**. Bước 3 cho bạn tự viết node, Bước 4 mở nắp xem bên trong.

Trang này đi từ workspace trống đến việc tự tìm ra vì sao hai máy không thấy nhau. Mọi ví dụ dùng tên node, topic, service **có thật** trong ba repo của sách.

!!! info "Mức kiểm chứng"
    - **Đã chạy** trên ROS 2 Humble (Ubuntu 22.04.5, `ros2cli` 0.18.19), hai máy nối mạng thật, với code của repo A, B, C. Output được cắt bớt dòng thừa.
    - **Thay phần cứng**: ESP32 của repo A thay bằng [`fake_esp32_base.py`](scripts/fake_esp32_base.py), cùng topic, QoS và frame như firmware. Tay máy repo C chạy `use_mock_hardware:=true`. micro-ROS agent là bản thật, nói chuyện với một XRCE-DDS client thật chạy trên PC, qua UDP và qua một cặp cổng serial ảo.
    - **Mất gói Wi-Fi** được giả bằng cách vứt ngẫu nhiên 5 % gói IP. Chưa đo trên sóng Wi-Fi thật.
    - **Chưa chạy**: ESP32 thật; plugin `mcap` của bag.

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung |
|---|---|
| [Linux từ số 0](01_linux_ubuntu_from_zero.md) | Terminal, biến môi trường, `ufw`, `tmux`, `udev`, chạy nhiều node an toàn |
| [Kiến trúc, mục 01.1](book/01_architecture_dds_tf2.md#rmw) | RMW, RTPS, discovery, công thức cổng theo domain |
| [Mục 01.2](book/01_architecture_dds_tf2.md#qos) | Ý nghĩa và bảng tương thích QoS |
| [Mục 01.6](book/01_architecture_dds_tf2.md#tf2) | TF2 nội suy theo thời gian thế nào |
| [Mục 06.6](book/06_perception_microros.md#micro-ros) | micro-ROS bên trong ESP32 |

**Chuẩn bị phòng tập** (không cần robot). Build workspace của repo A theo [C1](#workspace), rồi mở hai terminal:

```bash
ros2 launch amr_bringup bringup.launch.py agent:=none rviz:=false
```

```bash
python3 docs/scripts/fake_esp32_base.py
```

Hai lệnh này cho đúng cây node của robot thật, chỉ thiếu phần cứng.

---

## C1. Workspace, `colcon`, `rosdep` {#workspace}

### C1.1. Tại sao cần

`Package 'amr_bringup' not found` ngay sau khi build thành công. Sửa file Python mà robot vẫn chạy code cũ. Hai lỗi này có cùng gốc: chưa hiểu bốn thư mục của workspace và thứ tự `source`.

### C1.2. Hình dung

ROS 2 không chạy code trong `src`. Nó chạy bản đã **cài** vào `install`. `colcon` là người chuyển hàng từ `src` sang `install`. `source` là tờ chỉ đường tới kho.

```mermaid
flowchart LR
    S["src<br/>bạn viết"] -->|"colcon build"| B["build<br/>file trung gian"]
    B --> I["install<br/>bản để chạy"]
    B -.-> G["log"]
    I -->|"source setup.bash"| R["ros2 run"]
    U["/opt/ros/humble<br/>underlay"] --> R
```

Workspace của bạn là **overlay**, nằm đè lên **underlay** `/opt/ros/humble`. Trùng tên package thì bản nằm trên thắng.

### C1.3. Giải phẫu

| Thư mục | Chứa gì | Đưa lên Git? | Xóa được? |
|---|---|---|---|
| `src` | Các package của bạn | Có | **Không** |
| `build` | File trung gian, `CMakeCache.txt` | Không | Được, build lại là có |
| `install` | Bản cài, `setup.bash` | Không | Được |
| `log` | Log từng lần build | Không | Được |

Một thư mục là package khi có `package.xml`. File này ghi tên, phiên bản, giấy phép và phụ thuộc. Package Python có thêm `setup.py`, package C++ có `CMakeLists.txt`.

**`colcon`**, luôn chạy ở **gốc workspace**, thư mục chứa `src`:

| Lệnh hoặc cờ | Nghĩa |
|---|---|
| `colcon build` | Build mọi package, đúng thứ tự phụ thuộc |
| `--symlink-install` | Đặt symlink về `src` thay vì chép. Sửa Python, launch, YAML là có tác dụng ngay |
| `--packages-select amr_bringup` | Chỉ package này, **không** build phụ thuộc |
| `--packages-up-to amr_bringup` | Package này và mọi thứ nó cần |
| `--packages-skip X` | Bỏ qua X |
| `--cmake-args -DCMAKE_BUILD_TYPE=Release` | Bật tối ưu cho C++. Mọi thứ sau `--cmake-args` được chuyển cho CMake |
| `--cmake-clean-cache` | Xóa `CMakeCache.txt` rồi cấu hình lại |
| `--event-handlers console_direct+` | In thẳng output của trình biên dịch |
| `--parallel-workers 2` | Tối đa 2 package cùng lúc, cho máy ít RAM |
| `--continue-on-error` | Một package hỏng vẫn build tiếp các package không liên quan |
| `colcon list`, `colcon graph` | Liệt kê package, vẽ phụ thuộc bằng chữ |
| `colcon test`, `colcon test-result --verbose` | Chạy test, xem lỗi |

Không đặt `CMAKE_BUILD_TYPE` thì CMake để **trống**: không tối ưu. Node Nav2 hay ICP tự viết có thể chậm hơn nhiều lần.

**`rosdep`** đọc `package.xml` và đổi tên phụ thuộc thành gói `apt`:

```bash
sudo rosdep init      # một lần cho mỗi máy
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

| Cờ | Nghĩa |
|---|---|
| `--from-paths src` | Tìm package trong `src` |
| `--ignore-src` | Phụ thuộc nào đã có mã nguồn trong `src` thì không cài bằng `apt` |
| `-r` | Gặp lỗi thì vẫn đi tiếp |
| `-y` | Tự trả lời đồng ý cho `apt` |
| `--simulate` | Chỉ in lệnh sẽ chạy |

**`source` đúng thứ tự:**

| Lệnh | Nạp gì |
|---|---|
| `source /opt/ros/humble/setup.bash` | Underlay. Phải có **trước khi build** |
| `source install/setup.bash` | Workspace này **và** các underlay đã ghi nhớ lúc build |
| `source install/local_setup.bash` | Chỉ workspace này |

Tạo package mới `[Đề xuất mới - chưa có trong repo gốc]`:

```bash
ros2 pkg create my_py_pkg --build-type ament_python --node-name my_node --dependencies rclpy geometry_msgs --license Apache-2.0
```

`--build-type`: `ament_python` hoặc `ament_cmake`. `--node-name`: tạo sẵn một node rỗng. `--dependencies`: ghi vào `package.xml`. Viết code bên trong package đó: [Bước 3](03_write_ros2_nodes.md).

### C1.4. Ví dụ từng bước

Build repo A từ đầu:

```bash
source /opt/ros/humble/setup.bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
colcon list
colcon build --symlink-install
source install/setup.bash
```

```text
amr_bringup	src/amr_bringup	(ros.ament_cmake)
amr_description	src/amr_description	(ros.ament_cmake)
amr_lidar_bridge	src/amr_lidar_bridge	(ros.ament_python)

Starting >>> amr_description
Starting >>> amr_lidar_bridge
Finished <<< amr_description [1.39s]
Finished <<< amr_lidar_bridge [1.45s]
Starting >>> amr_bringup
Finished <<< amr_bringup [2.21s]

Summary: 3 packages finished [3.89s]
```

1. `amr_description` và `amr_lidar_bridge` không cần nhau nên chạy **song song**.
2. `amr_bringup` khai báo cần hai package kia, nên phải đợi.
3. Tổng 3.89 s nhỏ hơn $1.39+1.45+2.21=5.05$ s nhờ chạy song song.

Xem `source` thêm gì, với hai package thử `demo_py`, `demo_cpp`:

```text
$ echo $AMENT_PREFIX_PATH | tr ':' '\n'
/home/robot/lab/ws/install/demo_py
/home/robot/lab/ws/install/demo_cpp
/opt/ros/humble
```

Dò từ trên xuống: overlay trước, underlay sau.

Kiểm tra trước khi cài phụ thuộc:

```text
$ rosdep install --from-paths src --ignore-src -r -y --simulate
#[apt] Installation commands:
  sudo -H apt-get install -y ros-humble-nav2-bringup
  sudo -H apt-get install -y ros-humble-slam-toolbox
```

### C1.5. Lỗi và bẫy hay gặp

| Thông báo thật | Nguyên nhân | Sửa |
|---|---|---|
| `Package 'khong_co' not found: "package 'khong_co' not found, searching: ['/opt/ros/humble']"` | Sai tên, chưa build, hoặc chưa `source install/setup.bash` ở **terminal này** | `source`. Danh sách `searching` cho biết ROS đang nhìn vào đâu |
| `Could not find a package configuration file provided by "khong_ton_tai"` | Thiếu phụ thuộc C++ | `rosdep install`, kiểm tra `package.xml` |
| `/usr/bin/ld: cannot find -lcap` | Thiếu thư viện hệ thống khi liên kết | `sudo apt install libcap-dev`. Đuôi `-lX` cần gói có `libX.so` |
| `The current CMakeCache.txt directory ... is different` | Đã chuyển hoặc chép workspace sang chỗ khác | Xóa `build`, `install`, build lại |
| `ERROR: your rosdep installation has not been initialized yet` | Chưa `rosdep init` | `sudo rosdep init`, `rosdep update` |
| Máy treo khi build C++ | Hết RAM | `--parallel-workers 1`, `MAKEFLAGS=-j2` |

- **Sửa Python mà không đổi gì**: build không có `--symlink-install`. Kể cả khi có, thêm file mới, sửa `setup.py` hoặc sửa C++ vẫn phải build lại.
- **Đứng trong `src` gõ `colcon build`**: tạo ra `src/build`, `src/install`, từ đó có hai bản. Xóa hai thư mục đó.
- **Đổi qua lại giữa có và không có `--symlink-install`**: xóa `build` và `install` trước.
- **Build trong terminal đã `source` workspace khác**: workspace kia bị ghi nhớ làm underlay. Build trong terminal sạch, chỉ `source /opt/ros/humble/setup.bash`.

### C1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bạn sửa `lidar_bridge.yaml` trong `src`, đã build bằng `--symlink-install`. Có cần build lại không? Có cần chạy lại node không?</summary>

Không cần build lại. Cần chạy lại node, vì YAML chỉ được đọc lúc khởi động.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: chứng minh `install` chỉ chứa symlink.</summary>

```bash
readlink -f install/amr_bringup/share/amr_bringup/launch/bringup.launch.py
```

Kết quả phải nằm trong `src/amr_bringup/launch/`.
</details>

<details markdown="1">
<summary markdown="span">3. Bạn có bản `nav2_controller` riêng trong overlay và bản `apt` ở `/opt/ros/humble`. Làm sao biết bản nào đang chạy?</summary>

```bash
ros2 pkg prefix nav2_controller
```

In đường dẫn của bản được dùng. Nếu ra `/opt/ros/humble` thì chưa `source` overlay.
</details>

---

## C2. `ros2 pkg`, `ros2 run`, `ros2 launch` {#launch}

### C2.1. Tại sao cần

Một robot có 10 node. Hai robot cùng chạy thì 20 node, không được trùng tên. Bạn không sửa code để đổi tên topic: bạn đổi từ **bên ngoài**, lúc khởi động.

### C2.2. Hình dung

Tên trong ROS giống đường dẫn file. Tên **tương đối** `scan` được ghép với namespace. Tên **tuyệt đối** `/scan` thì không.

```mermaid
flowchart LR
    C["code ghi: scan"] --> N["namespace /amr2"]
    N --> A["/amr2/scan"]
    A -->|"remap scan:=scan_sau"| B["/amr2/scan_sau"]
```

### C2.3. Giải phẫu

**`ros2 pkg`:**

| Lệnh | Việc |
|---|---|
| `ros2 pkg list` | Mọi package đang thấy |
| `ros2 pkg executables amr_bringup` | Các chương trình chạy được. `--full-path` in đường dẫn |
| `ros2 pkg prefix amr_bringup` | Nơi cài. `--share` in thư mục `share`, chỗ có launch, YAML, URDF |
| `ros2 pkg xml amr_bringup -t version` | Đọc một thẻ của `package.xml` |

**`ros2 run <package> <chương trình>`**. Mọi thứ sau `--ros-args` là của ROS, trước đó là tham số riêng của chương trình:

| Cờ sau `--ros-args` | Nghĩa |
|---|---|
| `-r scan:=scan_sau` | Đổi tên topic, service |
| `-r __node:=lidar_sau` | Đổi tên node (hai gạch dưới) |
| `-r __ns:=/amr2` | Đặt namespace |
| `-p udp_port:=8890` | Đặt một tham số. Kiểu suy từ cách viết: `1` là số nguyên, `1.0` là số thực, `true` là bool |
| `--params-file f.yaml` | Nạp nhiều tham số |
| `--log-level warn` | Mức log chung. `--log-level lidar_bridge:=debug` cho một logger |

`--prefix 'gdb -ex run --args'` đứng **trước** tên package: chạy chương trình trong `gdb`.

**`ros2 launch <package> <file>`** hoặc `ros2 launch đường/dẫn/file.launch.py`:

| Viết | Nghĩa |
|---|---|
| `rviz:=false` | Đặt một argument của launch file |
| `-s`, `--show-args` | In các argument, giá trị mặc định, lựa chọn |
| `-p`, `--print` | In cây launch, không chạy |
| `-d` | Log chi tiết |
| `-a` | Hiện output của mọi tiến trình con, kể cả node không đặt `output='screen'` |

**Tham số YAML** có ba tầng: tên node, chữ `ros__parameters`, rồi tham số. Xem `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml:1`. Tầng một phải khớp **tên đầy đủ kèm namespace** của node, hoặc dùng `/**` cho mọi node.

### C2.4. Ví dụ từng bước

**Hỏi launch file trước khi chạy:**

```text
$ ros2 launch amr_bringup bringup.launch.py --show-args
Arguments (pass arguments as '<name>:=<value>'):
    'agent':
        ...  Valid choices are: ['auto', 'ros', 'docker', 'none']
        (default: 'auto')
    'agent_port':
        (default: '8888')
    'lidar_port':
        (default: '8889')
```

`agent:=auto` chọn cách chạy micro-ROS agent tùy máy có package `micro_ros_agent` hay không (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/bringup.launch.py:60`).

**Đổi mọi thứ từ bên ngoài:**

```bash
ros2 run amr_lidar_bridge lidar_bridge --ros-args \
  -r __node:=lidar_sau -r __ns:=/amr2 -r scan:=scan_sau \
  -p udp_port:=8890 --log-level warn
```

```text
$ ros2 node list
/amr2/lidar_sau
$ ros2 topic list | grep scan
/amr2/scan_sau
```

**Hai robot trong một launch file** `[Đề xuất mới - chưa có trong repo gốc]`, dùng lại launch file của repo A mà không sửa nó:

```python
--8<-- "docs/scripts/two_robots.launch.py:group"
```

```text
$ ros2 launch docs/scripts/two_robots.launch.py
$ ros2 node list
/amr1/lidar_bridge
/amr2/lidar_bridge
$ ros2 param get /amr2/lidar_bridge udp_port
Integer value is: 8899
$ ros2 param get /amr2/lidar_bridge frame_id
String value is: amr2/laser_frame
```

1. `PushRosNamespace` thêm tiền tố cho mọi node bên trong `GroupAction`.
2. Hai node không nghe chung một cổng, nên robot thứ $i$ (đếm từ 0) dùng cổng $8889+10\,i$.
3. Namespace **không** đổi `frame_id`. Phải tự thêm tiền tố, nếu không hai robot dùng chung một cây TF.

### C2.5. Lỗi và bẫy hay gặp

- **Argument gõ sai tên bị bỏ qua im lặng**: `rvizz:=false` không báo lỗi, RViz vẫn mở. Đã thử. Luôn dùng `--show-args`.
- **YAML đúng mà tham số không đổi**: thêm namespace làm khóa ở tầng một không khớp nữa. Đo với `data_timeout: 7.0` trong file:

    | Khóa tầng một | Tên node | `ros2 param get` |
    |---|---|---|
    | `lidar_bridge:` | `/lidar_bridge` | 7.0 |
    | `lidar_bridge:` | `/amr1/lidar_bridge` | **2.0**, giá trị mặc định, không cảnh báo |
    | `/**:` | `/amr1/lidar_bridge` | 7.0 |

- **`No executable found`**: package có, chương trình không. Python: thiếu dòng trong `entry_points` của `setup.py`. C++: thiếu `install(TARGETS ...)`.
- **Tên tuyệt đối trong code**: repo B ghi cứng `/map` (`_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:81`), nên `__ns` không có tác dụng với topic đó. Phải remap: `-r /map:=/kho1/map`.
- **`-p wheel:=1`** cho tham số kiểu số thực: báo sai kiểu. Viết `1.0`.

### C2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Code phát `odom`, chạy với `-r __ns:=/r1 -r odom:=/wheel/odom`. Tên cuối cùng?</summary>

`/wheel/odom`. Vế phải là tên tuyệt đối nên không ghép namespace.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: chạy node của repo B không có kiện hàng, tốc độ 25 Hz, không sửa code.</summary>

```bash
ros2 run sorting_bridge sim_bridge --ros-args -p parcels:=false -p rate:=25.0
```

Hai tham số `rate`, `parcels` khai ở `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:47`. Viết `25` sẽ lỗi vì kiểu là số thực.
</details>

<details markdown="1">
<summary markdown="span">3. Muốn thêm robot `amr3` vào ví dụ trên. Gõ gì, và LiDAR của nó phải gửi tới cổng nào?</summary>

`ros2 launch docs/scripts/two_robots.launch.py names:=amr1,amr2,amr3`. Cổng $8889+10\times2=8909$.
</details>

---

## C3. `ros2 node`, `ros2 topic` {#topic}

### C3.1. Tại sao cần

"Robot không chạy" có năm khả năng: node không sống, topic sai tên, không ai phát, có phát nhưng QoS không khớp, hoặc phát quá chậm. Nhóm lệnh này loại từng khả năng một, mỗi cái vài giây.

### C3.2. Hình dung

CLI cũng là một node. Khi bạn gõ `ros2 topic echo`, một node mới vào mạng, tự khám phá và đăng ký. Để nhanh, danh sách node lấy từ một tiến trình nền gọi là **daemon**.

```mermaid
flowchart LR
    CLI["ros2 topic list"] -->|"hỏi danh sách"| D["ros2 daemon"]
    D -.->|"discovery"| N["các node"]
    E["ros2 topic echo"] -->|"tự đăng ký<br/>không qua daemon"| N
```

Vì thế `list` có thể **cũ** trong khi `echo` luôn thật.

### C3.3. Giải phẫu

| Lệnh | Việc và cờ |
|---|---|
| `ros2 node list` | Tên các node. `-a` cả node ẩn, `-c` chỉ đếm |
| `ros2 node info /esp32_base` | Topic, service, action của node đó |
| `ros2 topic list -t` | Kèm kiểu message |
| `ros2 topic info -v /odom` | Từng publisher, subscriber và **QoS** của chúng |
| `ros2 topic find sensor_msgs/msg/LaserScan` | Topic nào có kiểu này |
| `ros2 topic type /scan` | Kiểu của topic này |

**`ros2 topic echo`:**

| Cờ | Nghĩa |
|---|---|
| `--once` | Một message rồi thoát |
| `--field pose.pose.position` | Chỉ một trường |
| `--no-arr` | Không in mảng (dùng cho `/scan`, ảnh, `/map`) |
| `--csv` | Mỗi message một dòng, để vẽ đồ thị |
| `--filter 'm.range < 0.2'` | Chỉ in khi biểu thức Python đúng, `m` là message |
| `--qos-reliability best_effort` | Ép QoS. Mặc định Humble tự khớp theo publisher đang có |
| `--qos-durability transient_local` | Cần cho message đã phát từ trước: `/map`, `/robot_description` |
| `-s` | Dùng thời gian mô phỏng |

**Đo:**

| Lệnh | Đo gì |
|---|---|
| `ros2 topic hz /scan` | Tần số nhận được. `-w 20` cửa sổ 20 message |
| `ros2 topic bw /scan` | Băng thông |
| `ros2 topic delay /odom` | Giờ nhận trừ `header.stamp` |

Với các thời điểm nhận $t_1,\dots,t_n$ trong cửa sổ, `hz` in:

$$
f=\frac{n-1}{t_n-t_1},\qquad
\text{delay}_i=t_i-t_i^{stamp}
$$

- $f$: tần số (Hz). $t_i$: lúc nhận message thứ $i$ (s), theo đồng hồ máy đang gõ lệnh.
- $t_i^{stamp}$: thời gian trong `header.stamp` (s), theo đồng hồ máy **phát**. Hai đồng hồ lệch nhau thì `delay` sai đúng bằng độ lệch đó.

**`ros2 topic pub <topic> <kiểu> '<YAML>'`:**

| Cờ | Nghĩa |
|---|---|
| `--once` | Đợi có một subscriber, gửi một lần rồi thoát |
| `-r 10` | Lặp 10 Hz. Mặc định 1 Hz |
| `-t 5` | Gửi đúng 5 lần |
| `-w 2` | Đợi đủ 2 subscriber mới gửi |
| `--qos-reliability best_effort` | Mặc định `pub` là reliable |

### C3.4. Ví dụ từng bước

Trên phòng tập, đi theo thứ tự này:

```text
$ ros2 node list
/esp32_base
/lidar_bridge
/robot_state_publisher

$ ros2 topic list -t
/cmd_vel [geometry_msgs/msg/Twist]
/joint_states [sensor_msgs/msg/JointState]
/odom [nav_msgs/msg/Odometry]
/scan [sensor_msgs/msg/LaserScan]
/tf [tf2_msgs/msg/TFMessage]
...

$ ros2 topic info -v /odom
Type: nav_msgs/msg/Odometry
Publisher count: 1
Node name: esp32_base
Endpoint type: PUBLISHER
QoS profile:
  Reliability: RELIABLE
  History (Depth): UNKNOWN
  Durability: VOLATILE
Subscription count: 0

$ ros2 topic hz /scan
average rate: 5.000
	min: 0.200s max: 0.201s std dev: 0.00026s window: 7

$ ros2 topic bw /scan
15.34 KB/s from 5 messages
	Message size mean: 2.94 KB min: 2.94 KB max: 2.94 KB

$ ros2 topic delay /odom
average delay: 0.001
```

1. Đủ ba node, đúng tên.
2. `/odom` có một publisher. `History: UNKNOWN` là bình thường: DDS không truyền thông tin này qua mạng.
3. `/scan` đều 5 Hz: `max` sát `min`, nên không rớt vòng quét nào.
4. Kiểm tra chéo: $2.94\ \text{KB}\times5\ \text{Hz}=14.7$ KB/s, khớp với `bw`.
5. Trễ 1 ms. Khoảng 1 giây trở lên hoặc **âm** là đồng hồ lệch.

Cho robot tiến 0.1 m/s, gửi đều 10 Hz vì firmware tự dừng sau 0.5 s không có lệnh (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:38`):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}}'
```

Ra lệnh cho robot kho của repo B tới một ô lưới:

```text
$ ros2 topic pub --once /R01/goal_cell geometry_msgs/msg/Point '{x: 21, y: 25}'
publishing #1: geometry_msgs.msg.Point(x=21.0, y=25.0, z=0.0)
```

Log của `sim_bridge` trả lời: `R01: (57, 16) -> (21, 25)`.

### C3.5. Lỗi và bẫy hay gặp

- **`list` thấy topic, `echo` không in gì**: QoS không khớp, hoặc dữ liệu không qua được (mục [C9](#dds)). Log của node nhận có dòng:

    ```text
    New publisher discovered on topic '/joint_states', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY
    ```

    `/joint_states` của ESP32 là best effort, subscriber đòi reliable. Xem [bảng tương thích](book/01_architecture_dds_tf2.md#qos).

- **`echo --once /robot_description` treo**: message chỉ phát một lần, trước khi bạn vào. Thêm `--qos-durability transient_local`.
- **Node đã chết mà `node list` vẫn còn**: sau `kill -9`, `list` vẫn in node đó cả khi thêm `--no-daemon`, vì các node khác chưa biết. Đo được khoảng 20 s sau mới mất, đúng bằng thời hạn sống mặc định của Fast DDS. Nghi daemon thì `ros2 daemon stop`.
- **`ros2 topic echo ... | head` in một tràng `BrokenPipeError`**: vô hại, do `head` đóng ống trước.
- **`pub --once` mà robot chỉ nhích**: đúng thiết kế, watchdog 0.5 s.
- **Quên một `pub` đang chạy ở terminal khác**: hai nguồn cùng gửi `/cmd_vel`, robot giật. `ros2 topic info /cmd_vel` phải có đúng 1 publisher.

### C3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. `hz` cho `/odom` là 30.0 nhưng `max` là 0.41 s. Có vấn đề gì?</summary>

Trung bình đẹp nhưng có một khoảng trống 0.41 s, tức mất khoảng 12 message liền. Với `/cmd_vel` thì gần chạm ngưỡng dừng 0.5 s. Luôn đọc `max` và `std dev`.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: in riêng vận tốc tiến của robot, dạng CSV.</summary>

```bash
ros2 topic echo /odom --field twist.twist.linear.x --csv
```
</details>

<details markdown="1">
<summary markdown="span">3. Thực hành: chạy `fake_esp32_base.py --ros-args -p fault:=a`, đo `delay`. Giải thích.</summary>

`ros2 topic delay /odom` in khoảng $-1.999$. Dấu âm: message mang dấu thời gian **tương lai** 2 s, như một ESP32 đồng bộ giờ sai. TF sẽ báo lỗi ngoại suy (mục [C10](#checklist)).
</details>

<details markdown="1">
<summary markdown="span">4. Robot có camera 640×480 RGB, 30 Hz, chưa nén. Băng thông bao nhiêu? Wi-Fi có tải nổi không?</summary>

$640\times480\times3\times30=27.6\times10^6$ byte/s, tức 221 Mbit/s. Wi-Fi 2.4 GHz thực tế vài chục Mbit/s: không. Dùng `/camera/image_raw/compressed` như repo C.
</details>

---

## C4. `service`, `action`, `param`, `interface` {#service}

### C4.1. Tại sao cần

Topic là dòng chảy. Có việc cần **trả lời ngay** ("bật servo mode"), có việc **kéo dài và phải hủy được** ("đưa khớp tới 0.5 rad"), có con số cần **chỉnh khi đang chạy**. Ba việc đó là service, action, parameter.

### C4.2. Hình dung

```mermaid
flowchart LR
    subgraph S["Service: hỏi, đáp"]
        A1["client"] -->|"request"| B1["server"]
        B1 -->|"response"| A1
    end
    subgraph T["Action: giao việc dài"]
        A2["client"] -->|"goal, cancel"| B2["server"]
        B2 -->|"feedback, result"| A2
    end
```

Bên trong, action là 3 service và 2 topic ẩn. Parameter là 6 service có sẵn trong mỗi node. Vì vậy cái gì chặn service thì cũng chặn param và action.

### C4.3. Giải phẫu

| `ros2 service` | Việc |
|---|---|
| `list -t` | Mọi service kèm kiểu |
| `type /servo_node/start_servo` | Kiểu của một service |
| `find std_srvs/srv/Trigger` | Service nào có kiểu này |
| `call <tên> <kiểu> '<YAML>'` | Gọi. `-r 1` lặp lại mỗi giây |

| `ros2 action` | Việc |
|---|---|
| `list -t`, `info <tên> -t` | Danh sách, ai là server |
| `send_goal -f <tên> <kiểu> '<YAML>'` | Giao việc. `-f` in feedback, `-t 30` bỏ cuộc sau 30 s |

| `ros2 param` | Việc |
|---|---|
| `list /lidar_bridge` | Tên các tham số. `--param-type` kèm kiểu |
| `get`, `set <node> <tên> <giá trị>` | Đọc, đổi khi đang chạy |
| `describe` | Kiểu, mô tả, giới hạn |
| `dump /lidar_bridge > f.yaml` | Lưu mọi tham số thành YAML dùng được cho `--params-file` |
| `load /lidar_bridge f.yaml` | Đặt lại từ file |

| `ros2 interface` | Việc |
|---|---|
| `show nav_msgs/msg/Odometry` | Định nghĩa đầy đủ. `--no-comments` bỏ chú thích |
| `proto std_srvs/srv/SetBool` | Mẫu YAML để điền vào `call` hoặc `pub` |
| `list -m`, `-s`, `-a` | Chỉ message, service, action |
| `package sensor_msgs` | Mọi kiểu của một package |

Đọc `interface show`: dòng `---` ngăn các phần. Service có 2 phần (hỏi, đáp). Action có 3 phần (goal, result, feedback).

### C4.4. Ví dụ từng bước

**Service**, đọc tham số bằng tay để thấy nó chính là service:

```text
$ ros2 service call /lidar_bridge/get_parameters rcl_interfaces/srv/GetParameters '{names: [udp_port]}'
requester: making request: rcl_interfaces.srv.GetParameters_Request(names=['udp_port'])
response:
rcl_interfaces.srv.GetParameters_Response(values=[rcl_interfaces.msg.ParameterValue(type=2, ... integer_value=8889, ...
```

Repo C dùng service để bật và dừng bám hình: `/ibvs_node/start`, `/ibvs_node/stop`, kiểu `std_srvs/srv/Trigger` (`_references/esp32-eye-in-hand-arm-ros2-humble/README.md:116`).

**Action**, đưa `joint1` của tay máy repo C (phần cứng giả) tới 0.5 rad trong 2 s:

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5],
    points: [{positions: [0.5, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}}'
```

```text
Goal accepted with ID: 6d20cf8c0e0f44ee81ac1ef323385663
Result:
    error_code: 0
error_string: Goal successfully reached!
Goal finished with status: SUCCEEDED
```

Kiểm tra bằng `/joint_states`. Thứ tự khớp trong message là `joint2, joint3, joint1, joint4, joint5, gripper_joint`: phải tra theo **tên**, không theo vị trí.

**Parameter:**

```text
$ ros2 param get /lidar_bridge max_stamp_skew
Double value is: 1.0
$ ros2 param set /lidar_bridge max_stamp_skew 5.0
Set parameter successful
$ ros2 param set /lidar_bridge khong_co 1
Setting parameter failed: ('Invalid access to undeclared parameter(s)', [])
```

### C4.5. Lỗi và bẫy hay gặp

- **`Set parameter successful` nhưng node không đổi gì**: node chỉ đọc tham số lúc khởi động. `lidar_bridge` là trường hợp đó: không có `add_on_set_parameters_callback`. Nav2 thì có cho nhiều tham số.
- **`set` mất khi khởi động lại**: `dump` ra file rồi nạp bằng `--params-file`.
- **`waiting for service to become available...` mãi**: sai tên, server chưa chạy, hoặc khác domain.
- **`requester: making request` rồi treo mãi**: CLI và node dùng **hai hãng DDS khác nhau**. Đo được: topic vẫn chạy 30 Hz, `node list` vẫn thấy, nhưng `service call` và `param get` không bao giờ trả lời (Cyclone DDS hỏi, Fast DDS đáp). Đặt cùng `RMW_IMPLEMENTATION` ở mọi máy.
- **Sai kiểu YAML**: thiếu dấu cách sau dấu hai chấm. `{x:1}` không phải YAML đúng, `{x: 1}` mới đúng.
- **Ctrl+C khi `send_goal` đang chạy** gửi lệnh hủy goal. Tay máy thật sẽ dừng, không phải chạy nốt.

### C4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Chọn topic, service hay action: (a) tốc độ bánh, (b) lưu bản đồ, (c) đi tới phòng khách.</summary>

(a) Topic: liên tục. (b) Service: ngắn, cần biết thành công. `map_saver_server` của Nav2 dùng service. (c) Action: dài, có tiến độ, phải hủy được. Nav2 dùng `/navigate_to_pose`.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành với `turtlesim`: quay rùa tới 1.57 rad và xem feedback.</summary>

```bash
ros2 run turtlesim turtlesim_node
ros2 action send_goal -f /turtle1/rotate_absolute turtlesim/action/RotateAbsolute '{theta: 1.57}'
```

Dòng `remaining` giảm dần 0.016 rad mỗi bước.
</details>

<details markdown="1">
<summary markdown="span">3. Thực hành: lưu tham số của `/lidar_bridge`, đổi cổng thành 8890, chạy lại node bằng file đó.</summary>

```bash
ros2 param dump /lidar_bridge > my.yaml
sed -i 's/udp_port: 8889/udp_port: 8890/' my.yaml
ros2 run amr_lidar_bridge lidar_bridge --ros-args --params-file my.yaml
```
</details>

---

## C5. `ros2 bag` {#bag}

### C5.1. Tại sao cần

Lỗi SLAM xảy ra một lần ở góc phòng rồi không lặp lại. Có bag thì lặp lại được 100 lần, trên bàn, với tham số khác nhau. Bag cũng là dữ liệu để chỉnh EKF, ICP mà không cần robot.

### C5.2. Hình dung

```mermaid
flowchart LR
    R["Robot thật"] -->|"record"| B["bag<br/>message + giờ nhận"]
    B -->|"play --clock"| C["/clock"]
    B -->|"play"| T["/scan, /odom, /tf"]
    C --> N["SLAM, EKF<br/>use_sim_time: true"]
    T --> N
```

Bag phát lại message với `header.stamp` **cũ**. Node phải sống theo giờ cũ đó, nên cần `/clock`.

### C5.3. Giải phẫu

| `ros2 bag record` | Nghĩa |
|---|---|
| `/odom /tf /tf_static /scan` | Chỉ các topic này |
| `-a` | Mọi topic. Cẩn thận với ảnh |
| `-e '/(odom|tf)'` | Theo regex |
| `-o tap1` | Tên thư mục |
| `-d 60`, `-b 1000000000` | Cắt file mỗi 60 s, mỗi 1 GB |
| `--compression-mode file --compression-format zstd` | Nén từng file |
| `--qos-profile-overrides-path q.yaml` | Ép QoS khi ghi |

| `ros2 bag play` | Nghĩa |
|---|---|
| `--clock 100` | Phát `/clock` 100 Hz |
| `-r 0.5` | Nửa tốc độ |
| `-l` | Lặp |
| `--start-offset 10` | Bỏ 10 s đầu |
| `--topics /scan /tf` | Chỉ phát các topic này |
| `-m /odom:=/odom_bag` | Đổi tên khi phát |
| `-p` | Bắt đầu ở trạng thái dừng |

Khi đang phát: phím cách để dừng và chạy tiếp, mũi tên phải để đi một message, mũi tên lên và xuống để đổi tốc độ.

| Lệnh khác | Việc |
|---|---|
| `ros2 bag info tap1` | Thời lượng, số message |
| `ros2 bag convert -i tap1 -o cat.yaml` | Lọc topic, nén, đổi định dạng |
| `ros2 bag reindex tap1` | Dựng lại `metadata.yaml` bị mất |

### C5.4. Ví dụ từng bước

```text
$ ros2 bag record -o tap1 /odom /tf /joint_states
[rosbag2_recorder]: All requested topics are subscribed. Stopping discovery...
$ ros2 bag info tap1
Files:             tap1_0.db3
Bag size:          229.9 KiB
Storage id:        sqlite3
Duration:          6.299992617s
Messages:          569
Topic information: Topic: /tf | Type: tf2_msgs/msg/TFMessage | Count: 189
                   Topic: /odom | Type: nav_msgs/msg/Odometry | Count: 190
                   Topic: /joint_states | Type: sensor_msgs/msg/JointState | Count: 190
```

1. Kiểm tra tần số ngay từ bảng: $(190-1)/6.3=30.0$ Hz. Đủ.
2. Dung lượng: $229.9/6.3\approx36.5$ KiB/s, tức khoảng 128 MiB mỗi giờ cho ba topic này.

Lọc riêng `/odom` sang bag mới:

```yaml
output_bags:
  - uri: tap1_odom
    storage_id: sqlite3
    topics: [/odom]
```

`ros2 bag convert -i tap1 -o cat.yaml` cho ra 190 message.

**Vì sao phải có `--clock`.** Phát lại bag và hỏi giờ của một node:

| Node | `now()` | `ros2 topic delay /odom` |
|---|---|---|
| `use_sim_time` sai | Giờ thật | 3943.875 s |
| `use_sim_time` đúng (`-s`) | Giờ trong bag | $-0.003$ s |

3943 giây là thời gian từ lúc ghi đến lúc phát. TF chỉ nhớ 10 s, nên node dùng giờ thật sẽ vứt mọi scan.

### C5.5. Lỗi và bẫy hay gặp

- **Quên `/tf_static`**: phát lại không có `laser_frame`, SLAM im lặng. Danh sách tối thiểu để chạy lại SLAM: `/scan /tf /tf_static /odom`.
- **Ghi cả `/tf` có `map → odom`** rồi chạy lại SLAM: hai nguồn cùng phát một transform. Khi ghi thì tắt SLAM, hoặc lọc.
- **Bật `use_sim_time` khi không ai phát `/clock`**: `now()` đứng ở 0. Với `lidar_bridge` của repo A, scan mang dấu thời gian 0 kèm cảnh báo lệch 1.8 tỷ giây.
- **`Could not find metadata in bag directory`**: máy tắt đột ngột khi đang ghi. `ros2 bag reindex`.
- **Topic best effort**: Humble tự chọn QoS theo publisher đang có. Ghi **trước** khi publisher xuất hiện thì có thể chọn sai: dùng `--qos-profile-overrides-path`.

### C5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bag 20 phút có `/scan` 5 Hz, mỗi message 2.94 KB. Phần scan nặng bao nhiêu?</summary>

$20\times60\times5\times2.94=17640$ KB, khoảng 17.6 MB.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: ghi 10 s từ phòng tập, phát lại với tên `/odom_bag`, so với `/odom` đang chạy.</summary>

```bash
timeout -s INT 10 ros2 bag record -o thu1 /odom
ros2 bag play thu1 -m /odom:=/odom_bag
ros2 topic hz /odom_bag
```

`timeout -s INT` gửi đúng tín hiệu Ctrl+C để bag được đóng tử tế.
</details>

<details markdown="1">
<summary markdown="span">3. Phát lại ở `-r 0.5` với `--clock`. `ros2 topic hz /scan` in 2.5 Hz. Node SLAM có chạy sai không?</summary>

Không. SLAM dùng `header.stamp` và `/clock`, cả hai cùng chậm một nửa. `hz` dùng giờ thật nên in 2.5.
</details>

---

## C6. `doctor`, TF, `rqt`, `rviz2` {#tools}

### C6.1. Tại sao cần

Số trên terminal không cho thấy robot đứng lệch 90° hay cây TF bị đứt. Nhóm công cụ này trả lời "cả hệ thống nối với nhau ra sao".

### C6.2. Hình dung

```mermaid
flowchart LR
    Q1["Node nối với ai?"] --> A1["rqt_graph"]
    Q2["Khung nối với khung nào?"] --> A2["view_frames"]
    Q3["Giữa hai khung<br/>là bao nhiêu?"] --> A3["tf2_echo"]
    Q4["Số thay đổi thế nào?"] --> A4["rqt_plot"]
    Q5["Trông có đúng không?"] --> A5["rviz2"]
```

### C6.3. Giải phẫu

| Lệnh | Việc và cờ |
|---|---|
| `ros2 doctor` | Kiểm tra nhanh cài đặt, mạng, topic thiếu một đầu |
| `ros2 wtf` | **Cùng một lệnh**, tên khác |
| `ros2 doctor --report` | In toàn bộ: card mạng, RMW, QoS từng cặp. `-rf` chỉ mục lỗi, `-iw` coi cảnh báo là lỗi |
| `ros2 doctor hello` | Phát và nghe thử giữa nhiều máy |
| `ros2 run tf2_ros tf2_echo odom laser_frame` | Transform từ khung thứ nhất tới khung thứ hai. Thêm số để giới hạn Hz |
| `ros2 run tf2_ros tf2_monitor odom laser_frame` | Độ trễ của cả chuỗi |
| `ros2 run tf2_tools view_frames` | Nghe 5 s, ghi `frames_<ngày giờ>.pdf` |
| `ros2 run tf2_ros static_transform_publisher --x 0.1 --yaw 1.57 --frame-id base_link --child-frame-id cam` | Phát một transform cố định (m, rad) |
| `rqt_graph` | Đồ thị node và topic. Bỏ chọn *Dead sinks*, *Debug* để thấy đủ |
| `rqt_console` | Log của mọi node, lọc theo mức |
| `ros2 run rqt_plot rqt_plot /odom/twist/twist/linear/x` | Vẽ theo thời gian, trường ngăn bằng dấu `/` |
| `rviz2 -d file.rviz` | Mở với cấu hình có sẵn |

**`tf2_echo A B` in gì.** Kết quả là ${}^{A}\mathbf T_{B}$: tư thế của khung $B$ nhìn từ khung $A$. Điểm $\mathbf p$ đo trong $B$ đổi sang $A$ bằng

$$
{}^{A}\mathbf p={}^{A}\mathbf R_{B}\,{}^{B}\mathbf p+{}^{A}\mathbf t_{B}
$$

- ${}^{A}\mathbf R_{B}$: ma trận quay, không đơn vị. ${}^{A}\mathbf t_{B}$: gốc của $B$ trong $A$ (m).
- Chứng minh và quy ước đầy đủ: [mục 01.6](book/01_architecture_dds_tf2.md#tf2).

### C6.4. Ví dụ từng bước

```text
$ ros2 run tf2_ros tf2_echo odom laser_frame
Waiting for transform odom ->  laser_frame: Invalid frame ID "odom" passed to canTransform argument target_frame - frame does not exist
At time 1798124551.478878898
- Translation: [0.128, 0.000, 0.147]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
```

1. Dòng `does not exist` **đầu tiên** là bình thường: lệnh vừa bật, chưa nhận được TF. Chỉ đáng lo khi nó lặp mãi.
2. Tâm quét cao 0.147 m so với sàn và ở trước trục bánh 0.128 m, khớp với `lidar_x` trong `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:7`.
3. README của workspace ghi 16,9 cm. Lấy con số tính từ URDF.

```text
$ ros2 run tf2_ros tf2_monitor odom laser_frame
Chain is: odom -> base_footprint -> base_link -> laser_frame
Net delay     avg = 0.00416558: max = 0.0237248
```

Cả chuỗi trễ trung bình 4 ms, tối đa 24 ms.

`ros2 doctor` trên phòng tập:

```text
UserWarning: Publisher without subscriber detected on /scan.
All 3 checks passed
```

Cảnh báo này đúng: chưa có SLAM nào nghe `/scan`. Nếu SLAM **đang chạy** mà vẫn thấy dòng này thì tên topic không khớp.

### C6.5. Lỗi và bẫy hay gặp

- **RViz trống, `Fixed Frame [map] does not exist`**: chưa có SLAM hay AMCL. Đổi *Fixed Frame* thành `odom`.
- **RViz thấy TF nhưng không thấy `/scan`**: đổi *Reliability Policy* của mục LaserScan thành *Best Effort* nếu publisher là best effort.
- **Hai cây rời trong `view_frames`**: thiếu node phát cạnh ở giữa. Phòng tập có thể giả lỗi này: `-p fault:=c` bỏ `odom → base_footprint`.
- **Một khung có hai cha, hoặc nhảy qua lại**: hai node cùng phát một cạnh. Hay gặp nhất: EKF và firmware cùng phát `odom → base_footprint`.
- **`tf2_echo` in tên khung ngược với bạn nghĩ**: khung **thứ nhất** là khung nhìn, khung thứ hai là vật.
- **Qua SSH, `rviz2` báo `could not connect to display`**: chạy RViz trên laptop, cùng `ROS_DOMAIN_ID`, không chạy trên robot.

### C6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. `tf2_echo base_link camera` in translation `[0.1, 0, 0.2]`, không quay. Vật ở `[0, 0, 1]` trong khung camera nằm đâu trong `base_link`?</summary>

$\mathbf R=\mathbf I$ nên cộng thẳng: $[0.1,\,0,\,1.2]$ m. Nếu số này vô lý (vật trước mặt lại ở trên trời) thì bạn quên phép quay sang khung quang học.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: thêm một camera giả, cao 0.3 m, nghiêng xuống 20°, gắn vào `base_link`. Kiểm tra bằng `tf2_echo`.</summary>

```bash
ros2 run tf2_ros static_transform_publisher --z 0.3 --pitch 0.349 --frame-id base_link --child-frame-id cam_thu
ros2 run tf2_ros tf2_echo base_link cam_thu
```

$20^\circ=0.349$ rad. Pitch **dương** là chúi xuống, vì trục $y$ hướng sang trái.
</details>

---

## C7. `ros2 control` {#control}

### C7.1. Tại sao cần

Tay máy không nhúc nhích dù `send_goal` được nhận. Cần biết: driver phần cứng có sống không, controller có `active` không, ai đang chiếm khớp.

### C7.2. Hình dung

```mermaid
flowchart LR
    C1["arm_controller"] -->|"claim"| CI["command interface<br/>joint1/position"]
    CI --> H["ArmSystem<br/>hardware component"]
    H --> SI["state interface<br/>joint1/position"]
    SI --> C2["joint_state_broadcaster"]
```

Một command interface chỉ có **một** chủ tại một thời điểm. State interface thì ai đọc cũng được.

### C7.3. Giải phẫu

| `ros2 control` | Việc |
|---|---|
| `list_controllers` | Tên, kiểu, trạng thái. `-v` thêm khớp đã chiếm |
| `list_controller_types` | Các plugin đã cài |
| `list_hardware_interfaces` | Từng interface: `available`, `claimed` |
| `list_hardware_components` | Driver, tên plugin, trạng thái |
| `set_controller_state X inactive` | Đổi trạng thái một controller |
| `switch_controllers --activate A --deactivate B --strict` | Đổi nguyên khối: `--strict` hỏng một là hủy hết |
| `load_controller`, `unload_controller` | Nạp, gỡ |

Tất cả nhận `-c /amr1/controller_manager` khi có namespace.

**`spawner`** nạp, cấu hình và bật trong một lệnh:

```bash
ros2 run controller_manager spawner arm_controller -c /controller_manager
```

| Cờ | Nghĩa |
|---|---|
| `-p file.yaml` | File tham số của controller |
| `--inactive` | Nạp và cấu hình, chưa bật |
| `--controller-manager-timeout 20` | Đợi `controller_manager` tối đa 20 s |

Repo C bật ba controller theo thứ tự trong launch file: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/launch/robot.launch.py`.

### C7.4. Ví dụ từng bước

```bash
ros2 launch arm_bringup robot.launch.py use_mock_hardware:=true
```

```text
$ ros2 control list_controllers
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster          active
gripper_controller      forward_command_controller/ForwardCommandController    active
arm_controller          joint_trajectory_controller/JointTrajectoryController  active

$ ros2 control list_hardware_interfaces
command interfaces
	joint1/position [available] [claimed]
	...
state interfaces
	joint1/position
	joint1/velocity

$ ros2 control list_hardware_components
Hardware Component 1
	name: ArmSystem
	plugin name: mock_components/GenericSystem
	state: id=3 label=active
```

Đọc từ dưới lên:

1. Driver `active`. Với robot thật, `plugin name` phải là `arm_hardware/ArmSerialHardware`. Thấy `mock_components` tức là đang chạy giả.
2. Command interface `[available] [claimed]`: có driver và đã có controller chiếm.
3. Cả ba controller `active`.

Tắt và bật lại tay kẹp:

```text
$ ros2 control set_controller_state gripper_controller inactive
$ ros2 control switch_controllers --activate gripper_controller --strict
Successfully switched controllers
```

### C7.5. Lỗi và bẫy hay gặp

- **`Controller already loaded, skipping load_controller` rồi `Failed to configure controller`**: chạy `spawner` lần hai cho controller đang chạy. Không phải lỗi phần cứng. Dùng `switch_controllers`.
- **`Failed loading controller khong_co`**: tên không có trong YAML của `controller_manager`.
- **Interface `[unavailable]`**: driver chưa `active`, thường do không mở được cổng serial. Xem log của `ros2_control_node` và [L4](01_linux_ubuntu_from_zero.md#serial).
- **Bật controller thứ hai cho cùng khớp**: bị từ chối vì đã `claimed`. Tắt cái cũ trong **cùng** một lệnh `switch_controllers`.
- **Goal bị từ chối**: `joint_names` thiếu một khớp, hoặc điểm đầu quá xa vị trí hiện tại.

### C7.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. `list_controllers` trống nhưng `/controller_manager` có trong `ros2 node list`. Thiếu bước nào?</summary>

Chưa ai chạy `spawner`. `controller_manager` không tự bật controller.
</details>

<details markdown="1">
<summary markdown="span">2. `arm_controller` là `inactive`. Gửi goal thì sao? Lệnh sửa?</summary>

Goal bị từ chối. `ros2 control switch_controllers --activate arm_controller --strict`.
</details>

---

## C8. Chạy `micro_ros_agent` {#agent}

### C8.1. Tại sao cần

ESP32 không nói DDS. Agent là người phiên dịch. Không có agent, hoặc agent sai cổng, thì **không** topic nào của robot xuất hiện.

### C8.2. Hình dung

```mermaid
flowchart LR
    E["ESP32<br/>XRCE client"] -->|"UDP 8888<br/>hoặc serial"| A["micro_ros_agent"]
    A -->|"DDS, domain do<br/>ESP32 chọn"| R["các node ROS 2"]
```

Agent tạo node, topic trên DDS **thay mặt** ESP32. Domain do firmware quyết định, không phải biến môi trường của agent.

### C8.3. Giải phẫu

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/esp32_base -b 115200 -v4
docker run --rm --init --net=host microros/micro-ros-agent:humble udp4 --port 8888 -v4
```

| Phần | Nghĩa |
|---|---|
| `udp4`, `serial` | Kiểu kết nối. Phải khớp transport đã biên dịch vào firmware |
| `--port 8888` | Cổng UDP, khớp `AGENT_PORT` của firmware |
| `--dev`, `-b` | Cổng serial, tốc độ baud, khớp firmware |
| `-v4` | Mức log 0 đến 6. 4 đủ thấy kết nối, 6 in từng gói |
| `--rm`, `--init` | Docker: xóa container khi xong; chuyển Ctrl+C đúng cách |
| `--net=host` | Docker: dùng thẳng card mạng của máy, bắt buộc để DDS thấy nhau |

Repo A dùng UDP (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/platformio.ini:14`), và launch file tự chọn bản `ros` hay `docker` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/bringup.launch.py:67-79`). Repo C **không** dùng micro-ROS, nó có giao thức serial riêng.

### C8.4. Ví dụ từng bước

Log đúng, đọc theo thứ tự:

```text
info | UDPv4AgentLinux.cpp | init               | running...           | port: 8888
info | Root.cpp            | create_client      | create               | client_key: 0x14141414, session_id: 0x81
info | SessionManager.hpp  | establish_session  | session established  | client_key: 0x14141414, address: 192.168.50.20:37412
info | ProxyClient.cpp     | create_participant | participant created  | ...
info | ProxyClient.cpp     | create_topic       | topic created        | ...
info | ProxyClient.cpp     | create_datawriter  | datawriter created   | ...
```

| Dừng ở dòng | Nghĩa |
|---|---|
| `running...` | Agent sống, ESP32 chưa tới: Wi-Fi, IP, `ufw`, cổng |
| `session established` | Tới nơi rồi, nhưng firmware lỗi khi tạo node |
| `datawriter created` | Xong phía agent. Không thấy topic thì xem domain |
| `create_client` lặp lại nhiều lần | ESP32 khởi động lại liên tục: nguồn yếu, tràn stack |

Sau đó, với domain của firmware repo A:

```bash
export ROS_DOMAIN_ID=14
ros2 topic hz /odom
```

### C8.5. Lỗi và bẫy hay gặp

- **`Serial port not found. | device: /dev/ttyUSB7, error 2, waiting for connection...`**: sai tên cổng. Agent **không thoát**, nó đợi.
- **`bind error | port: 8888, errno: 98`**: đã có agent khác. `sudo ss -ulpn 'sport = :8888'`.
- **Agent trong Docker, node ngoài Docker, cùng máy**: topic hiện ra nhưng không có dữ liệu. Fast DDS thấy cùng máy nên chuyển sang shared memory, mà container có `/dev/shm` riêng. Image chính thức đã tắt shared memory bằng biến `MICROROS_DISABLE_SHM=1`, đo được dữ liệu tới đủ. Đặt biến đó thành 0 thì lỗi hiện ra đúng như mô tả. Tự đóng image thì dùng file XML ở [C9](#dds).
- **Baud lệch**: agent im lặng ở `running...`. Repo A có hai con số dễ nhầm: `monitor_speed` 115200 và `upload_speed` 921600 (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/platformio.ini:9`). Baud nạp không liên quan tới agent.
- **Laptop đổi IP**: firmware ghi cứng IP của agent. Đặt IP tĩnh cho laptop trên bộ phát Wi-Fi.

### C8.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Log có `session established`, `datawriter created`. Laptop `ros2 topic list` chỉ có `/parameter_events`, `/rosout`. Nguyên nhân dễ nhất?</summary>

Khác domain. Firmware repo A dùng 14, terminal đang dùng 0. `export ROS_DOMAIN_ID=14`.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành không cần ESP32: chạy agent hai lần cùng cổng và đọc thông báo.</summary>

Bản thứ hai in `bind error | port: 8888, errno: 98`. `errno 98` là `Address already in use`.
</details>

---

## C9. Biến môi trường và file XML cho DDS {#dds}

### C9.1. Tại sao cần

Trên dây mạng, mặc định là đủ. Trên Wi-Fi thì ảnh và bản đồ rớt, hai máy lúc thấy nhau lúc không. Bốn biến môi trường và một file XML giải quyết phần lớn.

### C9.2. Hình dung

Một message lớn bị cắt nhỏ. **Mất một mảnh là mất cả message.** Reliable gửi lại mảnh thiếu, best effort thì không.

```mermaid
flowchart LR
    M["message 100 kB"] --> F["cắt thành<br/>nhiều gói"]
    F --> W["Wi-Fi<br/>mất 5 % số gói"]
    W --> B["best effort:<br/>thiếu là bỏ"]
    W --> R["reliable:<br/>xin lại mảnh thiếu"]
```

### C9.3. Giải phẫu

| Biến | Giá trị | Bẫy |
|---|---|---|
| `ROS_DOMAIN_ID` | 0 đến 232. Cùng số thì thấy nhau | Mặc định 0, firmware repo A là **14** |
| `ROS_LOCALHOST_ONLY` | `1`: chỉ trong máy này | Phải đặt giống nhau ở **mọi** terminal |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` (mặc định), `rmw_cyclonedds_cpp` | Khác nhau thì topic chạy, service treo ([C4.5](#service)) |
| `FASTRTPS_DEFAULT_PROFILES_FILE` | Đường dẫn file XML của Fast DDS | Sai đường dẫn: chỉ in lỗi `XMLPARSER` rồi chạy mặc định |
| `CYCLONEDDS_URI` | `file:///đường/dẫn/tuyệt/đối.xml`, ba dấu gạch | Sai tên thẻ: node **không** khởi động, báo số dòng |

Biến được đọc lúc node khởi động. Đổi biến thì chạy lại node **và** `ros2 daemon stop`.

**Chọn hãng nào?** Không có câu trả lời chung. Số đo trong phòng tập ở C9.4 cho thấy khi mất gói, file cấu hình quan trọng hơn hãng. Repo C chọn Cyclone vì ảnh khoảng 900 KB bị giật với Fast DDS mặc định (`_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh:5`).

**Vì sao message lớn chết trên Wi-Fi.** Gọi $p$ là xác suất mất một gói IP, message bị cắt thành $n$ gói, các gói mất độc lập. Xác suất nhận đủ khi không gửi lại:

$$
P_{ok}=(1-p)^{n}
$$

- $p$: không đơn vị, từ 0 đến 1. $n$: số gói, xấp xỉ kích thước message chia 1472 byte (một gói Ethernet 1500 byte trừ 28 byte đầu IP và UDP).
- `/scan` 2.94 KB: $n=3$, $p=0.05$: $P_{ok}=0.95^3=85.7\,\%$.
- 100 kB: $n=68$: $P_{ok}=0.95^{68}=3.1\,\%$.

Mặc định, DDS đưa cho kernel datagram UDP lớn hơn một gói: tới khoảng 64 kB với Fast DDS, 14 720 byte với Cyclone DDS. **Kernel** cắt datagram thành gói IP. Mất một gói IP là mất cả datagram, nên reliable phải gửi lại nguyên datagram và lại gặp đúng xác suất trên. File XML đổi cách cắt: datagram không quá 1400 byte, mất gói nào chỉ gửi lại gói đó.

**Cyclone DDS** `[Đề xuất mới - chưa có trong repo gốc]`:

```xml
--8<-- "docs/scripts/cyclonedds_wifi.xml"
```

| Thẻ | Việc |
|---|---|
| `AllowMulticast spdp` | Chỉ lời chào đầu dùng multicast. Dữ liệu đi unicast vì Wi-Fi phát multicast ở tốc độ thấp và không gửi lại |
| `MaxMessageSize`, `FragmentSize` | Mỗi datagram vừa một gói |
| `Peers` | Gọi thẳng các máy đã biết, cho mạng chặn multicast |
| `MaxAutoParticipantIndex` | Số thứ tự tiến trình lớn nhất trên một máy. Mặc định là 9 |
| `SocketReceiveBufferSize` | Bộ đệm nhận 2 MB, để chùm gói tới dồn không bị vứt |

**Fast DDS** `[Đề xuất mới - chưa có trong repo gốc]`: cùng ý tưởng.

```xml
--8<-- "docs/scripts/fastdds_wifi.xml"
```

Cả hai cần kernel cho phép bộ đệm lớn:

```bash
echo 'net.core.rmem_max=8388608' | sudo tee /etc/sysctl.d/60-ros2.conf
sudo sysctl --system
```

Chọn **một** trong hai cách bật, ở mọi terminal và mọi máy:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/robot/cyclonedds_wifi.xml
```

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/robot/fastdds_wifi.xml
```

ESP32 **không** đọc các file này. Đường ESP32 tới agent là XRCE trên UDP, chỉ chỉnh được bằng kích thước message và QoS ([mục 06.6](book/06_perception_microros.md#micro-ros)). File XML lo đoạn từ agent tới các máy còn lại.

### C9.4. Ví dụ từng bước

Đo bằng [`dds_probe.py`](scripts/dds_probe.py) giữa hai máy, vứt ngẫu nhiên 5 % gói IP. Message 100 kB, 10 Hz, 50 message:

| Cấu hình | Best effort | Reliable | Trễ trung vị (reliable) |
|---|---|---|---|
| Fast DDS mặc định | 2 đến 4 % | **0 %** | |
| Cyclone mặc định | 2 đến 4 % | 34 % | |
| Fast DDS + XML | 2 đến 4 % | **100 %** | 20.6 ms |
| Cyclone + XML | 2 đến 4 % | **100 %** | 10.5 ms |

1. Best effort khớp công thức: 3.1 %. XML **không** cứu được nó, vì không có ai gửi lại.
2. Reliable mặc định thua vì phải gửi lại cả datagram. Fast DDS: $n=45$ gói, chỉ $0.95^{45}=9.9\,\%$ sống sót mỗi lần thử. Cyclone: $n=10$ gói, $0.95^{10}=59.9\,\%$, nên khá hơn nhưng chưa đủ.
3. Với XML, mỗi mảnh thử lại riêng nên đủ 100 %.

Cùng phép đo với 2.9 kB (cỡ `/scan`): best effort 83 đến 88 %, lý thuyết 85.7 %. Reliable 98 đến 100 %. Không mất gói thì mọi cấu hình đều 100 %.

**Kết luận dùng được:** `/scan` và `/odom` để best effort hay reliable đều sống. Ảnh, `/map`, point cloud qua Wi-Fi: nén trước, dùng reliable, kèm XML.

Chặn multicast giữa hai máy: cấu hình mặc định của cả hai hãng chỉ còn thấy `/parameter_events`, `/rosout`. Với một trong hai file XML, nhờ danh sách `Peers`, thấy lại đủ topic, `/odom` 30 Hz.

### C9.5. Lỗi và bẫy hay gặp

- **Cyclone cộng `ROS_LOCALHOST_ONLY=1`, node thứ 10 trở đi chết**: `Failed to find a free participant index for domain 70`. Chạy 14 node thì 5 node không lên. Loopback không có multicast nên Cyclone phải đánh số tiến trình, mặc định chỉ tới 9. Repo C ghi nhận hiện tượng này là "phá discovery" và bỏ biến đó (`_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh:10`). `MaxAutoParticipantIndex` trong XML nâng giới hạn này.
- **`failed to increase socket receive buffer size to at least ...`**: Cyclone đòi bộ đệm lớn hơn `rmem_max`, node không chạy. Đặt `sysctl` như trên.
- **`Calculated port number is too high. Probably the domainId is over 232`**: domain quá lớn.
- **Cả lớp học dùng domain 0**: robot của nhóm này nhận `/cmd_vel` của nhóm kia. Mỗi nhóm một domain.
- **`RMW implementation not installed`**: `sudo apt install ros-humble-rmw-cyclonedds-cpp`.
- **Thêm địa chỉ máy mới**: danh sách `Peers` là tĩnh. Đổi IP là phải sửa file ở mọi máy.

### C9.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Mất gói 2 %, `/scan` 2.94 KB best effort 5 Hz. Mỗi phút mất trung bình bao nhiêu scan?</summary>

$1-0.98^3=5.9\,\%$. $300\times0.059\approx18$ scan mỗi phút. SLAM chịu được.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: chạy `dds_probe.py` giữa laptop và robot thật của bạn, ở gần và ở xa bộ phát.</summary>

```bash
python3 docs/scripts/dds_probe.py listen --count 100 --reliable
```

```bash
python3 docs/scripts/dds_probe.py talk --kb 100 --hz 10 --count 100 --reliable
```

Chạy lại cả hai với file XML. So cột phần trăm. Cột trễ chỉ đúng khi hai máy đồng bộ giờ.
</details>

<details markdown="1">
<summary markdown="span">3. Terminal 1 đặt `ROS_LOCALHOST_ONLY=1`, terminal 2 không đặt, cùng máy. Thấy nhau không?</summary>

Không. Đã thử: node bên này không hiện ở bên kia. Kiểm tra bằng `env | grep -E 'ROS_|RMW|DDS'` ở cả hai.
</details>

---

## C10. Danh sách kiểm tra: 10 lỗi phổ biến nhất {#checklist}

**Tại sao cần, và nghĩ thế nào.** Đừng sửa ngẫu nhiên. Mỗi câu hỏi trong sơ đồ loại một nửa khả năng.

```mermaid
flowchart TB
    A{"node list<br/>thấy node?"} -->|"không"| B["Lỗi 1, 2, 3, 4"]
    A -->|"có"| C{"echo có<br/>dữ liệu?"}
    C -->|"không"| D["Lỗi 5, 6"]
    C -->|"có"| E{"hz và delay<br/>đúng?"}
    E -->|"không"| F["Lỗi 7, 8, 9"]
    E -->|"có"| G["Lỗi 10, TF, rồi<br/>mới tới thuật toán"]
```

Bốn dòng đầu tiên nên gõ ở **cả hai** máy, trước mọi thứ khác:

```bash
env | grep -E 'ROS_|RMW|DDS'
ros2 daemon stop
ros2 node list
ros2 topic list -t
```

| Số | Triệu chứng | Lệnh xác nhận | Nguyên nhân hay gặp | Sửa |
|---|---|---|---|---|
| 1 | `Package 'X' not found` | `ros2 pkg prefix X` | Chưa `source`, chưa build | [C1.5](#workspace) |
| 2 | Hai máy không thấy topic của nhau | `ros2 multicast receive` và `send` | Khác domain, `ufw`, Wi-Fi chặn multicast | [L5](01_linux_ubuntu_from_zero.md#network), XML ở [C9](#dds) |
| 3 | Không thấy topic của ESP32 | Log agent `-v4`, `sudo tcpdump -ni any udp port 8888` | Sai IP agent, `ufw` chặn 8888, domain khác 14 | [C8.4](#agent) |
| 4 | Node trùng tên, robot giật | `ros2 node list` có cảnh báo, `ps` cột PPID | Node mồ côi từ lần chạy trước | [L3.5](01_linux_ubuntu_from_zero.md#processes) |
| 5 | Có topic, không có dữ liệu | `ros2 topic info -v`, tìm `incompatible QoS` trong log | Best effort gặp reliable, hoặc volatile gặp transient local | Sửa QoS bên **nhận** cho khớp |
| 6 | Có topic, QoS khớp, vẫn im, có Docker | Thử từ máy khác: có dữ liệu | Shared memory không qua được container | [C8.5](#agent) |
| 7 | Tần số thấp hoặc giật | `hz` ở máy **phát** rồi ở máy nhận | Phát đã chậm: CPU. Chỉ nhận chậm: mạng | `htop`, hoặc [C9](#dds) |
| 8 | `extrapolation into the future` | `ros2 topic delay /scan`, `delay /odom` | Đồng hồ lệch, hoặc tra TF ngay khi vừa nhận scan | `chrony`; dùng `tf2_ros::MessageFilter` hoặc timeout |
| 9 | Sim: mọi thứ đứng yên hoặc TF quá cũ | `ros2 topic hz /clock`, `ros2 param get N use_sim_time` | Một phần node dùng giờ thật | `use_sim_time: true` cho **mọi** node, kể cả RViz |
| 10 | `Invalid frame ID ... does not exist` mãi | `ros2 run tf2_tools view_frames` | Thiếu cạnh, sai tên khung, thiếu `/tf_static` trong bag | [C6.5](#tools) |

**Hai lỗi khó, xem kỹ hơn.**

**Lỗi 8.** Thông báo đầy đủ:

```text
Lookup would require extrapolation into the future.  Requested time 100.130000 but the latest data is at time 100.100000, when looking up transform from frame [base] to frame [odom]
```

Lấy hai số trừ nhau: $\Delta=100.130-100.100=0.030$ s. Độ lớn của $\Delta$ chỉ ra nguyên nhân:

| $\Delta$ | Nguyên nhân | Sửa |
|---|---|---|
| Dưới một chu kỳ TF, ở 30 Hz là 33 ms | Bình thường: TF mới hơn chưa tới | Đợi: `lookupTransform` với timeout 0.1 s |
| Vài trăm ms trở lên, không đổi | Đồng hồ hai máy lệch | `chrony`, hoặc đồng bộ giờ ESP32 ([mục 06.7](book/06_perception_microros.md#timing)) |
| Tăng dần mãi | Nguồn TF đã chết | `ros2 topic hz /tf` |
| Rất lớn, cỡ $10^9$ s | Trộn giờ thật với giờ mô phỏng | Lỗi 9 |

**Lỗi 9.** Đo trên phòng tập với `now()` của một node:

| `use_sim_time` | Có `/clock` | `now()` |
|---|---|---|
| Sai | Có | Giờ thật |
| Đúng | Có | Giờ mô phỏng |
| Đúng | **Không** | Đứng ở 0.0 |

Dòng cuối là khi bật `use_sim_time` trên robot thật: mọi timer của node đứng yên.

**Bẫy khi chẩn đoán:**

- Sửa hai thứ cùng lúc rồi không biết thứ nào có tác dụng.
- Tin `topic list` là bằng chứng có dữ liệu. Chỉ `echo` hoặc `hz` mới là bằng chứng.
- Đo `hz` ở máy nhận rồi kết luận node phát chậm.

### C10.1. Bài tập chẩn đoán

ESP32 giả gây được bốn lỗi. Nhờ người khác chọn, bạn tìm:

```bash
python3 docs/scripts/fake_esp32_base.py --ros-args -p fault:=a   # hoặc b, c, d
```

<details markdown="1">
<summary markdown="span">Lời giải</summary>

| Lỗi | Lệnh bắt được | Số đo |
|---|---|---|
| `a` | `ros2 topic delay /odom` | $-1.999$ s: dấu thời gian ở tương lai |
| `b` | `ros2 topic hz /odom` | 6 Hz thay vì 30 Hz |
| `c` | `tf2_echo odom base_footprint` | `does not exist` lặp mãi: thiếu cạnh `odom → base_footprint` |
| `d` | `ros2 topic hz /scan` | 2.5 Hz thay vì 5 Hz. Log `lidar_bridge` **không** báo, vì chưa im quá `data_timeout` 2 s |
</details>

<details markdown="1">
<summary markdown="span">Tự kiểm tra: `/odom` đo ở robot 30 Hz, ở laptop 21 Hz, `max` 0.4 s. `/cmd_vel` từ laptop làm robot giật. Ba bước tiếp theo?</summary>

1. Phát đủ, nhận thiếu: lỗi mạng, không phải CPU của robot.
2. `ping -i 0.2 <robot>` để xem trễ và mất gói; tắt tiết kiệm điện Wi-Fi.
3. Khoảng trống 0.4 s gần ngưỡng 0.5 s của firmware, nên robot dừng rồi chạy lại. Đưa phần điều khiển (Nav2 controller) lên máy gắn trên robot, hoặc gửi `/cmd_vel` dày hơn.
</details>

---

## C11. Bảng tra nhanh {#cheatsheet}

| Muốn | Gõ |
|---|---|
| Build một package | `colcon build --symlink-install --packages-select X` |
| Cài phụ thuộc | `rosdep install --from-paths src --ignore-src -r -y` |
| Xem tham số của launch | `ros2 launch P F --show-args` |
| Đổi tên topic | `ros2 run P N --ros-args -r cu:=moi` |
| QoS của topic | `ros2 topic info -v /X` |
| Tần số, băng thông, trễ | `ros2 topic hz`, `bw`, `delay /X` |
| Điền YAML cho `pub`, `call` | `ros2 interface proto KIỂU` |
| Ghi để chạy lại SLAM | `ros2 bag record -o T /scan /odom /tf /tf_static` |
| Phát lại | `ros2 bag play T --clock 100` |
| Cây TF | `ros2 run tf2_tools view_frames` |
| Controller | `ros2 control list_controllers` |
| Agent Wi-Fi | `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4` |
| Reset danh sách node | `ros2 daemon stop` |
| Mọi biến liên quan | `env | grep -E 'ROS_|RMW|DDS'` |

## Nguồn

- Repo A: `_references/esp32-4wd-amr-ros2-humble/README.md`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/README.md`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/bringup.launch.py`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml`.
- Repo B: `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py`.
- Repo C: `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml`.
- Trợ giúp `-h` của từng lệnh `ros2` và `colcon` trong bản cài Humble dùng để đo.
- Tài liệu cấu hình Fast DDS 2.6 và Cyclone DDS 0.10.
