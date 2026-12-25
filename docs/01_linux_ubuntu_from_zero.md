# Linux và Ubuntu từ số 0

!!! abstract "Bước 1/21 · Tầng 1: Công cụ và nền ROS 2"
    - **Cần có trước**: một máy Ubuntu 22.04, không cần biết gì thêm.
    - **Học xong làm được**: tự tìm ra vì sao cổng USB không mở được, hai máy không thấy nhau, node cũ chưa chết.
    - **Nối sang bước sau**: mọi lệnh `ros2` chạy trong terminal này. Nhiều lỗi trông như lỗi ROS 2 thật ra là lỗi Linux.

Robot không chạy được thường không phải do thuật toán. Cổng USB đổi tên, thiếu quyền, tường lửa chặn, node cũ chưa chết, biến môi trường sai: tất cả nằm ở Linux. Trang này đi từ cây thư mục đến script khởi động cả robot, trên **Ubuntu 22.04 LTS**.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: output trong trang lấy từ hai máy Ubuntu 22.04.5 + ROS 2 Humble dạng container có `systemd`, nối chung một mạng, chạy **workspace thật của repo A** và một ESP32 giả ([`fake_esp32_base.py`](scripts/fake_esp32_base.py)). Dòng quá dài được cắt bớt. Script có 14 test ([`test_linux_ros2_tools.py`](scripts/test_linux_ros2_tools.py)).
    - **Minh họa, ghi rõ tại chỗ**: `lsusb`, `dmesg` khi cắm USB và phần khớp mã USB của luật `udev`, vì máy thử không có cổng USB. Cú pháp luật và việc tạo symlink đã thử trên một cổng `tty` thật.
    - **Chưa chạy**: Terminator, tắt power save của card Wi-Fi, đăng xuất rồi đăng nhập lại trên máy có màn hình.
    - **Chỉ đọc**: script và nhật ký của ba repo.

**Phòng tập.** Mọi ví dụ dùng hai máy này. Địa chỉ là của phòng thử, không phải của repo nào.

| Máy | Vai trò | IP | User |
|---|---|---|---|
| `laptop` | Chạy workspace repo A, RViz | 192.168.50.10 | `robot` |
| `pi` | Máy thứ hai trên robot | 192.168.50.20 | `robot` |

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung |
|---|---|
| [Kiến trúc, mục 01.1](book/01_architecture_dds_tf2.md#rmw) | Công thức cổng UDP của DDS, multicast, xác suất mất message |
| [micro-ROS, mục 06.6](book/06_perception_microros.md#micro-ros) | Băng thông serial, khung truyền XRCE |
| [Dòng lệnh ROS 2](02_ros2_cli_from_zero.md) | Mọi lệnh `ros2`, `colcon`, file XML cho DDS |

**Cách đọc một lệnh.** Mọi lệnh có cùng khung:

```text
sudo   journalctl   -u amr-bringup   -n 20   --no-pager
 (1)      (2)            (3)          (3)       (4)
```

1. `sudo`: chạy lệnh phía sau với quyền `root`.
2. Tên chương trình, shell tìm nó theo `PATH`.
3. Cờ ngắn, một dấu gạch, có thể kèm giá trị. Nhiều cờ không có giá trị viết dồn được: `ls -l -a` là `ls -la`.
4. Cờ dài, hai dấu gạch.

Quên cờ thì gõ `lệnh --help`, `man lệnh` (thoát bằng `q`), hoặc `help cd` cho lệnh có sẵn trong shell. Phím `Tab` điền nốt tên, `Ctrl+R` tìm lệnh đã gõ.

---

## L1. Cây thư mục, đường dẫn, biến môi trường {#filesystem}

### L1.1. Tại sao cần

Bạn build xong, gõ `ros2 run` và nhận `Package '...' not found`. File vẫn ở trên đĩa. Shell chỉ không biết tìm ở đâu. Hầu hết lỗi "không tìm thấy" là lỗi **đường dẫn** hoặc **biến môi trường**.

### L1.2. Hình dung

Linux có **một** cây duy nhất, gốc là `/`. USB, ổ đĩa, thậm chí cổng serial đều là một nhánh trong cây đó. Mỗi tiến trình mang theo hai thứ: thư mục đang đứng và một **túi biến môi trường**. Tiến trình con nhận **bản sao** của cái túi, nên con sửa thì cha không thấy.

```mermaid
flowchart LR
    B["~/.bashrc"] -->|"mỗi terminal mới"| S["bash<br/>PATH, ROS_DISTRO"]
    U["source setup.bash"] -->|"thêm vào túi"| S
    S -->|"bản sao"| R["ros2 launch"]
    R -->|"bản sao"| N["lidar_bridge"]
```

### L1.3. Giải phẫu

**Cây thư mục, nhìn từ người làm robot:**

| Đường dẫn | Chứa gì | Bạn gặp nó khi |
|---|---|---|
| `/` | Gốc của mọi thứ | |
| `/home/robot`, viết tắt `~` | File của bạn, workspace | Mỗi ngày |
| `/etc` | Cấu hình cả máy, dạng văn bản | `udev`, `systemd`, `ufw`, `ssh` |
| `/dev` | Thiết bị dưới dạng file | `/dev/ttyUSB0`, `/dev/video0`, `/dev/shm` |
| `/opt` | Phần mềm cài thành một khối riêng | `/opt/ros/humble` |
| `/usr` | Chương trình và thư viện của Ubuntu | `/usr/bin/python3` |
| `/var` | Dữ liệu thay đổi: log, cache | `/var/log` |
| `/tmp` | File tạm, có thể mất sau khi khởi động lại | File khóa của script |
| `/proc`, `/sys` | Không nằm trên đĩa: cửa sổ nhìn vào kernel | `udev` đọc `/sys` |

```bash
ls -ld / /home /etc /dev /opt /usr /var /tmp
```

| Cờ của `ls` | Nghĩa |
|---|---|
| `-l` | Dạng dài: quyền, chủ, nhóm, kích thước, ngày |
| `-a` | Hiện cả file ẩn (tên bắt đầu bằng dấu chấm) |
| `-h` | Kích thước dễ đọc: `4.0K`, `9.5K` (dùng kèm `-l`) |
| `-d` | Xem chính thư mục, không xem ruột |
| `-t`, `-r` | Xếp theo thời gian mới nhất, đảo thứ tự |
| `-i` | Hiện số inode (dùng ở mục [L2](#files)) |

```bash
tree --charset=ascii -L 2 -d ~/esp32-4wd-amr-ros2-humble/ros2_ws/src
```

`-L 2`: sâu tối đa 2 tầng. `-d`: chỉ thư mục. `--charset=ascii`: vẽ bằng ký tự thường.

```text
|-- amr_bringup
|   |-- config
|   |-- launch
|   |-- rviz
|   |-- scripts
|   `-- test
|-- amr_description
...
```

**Đường dẫn:**

| Viết | Nghĩa |
|---|---|
| `/opt/ros/humble` | Tuyệt đối: bắt đầu từ `/`, đứng đâu cũng đúng |
| `src/amr_bringup` | Tương đối: tính từ thư mục đang đứng |
| `.` và `..` | Thư mục này, thư mục cha |
| `~` | Thư mục home của bạn |
| `cd -` | Quay lại thư mục vừa rời |

`pwd` in chỗ đang đứng. Script không biết người dùng đứng ở đâu khi gọi nó, nên phải tự tìm chính mình. Repo C làm việc này ở `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh:2`: lấy thư mục chứa script (`dirname "${BASH_SOURCE[0]}"`), lùi một cấp, rồi `pwd` để có đường dẫn tuyệt đối.

**Biến môi trường:**

| Biến | Ai đọc | Dùng để |
|---|---|---|
| `PATH` | Shell | Danh sách thư mục tìm chương trình, cách nhau dấu hai chấm |
| `LD_LIBRARY_PATH` | Bộ nạp thư viện | Nơi tìm file `.so` lúc **chạy** |
| `PYTHONPATH` | Python | Nơi tìm module khi `import` |
| `AMENT_PREFIX_PATH` | ROS 2 | Danh sách gốc cài đặt, để tìm package |
| `HOME`, `USER` | Mọi chương trình | Thư mục home, tên người dùng |

Ba cách đặt biến, khác nhau ở **ai nhìn thấy**. Đây là output thật:

```bash
X=1;        bash -c 'echo "con: [$X]"'      # chỉ shell này có
export X;   bash -c 'echo "con: [$X]"'      # mọi tiến trình con có
X=9         bash -c 'echo "con: [$X]"'      # chỉ riêng lệnh này có
echo "cha: $X"
```

```text
con: []
con: [1]
con: [9]
cha: 1
```

**`source` khác chạy.** `./file.sh` mở một shell **con**, mọi biến đặt trong đó mất khi nó thoát. `source file.sh` đọc từng dòng vào **shell hiện tại**. Vì thế `setup.bash` của ROS phải được `source`.

**`~/.bashrc`** chạy mỗi khi mở terminal tương tác. Thêm ROS vào cuối file:

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

`>>` ghi nối vào cuối. Gõ nhầm thành `>` là **xóa sạch** file cũ.

### L1.4. Ví dụ từng bước

Xem `source` làm gì với `PATH`:

```bash
echo $PATH
source /opt/ros/humble/setup.bash
echo $PATH
which ros2
```

```text
/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:/usr/games:/usr/local/games:/snap/bin
/opt/ros/humble/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:/usr/games:/usr/local/games:/snap/bin
/opt/ros/humble/bin/ros2
```

1. Trước khi `source`, không thư mục nào trong `PATH` chứa `ros2`, nên có lỗi `command not found`.
2. `source` chèn `/opt/ros/humble/bin` vào **đầu** danh sách.
3. Shell dò từ trái sang phải và dừng ở kết quả đầu tiên. Hai thư mục có cùng tên lệnh thì thư mục đứng trước thắng.

`type -a python3` in **mọi** kết quả theo đúng thứ tự dò, tốt hơn `which` khi nghi có hai bản:

```text
python3 is /usr/bin/python3
python3 is /bin/python3
```

Hai dòng này là một file: `/bin` chỉ là symlink trỏ tới `usr/bin`.

`ldd` cho biết thư viện `.so` được lấy từ đâu:

```bash
ldd /opt/ros/humble/lib/librcl.so | grep humble
```

```text
librcl_yaml_param_parser.so => /opt/ros/humble/lib/librcl_yaml_param_parser.so (0x00007f3681d8e000)
librmw_implementation.so => /opt/ros/humble/lib/librmw_implementation.so (0x00007f3681d81000)
```

Nếu thấy `not found` ở đây, bạn quên `source` hoặc thiếu gói.

### L1.5. Lỗi và bẫy hay gặp

- **`export PATH=/thu/muc`** thay vì `export PATH=/thu/muc:$PATH`: mất hết lệnh, kể cả `ls`. Mở terminal mới để thoát.
- **`ssh pi 'ros2 topic list'` báo `command not found`** dù `~/.bashrc` đã có dòng `source`. Dòng đầu của `~/.bashrc` trên Ubuntu thoát ngay khi shell không tương tác (`case $- in *i*) ;; *) return;; esac`). Output thật và cách sửa:

    ```bash
    ssh pi 'ros2 --help'
    ssh pi 'source /opt/ros/humble/setup.bash && echo [$ROS_DISTRO]'
    ```

    ```text
    bash: line 1: ros2: command not found
    [humble]
    ```

    `cron` và `systemd` cũng không đọc `~/.bashrc`.

- **`conda` tự bật** đứng đầu `PATH`: `python3` không còn là bản 3.10 mà ROS 2 Humble dùng, `import rclpy` lỗi. Kiểm tra bằng `type -a python3`, tắt bằng `conda config --set auto_activate_base false`.
- **`source` hai workspace của hai dự án** trong `~/.bashrc`: package trùng tên bị che mà không báo. Chi tiết ở [overlay và underlay](02_ros2_cli_from_zero.md#workspace).

### L1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Thực hành: tìm xem lệnh `colcon` nằm ở đâu và thuộc loại gì.</summary>

```bash
type -a colcon
file "$(which colcon)"
```

Thường là `/usr/bin/colcon`, một script Python. Lệnh `file` đọc nội dung, không tin vào đuôi tên.
</details>

<details markdown="1">
<summary markdown="span">2. Bạn chạy `./set_env.sh` có dòng `export ROS_DOMAIN_ID=14`, sau đó `echo $ROS_DOMAIN_ID` in rỗng. Vì sao?</summary>

`./` mở shell con. Biến được đặt trong shell con và mất khi nó thoát. Dùng `source set_env.sh`.
</details>

<details markdown="1">
<summary markdown="span">3. `PATH=/a:/b`, cả `/a/talker` và `/b/talker` đều chạy được. Gõ `talker` thì chạy file nào? Muốn chạy file kia thì làm gì?</summary>

`/a/talker`. Muốn chạy file kia: gõ đường dẫn đầy đủ `/b/talker`.
</details>

<details markdown="1">
<summary markdown="span">4. Đang đứng ở `~/ros2_ws/src/amr_bringup`. Viết đường dẫn tương đối tới `~/ros2_ws/install`.</summary>

`../../install`: `..` là `src`, `../..` là `ros2_ws`.
</details>

---

## L2. File, quyền, symlink, tìm kiếm {#files}

### L2.1. Tại sao cần

`Permission denied: '/dev/ttyUSB0'` là lỗi đầu tiên của gần như mọi người làm robot. Cách "sửa" phổ biến là `sudo` hoặc `chmod 777`, và nó tạo ra lỗi khó hơn: file trong workspace thuộc về `root`, lần build sau không ghi được.

### L2.2. Hình dung

Mỗi file mang một **ổ khóa ba tầng**: chủ, nhóm, người khác. Kernel hỏi theo thứ tự và **dừng ở tầng đầu tiên khớp**.

```mermaid
flowchart LR
    P["Tiến trình<br/>uid, các nhóm"] --> Q1{"Là chủ?"}
    Q1 -->|"có"| U["Xét bộ rwx<br/>của chủ"]
    Q1 -->|"không"| Q2{"Thuộc nhóm?"}
    Q2 -->|"có"| G["Xét bộ rwx<br/>của nhóm"]
    Q2 -->|"không"| O["Xét bộ rwx<br/>của người khác"]
```

`/dev/ttyUSB0` có chủ `root`, nhóm `dialout`. Cách đúng là **vào nhóm**, không phải phá khóa.

### L2.3. Giải phẫu

**Đọc một dòng `ls -l`:**

```text
-rwxrw-r-- 1 robot robot 14 Dec 24 13:26 go.sh
```

| Phần | Nghĩa |
|---|---|
| `-` | Loại: `-` file, `d` thư mục, `l` symlink, `c` thiết bị ký tự (như `ttyUSB0`) |
| `rwx` | Chủ: đọc, ghi, chạy |
| `rw-` | Nhóm: đọc, ghi |
| `r--` | Người khác: chỉ đọc |
| `1` | Số tên (hard link) đang trỏ tới nội dung này |
| `robot robot` | Chủ, nhóm |
| `14` | Số byte |

Với **thư mục**, ba chữ này nghĩa khác: `r` liệt kê được tên, `w` thêm và xóa file bên trong, `x` đi vào được. Thư mục mất `x` thì `cd` báo `Permission denied` dù `r` vẫn còn.

**Quyền dạng số.** Mỗi bộ là một số bát phân $m$:

$$
m=4\,r+2\,w+1\,x,\qquad r,w,x\in\{0,1\}
$$

- $r,w,x$: có quyền đó thì bằng 1, không thì bằng 0. Không có đơn vị.
- Ba bộ viết liền nhau: `rwxrw-r--` là $4+2+1=7$, $4+2=6$, $4$, tức `764`.

**Quyền của file mới** do `umask` quyết định. File thường bắt đầu từ `666`, thư mục từ `777`, rồi **tắt** các bit có trong `umask`:

$$
m_{new}=m_{base}\;\&\;\lnot\,m_{umask}
$$

Ở đây $\&$ và $\lnot$ là phép AND, NOT trên từng bit. Với `umask` bằng `0002`: file mới có quyền `664`, đúng như `-rw-rw-r--` ở output phía dưới.

| Lệnh | Giải thích từng phần |
|---|---|
| `chmod u+x go.sh` | `u` chủ (`g` nhóm, `o` khác, `a` tất cả), `+` thêm (`-` bớt, `=` đặt đúng), `x` chạy |
| `chmod 640 go.sh` | Đặt thẳng bằng số: chủ `rw-`, nhóm `r--`, khác `---` |
| `chmod -R u+rwX maps/` | `-R` cả cây; `X` hoa: chỉ thêm quyền chạy cho **thư mục** |
| `sudo chown robot:robot f` | Đổi chủ và nhóm, dạng `chủ:nhóm` |
| `sudo chown -R robot: build/` | `robot:` không ghi nhóm: lấy nhóm chính của `robot` |
| `id`, `groups` | Nhóm của **phiên đang chạy** |
| `id -nG robot` | Nhóm trong **cấu hình** (`-n` in tên, `-G` mọi nhóm) |
| `sudo usermod -aG dialout $USER` | `-G` danh sách nhóm phụ, `-a` **thêm vào**. Thiếu `-a` là bị đuổi khỏi mọi nhóm khác, kể cả `sudo` |

**File và thư mục:**

| Lệnh | Việc và cờ hay dùng |
|---|---|
| `mkdir -p a/b/c` | Tạo cả chuỗi, có sẵn thì không báo lỗi |
| `cp -r src dst` | `-r` cả thư mục; `-i` hỏi trước khi đè; `-a` giữ quyền, ngày, symlink |
| `mv a b` | Đổi tên hoặc chuyển chỗ; `-n` không đè file có sẵn |
| `rm f`, `rm -r d` | Xóa hẳn, **không có thùng rác**; `-i` hỏi từng file |
| `cat`, `less`, `head -n 20`, `tail -n 20` | In hết, xem từng trang (`q` thoát, `/` tìm), đầu, cuối |
| `tail -f log` | Bám theo file đang được ghi |
| `du -sh d` | Tổng dung lượng (`-s` một dòng, `-h` dễ đọc) |
| `df -hT` | Chỗ trống từng ổ, `-T` kèm loại hệ thống file |
| `ln -s đích tên` | Tạo symlink: **đích trước, tên mới sau** |
| `readlink -f tên` | Đi theo mọi symlink, in đường dẫn thật |

**Symlink** là một mẩu giấy ghi đường dẫn. **Hard link** là tên thứ hai của cùng nội dung. Thử thật:

```bash
echo v1 > a.txt; ln -s a.txt sym; ln a.txt hard; ls -li
rm a.txt; cat sym; cat hard
```

```text
2361235 -rw-rw-r-- 2 robot robot    3 Dec 24 13:26 a.txt
2361235 -rw-rw-r-- 2 robot robot    3 Dec 24 13:26 hard
2361236 lrwxrwxrwx 1 robot robot    5 Dec 24 13:26 sym -> a.txt
cat: sym: No such file or directory
v1
```

`a.txt` và `hard` có cùng inode `2361235`, số tên là 2. Xóa `a.txt` thì nội dung còn, vì còn một tên. `sym` thì gãy.

Bạn gặp symlink ở `colcon build --symlink-install`, `/dev/serial/by-id/` và tên cố định do [`udev`](#serial) tạo.

**Tìm kiếm.** `find` tìm theo **tên và thuộc tính**, `grep` và `rg` tìm trong **nội dung**.

| `find` | Nghĩa |
|---|---|
| `find ros2_ws/src` | Bắt đầu từ thư mục này |
| `-name '*.launch.py'` | Theo tên. **Phải có nháy**, nếu không shell tự mở rộng dấu sao |
| `-type f`, `d`, `l` | File, thư mục, symlink |
| `-size +5k`, `-mmin -5` | Lớn hơn 5 kB, sửa trong 5 phút qua |
| `-exec ls -lh {} +` | Chạy lệnh trên kết quả; `{}` là chỗ điền tên, `+` gom một lần |

| `grep` / `rg` | Nghĩa |
|---|---|
| `grep -rn 'chuỗi' thư_mục` | `-r` cả cây, `-n` kèm số dòng |
| `-i`, `-w`, `-l`, `-c` | Không phân biệt hoa thường, cả từ, chỉ in tên file, đếm dòng |
| `-A2`, `-B2`, `-C2` | Thêm 2 dòng sau, trước, cả hai phía |
| `-E 'a|b'` | Regex mở rộng: a hoặc b |
| `--include='*.yaml'` | Chỉ xét loại file này |
| `rg -n 'chuỗi' -t py` | `ripgrep`: mặc định đệ quy, bỏ qua file trong `.gitignore` và file ẩn, `-t` theo ngôn ngữ |

**Ống và chuyển hướng:**

| Viết | Nghĩa |
|---|---|
| `a | b` | Output của `a` thành input của `b` |
| `> f`, `>> f` | Ghi đè, ghi nối |
| `2> f`, `&> f` | Chỉ luồng lỗi, cả hai luồng |
| `a && b`, `a || b` | Chạy `b` khi `a` thành công, khi `a` thất bại |
| `$?` | Mã thoát của lệnh vừa xong: 0 là thành công |

### L2.4. Ví dụ từng bước

**Quyền chạy:**

```text
$ ls -l go.sh
-rw-rw-r-- 1 robot robot 14 Dec 24 13:26 go.sh
$ ./go.sh
bash: ./go.sh: Permission denied
$ chmod u+x go.sh && ls -l go.sh && ./go.sh
-rwxrw-r-- 1 robot robot 14 Dec 24 13:26 go.sh
xin chao
```

Kiểm lại số: $m=4+2+1=7$ cho chủ, $4+2=6$ cho nhóm, $4$ cho người khác. `stat -c '%A %a %U:%G' go.sh` in `-rwxrw-r-- 764 robot:robot`.

**Bẫy `sudo` với `>`:**

```text
$ sudo echo hi > root.txt
bash: root.txt: Permission denied
$ echo hi | sudo tee root.txt
hi
```

Dấu `>` do **shell của bạn** mở file, trước khi `sudo` chạy. `sudo` chỉ nâng quyền cho `echo`. Dùng `sudo tee` để phần mở file cũng có quyền.

**Quyền cổng serial**, thử trên một file thiết bị có cùng chủ và nhóm với cổng thật:

```text
$ ls -l /dev/ttyUSB9
crw-rw---- 1 root dialout 188, 9 Dec 24 13:26 /dev/ttyUSB9
$ python3 -c "open('/dev/ttyUSB9')"
PermissionError: [Errno 13] Permission denied: '/dev/ttyUSB9'
$ sudo usermod -aG dialout robot
$ id -nG           # phiên đang mở
robot
$ id -nG robot     # cấu hình mới
robot dialout
```

Hai lệnh `id` khác nhau: phiên đang mở giữ danh sách nhóm cũ. Phải **đăng xuất rồi đăng nhập lại**. Cả hai repo phần cứng đều có bước này: `_references/esp32-4wd-amr-ros2-humble/README.md:287` và `_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:47`.

**Tìm trong repo thật:**

```bash
rg -n 'create_publisher|create_subscription' ros2_ws/src -t py
```

```text
ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:96:        self.publisher = self.create_publisher(LaserScan, 'scan', qos)
ros2_ws/src/amr_bringup/scripts/auto_explore.py:190:            self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
ros2_ws/src/amr_bringup/scripts/calibrate_odom.py:179:    node.create_subscription(Odometry, 'odom', on_odom, 10)
...
```

Một lệnh cho biết ngay node nào đọc, node nào ghi topic nào.

```bash
grep -rn 'ROS_DOMAIN_ID' firmware_esp32/include firmware_esp32/src
```

```text
firmware_esp32/include/robot_config.h:43:#define ROS_DOMAIN_ID           14
firmware_esp32/src/microros_task.cpp:167:  ignoreResult(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));
```

Dòng này quan trọng: bảng xử lý sự cố ghi domain "mặc định 0" (`_references/esp32-4wd-amr-ros2-humble/README.md:602`), code là **14** (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:43`). Tin code.

### L2.5. Lỗi và bẫy hay gặp

- **`sudo colcon build`**: `build/`, `install/`, `log/` thuộc `root`. Lần sau build thường báo `Permission denied`. Sửa: `sudo chown -R $USER: build install log`.
- **`chmod 777 /dev/ttyUSB0`**: mất hiệu lực ngay khi rút cắm lại, vì `/dev` do kernel và `udev` tạo mới.
- **`rm -r $DIR/`** khi `DIR` rỗng trở thành `rm -r /`. Trong script dùng `"${DIR:?}"`: biến rỗng thì dừng.
- **Tên có dấu cách**: luôn để trong nháy, `"$file"`.
- **`rg` không thấy file bạn chắc chắn có**: nó bỏ qua file trong `.gitignore`. Thêm `--no-ignore`. Ở chính repo sách này, `_references/` bị bỏ qua vì lý do đó.
- **Đầy đĩa vì log**: `~/.ros/log` và bag không tự xóa. `du -h --max-depth=1 ~ | sort -h` cho thấy ai chiếm.

### L2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Tính số của `rwxr-x---`. File tạo mới với `umask 0027` có quyền gì?</summary>

`rwxr-x---` là 7, 5, 0: `750`.

`666` tắt các bit của `027`: chủ $6$, nhóm $6\,\&\,\lnot2=4$, khác $6\,\&\,\lnot7=0$. Kết quả `640`, tức `rw-r-----`.
</details>

<details markdown="1">
<summary markdown="span">2. Chủ file có quyền `---`, nhóm có `rw-`. Chủ file cũng ở trong nhóm đó. Chủ đọc được không?</summary>

Không. Kernel dừng ở tầng đầu tiên khớp, là tầng chủ. Tuy vậy chủ có thể tự `chmod` lại.
</details>

<details markdown="1">
<summary markdown="span">3. Thực hành: liệt kê 5 file lớn nhất trong `ros2_ws/src`.</summary>

```bash
find ros2_ws/src -type f -printf '%s %p\n' | sort -rn | head -n 5
```

`%s` số byte, `%p` đường dẫn, `sort -rn` xếp số giảm dần. Ở repo A, đứng đầu là các file `.stl` trong `amr_description/meshes`.
</details>

<details markdown="1">
<summary markdown="span">4. Thực hành: tìm mọi file YAML của repo A có `inflation_radius`, kèm 2 dòng phía sau.</summary>

```bash
grep -rn -A2 --include='*.yaml' 'inflation_radius' ros2_ws/src
```

Có hai chỗ, cùng giá trị 0.13 m: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:199` và dòng 236.
</details>

---

## L3. Tiến trình và tài nguyên {#processes}

### L3.1. Tại sao cần

Bạn tắt `ros2 launch`, chạy lại, và RViz giật giữa hai vị trí. Lý do: node cũ vẫn sống. Hai node cùng tên cùng phát một topic. Muốn hết phải biết **tìm** tiến trình, **gửi tín hiệu** đúng cách, và **chạy nền** mà không tạo ra tiến trình mồ côi.

### L3.2. Hình dung

Tiến trình là một cây. `ros2 launch` là cha, các node là con. Terminal đóng thì cả nhóm nhận `SIGHUP`. `systemd` là tổ tiên, mang PID 1.

```mermaid
flowchart LR
    SD["systemd<br/>PID 1"] --> T["bash<br/>trong terminal"]
    T -->|"Ctrl+C: SIGINT<br/>cho cả nhóm"| L["ros2 launch"]
    L --> N1["lidar_bridge"]
    L --> N2["robot_state_publisher"]
```

Ctrl+C gửi `SIGINT` cho **cả nhóm** đang ở tiền cảnh, nên cha và con cùng nhận. `kill PID` gửi `SIGTERM` cho **một** tiến trình. Khác biệt này sinh ra lỗi khó chịu nhất ở mục L3.5.

### L3.3. Giải phẫu

**Tín hiệu:**

| Tín hiệu | Số | Cách gửi | Chương trình làm gì |
|---|---|---|---|
| `SIGINT` | 2 | Ctrl+C, `kill -INT` | Bắt được: node dừng động cơ rồi thoát |
| `SIGTERM` | 15 | `kill` (mặc định) | Bắt được |
| `SIGKILL` | 9 | `kill -9` | **Không bắt được**: chết ngay, không dọn dẹp |
| `SIGHUP` | 1 | Đóng terminal | Mặc định là chết |

**Mã thoát** khi chết vì tín hiệu số $s$ là $128+s$. `SIGKILL` cho $128+9=137$, `SIGTERM` cho $128+15=143$. Thấy `137` trong log Docker hay CI thường là hết RAM.

**Xem tiến trình:**

| Lệnh | Giải thích cờ |
|---|---|
| `ps aux` | `a` của mọi người dùng, `u` có cột CPU và RAM, `x` cả tiến trình không gắn terminal |
| `ps -eo pid,ppid,ni,pcpu,rss,etime,cmd --sort=-pcpu` | `-e` tất cả, `-o` tự chọn cột, `--sort=-` giảm dần |
| `pgrep -af lidar_bridge` | `-f` tìm trong cả dòng lệnh, `-a` in dòng lệnh |
| `pstree -p PID` | Cây con kèm PID |
| `htop -u robot` | Theo thời gian thực. `F4` lọc, `F5` dạng cây, `F6` sắp xếp, `F9` gửi tín hiệu, `H` ẩn thread |
| `free -h`, `uptime`, `nproc` | RAM, tải trung bình, số nhân |
| `lsof FILE`, `fuser -v FILE` | Ai đang mở file, cổng serial hay cổng mạng này |

`PPID` là PID của cha. `RSS` là RAM thật (kB). `VSZ` là không gian địa chỉ đã xin, thường lớn hơn nhiều và không đáng lo.

**Dừng tiến trình:**

| Lệnh | Gửi cho |
|---|---|
| `kill -INT 2657` | Một PID |
| `kill -INT -- -2654` | **Cả nhóm** 2654 (số âm). `--` để shell không hiểu nhầm là cờ |
| `pkill -INT -f 'ros2 launch amr'` | Mọi tiến trình có dòng lệnh khớp |
| `pkill -x sleep` | Khớp **đúng** tên |
| `timeout -s INT 10 lệnh` | Tự gửi `SIGINT` sau 10 giây, mã thoát 124 |

**Chạy nền trong một terminal:**

| Phím hoặc lệnh | Việc |
|---|---|
| `lệnh &` | Chạy nền |
| Ctrl+Z, `bg`, `fg` | Tạm dừng, cho chạy tiếp ở nền, kéo lại tiền cảnh |
| `jobs -l` | Danh sách, `-l` kèm PID |
| `kill %1`, `disown %2` | Theo số job; bỏ job khỏi danh sách để nó sống khi đóng terminal |

**Giữ phiên khi mất SSH.** Mất Wi-Fi thì SSH đóng, mọi lệnh đang chạy nhận `SIGHUP`. `tmux` và `screen` giữ phiên trên máy từ xa.

| Việc | `tmux` | `screen` |
|---|---|---|
| Mở phiên tên `robot` | `tmux new -s robot` | `screen -S robot` |
| Rời ra, phiên vẫn chạy | Ctrl+B rồi `d` | Ctrl+A rồi `d` |
| Xem các phiên | `tmux ls` | `screen -ls` |
| Vào lại | `tmux attach -t robot` | `screen -r robot` |
| Cửa sổ mới | Ctrl+B rồi `c` | Ctrl+A rồi `c` |
| Chia đôi dọc, ngang | Ctrl+B rồi `%`, `"` | |
| Cuộn xem lại | Ctrl+B rồi `[`, thoát bằng `q` | Ctrl+A rồi `[` |
| Đóng phiên | `tmux kill-session -t robot` | `screen -S robot -X quit` |

`Terminator` chia ô trên máy có màn hình: Ctrl+Shift+E chia dọc, Ctrl+Shift+O chia ngang, Alt+mũi tên để đổi ô. Nó **không** giữ phiên khi mất SSH.

`screen /dev/ttyUSB0 115200` còn dùng làm cửa sổ đọc serial. Thoát: Ctrl+A rồi `k`.

**`systemd`: chạy khi khởi động, tự chạy lại khi chết.** File dưới đây đã chạy thật với repo A `[Đề xuất mới - chưa có trong repo gốc]`:

```ini
--8<-- "docs/scripts/amr-bringup.service"
```

| Dòng | Nghĩa |
|---|---|
| `After`, `Wants` | Đợi mạng lên rồi mới chạy |
| `User` | Không chạy bằng `root` |
| `Environment` | `systemd` không đọc `~/.bashrc`, phải khai ở đây |
| `ExecStart` | Đường dẫn tuyệt đối. `exec` thay `bash` bằng `ros2`, bớt một tầng tiến trình |
| `Restart=on-failure`, `RestartSec` | Chết vì lỗi thì đợi 3 s rồi chạy lại |
| `KillSignal=SIGINT` | Dừng như Ctrl+C. Mặc định `systemd` gửi cho **mọi** tiến trình của dịch vụ |
| `WantedBy` | `enable` sẽ gắn vào mức khởi động bình thường |

```bash
sudo cp docs/scripts/amr-bringup.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now amr-bringup
systemctl status amr-bringup
```

| `systemctl` | Việc |
|---|---|
| `start`, `stop`, `restart` | Ngay bây giờ |
| `enable`, `disable` | Khi khởi động máy. `--now` làm cả hai |
| `status`, `is-active`, `is-enabled` | Xem |
| `daemon-reload` | Đọc lại file `.service` sau khi sửa |

| `journalctl` | Nghĩa |
|---|---|
| `-u amr-bringup` | Chỉ dịch vụ này |
| `-f` | Bám theo, như `tail -f` |
| `-n 20`, `--since '10 min ago'` | 20 dòng cuối, từ 10 phút trước |
| `-b`, `-b -1` | Từ lần khởi động này, lần trước |
| `-p warning` | Mức `systemd` từ `warning` trở lên |
| `-k` | Log của kernel, giống `dmesg` |

### L3.4. Ví dụ từng bước

**Đọc `htop`** khi chạy bringup của repo A với ESP32 giả, máy 4 nhân:

```text
    0[                                    0.0%]   Tasks: 21, 46 thr; 1 running
    1[                                    0.0%]   Load average: 0.39 0.46 0.27
    2[|                                   1.0%]   Uptime: 00:11:07
    3[|||                                 5.0%]
  Mem[|||||||||||||||||||||||||||535M/15.7G]

    PID USER      PRI  NI  VIRT   RES   SHR S CPU%-MEM%   TIME+  Command
   2682 robot      20   0  613M 59792 29872 S  4.0  0.4  0:04.62 python3 .../fake_esp32_base.py
   2659 robot      20   0  562M 26064 19312 S  1.0  0.2  0:00.85 .../robot_state_publisher
```

1. `CPU%` 4.0 là 4 % của **một** nhân. Cả máy có 4 nhân, tức $400\,\%$, nên node này dùng $4/400=1\,\%$ máy.
2. Tải trung bình 0.39 trên 4 nhân: còn rất rảnh. Tải lớn hơn số nhân nghĩa là có việc phải xếp hàng.
3. RAM thật là 59 792 kB, khoảng 58 MB, dù `VIRT` là 613 MB.
4. Node Python có 12 thread (`grep Threads /proc/PID/status`), dù code chỉ tạo một. Phần còn lại là của DDS.

**Ai đang giữ cổng?**

```text
$ sudo lsof -iUDP:8889 -n -P
COMMAND    PID  USER   FD   TYPE DEVICE SIZE/OFF NODE NAME
lidar_bri 2657 robot   15u  IPv4  19040      0t0  UDP *:8889
```

Với cổng serial: `fuser /dev/ttyUSB0`. Repo C kiểm tra đúng cách này trước khi mở cổng: `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/robot_real.sh:20`.

**Dịch vụ tự hồi phục.** Giết `ros2 launch` bằng `kill -9` rồi hỏi `systemd`:

```text
$ systemctl is-active amr-bringup        # sau 1 giây
activating
$ systemctl is-active amr-bringup        # sau 6 giây
active
$ systemctl show amr-bringup -p NRestarts
NRestarts=1
```

### L3.5. Lỗi và bẫy hay gặp

**Bẫy lớn nhất: `kill` vào `ros2 launch` để lại node mồ côi.** Đo trên Humble, launch file `lidar_bridge.launch.py` của repo A:

| Gửi gì, cho ai | Kết quả |
|---|---|
| Ctrl+C trong terminal | Cha và con cùng thoát |
| `kill -INT PID` (cha), chạy ở terminal | `launch` chuyển `SIGINT` cho con, hết sau 0.4 s |
| `kill -TERM PID` (cha) | Cha chết, **node con vẫn sống**, `PPID` thành 1 |
| `kill -INT PID` (cha), chạy bằng `&` **trong script** | **Không có gì xảy ra**: sau 16 s cả hai vẫn còn |

Hai dòng cuối là hai lỗi khác nhau:

- `ros2 launch` không chuyển `SIGTERM` cho con. `ros2 run` cũng vậy. Mà `kill` và `pkill` mặc định gửi đúng `SIGTERM`.
- `bash` không tương tác đặt mọi lệnh chạy bằng `&` thành **bỏ qua** `SIGINT`. Nhìn thấy trong `/proc/PID/status`: dòng `SigIgn` có bit thứ hai bật.

Dấu hiệu là `ros2 node list` in tên trùng kèm cảnh báo:

```text
WARNING: Be aware that there are nodes in the graph that share an exact name, which can have unintended side effects.
/lidar_bridge
/lidar_bridge
```

Tìm kẻ mồ côi bằng cột `PPID`:

```bash
ps -eo pid,ppid,etime,cmd | awk '$2==1' | grep -E 'ros|lidar'
```

Cách tránh: Ctrl+C, hoặc dùng [`run_robot.sh`](#shell), hoặc `systemd`.

- **`kill -9` là lựa chọn đầu tiên**: node không kịp gửi lệnh dừng động cơ. Robot chỉ dừng nhờ watchdog 0.5 s của firmware (`CMD_VEL_TIMEOUT_MS`). Thử `-INT`, rồi `-TERM`, cuối cùng mới `-9`.
- **`pkill -f mẫu` tự bắn vào mình**: dòng lệnh của `bash -c "pkill -f talker"` cũng chứa chữ `talker`. Đo được shell chết với mã 143. Viết `pkill -f '[t]alker'`: mẫu khớp `talker`, còn dòng lệnh chứa `[t]alker` thì không.
- **`journalctl` in rất ít**: người dùng thường chỉ thấy log của mình. Dùng `sudo journalctl`, hoặc vào nhóm `systemd-journal`.
- **`-p warning` không lọc được log của ROS**: `[WARN]` của ROS chỉ là chữ, `systemd` ghi mọi dòng ở mức `info`. Lọc bằng `journalctl -u ... | grep WARN`.

### L3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Container ROS thoát với mã 137. Nghĩ tới điều gì đầu tiên?</summary>

$137-128=9$: `SIGKILL`. Thường do kernel hết RAM (`sudo dmesg | grep -i oom`), hoặc `docker stop` chờ quá hạn.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: mở `tmux`, chạy `ping 127.0.0.1`, rời ra, đóng terminal, mở terminal mới và vào lại.</summary>

```bash
tmux new -s thu
ping 127.0.0.1
# Ctrl+B rồi d, đóng cửa sổ, mở lại
tmux attach -t thu
```

`ping` vẫn đang đếm. Kết thúc: Ctrl+C rồi `exit`.
</details>

<details markdown="1">
<summary markdown="span">3. Thực hành: tái hiện node mồ côi rồi dọn.</summary>

```bash
ros2 run demo_nodes_cpp talker &
kill -TERM $!
ps -eo pid,ppid,cmd | grep '[t]alker'
```

Dòng còn lại có `PPID` 1 (hoặc PID của `systemd --user`). Dọn: `pkill -INT -f '[t]alker'`.
</details>

<details markdown="1">
<summary markdown="span">4. Máy 8 nhân, `htop` báo node dùng 250 % CPU. Node dùng bao nhiêu phần của máy, và nó có mấy thread đang bận?</summary>

$250/800\approx31\,\%$ máy. Ít nhất 3 thread, vì một thread không vượt quá 100 %.
</details>

---

## L4. USB, serial và tên cố định {#serial}

### L4.1. Tại sao cần

ESP32 hôm nay là `/dev/ttyUSB0`, rút cắm lại thành `/dev/ttyUSB1`. Đây là dòng đầu tiên trong bảng lỗi của repo C (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:170`). Robot có hai thiết bị serial thì thứ tự khi khởi động là ngẫu nhiên, và driver LiDAR có thể mở nhầm cổng của ESP32.

### L4.2. Hình dung

Số `0`, `1` chỉ là **thứ tự cắm**. Muốn tên cố định phải dựa vào thứ không đổi: mã nhà sản xuất, số serial của chip, hoặc **ổ cắm vật lý**.

```mermaid
flowchart LR
    U["Cắm USB"] --> K["Kernel<br/>tạo ttyUSB0"]
    K --> D["udev đọc<br/>/etc/udev/rules.d"]
    D --> S["Symlink<br/>/dev/esp32_base"]
    D --> G["Nhóm dialout<br/>quyền 0660"]
```

### L4.3. Giải phẫu

| Lệnh | Việc |
|---|---|
| `lsusb` | Liệt kê thiết bị USB. `-t` dạng cây kèm tốc độ, `-v -d 10c4:ea60` chi tiết một mã |
| `sudo dmesg -w` | Log kernel, `-w` chờ dòng mới. Mở trước, cắm sau |
| `ls -l /dev/serial/by-id/` | Tên ổn định mà Ubuntu tự tạo |
| `udevadm info -a -n /dev/ttyUSB0` | Mọi thuộc tính dùng được trong luật. `-a` đi ngược lên thiết bị cha, `-n` theo tên file |
| `sudo udevadm control --reload` | Đọc lại luật |
| `sudo udevadm trigger` | Áp dụng cho thiết bị đang cắm |
| `sudo udevadm test /sys/class/tty/ttyUSB0` | Chạy thử, in từng luật khớp |

Khi cắm một board ESP32 dùng chip CP2102 (**minh họa**, máy thử không có USB):

```text
$ lsusb
Bus 001 Device 007: ID 10c4:ea60 Silicon Labs CP210x UART Bridge
$ sudo dmesg -w
usb 1-2: New USB device found, idVendor=10c4, idProduct=ea60, bcdDevice= 1.00
usb 1-2: SerialNumber: 0001
usb 1-2: cp210x converter now attached to ttyUSB0
```

- `10c4:ea60` là `idVendor:idProduct`. Chip hay gặp khác: `1a86:7523` là CH340.
- `1-2` là **vị trí**: bus 1, cổng 2. Cắm sang ổ khác thì số này đổi.
- `SerialNumber` là của chip. CH340 phổ biến không có. Nhiều board CP2102 rẻ tiền cùng mang số `0001`.

**File luật** `[Đề xuất mới - chưa có trong repo gốc]`. Ở repo A, LiDAR nối thẳng vào ESP32 nên laptop chỉ thấy một cổng. Luật thứ hai dành cho robot có LiDAR cắm USB.

```text
--8<-- "docs/scripts/99-robot-serial.rules"
```

| Phần | Nghĩa |
|---|---|
| `==` | **So khớp**. Mọi điều kiện trên dòng phải đúng |
| `=`, `+=` | **Gán**, thêm vào danh sách |
| `SUBSYSTEM=="tty"` | Chỉ xét file cổng serial, không xét chính con chip USB |
| `ATTRS{...}` | Thuộc tính của thiết bị **hoặc một thiết bị cha** (chữ `S`). `ATTR` không có `S` chỉ xét chính nó |
| `KERNELS=="1-2"` | Tên của thiết bị cha: ổ cắm vật lý |
| `SYMLINK+="lidar"` | Tạo `/dev/lidar`. Tên `ttyUSB0` vẫn còn |
| `GROUP`, `MODE` | Nhóm và quyền của file thiết bị |
| `ENV{ID_MM_DEVICE_IGNORE}="1"` | Dặn ModemManager đừng thử nói chuyện với cổng này |

Mọi `ATTRS` và `KERNELS` trên một dòng phải cùng nằm ở **một** thiết bị cha. `udevadm info -a` in từng khối cho từng thiết bị: lấy các giá trị trong cùng một khối.

Số `99` trong tên file: các file được đọc theo thứ tự tên, `99` chạy sau cùng.

### L4.4. Ví dụ từng bước

Cài luật và kiểm tra. Output này lấy từ một cổng `ttyS0` thật, với luật khớp theo `KERNEL=="ttyS0"`:

```bash
sudo cp docs/scripts/99-robot-serial.rules /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger
sudo udevadm test /sys/class/tty/ttyS0 2>&1 | grep rules
ls -l /dev/esp32_base
```

```text
ttyS0: /etc/udev/rules.d/99-lab.rules:1 GROUP 20
ttyS0: /etc/udev/rules.d/99-lab.rules:1 MODE 0660
ttyS0: /etc/udev/rules.d/99-lab.rules:1 LINK 'esp32_base'
lrwxrwxrwx 1 root root 5 Dec 24 13:46 /dev/esp32_base -> ttyS0
```

Ba dòng đầu cho biết **file nào, dòng mấy** đã khớp. Không thấy dòng nào của bạn nghĩa là điều kiện sai.

Dùng tên mới với driver của repo C, không sửa code:

```bash
ros2 launch arm_bringup robot.launch.py serial_port:=/dev/esp32_base
```

Repo C không có luật `udev`. Nó tự dò bằng `/dev/serial/by-id/` và `readlink -f`: `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/robot_real.sh:7`. Cách đó đủ khi chỉ có **một** thiết bị serial.

### L4.5. Lỗi và bẫy hay gặp

- **CH340 cắm vào là mất**: `brltty` (màn hình chữ nổi) chiếm cổng trên Ubuntu 22.04. Gỡ: `sudo apt remove brltty`. Cả repo A (`_references/esp32-4wd-amr-ros2-humble/README.md:293`) và repo C (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:48`) đều gặp.
- **Không thấy gì trong `dmesg`**: cáp chỉ có dây nguồn. Đổi cáp trước khi nghi driver.
- **Viết `=` thay cho `==`**: ở phép so `SUBSYSTEM`, `udev` trên Ubuntu 22.04 báo `Invalid operator for SUBSYSTEM` và bỏ qua dòng đó. Thông báo chỉ hiện trong `udevadm test` hoặc `journalctl`, không hiện khi `reload`.
- **Hai board cùng số serial `0001`**: cả hai giành tên `/dev/esp32_base`. Dùng `KERNELS` theo ổ cắm.
- **Hai chương trình cùng mở một cổng**: mỗi bên nhận một phần số byte, cả hai đều hỏng. Tắt Serial Monitor của PlatformIO trước khi chạy agent.
- **Mở cổng làm ESP32 khởi động lại**: mạch nạp tự động nối DTR và RTS với chân EN, IO0. Đợi khoảng 2 giây rồi mới nói chuyện.

### L4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Hai ESP32 giống hệt, cùng `10c4:ea60`, cùng serial `0001`. Viết phần điều kiện để phân biệt.</summary>

Theo ổ cắm: một dòng `KERNELS=="1-1"`, dòng kia `KERNELS=="1-2"`, vẫn giữ `SUBSYSTEM` và hai mã. Điều kiện kèm theo: không được đổi ổ cắm. Dán nhãn lên ổ.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: xem thuộc tính của một cổng `tty` có sẵn trên máy bạn.</summary>

```bash
udevadm info -a -n /dev/ttyS0 | head -n 20
```

Khối đầu có `KERNEL=="ttyS0"` và `ATTR{...}`: chính thiết bị. Các khối sau có `KERNELS`, `ATTRS`: thiết bị cha.
</details>

<details markdown="1">
<summary markdown="span">3. Sửa luật xong, `reload` xong, `/dev/lidar` vẫn không có. Hai bước kiểm tra tiếp theo?</summary>

`sudo udevadm trigger` hoặc rút cắm lại, vì luật chỉ chạy khi có sự kiện. Rồi `sudo udevadm test /sys/class/tty/ttyUSB0` để xem dòng luật có khớp không.
</details>

---

## L5. Mạng cho robot {#network}

### L5.1. Tại sao cần

Robot repo A chạy Wi-Fi: ESP32 gửi UDP tới cổng 8888 và 8889 của laptop. Hai máy cùng ROS 2 tìm nhau bằng multicast. Khi "không thấy topic", phải trả lời theo đúng thứ tự: có mạng không, có tới nơi không, cổng có mở không, multicast có qua không.

### L5.2. Hình dung

```mermaid
flowchart TB
    A["1. Có IP không?<br/>ip -br a"] --> B["2. Tới nhau không?<br/>ping"]
    B --> C["3. Có ai nghe cổng không?<br/>ss -ulpn"]
    C --> D["4. Tường lửa có chặn không?<br/>ufw status"]
    D --> E["5. Multicast có qua không?<br/>ros2 multicast"]
```

Đi từ dưới lên, dừng ở bước đầu tiên hỏng. Sửa DDS khi `ping` còn chưa được là phí thời gian.

### L5.3. Giải phẫu

| Lệnh | Giải thích |
|---|---|
| `ip -br a` | `-br` gọn một dòng mỗi card, `a` là `address` |
| `ip r` | Bảng định tuyến: đi đâu qua card nào |
| `hostname -I` | Mọi IP của máy, dùng để điền `AGENT_IP` cho ESP32 |
| `ping -c 3 -W 1 IP` | Gửi 3 gói, chờ mỗi gói 1 s |
| `ss -tulpn` | `-t` TCP, `-u` UDP, `-l` đang nghe, `-p` tên tiến trình, `-n` in số cổng |
| `sudo tcpdump -ni eth0 udp port 8889` | Xem gói thật đi qua card. `-n` không đổi ra tên, `-i` chọn card |
| `ip maddr show dev eth0` | Các nhóm multicast đang tham gia |

`sudo` cho `ss` để thấy tiến trình của người dùng khác.

**Địa chỉ và mặt nạ.** `192.168.50.10/24`: 24 bit đầu là số của mạng, $32-24=8$ bit còn lại là số của máy. Số máy dùng được:

$$
N=2^{32-n}-2
$$

- $n$: số bit của mặt nạ, ở đây 24. $N=2^8-2=254$, không có đơn vị.
- Trừ 2 vì địa chỉ đầu là tên mạng, địa chỉ cuối `.255` là broadcast.

Hai máy cùng mạng khi 24 bit đầu giống nhau. `192.168.50.10` và `192.168.51.20` **không** cùng mạng `/24`: multicast discovery của DDS không đi qua router.

**SSH và SCP:**

| Lệnh | Việc |
|---|---|
| `ssh robot@192.168.50.20` | Mở shell trên máy kia |
| `ssh pi 'lệnh'` | Chạy một lệnh rồi về |
| `ssh -t pi htop` | `-t` cấp terminal, cần cho chương trình toàn màn hình |
| `ssh-keygen -t ed25519` | Tạo cặp khóa. File không có đuôi `.pub` là **bí mật** |
| `ssh-copy-id robot@192.168.50.20` | Chép khóa công khai sang, từ đó không cần mật khẩu |
| `scp file pi:~/` | Chép sang. `-r` cả thư mục. Đích phải có dấu `:` |

`~/.ssh/config` đặt tên tắt:

```text
Host pi
  HostName 192.168.50.20
  User robot
  ServerAliveInterval 5
```

`ServerAliveInterval 5`: hỏi thăm mỗi 5 giây, mất Wi-Fi thì phiên đóng nhanh thay vì treo.

**`ufw`:**

| Lệnh | Việc |
|---|---|
| `sudo ufw status numbered` | Xem luật, có đánh số |
| `sudo ufw allow OpenSSH` | Cho SSH. **Làm trước khi `enable` trên máy từ xa** |
| `sudo ufw allow 8888/udp comment 'micro-ROS agent'` | Cho một cổng, một giao thức |
| `sudo ufw allow from 192.168.50.0/24` | Cho cả mạng nội bộ |
| `sudo ufw delete 3` | Xóa luật số 3 |
| `sudo ufw enable`, `disable` | Bật, tắt |

### L5.4. Ví dụ từng bước

**Bước 1 đến 3** trên phòng tập:

```text
$ ip -br a
lo               UNKNOWN        127.0.0.1/8
eth0@if15        UP             192.168.50.10/24
$ ping -c 3 192.168.50.20
3 packets transmitted, 3 received, 0% packet loss, time 2041ms
rtt min/avg/max/mdev = 0.050/0.307/0.800/0.348 ms
$ sudo ss -ulpn 'sport = :8889'
State  Recv-Q Send-Q Local Address:Port Peer Address:PortProcess
UNCONN 0      0            0.0.0.0:8889      0.0.0.0:*    users:(("lidar_bridge",pid=2657,fd=15))
```

`0.0.0.0:8889` là nghe trên **mọi** card. Nếu thấy `127.0.0.1:8889` thì máy khác không vào được. `Recv-Q` tăng mãi nghĩa là chương trình đọc không kịp.

**Bước 4, tường lửa với ROS 2.** Bật `ufw` và mở đúng ba cổng như README của repo A hướng dẫn (`_references/esp32-4wd-amr-ros2-humble/README.md:243`):

```text
$ sudo ufw status
8888/udp                   ALLOW       Anywhere                   # micro-ROS agent
8889/udp                   ALLOW       Anywhere                   # AMR LiDAR
OpenSSH                    ALLOW       Anywhere
```

ESP32 vào được. Nhưng từ máy `pi`, `ros2 topic list` chỉ còn hai topic của chính nó:

```text
/parameter_events
/rosout
```

Hai cổng kia dành cho ESP32, không phải cho DDS. Mở cả mạng nội bộ:

```bash
sudo ufw allow from 192.168.50.0/24 comment 'ROS 2 LAN'
```

Sau lệnh này `pi` thấy đủ 9 topic, `/odom` đo được 30 Hz. Vì sao không mở từng cổng theo công thức: xem [mục 01.1](book/01_architecture_dds_tf2.md#rmw), Cyclone DDS chọn cổng unicast từ dải cổng tạm.

**Bước 5, multicast.** Trên `laptop` chạy lệnh nhận, trên `pi` chạy lệnh gửi:

```text
laptop$ ros2 multicast receive
Waiting for UDP multicast datagram...
Received from 192.168.50.20:43408: 'Hello World!'

pi$ ros2 multicast send
Sending one UDP multicast datagram...
```

Đổi vai hai máy và thử lại, vì có mạng chỉ thông một chiều. Muốn thấy gói discovery thật:

```text
$ sudo tcpdump -ni eth0 'udp and dst net 224.0.0.0/4'
13:27:48.791680 IP 192.168.50.10.37913 > 239.255.0.1.7400: UDP, length 280
```

`239.255.0.1` là nhóm discovery của DDS, cổng 7400 ứng với domain 0.

### L5.5. Lỗi và bẫy hay gặp

- **Ping được mà không thấy topic**: ping là unicast ICMP, discovery là multicast UDP. Điểm phát Wi-Fi có thể chặn multicast, hoặc bật *AP isolation* để các máy không thấy nhau. Tắt isolation, không dùng mạng khách, hoặc khai địa chỉ tĩnh trong [file XML của DDS](02_ros2_cli_from_zero.md#dds).
- **Bật `ufw` qua SSH khi chưa mở SSH**: tự khóa mình ở ngoài.
- **Phân biệt chặn và không có ai nghe**: thử một cổng TCP. Bị `ufw` chặn thì **treo** tới hết giờ. Không có ai nghe thì báo ngay `Connection refused`. Cả hai đã đo trên phòng tập.
- **Wi-Fi giật mỗi vài trăm ms**: card laptop bật tiết kiệm điện. Repo A tắt bằng `iw dev <card> set power_save off` và cấu hình NetworkManager (README, mục 4.5).
- **ESP32 không vào mạng 5 GHz**: chip chỉ có 2.4 GHz.
- **Đồng hồ hai máy lệch nhau**: TF báo lỗi ngoại suy. Cài `chrony` trên cả hai. Lý thuyết ở [mục 3.4](book/03_lidar_deskew.md#stamps).
- **`scp -r` cả workspace sang Pi**: thư mục `build/` và `install/` chứa đường dẫn tuyệt đối và mã máy x86. Chỉ chép `src/` rồi build lại.

### L5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Laptop `10.0.0.5/16`, robot `10.0.3.7/16`. Cùng mạng không? Có bao nhiêu địa chỉ máy?</summary>

Cùng: 16 bit đầu là `10.0`. $N=2^{16}-2=65534$.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: tìm chương trình đang nghe cổng 22 trên máy bạn.</summary>

```bash
sudo ss -tlpn 'sport = :22'
```

Thấy `sshd`. Trống nghĩa là chưa cài: `sudo apt install openssh-server`.
</details>

<details markdown="1">
<summary markdown="span">3. ESP32 báo đã kết nối Wi-Fi nhưng `lidar_bridge` cảnh báo chưa nhận gói nào. `tcpdump` trên laptop thấy gói tới cổng 8889. Lỗi ở đâu?</summary>

Gói đã tới card mạng nên Wi-Fi và địa chỉ đúng. `tcpdump` đọc **trước** tường lửa, nên nghi `ufw` đầu tiên: `sudo ufw allow 8889/udp`. Nếu log đếm "gói lỗi" tăng thì sai định dạng gói (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:191`).
</details>

---

## L6. Shell script an toàn {#shell}

### L6.1. Tại sao cần

Mở 5 terminal, `source` 5 lần, chạy 5 lệnh, quên một cái. Script giải quyết việc đó, nhưng script viết ẩu còn tệ hơn: lệnh giữa hỏng mà vẫn chạy tiếp, hoặc tắt script nhưng node vẫn sống.

### L6.2. Hình dung

```mermaid
flowchart LR
    A["Bật chế độ<br/>nghiêm ngặt"] --> B["Nạp môi trường<br/>khóa một bản"]
    B --> C["Mỗi lệnh<br/>một nhóm riêng"]
    C --> D["Đợi lệnh<br/>đầu tiên chết"]
    D --> E["trap EXIT<br/>dọn mọi nhóm"]
```

Nguyên tắc: **một node chết thì cả nhóm dừng**, và mọi đường thoát đều đi qua cùng một hàm dọn dẹp.

### L6.3. Giải phẫu

**Chế độ nghiêm ngặt:**

```bash
--8<-- "docs/scripts/run_robot.sh:strict"
```

| Cờ | Không có thì sao | Có thì sao |
|---|---|---|
| `-e` | Lệnh hỏng, script chạy tiếp | Dừng ở lệnh hỏng đầu tiên |
| `-u` | Biến gõ sai tên thành chuỗi rỗng | Báo `unbound variable` rồi dừng |
| `-o pipefail` | `hỏng | grep x` lấy mã thoát của `grep` | Lấy mã lỗi cuối cùng trong ống |
| `-E` | `trap ERR` không chạy trong hàm | Có chạy |

`trap 'lệnh' ERR` in số dòng và lệnh vừa hỏng. Cú pháp hay dùng khác:

| Viết | Nghĩa |
|---|---|
| `"$1"`, `"$@"`, `$#` | Tham số 1, mọi tham số (giữ nguyên dấu cách), số tham số |
| `${VAR:-mặc_định}` | Dùng giá trị mặc định khi biến trống hoặc chưa đặt |
| `${VAR:?thông báo}` | Dừng với thông báo khi trống |
| `$(lệnh)` | Thay bằng output của lệnh |
| `$!`, `$?`, `$$` | PID của lệnh nền cuối, mã thoát, PID của chính script |
| `[ -f f ]`, `-d`, `-e`, `-z "$a"` | Là file, là thư mục, tồn tại, chuỗi rỗng |

**Nạp môi trường.** `set -u` và `setup.bash` của ROS **đánh nhau**. Output thật:

```text
$ bash -c 'set -u; source /opt/ros/humble/setup.bash; echo toi duoc day'
/opt/ros/humble/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable
```

Vì thế [`ros_env.sh`](scripts/ros_env.sh) `[Đề xuất mới - chưa có trong repo gốc]` tạm tắt `-u` quanh lệnh `source`, xong thì trả lại:

```bash
--8<-- "docs/scripts/ros_env.sh:env"
```

- `local_setup.bash` chỉ nạp workspace này. `setup.bash` nạp thêm các underlay ghi lúc build. Ở đây `/opt/ros` đã nạp riêng nên dùng bản `local`.
- Domain mặc định 14 để khớp firmware repo A.

**Chỉ cho chạy một bản.** `flock` khóa một file. Kernel tự nhả khóa khi tiến trình chết, kể cả `kill -9`, nên không có khóa "kẹt" như khi tự tạo file `.pid`:

```bash
--8<-- "docs/scripts/run_robot.sh:lock"
```

`exec 9>file` mở file với số mô tả 9. `flock -n 9`: thử khóa, không đợi. Repo C khóa camera bằng đúng cách này: `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/camera.sh:9`.

**Khởi động và đợi:**

```bash
--8<-- "docs/scripts/run_robot.sh:start"
```

- `setsid`: mỗi lệnh có nhóm tiến trình riêng, để `kill -- -PID` tới được cả node con. Đây là lời giải cho bẫy ở [L3.5](#processes).
- `env --default-signal=INT,QUIT`: lệnh chạy nền trong script bị đặt **bỏ qua** `SIGINT`. Dòng này khôi phục lại.
- `9>&-`: đóng file khóa trong tiến trình con, nếu không node con sẽ giữ khóa hộ.
- `wait -n`: trở về ngay khi lệnh **đầu tiên** kết thúc.

**Dọn dẹp, leo thang dần:**

```bash
--8<-- "docs/scripts/run_robot.sh:stop"
```

`SIGINT` trước để node dừng động cơ, sau 5 s mới `SIGTERM`, thêm 5 s mới `SIGKILL`. Thời gian dừng dài nhất với một nhóm cứng đầu là khoảng $3\times5=15$ s.

### L6.4. Ví dụ từng bước

Chạy với hai lệnh giả, lệnh thứ hai chết sau 1 giây với mã 3:

```text
$ ./run_robot.sh "sleep 300" "bash -c 'sleep 1; exit 3'"
started [8043] sleep 300
started [8044] bash -c 'sleep 1; exit 3'
logs: /home/robot/lab/logs1
one command ended with status 3: stopping the others
$ echo $?
3
$ pgrep -c sleep
0
```

1. `wait -n` trở về với mã 3 sau 1 giây.
2. `exit 3` kích hoạt `trap EXIT`, tức `stop_all`.
3. `sleep 300` nhận `SIGINT` và thoát. Không còn tiến trình nào.

Chạy thật với repo A và ESP32 giả, dừng bằng `kill -TERM`, là đúng tình huống đã sinh ra node mồ côi ở L3.5:

```bash
export ROS_WS=~/esp32-4wd-amr-ros2-humble/ros2_ws
docs/scripts/run_robot.sh &
sleep 6
kill -TERM %1
wait %1; echo "mã $?"
pgrep -af '[l]idar_bridge|[r]obot_state_pub|[r]os2 launch' | wc -l
```

```text
mã 143
0
```

Không còn node nào. Trường hợp xấu nhất, một lệnh cố tình bỏ qua cả `INT` và `TERM`, đo được 10.2 s rồi bị `KILL`.

**Kiểm tra script trước khi chạy:** `bash -n file.sh` chỉ xét cú pháp. `shellcheck file.sh` tìm lỗi thói quen. `bash -x file.sh` in từng lệnh khi chạy.

### L6.5. Lỗi và bẫy hay gặp

- **`set -e` không bắt mọi lỗi**: lệnh trong `if`, hoặc đứng trước `&&`, `||`, hỏng thì script vẫn chạy tiếp. `local x=$(lệnh)` che mã lỗi của `lệnh`. Tách thành hai dòng.
- **Chỉ có `set -u` như script của repo A** (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/save_map.sh:2`): tác giả phải tự thêm `|| { ...; exit 1; }` sau từng lệnh. Script cũng không nhận `--help`: gọi `save_map --help` thì chữ `--help` bị coi là tên bản đồ và `mkdir` báo lỗi rối rắm (đã thử).
- **File soạn trên Windows**: báo `bad interpreter: /bin/bash^M`. Đổi xuống dòng: `sed -i 's/\r$//' file.sh`.
- **`sleep 5` để đợi node khác**: máy chậm hơn là hỏng. Đợi đúng điều kiện: `until ros2 topic list | grep -q '^/scan$'; do sleep 0.5; done`.
- **Ghi mật khẩu vào script** rồi commit. Để trong file nằm ngoài Git và quyền `600`.

### L6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. `set -euo pipefail`, rồi `ros2 topic list | grep /scan`, chưa có `/scan`. Script làm gì?</summary>

`grep` không tìm thấy nên trả mã 1, `pipefail` và `-e` làm script **dừng**. Nếu đó không phải lỗi thì viết `if ros2 topic list | grep -q /scan; then ...`.
</details>

<details markdown="1">
<summary markdown="span">2. Thực hành: viết script nhận một tham số là domain, từ chối nếu thiếu hoặc lớn hơn 232.</summary>

```bash
#!/usr/bin/env bash
set -euo pipefail
domain="${1:?dung: $0 <domain>}"
if [ "$domain" -gt 232 ]; then
  echo "domain phai tu 0 den 232" >&2
  exit 1
fi
export ROS_DOMAIN_ID="$domain"
echo "dung domain $ROS_DOMAIN_ID"
```

Vì sao là 232: công thức cổng ở [mục 01.1](book/01_architecture_dds_tf2.md#rmw).
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao `trap 'kill $(jobs -p)' EXIT`, mẫu hay gặp trên mạng, không đủ cho `ros2 launch`?</summary>

`jobs -p` chỉ có PID của `ros2 launch`, và `kill` mặc định gửi `SIGTERM`. Theo bảng đo ở L3.5, đó đúng là trường hợp để lại node mồ côi. Phải gửi cho cả nhóm.
</details>

---

## L7. Bảng tra nhanh và bài tổng hợp {#cheatsheet}

| Triệu chứng | Lệnh đầu tiên |
|---|---|
| `command not found` | `type -a lệnh`, `echo $PATH` |
| `Permission denied` ở `/dev/ttyUSB0` | `ls -l /dev/ttyUSB0`, `id -nG` |
| `Permission denied` khi build | `ls -ld build install log` |
| Cắm ESP32 không có cổng | `sudo dmesg -w`, rồi `lsusb` |
| Cổng đang bận | `fuser -v /dev/ttyUSB0`, `sudo ss -ulpn 'sport = :8888'` |
| Node trùng tên | `ps -eo pid,ppid,etime,cmd | grep '[l]idar'` |
| Robot chậm dần | `htop`, `df -h`, `du -sh ~/.ros/log` |
| Dịch vụ không lên | `systemctl status X`, `sudo journalctl -u X -n 50` |
| Không thấy máy kia | `ip -br a`, `ping -c 3 IP`, `sudo ufw status` |

**Bài tổng hợp.** Không cần robot. Làm lần lượt, tự kiểm tra bằng output.

1. Build workspace của repo A theo [trang Dòng lệnh ROS 2](02_ros2_cli_from_zero.md#workspace).
2. Chạy `docs/scripts/run_robot.sh` trong `tmux`. Rời phiên.
3. Tìm PID của `lidar_bridge` và cổng UDP nó đang nghe.
4. Gửi `SIGKILL` cho riêng `lidar_bridge`. Giải thích vì sao `run_robot.sh` **không** dừng.

<details markdown="1">
<summary markdown="span">Lời giải</summary>

```bash
tmux new -s robot
export ROS_WS=~/esp32-4wd-amr-ros2-humble/ros2_ws
docs/scripts/run_robot.sh
# Ctrl+B rồi d
pgrep -af '[l]idar_bridge'
sudo ss -ulpn 'sport = :8889'
pkill -KILL -f '[l]idar_bridge --ros'
```

`run_robot.sh` theo dõi `ros2 launch`, không theo dõi từng node. `ros2 launch` mặc định vẫn sống khi một node chết, trừ khi node đó khai báo `on_exit=Shutdown()`. Launch file của repo A không khai báo điều này cho `lidar_bridge`.
</details>

## Nguồn

- Repo A: `_references/esp32-4wd-amr-ros2-humble/README.md`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/save_map.sh`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py`.
- Repo C: `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh`, `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/robot_real.sh`, `_references/esp32-eye-in-hand-arm-ros2-humble/scripts/camera.sh`, `_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md`.
- Trang `man` trên Ubuntu 22.04: `bash`, `ps`, `kill`, `find`, `grep`, `udev`, `udevadm`, `systemd.service`, `systemd.kill`, `ufw`, `ssh_config`, `ip`, `ss`.
