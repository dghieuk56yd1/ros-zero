# Scripts

Code chạy được dùng trong sách và công cụ kiểm tra. Chạy từ thư mục gốc của repo.

| Script | Việc |
|---|---|
| [`check_references.py`](check_references.py) | Kiểm tra mọi đường dẫn `_references/...` đã trích có tồn tại, số dòng nằm trong file |
| [`gen_yaml_appendix.py`](gen_yaml_appendix.py) | Sinh [phụ lục tham số YAML](../repos/yaml_parameters.md) (cần PyYAML) |
| [`ch01_diff_drive.py`](ch01_diff_drive.py) | Code và số liệu của [chương 1](../book/01_diff_drive_odometry.md) (cần numpy) |
| [`test_ch01_diff_drive.py`](test_ch01_diff_drive.py) | Test cho chương 1, gồm đối chiếu với C++ gốc của repo A (cần pytest, g++ và `_references/`) |
| [`ch02_wheel_pid.py`](ch02_wheel_pid.py) | Code và số liệu của [chương 2](../book/02_wheel_speed_pid.md) (cần numpy) |
| [`test_ch02_wheel_pid.py`](test_ch02_wheel_pid.py) | Test cho chương 2, gồm đối chiếu với PID gốc của repo A |

```bash
pip install numpy pytest
python3 -m pytest -q docs/scripts
```
