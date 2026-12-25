# CLAUDE.md: quy ước cho `ros2-algorithm-masterbook`

Sách giáo khoa về thuật toán robotics và điều khiển trên **ROS 2 Humble (Ubuntu 22.04 LTS)**, dựng bằng MkDocs Material. Các quy ước dưới đây **bắt buộc** với mọi phiên viết.

## 1. Quy ước viết

1. **Ngôn ngữ**: viết tiếng Việt rõ ràng. Giữ nguyên tiếng Anh cho thuật ngữ chuyên ngành, tên API, lệnh CLI, công thức và comment trong code.
2. **Toán**: mọi công thức dùng LaTeX, `$...$` (trong dòng) và `$$...$$` (khối riêng). Phải nêu rõ ý nghĩa từng ký hiệu, đơn vị SI và hệ tọa độ tham chiếu.
3. **Cấu trúc bắt buộc cho mỗi thuật toán lớn**, đủ và đúng thứ tự:
   1. Bài toán
   2. Mô hình toán và chứng minh / dẫn xuất
   3. Pseudocode
   4. Code Python hoặc C++ tối giản **chạy được**
   5. Phân tích độ phức tạp, tham số chỉnh định và điều kiện thất bại
   6. Ví dụ tính số cụ thể
4. **Trích dẫn repo**: khi nhắc đến bất kỳ file, topic, node, biến hay thông số nào của 3 repo, phải ghi chính xác đường dẫn bắt đầu bằng `_references/`, kèm số dòng nếu có thể, ví dụ `_references/sorting-robot-sim/sim/traffic.py:144`. Nếu không tồn tại trong repo, ghi rõ `[Đề xuất mới - chưa có trong repo gốc]`.
5. **Sơ đồ**: không dùng sơ đồ ASCII box-drawing. Dùng Mermaid hoặc công thức LaTeX.

## 2. Không suy đoán

- Đọc file trong `_references/` trước khi viết về nó. Không viết về file hoặc code chưa đọc.
- `docs/00_audit_inventory.md` là bản kiểm kê gốc. Phát hiện sai lệch thì mở file nguồn kiểm tra lại rồi sửa bản kiểm kê.
- Khi README của repo gốc khác code, lấy **code** làm chuẩn và nêu chỗ lệch.
- Phân biệt ba loại phát biểu: đã chạy, chỉ đọc code, lời tác giả repo.
- Code trong sách phải được chạy thử trước khi commit. Phần chưa chạy được (cần ROS 2, phần cứng) phải ghi rõ là chưa chạy.

## 3. Nguồn tham chiếu

`_references/` nằm trong `.gitignore`, chỉ để đọc, không sửa. Tạo lại đúng phiên bản đã kiểm kê:

```bash
mkdir -p _references && cd _references
clone() { git clone "https://github.com/$1" "$2" && git -C "$2" checkout --detach "$3"; }
clone duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble esp32-4wd-amr-ros2-humble f045c6cbb05d4a69235cffea4cd467c48e75e424
clone hungnq676/sorting-robot-sim sorting-robot-sim 7f77631284e243f0a59b96cf2bb15e40f8e2d69c
clone duonghieuk56yd1-ai/esp32-eye-in-hand-arm-ros2-humble esp32-eye-in-hand-arm-ros2-humble 7d6cc5719eb64d2447b2358f364181c594d6e72a
clone pouya-mansournia/ros2-zero-to-robot ros2-zero-to-robot 8948f1ad37636d5766bef4c77632b8ed1cd3430a
```

- Muốn dùng commit mới hơn: cập nhật SHA ở đây và trong bản kiểm kê, rồi kiểm tra lại các số dòng đã trích.
- `ros2-zero-to-robot` theo giấy phép CC BY 4.0: khi dùng ý hoặc trích dẫn phải ghi tác giả (Pouya Mansournia), link, giấy phép và thay đổi đã làm. Nguồn này viết cho **ROS 2 Jazzy**: đối chiếu lại với tài liệu Humble trước khi dùng.
- Ba repo còn lại không có file LICENSE ở gốc: chỉ trích đoạn code ngắn kèm đường dẫn.
- Không đưa mật khẩu Wi-Fi, IP, email hay thông tin cá nhân trong repo gốc vào sách.

## 4. Cấu trúc thư mục

| Đường dẫn | Nội dung |
|---|---|
| `docs/roadmap.md` | Lộ trình 12 tuần, 6 tầng, 22 bước: thứ tự đọc của cả sách |
| `docs/00_audit_inventory.md` | Kiểm kê 3 repo và website |
| `docs/book/` | Các chương giáo trình |
| `docs/mujoco/` | Mô phỏng MuJoCo |
| `docs/repos/` | Phân tích sâu từng repo, phụ lục tham số YAML |
| `docs/amr_research/` | Nghiên cứu chuyên sâu về AMR |
| `docs/scripts/` | Script chạy được dùng trong sách và công cụ kiểm tra |

Thêm trang mới thì phải thêm vào `nav` trong `mkdocs.yml`, đúng tầng theo kiến thức cần có trước. Bài học thì đánh số bước lại ở ba nơi: `nav`, khung `!!! abstract "Bước n/22 · Tầng t"` ngay dưới tiêu đề trang, và `docs/roadmap.md`. Mã mục (01.x, 1.x, R1.x, N1.x) là địa chỉ, không đổi. Tiêu đề viết tiếng Việt, trừ thuật ngữ.

## 5. Kiểm tra trước khi commit

```bash
pip install -r requirements-docs.txt
mkdocs build --strict
python3 docs/scripts/check_references.py
python3 docs/scripts/check_path.py
pip install numpy pytest && python3 -m pytest -q docs/scripts
```

- Code trong chương chèn từ `docs/scripts/` bằng `--8<-- "docs/scripts/<file>.py:<section>"`, không chép tay, để đoạn in trong sách luôn là đoạn đã test.
- `check_references.py` kiểm tra mọi đường dẫn `_references/...` đã trích có tồn tại và số dòng nằm trong file.
- `check_path.py` kiểm tra số bước trong `mkdocs.yml`, khung đầu trang và `docs/roadmap.md` khớp nhau.
- `docs/repos/yaml_parameters.md` do `docs/scripts/gen_yaml_appendix.py` sinh ra (cần PyYAML): không sửa tay.

## 6. Quy trình

- **CHỈ viết đúng file người dùng chỉ định ở mỗi lượt.**
- Không tự ý nhảy sang chương kế tiếp khi người dùng chưa duyệt.
- Viết từng chương một. Xong thì dừng, báo cáo ngắn gọn rồi chờ người dùng ra lệnh tiếp.
