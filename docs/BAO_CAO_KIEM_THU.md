# Báo cáo kiểm thử · Universal Telemetry V1

Ngày 29/11/2026, Windows 11, PlatformIO ststm32@20.0.0, g++ WinLibs, Node 26, Chrome headless.
**Chưa thử trên xe thật / module BLE thật** (xem mục 5).

## 1. Biên dịch firmware (13/13 env đạt)

Lệnh: `pio run -e <mọi env>`. Không lỗi biên dịch/liên kết; cảnh báo duy nhất là `boolean is deprecated` trong thư viện
VL53L0X (có từ trước). Giới hạn flash: 63488 B cho `test_static_route` (giữ trang 62–63 cho bản đồ), 64512 B cho env khác.

| Env | Flash trước | Flash sau | RAM trước → sau |
|---|---:|---:|---:|
| test_static_route | 62804 | **63192 / 63488 (còn 296 B)** | 8804 → 9036 |
| dieu_khien_web | 43920 | 44388 | 5232 → 5468 |
| test_all | 48364 | 52884 | 1888 → 2996 |
| test_encoder | 23248 | 27132 | 1344 → 2452 |
| test_motor_pi | 23876 | 25188 | 1700 → 2808 |
| test_mpu | 26376 | 30668 | 1496 → 2604 |
| test_led | 9424 | 16084 | 852 → 2364 |
| test_vl53 | 27892 | 31520 | 1612 → 2752 |
| test_vl53_encoder | 35832 | 39684 | 1684 → 2792 |
| test_distance | 30520 | 34232 | 1724 → 2832 |
| hybrid_2laps | 50012 | 53796 | 2628 → 3744 |
| xe_full | 52552 | 56324 | 3972 → 5084 |
| auto (firmware_mau.cpp) | **lỗi liên kết** (trỏ tới test_static_route.cpp thiếu `-flto`) | 16360 |  → 2376 |

`test_static_route_bt`, `test_all_bt` được gộp vào env chính (cùng 38400 baud trung tâm). Cấu trúc map trong flash không đổi.

## 2. Hồi quy thuật toán (mô phỏng C++)

`python tools/run_host_tests.py`: **400 CPS 52/52, 700 CPS 52/52 PASS**, đối chiếu mô phỏng Web↔C++ `all checks passed`
(cùng số liệu với trước khi sửa: route 700 CPS về đích 23210 ms, 2876 mm, sai số 4,7 mm). Firmware lộ trình chỉ thêm
`#HELLO/#ID` qua hàng đợi sẵn có; thuật toán, PI, né vật, đọc encoder/cảm biến không đổi.

## 3. Giao thức (tools/web/test_ut_protocol.js + test/ut_host.cpp) – 56/56 PASS

- Thư viện C++ thật (biên dịch trên PC với stub Arduino) → parser Web: mọi checksum khớp, `#HELLO` mang đúng tên file
  `.cpp`/env, số âm/số thực/chữ/`-` đúng, khung dài tự tách dòng không cắt khóa, hàng đợi đầy bỏ `#D` nhưng giữ sự kiện,
  không ghi khi bộ đệm TX thiếu chỗ (không chen giữa dòng).
- Luồng mô phỏng 7 firmware (lộ trình, điều khiển, encoder, motor PI, MPU, VL53, test_all) chia gói ngẫu nhiên 1–20 byte:
  nhận diện đúng firmware và file `.cpp`, đủ trường dữ liệu, Raw không sót dòng, không báo sai checksum.
- Cảm biến OFF / `-1` / `-2` → "không hợp lệ", không sinh số giả.
- Firmware chưa tích hợp: không bịa tên, Raw đủ dòng, tách `KEY=VALUE` từ `Serial.print`.
- Checksum sai, dòng cắt ngang, rác nhị phân: không ghi đè giá trị đúng, vẫn giữ trong Raw.
- Sequence: phát hiện khung mất và sai thứ tự. Khởi động lại: đếm, giữ bảng số. Đổi firmware: nhận tên mới, xóa trường cũ.
- Tải 50 000 dòng: xử lý ~1,1 s, bộ đệm có giới hạn. Xuất TXT/CSV/JSON hợp lệ.

Rà soát mã (agent code-reviewer) tìm thêm và đã sửa: test_all gửi khoảng cách cũ/0 mm khi cảm biến chưa có mẫu
trong giây đó; hybrid_2laps gửi khoảng cách cũ khi VL53 tạm dừng/lỗi và mức 2000 mm "không thấy vật" như số đo;
test_encoder báo PWM 160 sau khi đã tắt motor; `#META` lúc khởi động có thể bị rơi khi hàng đợi gần đầy; `Line::f`
tràn số với giá trị rất lớn. Baud thực tế sau khi test_static_route tự dò baud: Web lấy từ dòng `#BAUD` (thêm vào
firmware thì tốn ~300 B flash do LTO). Còn lại: `utSink` của 2 firmware có hàng đợi riêng không đếm dòng bị bỏ.

Lỗi tìm ra và đã sửa trong lúc kiểm thử: tiền tố `#D,` bị làm sạch thành `#D ` (Line::s), khung dài bị cắt giữa khóa.

## 4. Giao diện và công cụ

- Chrome headless mở `universal_monitor.html?sim=<FW>` cho STATIC_ROUTE, DIEU_KHIEN_WEB, TEST_MPU, TEST_ALL và firmware lạ:
  không lỗi console; ô "Đang chạy" hiện đúng `test_static_route.cpp`, `dieu_khien_web.cpp`, `test_mpu.cpp`, `test_all.cpp`;
  firmware lạ hiện "Đang chờ nhận diện…"; dashboard/biểu đồ/panel riêng tự tạo; ảnh chụp kiểm tra bố cục.
- `1_NAP_CODE_XE.bat` chạy khô (không cắm ST-Link, không nạp): chọn 6 → env `test_mpu`, trả lời N → quay lại menu không
  biên dịch/nạp; lựa chọn `99` → "không hợp lệ"; `0` thoát. Đã bỏ `chcp 65001` vì làm `set /p` mất dữ liệu nhập.
- `MO_WEB_MAC.command`: kiểm cú pháp `sh -n` và Python; **chưa chạy trên macOS**.
- Trang cũ `xe_live.html`, `dieu_khien.html` bỏ qua dòng UT1 (không bị spam sự kiện); `sa_ban.html`/`uart.js` không đổi.

## 5. Cần xác nhận trên phần cứng

| Hạng mục | Đã kiểm bằng | Cần làm trên xe |
|---|---|---|
| Kết nối BLE GATT tới module (FFE0…), ghép gói, tự nối lại | mô phỏng gói 1–20 byte | Kết nối BLE từ Chrome/Mac, rút nguồn xe rồi bật lại |
| Nhận diện firmware ≤ 2 s sau khi kết nối | mô phỏng + thư viện C++ trên PC | Nạp lần lượt vài firmware, xem ô "Đang chạy" |
| Baud 38400 của module khớp firmware | cấu hình | Nếu thấy ký tự lạ: kiểm baud module (AT) |
| Không ảnh hưởng vòng điều khiển | phân tích mã + mô phỏng C++ | Chạy lộ trình, so `#MAX_CONTROL_US` với trước |
| Web Serial qua USB–UART 38400 | — | Cắm dây, Kết nối Serial |
| Lái tay W/A/S/D từ Universal Monitor | — | dieu_khien_web, nâng bánh thử trước |
| Nạp qua menu `.bat` | chạy khô | Nạp thật từng mục |
