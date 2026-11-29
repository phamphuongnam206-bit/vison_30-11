# Universal Telemetry (UT1)

Một lớp telemetry dùng chung cho mọi firmware STM32 của dự án và một trang Web duy nhất để đọc chúng.

```
Windows (VS Code + ST-Link)            Xe (STM32F103C8T6)                      MacBook (Chrome)
1_NAP_CODE_XE.bat ── nạp env ──►  firmware bất kỳ + universal_telemetry.h
                                   USART1 PA9/PA10 @ 38400 ── module BLE ── BLE GATT ──► universal_monitor.html
                                                          └── (USB–UART) ── Web Serial ─┘
```

## 1. Cấu hình UART trung tâm

- Một chỗ duy nhất: `platformio.ini` → `[uart] baud = 38400`. Mọi env nhận `-DUT_BAUD=38400`,
  `-DUT_ENV="<tên env>"` và `monitor_speed = 38400`.
- USART1: **PA9 = TX STM32 → RXD module**, **PA10 = RX STM32 ← TXD module**, GND chung. Không cắm
  dây USB–UART và module Bluetooth vào PA9/PA10 cùng lúc (hai thiết bị cùng lái chân RX).
- Debug bằng dây USB–UART: cắm dây thay cho module, Universal Monitor → **Kết nối Serial** → 38400.
- Đổi baud module (lệnh AT) thì sửa đúng dòng `baud` rồi nạp lại firmware. `test_static_route` còn tự dò
  baud (115200/9600/38400/57600/19200) khi nhận rác, như trước.

### BLE GATT và Bluetooth Classic

| Loại module | Cách nối trên Mac | Ghi chú |
|---|---|---|
| UART-BLE (HC-05/BT05/HM-10 bản BLE, JDY…, dịch vụ FFE0/FFF0/Nordic UART) | **Kết nối BLE** (Web Bluetooth) | Module của xe thuộc loại này. Gói ≤ 20 byte, thông lượng thực ~1 KB/s. |
| Bluetooth Classic SPP (HC-05 thật, không có GATT) | Ghép đôi trong Cài đặt Bluetooth → **Kết nối Serial** → chọn `/dev/cu.<tên>` | Web Bluetooth **không** nối được Classic SPP. macOS mới có thể không tạo cổng SPP: khi đó dùng dây USB–UART. |
| Dây USB–UART | **Kết nối Serial** | Cần driver CH340/CP210x trên Mac nếu là loại đó. |

## 2. Giao thức UT1

Mỗi bản tin là một dòng ASCII kết thúc `\r\n`. Dòng mới có checksum `*CK` = XOR 8 bit mọi ký tự giữa `#` và
`*`, 2 chữ số HEX. Web loại dòng sai checksum (vẫn hiện gạch ngang trong Raw), không dùng giá trị của nó.

| Dòng | Ý nghĩa |
|---|---|
| `#HELLO,FW,VER,UT1,BAUD,UPTIME_MS,STATE,SRC,ENV,CAPS*CK` | Lúc khởi động. `SRC` = tên file `.cpp` (`__BASE_FILE__`), `ENV` = PlatformIO env, `CAPS` = nhóm dữ liệu cách nhau `|` |
| `#ID,...` (giống HELLO) | Phát lại mỗi 2 s và khi nhận `$ID` (firmware có bộ đọc lệnh dòng). Web kết nối muộn vẫn nhận diện được trong ≤ 2 s |
| `#META,KEY,UNIT,GROUP*CK` | Đơn vị / nhóm của một trường; nhắc lại dần sau mỗi `#ID` |
| `#D,UPTIME_MS,SEQ,K=V,K=V,...*CK` | Dữ liệu có cấu trúc. `V` = số, chữ (trạng thái) hoặc `-` = **chưa đọc được / không hợp lệ**. `SEQ` 16 bit để phát hiện mất / sai thứ tự |
| `#STATUS,UPTIME_MS,STATE,DETAIL*CK` | Trạng thái hệ thống (RUN, WAIT, FAULT, DEGRADED…) |
| `#EVT,UPTIME_MS,NAME,DETAIL*CK` | Sự kiện (PASS/FAIL của bài test, READY…) |
| `#LOG,UPTIME_MS,E|W|I|D,TEXT*CK` | Nhật ký lỗi / cảnh báo / thông tin / debug |

Giữ tương thích: các dòng cũ `#PONG #STATE #PARAM #SENSORS #CSV/TIME_MS,... #RANGE #MAP_* #WARN #ERR #RC ...`
và mọi `Serial.print` vẫn được gửi y nguyên; `xe_live.html`, `sa_ban.html`, `dieu_khien.html`, `tools/read_map.py`
vẫn đọc như trước (chúng bỏ qua dòng UT1). Universal Monitor giải mã thêm các dòng cũ thành trường có cấu trúc.

Độ bền: Web ghép dòng từ các gói BLE bị chia nhỏ, bỏ dòng quá 4 KB không có xuống dòng, giới hạn 5000 dòng Raw,
1500 điểm mỗi biểu đồ, 300 sự kiện (RAM không tăng vô hạn). `HELLO` mới hoặc uptime giảm = **firmware khởi động lại**
(đếm, giữ giao diện). `ID`/file `.cpp` khác = **đã nạp firmware khác** (xóa bảng số cũ, tạo lại dashboard).

## 3. Thư viện firmware `src/telemetry/universal_telemetry.h`

Header-only, không `malloc`, không `String`, không `delay`, không `printf` số thực.

- Hàng đợi phát vòng 640 byte; chỉ ghi **nguyên dòng** khi bộ đệm TX của Serial (256 byte, `SERIAL_TX_BUFFER_SIZE`)
  còn đủ chỗ → không bao giờ chờ UART, không chen vào giữa dòng `Serial.print` của firmware.
- Khi hàng đợi đầy: `#D` bị bỏ trước (dành 1/3 hàng đợi cho sự kiện/trạng thái); số dòng bỏ ở `UT::g.dropped`.
- Firmware đã có hàng đợi riêng (`test_static_route`, `dieu_khien_web`) định nghĩa `UT_EXTERNAL_SINK` và hàm
  `utSink()` → UT1 đi chung hàng đợi đó, không ghi Serial song song.

### Tích hợp vào firmware mới (5 bước)

1. Sao chép `src/firmware_mau.cpp` thành `src/<ten_moi>.cpp` (hoặc thêm vào file có sẵn):
   ```cpp
   #include "telemetry/universal_telemetry.h"         // file trong src/diagnostics/: "../telemetry/..."
   ```
2. Trong `setup()`, thay `Serial.begin(...)` bằng:
   ```cpp
   UT::begin("TEN_FIRMWARE", "1", "ENC|IMU|TOF4");    // mở USART1 PA9/PA10 @ UT_BAUD, phát #HELLO
   UT::meta("ENC_L", "cnt", "encoder");               // tuỳ chọn: đơn vị + nhóm cho từng khoá
   ```
3. Sau phần điều khiển, gửi số đo **thật**:
   ```cpp
   UT::Frame d;
   d.add("ENC_L", left).add("GZ", gz, 1);             // số nguyên, số thực (số chữ số thập phân)
   if (ok) d.add("J8", mm); else d.na("J8");          // chưa đọc được -> "-" (Web ghi "không hợp lệ")
   d.send();
   ```
4. Trạng thái / sự kiện / lỗi khi chúng xảy ra: `UT::status("RUN", "MOTORS_ON")`, `UT::event("PASS", "Encoder")`,
   `UT::log('E', "MPU_INIT")`.
5. Cuối `loop()` (sau điều khiển): `UT::service();` — phát `#ID` mỗi 2 s và đẩy hàng đợi. Nếu firmware đang ghi
   dở một dòng bằng bộ đệm riêng: `UT::service(dongDaXong)`.

**Bắt buộc khi build:** `tools/check_ut.py` (chạy trước mỗi lần build, khai báo `extra_scripts` trong `[env]`) kiểm tra
file firmware có `#include` thư viện, `UT::begin(` và `UT::service(`. Thiếu một trong ba → build **lỗi** và in hướng dẫn,
nên không nạp được firmware mà web không đọc được. Bỏ qua tạm thời (không khuyến nghị): thêm `-DUT_SKIP_CHECK` vào `build_flags`.

Mở file đó trong VS Code, Ctrl+Shift+B → *Nap code* (env `auto`, không cần sửa `platformio.ini`). Web tự hiện tên
file, tạo thẻ số liệu và biểu đồ. Quy ước khoá: IN HOA, không dấu phẩy/`=`/`*`; khoảng cách VL53 dùng `J8..J11`
(mm) để có panel 4 cảm biến; vị trí `X`/`Y`(mm) để vẽ quỹ đạo.

Firmware chưa tích hợp UT1 vẫn đọc được: mọi dòng hiện trong Raw Data, cặp `KEY=số` trong `Serial.print` được
tách thành thẻ số liệu (nguồn "log"); Web hiện "Đang chờ nhận diện…" thay vì đoán tên.

**Không** để Web gửi lệnh tới firmware đọc lệnh 1 ký tự: Web chỉ tự gửi (`$LINK`, `$GET`, `$SENSORS`) tới
`STATIC_ROUTE` và không gửi gì cho firmware chưa nhận diện. Muốn Web tự gửi lệnh cho firmware mới, thêm id vào
`LINE_COMMANDS` trong `tools/web/ut_monitor.js`.

## 4. Bảng firmware {#bang-firmware}

| Menu | Env / file | ID (Web hiện) | Lệnh nhận | Dữ liệu có cấu trúc | Ghi chú tích hợp |
|---:|---|---|---|---|---|
| 1 | `test_static_route` / test_static_route.cpp | STATIC_ROUTE v2 | `$PING $GET $SET $START $STOP $MAP $SENSORS $RANGE $LINK $CAL $REBOOT $DEFAULTS $ID` | `#SENSORS` (ENC_L/R, GYRO_RAW, GZ, J8–J11), CSV lúc chạy (X_MM, Y_MM, YAW_DEG, tốc độ, PWM, RANGE0–3…), `#PARAM`, `#PATH_SEG`, `#OBSTACLE`, `#MAP_*` | `UT_EXTERNAL_SINK`, chỉ `#HELLO/#ID` (+388 B flash). Panel: bản đồ, nút $START/$STOP/$MAP |
| 2 | `dieu_khien_web` | DIEU_KHIEN_WEB v1 | `$D $MODE $SPEED $STOP $ZERO $CALIB $PING $ID` | `#RC` 5 Hz: X, Y, YAW, ENC_L/R, CPS_L/R, GZ, PWM_L/R, J8–J11, TGT_L/R, MODE, FLAGS | `UT_EXTERNAL_SINK`. Panel: lái W/A/S/D, chế độ, tốc độ, quỹ đạo |
| 3 | `test_all` | TEST_ALL v1 | phím 1 ký tự | `#D` ENC_L/R, CPS_L/R, GZ, ACC, J8–J11, SW1_PRESS, LOOP_US; `#EVT` PASS/FAIL; `#STATUS` TEST/MENU | Panel: nút menu. Web không tự gửi lệnh |
| 4 | `test_encoder` | TEST_ENCODER v1 | — | `#D` ENC_L/R, DELTA_L/R, PWM_L/R, DT; trạng thái RUN/COAST/DONE/FAULT | |
| 5 | `test_motor_pi` | TEST_MOTOR_PI v1 | — | CSV 5 Hz (TARGET_CPS, ACTUAL_CPS_L/R, PWM_L/R, RAW_TOTAL, STATE, FAULT…), `#STATUS` | UT1 chỉ ghi giữa hai dòng CSV |
| 6 | `test_mpu` | TEST_MPU v1 | — | `#D` AX/AY/AZ (g), GX/GY/GZ (°/s), TEMP (°C) | |
| 7 | `test_vl53` | TEST_VL53 v1 | — | `#D` J8–J11 (mm hoặc `-`), J8_ST–J11_ST (OK/TIMEOUT/I2C/INVALID_…), READY_MASK | Panel 4 cảm biến |
| 8 | `test_vl53_encoder` | TEST_VL53_ENCODER v1 | — | `#D` J8–J11, ENC_L/R, DELTA_L/R, PWM_L/R, DT, ACTION | |
| 9 | `test_distance` | TEST_DISTANCE v1 | — | `#D` J8–J11 (đã bù offset), FRONT_MIN, ZONE, J8_ST–J11_ST | Dùng I2C2 PB10/PB11 như bản gốc |
| 10 | `hybrid_2laps` | HYBRID_2LAPS V26 | ký tự từ app Bluetooth | `#D` 1 Hz: X, Y, S (cm), YAW, PWM_L/R, J8–J11 | Firmware thi đấu cũ, chỉ đọc |
| 11 | `xe_full` | XE_FULL legacy | ký tự từ app Bluetooth | `#D` 1 Hz: X, Y (mm), H, PWM_L/R, PTS, IDX, PAUSED, J8–J11 | Trang flash 63 = EEPROM: xung đột với map của lộ trình |
| 12 | `test_led` | TEST_LED v1 | — | `#D` LED 0/1 | Trước đây không mở Serial |
| 13 | `auto` / firmware_mau.cpp | FIRMWARE_MAU v1 | — | `#D` SW1, PRESSES; `#EVT` SW1_PRESS | Mẫu cho firmware mới |

Toàn bộ `Serial.print` cũ của từng firmware giữ nguyên và hiện trong Raw Data Monitor.

## 5. Giới hạn phần cứng còn tồn tại

- **Flash `test_static_route`: 63192 / 63488 B (còn 296 B).** Trang 62–63 giữ bản đồ; thêm tính năng phải bớt chỗ khác.
  Nạp `xe_full` (EEPROM trang 63) làm mất bản đồ và ngược lại.
- Thông lượng BLE ~1 KB/s: `test_static_route` tự giới hạn 1000 B/s sau `$LINK,BLE` (Web tự gửi). Firmware chẩn đoán gửi
  ≤ ~0,6 KB/s. Khi tràn, `#D` bị bỏ trước; Web đếm khung mất theo `SEQ`.
- Firmware chẩn đoán cũ dùng `delay()`/đọc VL53 chặn ngay trong vòng lặp gốc (không đổi thuật toán theo yêu cầu): `#ID`
  có thể trễ hơn 2 s trong lúc một bài test chặn đang chạy (vd test_all bài 15 s, test_vl53_encoder chờ 5 s lúc khởi động).
- Đổi baud mặc định 115200 → 38400 cho các bài chẩn đoán (để cùng baud module): dùng dây USB–UART thì chọn 38400.
- Web Bluetooth chỉ có trên Chrome/Edge máy tính; Safari/Firefox không có. Module Bluetooth Classic SPP không đi qua Web Bluetooth.
- `hybrid_2laps`/`xe_full` nhận lệnh 1 ký tự từ ứng dụng điện thoại; Universal Monitor chỉ đọc, ô lệnh gửi tay thì gửi kèm xuống dòng.
