# NhungProject · Universal Telemetry V1

Xe STM32F103C8T6 (Blue Pill). **Windows = viết code + nạp (ST-Link). MacBook = đọc dữ liệu không dây qua BLE.**

## Kiến trúc
- `src/telemetry/universal_telemetry.h`: thư viện telemetry dùng chung (header-only, không heap, không delay).
  Mọi firmware gửi `#HELLO`/`#ID` (tên FW, file .cpp, env, baud, uptime, state), `#D` dữ liệu, `#STATUS`, `#EVT`, `#LOG`
  có checksum `*CK`. Giao thức + cách thêm firmware mới: `docs/UNIVERSAL_TELEMETRY.md`.
- 12 firmware trong `src/` (lộ trình, dieu_khien_web, diagnostics/*, competition_legacy/*) đã tích hợp; mẫu firmware mới:
  `src/firmware_mau.cpp` (env `auto`).
- Web: `tools/web/universal_monitor.html` (+ `ut_protocol.js`, `ut_transport.js`, `ut_monitor.js`, `ut_sim.js`).
  Một trang cho mọi firmware: tự nhận diện, hiện "Đang chạy: <file>.cpp", dashboard, biểu đồ, Raw log, panel riêng.
  Màn hình khoá: mã `2712` (hash FNV trong `ut_monitor.js`, chỉ là khoá đơn giản, không phải bảo mật).
- Trang cũ vẫn giữ: `xe_live.html`, `sa_ban.html`, `dieu_khien.html`.

## QUY TẮC BẮT BUỘC cho mọi firmware (để web đọc được)
Web: repo `web_code` (https://phamphuongnam206-bit.github.io/web_code/, trang chính `xem_xe.html` = giao diện "Lái xe và xem cảm biến" chỉ đọc) và `tools/web/`.
Mọi file firmware mới hoặc sửa (file có `setup()`/`loop()`) PHẢI:
1. `#include "telemetry/universal_telemetry.h"` (từ `src/diagnostics/`: `"../telemetry/universal_telemetry.h"`).
2. Trong `setup()`: `UT::begin("TEN_FW", "VER", "NHOM|NHOM")` THAY cho `Serial.begin(...)`. Không tự mở Serial ở baud khác.
3. Cuối `loop()`, SAU phần điều khiển: `UT::service();`. Không gọi giữa một dòng `Serial.print` đang in dở.
4. Số liệu gửi bằng `UT::Frame d; d.add("KHOA", giatri)...; d.send();`. Chỉ gửi giá trị THẬT; chưa đọc được thì `d.na("KHOA")`.
   Khoá IN HOA, không chứa `,` `=` `*`. Quy ước: khoảng cách VL53 `J8..J11` (mm), encoder `ENC_L/ENC_R`, PWM `PWM_L/PWM_R`,
   vị trí `X`/`Y` (mm), gyro `GZ` (°/s). Đơn vị khai báo bằng `UT::meta("KHOA", "don_vi", "nhom")`.
5. Trạng thái/sự kiện/lỗi: `UT::status(...)`, `UT::event(...)`, `UT::log('E', ...)`.
6. Không `delay()`/chờ UART trong vòng điều khiển; `UT::flush()` chỉ dùng trong `setup()`.
7. Firmware đã có hàng đợi UART riêng: `#define UT_EXTERNAL_SINK` + hàm `utSink()` (xem `test_static_route.cpp`).
8. Không đổi baud riêng: dùng `[uart] baud` trong `platformio.ini` (38400).
Build tự kiểm tra (`tools/check_ut.py`, `extra_scripts` trong `[env]`): thiếu 1–3 thì build LỖI, không nạp được.
Mẫu đầy đủ: `src/firmware_mau.cpp`. Hướng dẫn: `docs/UNIVERSAL_TELEMETRY.md` mục 3.
Nếu thêm firmware có bộ đọc lệnh dòng `$...` mà muốn web tự gửi lệnh: thêm id vào `LINE_COMMANDS` (ut_monitor.js) và
cổng `fwId` trong `route_link.js` của repo web. Firmware đọc lệnh 1 ký tự: web KHÔNG được tự gửi lệnh.

## Phần cứng / cấu hình
- USART1 PA9 (TX) / PA10 (RX), GND chung. Module Bluetooth (ghi HC-05) là loại **BLE UART (GATT)** → Web Bluetooth.
- Baud trung tâm duy nhất: `platformio.ini` `[uart] baud = 38400` (macro `UT_BAUD`).
- Không đổi GPIO/UART/I2C/timer, không đổi thuật toán điều khiển/PI/né vật cản.

## Ràng buộc quan trọng
- `test_static_route` flash 63192 / 63488 B (còn ~296 B). Trang flash 62–63 lưu bản đồ; `xe_full` dùng trang 63 làm EEPROM.
  Trên xe + src: firmware bản 05:3x (`docs/ban_0530_2026-11-29/`, 63132 B, có `$ZERO`, gửi vị trí lúc chờ), đi cùng web 05:26.
  Bản ổn định (`docs/ban_on_dinh_2026-11-29/` + web tag `ban-on-dinh-2026-11-29`): lúc chờ START
  không gửi vị trí (đẩy tay map không đổi), lề lọc sàn VL53 30 mm. Bản cải tiến (vị trí lúc chờ, `$ZERO`, tắt tự đổi baud,
  lề 20 mm, né vòng cung `ORBIT`, tắt `STUCK`) lưu ở `docs/ban_ne_vong_cung_2026-11-29/`, chưa thử trên xe.
- Web KHÔNG tự gửi lệnh tới firmware đọc lệnh 1 ký tự (test_all, xe_full, hybrid): `$ID` sẽ bị hiểu là phím `D` = chạy motor.
  Lệnh web gửi: `STATIC_ROUTE` ($LINK/$GET/$SENSORS, từ xe_live/universal_monitor); `xem_xe.html` gửi `$LINK,BLE` cho STATIC_ROUTE khi nối BLE, và `$ZERO`
  (nút Đưa về START, bấm lúc nào cũng được) cho dieu_khien_web (#RC) và STATIC_ROUTE; firmware khác: chỉ đặt lại trên web.
  Web đang ở bản 05:26 (commit `b7fcf9f`, nguyên văn): map 20 lần/s, xe trượt mượt, không lọc sàn VL53, chưa sửa nối BLE.
  Firmware gốc không có `$ZERO` (trả `#ERR,UNKNOWN_COMMAND`, vô hại); bản cải tiến trong docs có.
- `test_static_route` có tự đổi baud khi nhận ≥ 3 byte lạ mà chưa có lệnh hợp lệ (vd chữ "OK+CONN" của module BLE): web có thể nhảy "tốt / rác" (bản cải tiến đã tắt).
- VL53 gắn cố định, luôn thấy sàn ~13–19 cm (rung ±7–15 mm); vật ở gần chỉ làm số tụt 15–50 mm dưới sàn. Firmware: `FLOOR_MARGIN_MM=30` (platformio.ini; bản cải tiến 20). (Web bản 03:55 không lọc sàn: tia dài ngắn theo mức sàn.) Vật cản ngẫu nhiên hợp lệ (14–17) lộ trình đã tránh sẵn (gap 36–50 mm); hộp giữa đường ở chỗ khác thường `NO_ROOM`.
- Pin yếu (~4 V) làm xe reset khi motor chạy, FAULT lúc bật, mất BLE: kiểm tra pin trước khi nghi code.
- Không tự nạp phần cứng khi kiểm thử phần mềm.

## Lỗi đã gặp và cách sửa (29/11/2026)
- **Web chỉ có log, không có cảm biến / map / thông số khi xe đứng yên.** Nguyên nhân: xe chạy firmware gốc
  (`docs/ban_on_dinh_2026-11-29/`), bản này lúc WAIT_START / FAULT chỉ gửi `#ID` 2 s/lần, không gửi vị trí và VL53;
  web 05:26 (`b7fcf9f`) làm để đi cùng firmware 05:3x. Sửa: nạp firmware 05:3x (`docs/ban_0530_2026-11-29/`, 63132 B):
  xe gửi vị trí + 4 VL53 4 lần/s khi đứng yên, có `$ZERO`. Luôn nạp firmware và web ĐI CÙNG NHAU:
  web 05:26 ↔ firmware 05:3x; web tag `ban-on-dinh-2026-11-29` ↔ firmware gốc.
- **Log toàn `#ID,...,FAULT`, bấm SW1 không chạy.** Xe khoá ở FAULT (vd sau khi rút ST-Link lúc xe đang có điện, hoặc xe bị
  xê dịch lúc hiệu chuẩn gyro). Sửa: tắt hẳn pin rồi bật lại, để xe nằm yên ~3 s. Muốn biết tên lỗi: universal_monitor.html
  (mã 2712) tự gửi `$GET` → tìm dòng `#STATE,FAULT,<tên lỗi>` trong Dữ liệu thô.
- **BLE: "GATT Server is disconnected. Cannot retrieve services", hoặc tab có biểu tượng Bluetooth mà web vẫn "Chưa kết nối",
  hoặc nối được mà "không nhận byte nào".** Nguyên nhân chính: pin yếu (6 V; 4 V còn làm xe reset khi motor chạy). Pin đầy ~8,1 V
  thì hết. Sửa: sạc pin; đóng hẳn tab (nhả kết nối treo), tắt-bật xe, mở lại trang (Cmd+Shift+R), Kết nối BLE.
  Module chỉ cho 1 máy nối: tắt app điện thoại / tab khác. (Bản web có hạn giờ + tự thử lại nối BLE: commit `da6f33a`, chưa dùng.)
- **Ô tín hiệu nhảy "tốt / rác".** Firmware gốc tự đổi baud khi nhận byte lạ (chữ "OK+CONN" của module). Sửa: dùng firmware 05:3x (đã tắt).

## Code chính không khóa bánh (30/11/2026)
- `test_static_route` build với `-DSTATIC_ROUTE_NO_STOP` + `-DSTATIC_ROUTE_NO_MAP`: không còn điều kiện khóa bánh (MPU mất mẫu xe vẫn chạy bằng encoder, không STALL/STUCK/CONTROL_TIMEOUT/FAULT khi khởi động VL53), không lưu map vào flash (`$MAP` = `#MAP_EMPTY`). Web không đổi. Bản trước: `docs/ban_truoc_khong_khoa_banh_2026-11-29/`, bản mới: `docs/ban_khong_khoa_banh_2026-11-29/`.
- Lọc Kalman 1-D cho 4 tia VL53 (`rangeKf`); khởi động VL53 tự thử lại (`RangeSensors::begin`). Kiểm thử: `tools/run_host_tests.py` có thêm 3 kịch bản `no-lock-*`.

## ToF cho dieu_khien_web (30/11/2026)
- `src/navigation/tof_filter.h` (không phụ thuộc Arduino, kiểm bằng `test/tof_filter_host.cpp`): median 3 mẫu độc lập từng cảm biến, chặn tiến khi 2 mẫu MỚI liên tiếp < BLOCK_* (1 mẫu < TOF_NEAR_MM chặn ngay), nhả khi FILTERED >= BLOCK + HYSTERESIS_MM, giảm tốc (chỉ 2 cảm biến thẳng) khi < TOF_SLOW_MM. -1 / -2 không phải đường trống (không vào bộ lọc, không xóa chặn); số đo < 30 mm được giữ. Thứ tự: 0 trái chéo J8, 1 trái thẳng J9, 2 phải thẳng J10, 3 phải chéo J11; chéo bỏ qua khi xe rẽ ra xa phía đó.
- Tune trên web (nhóm ToF): BLOCK_L_DIAG/L/R/R_DIAG 150/180/180/150, HYSTERESIS_MM 30, TOF_OFS_* 0, TOF_SCALE_* 1, TOF_SLOW_MM 250, TOF_WARNING_MM 400, TOF_MAX_MM 1200, TOF_STALE_MS 150, TOF_NEAR_MM 90, TOF_SLOW_PCT 40, TOF_CONFIRM 2, TOF_DIAG_USE 1; BLOCK_MM = công tắc chung (0 = tắt chặn). `$GET` gửi 46 thông số, mỗi 60 ms 1 dòng (không nghẽn BLE). `TOF_LOG=1` bật `#TOF,ms,[raw,filtered,status,age_ms,hw]x4` (3 dòng/s).
- Chưa đo trên xe: độ trễ và quãng phanh thật; ngưỡng 180 mm chỉ an toàn ở tốc độ thấp (xem phần ước tính khi nạp).

## Né vật V2 (nhánh ne-vat-can-v2, 30/11/2026)
- Firmware riêng `src/ne_vat_can_v2/` (env `ne_vat_can_v2`, `-flto`, flash ~95,8 %), `#HELLO` = `NE_VAT_CAN_V2`. Bản cũ `ne_vat_can` (d42ea39) giữ nguyên.
- Env `ne_vat_can_v2_thang` (`-DROUTE_ENABLE=0`): đi thẳng 100 cm (TURN_AT_MM), né, về đường, rẽ phải, FINAL_MM. Không có map nên dùng vùng thử trống TEST_FIELD_* (trái 40 / phải 60 cm, giả định). Không có luật "vật thứ 2 → rẽ phải luôn" của bản cũ.
- `GEOM_MEASURED 0` (v2_config.h) = LOG_ONLY: chỉ ghi phía định né rồi dừng trước vật. Chỉ đặt 1 sau khi đo thật kích thước xe (CAR_FRONT/REAR/LEFT/RIGHT) và vị trí / góc / mốc 0 của J8–J11 (đang là số mô phỏng).
- Đẩy tay: giữ SW1 ≥ 1 s rồi thả hoặc `$PUSH` (motor tắt). #EVT mới: OBS, STAY, SIDE_L/R, AVOID_PLAN, DECIDE, STOP_BEFORE, REJOIN_AT, V2_MODE, STEP_US.
- Mô phỏng map thật: tuyến 73 điểm đi sát hộp 3 / 14 (~13 mm trên sa bàn), hành lang không đủ chỗ vòng qua hộp lạ → V2 dừng NO_ROOM. Bản cũ trong mô phỏng né nhầm hộp 3 rồi dừng ở s≈207.
- Test: `test/ne_vat_can_v2_host.cpp` (trong run_host_tests.py, `-DGEOM_MEASURED=1`), so sánh trên map: `test/ne_vat_can_v2_map.cpp`.
- `run_host_tests.py`: 16 lỗi `static_route` (44/52 ở 400 và 700 CPS) có sẵn từ d42ea39, không do V2.

## Lệnh
- Nạp (Windows): `1_NAP_CODE_XE.bat` (menu 13 firmware) hoặc `pio run -e <env> -t upload`.
- Mở Web (Mac): `/bin/sh MO_WEB_MAC.command` hoặc VS Code task "Web - Mo Universal Monitor".
- Kiểm thử: `python tools/run_host_tests.py` (104 kịch bản C++ + 57 kiểm thử UT) và build mọi env; hoặc `/kiem-tra`.
- Báo cáo kiểm thử: `docs/BAO_CAO_KIEM_THU.md`. Chưa kiểm trên xe thật: BLE thật, nạp thật, `.command` trên macOS.
