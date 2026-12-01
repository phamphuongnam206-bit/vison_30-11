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
- **1/12: env `dieu_khien_web` build với `-DDKW_NO_LOCK=1` (người dùng: "lệnh web chi phối hết, không khóa bánh")**: bỏ chặn / giảm tốc ToF (VL53 vẫn đọc và gửi web; BLOCK_* / TOF_SLOW_MM trên web không còn tác dụng), bỏ khoá STALL, lệnh lái lúc đang CALIB thì chạy ngay (hướng từ encoder, tự đo lại gyro khi đứng yên 1,5 s). Giữ: mất lệnh > DEADMAN_MS thì dừng, SysTick cắt STBY khi vòng lặp treo. `#HELLO` version `1-nolock`. Bản có khoá: `-DDKW_NO_LOCK=0` (flash 49352 B, y như cũ). Trang web lái trên GitHub Pages (`web_code/dieu_khien.html`) đã bật lại lái / tinh chỉnh (commit `7009c31`).

## Né vật V2 (nhánh ne-vat-can-v2, 30/11/2026)
- Firmware riêng `src/ne_vat_can_v2/` (env `ne_vat_can_v2`, `-flto`, flash ~95,8 %), `#HELLO` = `NE_VAT_CAN_V2`. Bản cũ `ne_vat_can` (d42ea39) giữ nguyên.
- Env `ne_vat_can_v2_thang` (`-DROUTE_ENABLE=0`): đi thẳng 100 cm (TURN_AT_MM), né, về đường, rẽ phải, FINAL_MM. Không có map nên dùng vùng thử trống TEST_FIELD_* (trái 40 / phải 60 cm, giả định). Không có luật "vật thứ 2 → rẽ phải luôn" của bản cũ.
- `GEOM_MEASURED 0` (v2_config.h) = LOG_ONLY: chỉ ghi phía định né rồi dừng trước vật. Chỉ đặt 1 sau khi đo thật kích thước xe (CAR_FRONT/REAR/LEFT/RIGHT) và vị trí / góc / mốc 0 của J8–J11 (đang là số mô phỏng).
- Đẩy tay: giữ SW1 ≥ 1 s rồi thả hoặc `$PUSH` (motor tắt). #EVT mới: OBS, STAY, SIDE_L/R, AVOID_PLAN, DECIDE, STOP_BEFORE, REJOIN_AT, V2_MODE, STEP_US.
- Mô phỏng map thật: tuyến 73 điểm đi sát hộp 3 / 14 (~13 mm trên sa bàn), hành lang không đủ chỗ vòng qua hộp lạ → V2 dừng NO_ROOM. Bản cũ trong mô phỏng né nhầm hộp 3 rồi dừng ở s≈207.
- Test: `test/ne_vat_can_v2_host.cpp` (trong run_host_tests.py, `-DGEOM_MEASURED=1`), so sánh trên map: `test/ne_vat_can_v2_map.cpp`.
- `run_host_tests.py`: 16 lỗi `static_route` (44/52 ở 400 và 700 CPS) có sẵn từ d42ea39, không do V2.

## Né vật V3 (nhánh ne-vat-can-v2, 30/11) — ĐÃ ĐÓNG BĂNG, KHÔNG SỬA NỮA (chạy khá tốt trên xe, ít chạm). Phát triển tiếp: `src/ne_vat_can_v4/` (xem mục V4)
- **Kết quả chạy thật (30/11 ~17:00, bản `docs/ban_v3_chay_tot_2026-11-30/`: tốc độ 1500, LOC / né nhẹ / ZONE_A tắt, flash 64856 B):** người dùng báo "khá tốt, ít va chạm, tìm được một số đường đi"; còn vài ca đặc biệt xe đứng lại không tìm được đường, chỉnh tay về tuyến thì tới đích (chưa có log; nghi: xe lệch tuyến gần hộp trong map → tia thẳng ≤ 45 mm → TOO_CLOSE, mọi tuyến dự phòng bị loại vì đoạn nối cắt qua hộp, như 2 log trước đứng ở góc T15 (1305, 566)). Lần nạp trước (tốc độ 2000, LOC bật) chạy tệ: bánh trái chạm trần PWM, trôi trái, đâm T15.
- Xe của người dùng LỚN HƠN xe Micromouse của repo tham khảo `justmangoou/micromouse`: không áp số liệu của repo đó (R_ROBOT, lookahead, hệ số giảm tốc), chỉ lấy ý tưởng. Kích thước xe / vị trí VL53 vẫn chưa đo (`CAR_*`, `TRACK_MM`, `TOF_MOUNT_*` là số giả định).
- Firmware riêng `src/ne_vat_can_v3/` (env `ne_vat_can_v3`, `ne_vat_can_v3_thang`; `#HELLO` = `NE_VAT_CAN_V3`). Flash ~99 % của **64 KB** (env V3 đặt `board_upload.maximum_size = 65536`: dùng luôn 2 trang 62–63, V3 không lưu map).
- Khác V2: (1) **không dừng hẳn**: TOO_CLOSE / NO_ROOM / NO_SIDE_DATA / AVOID_TIMEOUT chỉ GIỮ xe (`STOP_BEFORE`, `RELAX` sau 1,5 s thử khe nhỏ hơn), tự chạy lại khi vật biến mất; mất ToF thẳng > 300 ms chạy chậm, > 1,5 s mới dừng. (2) tự lái BẬT mặc định (`V3_AUTO_STEER 1`, hình học xe vẫn là số giả định, + `GEOM_MARGIN_MM`). (3) hộp trong map không làm xe giảm tốc. (4) **vùng cảnh giác** từ x sa bàn ≥ 900 (gần T12 / T14): tốc độ x0,6, nhìn xa (EVAL 800, CONFIRM 600, EVIDENCE 1000), ôm cua sớm (COMMIT 320). (5) **đổi tuyến** (`v3_detour.h`, tuyến R1–R4 khe thân xe ≥ 27 mm): vật lạ chắn tuyến chính trong vùng cảnh giác → sang hành lang phải x ≈ 1600 rồi qua vạch (mũi xe qua y = 0 ≥ 60 mm); chỉ rẽ nhánh ở đỉnh đầu (nằm trên tuyến chính), đoạn nối kiểm khe với hộp map / vùng cam. #EVT mới: VIGIL, REROUTE (`R<n> len n @x;y`), RELAX. (6) **định vị nhẹ theo map — TẮT mặc định, env `ne_vat_can_v3_loc` bật** (`LOC_*`, `brain.dx/dy`; lần chạy thật 30/11 xe trôi lệch ~100 mm dù web thấy đúng tuyến, nghi định vị kéo vị trí sai khi ToF thấy đồ vật ngoài sân trùng số đo dự kiến của hộp): tia gần nhất giải thích được bằng mặt hộp trong map (lệch ≤ 60 mm) kéo vị trí về map; firmware dùng `pose + (dx, dy)` để bám tuyến → xe / hộp đặt lệch vẫn đi đúng. (7) tuyến chính tối ưu khe (lệch ≤ 38 mm so với V2) + kéo dài cuối tuyến. (8) sau lần chạy thật 30/11 (bánh trái chạm trần PWM 130, chỉ 1400–2100 CPS so với mục tiêu 2600; tốc độ quay gyro dao động ±50 °/s; đâm T15): tốc độ chạy 2000 → 1500 CPS, giới hạn hệ số khuếch đại lái theo tốc độ (`GAIN_SPEED_CAP`), bánh ngoài chạm trần thì hạ CẢ 2 bánh giữ tỉ lệ (`WHEEL_CAP_CPS`), hộp trong map cũng làm xe giảm tốc (`KNOWN_SLOW` 0,55), giữ xe > `ESCAPE_MS` trong vùng cảnh giác thì tự thoát sang tuyến dự phòng (nối vào đỉnh bất kỳ phía trước, `REROUTE ... ESC`). Pin yếu: kiểm tra pin trước (V2 cần PWM ~100 cho 2000 CPS, V3 hôm đó 130 vẫn thiếu).
- Mô phỏng (chưa kiểm xe thật): đặt lệch START ±30 mm / ±3° (27 kiểu): V2 chỉ 4/27 về đích, V3 LOC tắt 7/27 (19 giữ xe), V3 LOC bật 27/27; 4 trường hợp vật lạ do người dùng gợi ý (1260,680) (1281,443) (1285,277) (1287,137): 4/4 về đích (R3, R4, R4, R2), 0 chạm; lưới 56 ô cuối sân (LOC tắt): 55 về đích, 1 giữ xe (ô 1250, 450), 0 chạm / vùng cấm. Hộp T9 / T3 chỉ cách ~8 mm lúc chạy (khe trên tuyến sau làm mượt 26–35 mm: phần hao do bộ bám đường, không do làm mượt). **Phép đếm chạm cũ (`boxGap < 0`) bỏ sót ca xe đè lên hộp** (khe = 0 khi 1 điểm viền xe nằm trong hộp mà tâm hộp không nằm trong xe): `test/ne_vat_can_v3_nudge.cpp` và V4 đếm khe ≤ 0, nên "0 chạm" ở trên là theo phép đếm cũ.
- Né nhẹ bằng 4 tia riêng (`NUDGE_*`) và `ZONE_A_REACTIVE` có trong nguồn nhưng TẮT (biên dịch loại ra): bật `NUDGE_ENABLE` làm flash tràn 660 B; mô phỏng chỉ nới T9 / T11 / T14 thêm ~10 mm, T3 hẹp lại 4 mm; `ZONE_A_REACTIVE` làm số ca chạm hộp tăng gần gấp đôi khi LOC tắt.
- Test: `test/ne_vat_can_v3_host.cpp`, `test/ne_vat_can_v3_detour.cpp` (`./v3d -c <x> <y>` chạy 1 ô, `-p <lệch_x> <lệch_y> <góc>` 1 lượt đặt lệch), có trong `tools/run_host_tests.py`; `test/ne_vat_can_v3_nudge.cpp` (công cụ so sánh, không nằm trong run_host_tests.py: xe trôi / đặt lệch / hộp lệch, `-DNUDGE_ENABLE=0/1`). Sim có thêm `Options.odoDriftDegPerM` (xe thật quay thêm so với odometry).

## Mô tả từng bản (V1…V5 là code về cái gì) nằm ở 3 chỗ, giữ đồng bộ khi tạo / đóng băng một bản: mục "Code né vật cản" trong `README.md` gốc, mục 2.1 của `docs/CODE_NE_VAT_CAN.md`, và `README.md` trong thư mục từng bản (`src/ne_vat_can_v2/`, `_v3/`, `_v4/`, `_v4_tich_hop_ne/`, `_v5/`). Người dùng yêu cầu 2/12 để người khác đọc repo hiểu được. **Bàn giao cho AI (đã làm được gì, trạng thái, việc kế tiếp): `docs/AI_BAN_GIAO.md`: cập nhật file này sau mỗi đợt làm việc lớn.**

## Bản đồ code né vật: `docs/CODE_NE_VAT_CAN.md` (đọc trước). **Phát triển tiếp ở `src/ne_vat_can_v5/` (V5, env `ne_vat_can_v5`, `_cd`, `_cu`, `_giu`, `_thang`; README trong thư mục đó).** V3, V4 và V4 tích hợp né (`src/ne_vat_can_v4_tich_hop_ne/`, env `ne_vat_can_v4_ne`, commit `0c22687`, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02`, đã chạy khá trên xe 2/12) là bản lưu, không sửa logic.

## Né vật V5 (nhánh wip-v5-local, 2/12) — PHÁT TRIỂN TIẾP; CHƯA NẠP XE
- `src/ne_vat_can_v5/` (README: giải thích đầy đủ), `#HELLO` = `NE_VAT_CAN_V5`. Bản sao V4 tích hợp né + (1) bộ lái bù hệ số bánh (`DIFF_COMP` / `ADAPT_COMP` tự thích nghi / `YAW_LEAD`): log 2/12 cho thấy xe thật chỉ tạo ~55 % chênh tốc độ 2 bánh, trễ 0,22 s → cắt cua rồi văng; (2) **`NO_STOP 1`: yêu cầu người dùng "xe chỉ dừng khi tới đích hoặc xe lỗi (mất encoder / cảm biến, bánh kẹt), KHÔNG dừng vì vật cản"** → hết chỗ né thì bò (`CREEP_CPS`), rẽ gắt ra bên thoáng, ép né phía khả thi; có thể QUỆT vật. Muốn xe giữ như cũ: env `ne_vat_can_v5_giu`; (3) vùng T1–T13 (`ZONE_A_REACTIVE`) hộp trong map có dung sai 120 / 140 mm, chỉ né nhẹ (sửa lỗi đứng ở T5 / chờ ở T11 chéo trái khi đặt START lệch); (4) đổi tuyến R1–R4 cho vật lạ ở T14–T17 (4/4 ca người dùng + lưới 56 ô sạch trong mô phỏng); (5) lộ trình tạo bằng `tools/route_tool.py`.
- V5_SPEED: `src/ne_vat_can_v5_speed/` (env `ne_vat_can_v5_speed`, `#HELLO` = `NE_VAT_CAN_V5_SPEED`) = bản sao V5 chạy nhanh hơn (`TARGET_L` 1500 → 2000 CPS (trưa 1/12, trước 1700; người dùng không cần mô phỏng nên 2000 CHƯA kiểm thử), hệ số né / về / cảnh giác nhân 1500/2000, góc J9 / J10 ±10°; chỉ khác `v5_config.h`), flash 64872 B, chưa nạp xe; không sửa `src/ne_vat_can_v5/`.
- V6: `src/ne_vat_can_v6/` (env `ne_vat_can_v6`, `#HELLO` = `NE_VAT_CAN_V6`) = tách từ V5_SPEED (file riêng `v6_*.h`, giữ tune 2 bánh cũ), chạy lại lộ trình vẽ / đẩy tay, BỎ QUA VL53 (`V6_REPLAY 1`), tới 5 lộ trình chọn bằng `$ROUTE,<i>` / giữ SW1 ≥ 3 s, map sân thật 1/12 riêng `v6_map_san.h` (chỉ V6, `map_config.h` giữ map cũ). Có lộ trình TH24 (hộp ô 2 + 4, số hoá từ ảnh vẽ trên map), các cặp khác chờ; flash 63428 B, chưa nạp xe.
- **Dữ liệu sân thật áp cho MỌI phiên bản (yêu cầu người dùng 2/12), nhưng CHỈ khi người dùng nói rõ "đây là map mới":** map hiện tại là map sân nhà, đã lưu dự phòng ở `docs/map_nha_2026-12-01/` (khôi phục: `python tools/route_tool.py --restore docs/map_nha_2026-12-01`). Khi được báo map mới + log: `python tools/route_tool.py <log> --gap 28 --write --all` (tự lưu map cũ vào `docs/map_cu_*`, ghi lộ trình + `SIDE_PREF` vào V1, V2, V3, V4, V4 tích hợp né, V5; chỉ file dữ liệu, không đổi logic bản cũ), rồi build mọi env + `python tools/run_host_tests.py --no-web`, kiểm lại `*_detour.h` / `include/map_config.h`. Không tự ghi đè map khi chưa được báo.
- Chưa kiểm xe thật: toàn bộ V5. Số liệu mô phỏng (thân xe bi quan 70/50/55/55, 3 mô hình bánh): NO_STOP mọi lượt `DONE`, không đứng yên; 133 lượt có sai số về đích 129–132, chạm hộp 48–59; chế độ giữ xe chỉ 90–107 về đích, chạm 36–51. Test: `ne_vat_can_v5_{host (giữ xe), detour, nostop}`.

## Né vật V4 (nhánh ne-vat-can-v2, 30/11) — BẢN LƯU 2/12 (commit `c43d9c0`); V3 ĐÃ ĐÓNG BĂNG
- `src/ne_vat_can_v4/` = bản sao V3 (commit `a6ba9f5`, tag `ne-vat-can-v3-chay-tot-2026-11-30`), env `ne_vat_can_v4` / `_loc` / `_thang`, `#HELLO` = `NE_VAT_CAN_V4`, sự kiện `V4_MODE`. Lúc tạo: build y hệt V3 (64856 B, 99,0 %), test V4 ra cùng số với V3. Test: `test/ne_vat_can_v4_{host,detour,map,nudge}.cpp` + `ne_vat_can_v4_sim.h` (host + detour có trong `tools/run_host_tests.py`).
- **Mọi thay đổi tiếp theo vào V4. KHÔNG sửa `src/ne_vat_can_v3/`, `test/ne_vat_can_v3_*`, env `ne_vat_can_v3*`** (bản đã chạy khá tốt trên xe). Nạp lại bản tốt: `pio run -e ne_vat_can_v3 -t upload` (hoặc `docs/ban_v3_chay_tot_2026-11-30/`).
- Khác V3: (1) **định vị nhẹ (LOC) TẮT mặc định** (như V3); env `ne_vat_can_v4_loc` bật LOC kèm **đặt 0 cảm biến lúc đứng chờ ở START** (`START_CAL`, `Brain::calibrateStart`, event `CAL b8,b9,b10,b11`; `LOC_UNTIL_S_MM` > 0 = chỉ định vị đoạn đầu). Lý do (log 2/12, 3 lượt V4 LOC bật): lúc đứng chờ ở START số đo J8 / J9 / J10 DÀI HƠN map ~25 mm (hình học cảm biến chưa đo) → LOC kéo vị trí lùi ~30 mm + sang phải ~26 mm trong 0,2 s đầu và cả lộ trình xe bị hút về phía hộp (quệt T5, T12, vùng cấm); mô phỏng với số đo dài hơn 25 mm: LOC không đặt 0 → lượt chuẩn chạm T14, 55 / 133; đặt 0 + LOC cả lộ trình 103 / 133; tắt LOC 96 / 133; LOC chỉ đoạn đầu 74 / 133 (kém hơn). (2) sin / cos / atan2 gọn (`Ne::fsin`, `fcos`, `fatan2`) thay libm: flash gọn hơn ~4 KB, số học mô phỏng y hệt V3. (3) log chẩn đoán: `LOC dx,dy @x;y`, `CAL`, `NOPATH <c|j|k|p|o>×4`, `TOO_CLOSE d v K=ab`. (4) lộ trình mới (đẩy tay 1/12, tối ưu khe, cắt đuôi y = -10, nâng 22 mm đoạn x 850..1160 qua T12) + vật SAU vạch bị bỏ qua, `GOAL_EXTRA_MM` 70 (xem dưới).
- **Mô phỏng, chưa kiểm xe thật** (lưới vật lạ 179 ô cách 50 mm × 5 điều kiện, phép đếm chạm khe ≤ 0): LOC tắt: chuẩn 177 về đích; xe trôi trái 1°/m 0; đặt lệch +15 mm / 1,5° 0. LOC bật: 176 / 132 / 157. Nhóm sai số nặng (133 lượt, không vật lạ): LOC tắt 63 về đích 59 lượt chạm; LOC bật 106 về đích 41 lượt chạm. Nguyên nhân ca "đứng yên rồi kéo tay về tuyến": xe lệch ≥ 15 mm → hộp trong map có số đo ngắn hơn dự kiến → bị coi là vật lạ → `NO_ROOM` giữ mãi (tái hiện bằng mô phỏng; chưa có log thật). Đã thử và BỎ: phình hộp khi phân loại (mất vật lạ đặt sát hộp: −20..40/179 ô), né nhẹ 4 tia, `ZONE_A_REACTIVE` (tăng ca chạm), LOC đóng băng ở vùng cảnh giác (xấu hơn khi xe trôi).
- **Lộ trình V4 (1/12): MỚI**, người dùng đẩy tay lại bằng `do_map` (120 điểm, 2553 mm, đích (1326, -77)), rồi tối ưu khe thân xe (≥ 28 mm, lệch ≤ 45 mm so với đường đẩy tay; bản đẩy tay gốc khe T3 = T9 = 0, vùng cấm 4 mm). Lộ trình cũ ở `src/ne_vat_can_v3/v3_route.h`. Tuyến dự phòng R1–R4 giữ nguyên: 4 trường hợp vật lạ vẫn về đích, lưới 56 ô 56/56 (LOC tắt). Flash V4 60796 B. Chưa kiểm xe thật.
- **Chạy thật 1/12 (V4, lộ trình mới):** lần 1 xe rẽ trái sau T15 vì lộ trình kết thúc ở y = -77 → tường / mép bàn sau vạch (~y -148) bị coi là vật lạ chắn tuyến → `REROUTE R2`. Sửa: cắt lộ trình về y = -10. Lần 2: "chạy khá, quệt nhẹ 1 vật, xe dừng khi tâm xe tới vạch (thân còn đè lên vạch)". Sửa: `GOAL_EXTRA_MM` 70 (xe chạy thêm sau điểm cuối lộ trình khi không có gì cản; tâm dừng ~ y -58, đuôi qua vạch). Log 1/12 lô sau: vật cản của người dùng nằm NGAY SAU vạch (mặt y ≈ -87, `OBS ... @1321;-87`): trước đó xe coi là vật chắn → `REROUTE R2` rẽ trái, hoặc giữ xe cách 90 mm = dừng ngay trên vạch. Sửa: bằng chứng vật lạ nằm sau mũi xe (lúc xe ở điểm cuối lộ trình) + `END_IGNORE_MM` 15 thì bỏ; vùng cuối (`END_ZONE_MM` 150) chỉ giữ xe khi vật cách mũi < `END_STOP_MM` 20, và giữ xe khi mũi đã qua vạch ≥ 45 mm (`END_PAST_MM`) = GOAL. Mô phỏng: vật có mặt y -87 / -100 / -148: về đích, mũi dừng -73 / -87 / -128. Chưa kiểm xe thật. Lô log cũng có 1 lần xe KHỞI ĐỘNG LẠI giữa chạy (`#HELLO ... BOOT`, nghi pin yếu).
- **Bản lưu "V4 tích hợp né" (2/12): `docs/ban_v4_tich_hop_ne_2026-12-01/`, tag `ne-vat-can-v4-2026-12-01`.** Env nạp thật gần nhất: `ne_vat_can_v4_loc` (LOC + đặt 0 cảm biến lúc đứng chờ; 4 / 6 lượt sạch). Thêm so với bản đã nạp: `ESC_TURN` (bị giữ vì hộp đã biết ở góc trước mũi mà tuyến rẽ ra xa hộp → bò chậm + rẽ gắt thay vì đứng; mô phỏng chỉ 81 → 82 / 133, ca `K=01` chưa xử lý), hệ số `FF_STRAIGHT` (mặc định 0,5 = như cũ).
- **Cắt cua (đo 2/12, log thật + mô phỏng):** bộ lái là P theo hướng (`HOLD_GAIN`) + `0,5 × goc_re_tuyen` trong `REJOIN_LOOKAHEAD_MM` 150 mm; cần lệch hướng 2250 / R độ (R mm) cho bán kính đúng mà 0,5 × góc rẽ cho ~4000 / R độ → thừa → xe bù bằng lệch ngang VÀO TRONG khuc cua ~ 4600 / R mm (R 300: 15 mm, R 150: 31 mm). Log thật (757 mẫu, 6 lượt, tuyến 1/12): cua phải bán kính 250–300 mm cắt trong 14–28 mm — đúng chỗ quệt: cua trước T9 / T11 (550, 871), cua sau T12 sát vùng cấm (1268, 652), cua giữa T3 / T5. Mô phỏng tái hiện: TB 12 mm / tối đa 26 mm (0,5), 5 / 16 mm (0,35), 1,7 / 12 mm (0,28). Env `ne_vat_can_v4_loc_cua` (`-DFF_STRAIGHT=0.35f`, 61764 B) là bản THỬ, chưa nạp xe: 133 lượt mô phỏng có sai số (LOC bật) số lượt chạm hộp 62 → 37 (bias 0) / 64 → 46 (bias +25 mm), về đích giữ nguyên; nhưng test cục bộ có 1 ca khe 12 mm và lưới ô cuối sân giữ xe 2 / 56.
- **Đẩy tay 2/12 (READY, không PUSH):** người dùng đẩy xe 2 lượt (sa bàn nhà, vị trí hộp chỉ tương đương sân thật) không chạm vật, kể cả chỗ tính khe 0 mm → mô hình xe 70/50/55/55 thừa an toàn hoặc vị trí lúc đẩy lệch vài chục mm. Đường đẩy sát vật hơn tuyến trong code ở mọi hộp (khe 13–29 mm so với 29–50 mm): KHÔNG dùng làm tuyến, vì xe tự chạy bám lệch vài chục mm. Muốn thấy quyết định của bộ não phải vào PUSH (giữ SW1 ≥ 1 s): READY không chạy bộ não, không có `#EVT`.
- Học kiểu né vật lạ (kế hoạch): người dùng đặt 1 vật trước mặt, đẩy tay xe vào mép trái / mép phải / giữa rồi né mỗi phía; chỉ lấy KIỂU né (sớm hay muộn, lệch bao nhiêu, quay về tuyến ra sao), không lấy đường. Nạp `ne_vat_can_v4_thang` (không map), vào PUSH, ghi vị trí vật bằng thước. Chưa có dữ liệu.
- Còn lỗi: `TOO_CLOSE` ở góc hộp trong map khi xe đã lệch (như góc T15 (1305, 566)): xe không lùi / không xoay nên bò tiếp có thể chạm, giữ xe thì đứng; cần log thật.
- Việc cần làm ở V4: xin log ca đứng yên (vị trí vật lạ + `#EVT` quanh chỗ đứng, nay có LOC / NOPATH / K=); đo kích thước xe / vị trí VL53 rồi điền `v4_config.h`.

## Lệnh
- Nạp (Windows): `1_NAP_CODE_XE.bat` (menu 13 firmware) hoặc `pio run -e <env> -t upload`.
- Mở Web (Mac): `/bin/sh MO_WEB_MAC.command` hoặc VS Code task "Web - Mo Universal Monitor".
- Kiểm thử: `python tools/run_host_tests.py` (104 kịch bản C++ + 57 kiểm thử UT) và build mọi env; hoặc `/kiem-tra`.
- Báo cáo kiểm thử: `docs/BAO_CAO_KIEM_THU.md`. Chưa kiểm trên xe thật: BLE thật, nạp thật, `.command` trên macOS.
