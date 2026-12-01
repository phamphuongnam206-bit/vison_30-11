# NhungProject · Universal Telemetry V1

**Windows = viết code, biên dịch, nạp. MacBook = kết nối không dây và đọc toàn bộ dữ liệu.**

1. Windows: chạy **`1_NAP_CODE_XE.bat`**, chọn firmware (1–13), xác nhận Y → biên dịch rồi nạp qua ST-Link.
2. Bật xe. Mac: nhấp đúp **`MO_WEB_MAC.command`** → Chrome mở **Universal Monitor** (`tools/web/universal_monitor.html`).
3. Bấm **Kết nối BLE**, chọn module của xe. Trong ≤ 2 s đầu trang hiện **tên file `.cpp` đang chạy**, tên firmware, phiên bản, env, baud; dashboard, biểu đồ và panel riêng tự tạo theo dữ liệu firmware gửi.

Đổi firmware không cần sửa Web hay cấu hình Mac. Chi tiết giao thức và cách tích hợp firmware mới: [docs/UNIVERSAL_TELEMETRY.md](docs/UNIVERSAL_TELEMETRY.md). Báo cáo kiểm thử: [docs/BAO_CAO_KIEM_THU.md](docs/BAO_CAO_KIEM_THU.md). Hướng dẫn nhanh: [HUONG_DAN_NHANH.txt](HUONG_DAN_NHANH.txt).

| Mục đích | Trang | Firmware PlatformIO |
|---|---|---|
| **Mọi firmware**: nhận diện, dashboard, biểu đồ, Raw log, xuất TXT/CSV/JSON, panel riêng | [Universal Monitor](tools/web/universal_monitor.html) | tất cả |
| Phân tích lộ trình chuyên sâu, đọc bản đồ đã lưu | [Theo dõi xe](tools/web/xe_live.html) | `test_static_route` |
| Mô phỏng, chỉnh tham số và theo dõi lộ trình | [Sa bàn](tools/web/sa_ban.html) | Cùng firmware lộ trình khi dùng với xe thật |
| Lái thủ công bằng W/A/S/D (trang cũ; Universal Monitor cũng có panel lái) | [Lái tay](tools/web/dieu_khien.html) | `dieu_khien_web` |

## Code né vật cản: V1 → V5 (mỗi bản là code về cái gì)
Xe 2 bánh chạy từ START qua sa bàn có 13 hộp cố định (T1–T13), 4 hộp ở vị trí ngẫu nhiên (T14–T17) và một vật lạ gần cuối; mũi xe phải qua vạch đích, không chạm hộp, không dừng giữa chừng. Code né vật cản được làm qua nhiều bản. **Bản đã chạy được trên xe được giữ nguyên** (commit + tag) để so sánh và làm dự phòng; bản mới là bản sao của bản trước rồi sửa tiếp.

| Bản | Thư mục | Env (`pio run -e <env> -t upload`) | Là code về cái gì | Trạng thái |
|---|---|---|---|---|
| **V1** | `src/ne_vat_can*.cpp`, `*.h` | `ne_vat_can` | Bản đầu. Bám lộ trình đẩy tay (73 điểm); thấy vật cách 15–18 cm thì ôm cua sang làn né rồi quay về đường cũ; vật thứ 2 thì rẽ phải luôn. **Không biết bản đồ**: hộp có sẵn trong map cũng bị coi là vật cản. Vật quá gần / né quá lâu / kẹt bánh → dừng hẳn | Giữ nguyên, chạy tốt |
| **V2** | `src/ne_vat_can_v2/` | `ne_vat_can_v2`, `ne_vat_can_v2_thang` | **Biết bản đồ**: hộp có trong map thì không né, chỉ né **vật lạ**; trước khi đánh lái tính 2 cung né (trái / phải) xem cung nào còn chỗ. Có chế độ đẩy tay (PUSH) để ghi log. Hết chỗ → dừng | Giữ nguyên |
| **V3** | `src/ne_vat_can_v3/` | `ne_vat_can_v3`, `_loc`, `_thang` | V2 + **không dừng hẳn** (giữ xe, tự chạy lại khi vật biến mất) + tự lái + **vùng cảnh giác** cuối sân (chạy chậm, nhìn xa) + **đổi tuyến** R1–R4 khi vật lạ chắn hành lang ở T14–T17 | **Đóng băng**, chạy khá tốt trên xe (30/11) |
| **V4** | `src/ne_vat_can_v4/` | `ne_vat_can_v4`, `_loc`, `_thang` | Bản sao V3 + lộ trình mới (đẩy tay 1/12), bỏ qua vật nằm sau vạch, định vị nhẹ theo map (LOC) kèm đặt 0 cảm biến lúc đứng chờ ở START, log chẩn đoán | Bản lưu, đã nạp 1–2/12 |
| **V4 né** ("V4 tích hợp né") | `src/ne_vat_can_v4_tich_hop_ne/` | `ne_vat_can_v4_ne`, `ne_vat_can_v4_ne_thang` | V4 + chỉnh né rút ra từ log và đẩy tay: **phía né ưu tiên theo từng hộp** (`SIDE_PREF`), cua gắt trước T11 bám kịp hơn (`HOLD_MAX` 0,45) | **Đóng băng**, chạy khá trên xe (2/12) |
| **V5** | `src/ne_vat_can_v5/` | `ne_vat_can_v5` (+ `_cd`, `_cu`, `_giu`, `_thang`) | V4 né + bộ lái bù hệ số 2 bánh (sửa cắt cua) + **không dừng vì vật cản** (chỉ dừng khi tới đích hoặc xe lỗi; hết chỗ né thì bò, rẽ gắt, có thể quệt) + né nhẹ + đổi tuyến cho vật lạ ở T14–T17 | **Đang phát triển**; mới chạy mô phỏng, chưa nạp xe |
| **V5_SPEED** | `src/ne_vat_can_v5_speed/` | `ne_vat_can_v5_speed` | Bản sao V5 chạy nhanh hơn: `TARGET_L` 1500 → 2000 CPS (+33 %), các hệ số né / quay về / vùng cảnh giác nhân 1500/2000 để giữ cùng tốc độ tuyệt đối; chỉ nhanh hơn ở đoạn đường trống | Chưa nạp xe; 2000 CPS chưa kiểm thử mô phỏng; flash 64872 B (99,0 %) |
| **V6** | `src/ne_vat_can_v6/` | `ne_vat_can_v6` | Chạy lại lộ trình đẩy tay, **bỏ qua VL53** (không né vật), tới 5 lộ trình chọn bằng `$ROUTE,<i>` / giữ SW1 ≥ 3 s, map sân thật 1/12 riêng (`v6_map_san.h`), file riêng `v6_*.h`, giữ tune 2 bánh cũ. Có lộ trình TH24 (hộp ô 2 + 4). **Chưa nạp xe** |

`_thang` = không dùng map, đi thẳng 100 cm rồi né (thử né 1 vật); `_loc` = bật định vị nhẹ theo map. Công cụ: `do_map` (đẩy xe bằng tay để ghi lộ trình), `tools/route_tool.py` (đổi log thành lộ trình cho mọi bản, tự lưu map cũ vào `docs/map_*`). **Đọc tiếp: [docs/CODE_NE_VAT_CAN.md](docs/CODE_NE_VAT_CAN.md)** (bản đồ code, cách đọc log, những điều đã biết) và `README.md` trong thư mục từng bản. **Cho AI / người nhận bàn giao: [docs/AI_BAN_GIAO.md](docs/AI_BAN_GIAO.md)** (đã làm được gì, trạng thái, quy tắc, việc kế tiếp).

## Bắt đầu
1. Mở thư mục **NhungProject** chứa `platformio.ini` trong VS Code.
2. Cài extension PlatformIO IDE nếu chưa có.
3. Nạp: `1_NAP_CODE_XE.bat` (menu), hoặc mở file firmware rồi Ctrl+Shift+B → *Nap code* (file mới chưa đăng ký tự dùng env `auto`). Chỉ build: `pio run -e <env>`, hoặc gõ `/kiem-tra` trong Claude Code.
4. Chương trình test lộ trình chờ SW1 sau hiệu chuẩn gyro. Thử trên sàn trống, đặt đúng START và hướng 90°, sẵn sàng ngắt nguồn. Không kê bánh khi chạy lộ trình vì có kiểm tra trượt bánh. Các bài test encoder/PI riêng thì kê xe để xác nhận chiều.

## TẠM THỜI: tắt START_FIX, bấm SW1 là chạy
`platformio.ini` (`[env:test_static_route]`) đang có `-DSTATIC_ROUTE_START_FIX=0.0f`:
- Xe luôn coi như đặt đúng START (300, −65), hướng 90°: đặt xe chuẩn bằng tay (mũi chạm vạch, giữa vạch).
- **Bấm SW1 là chạy ngay.** Bấm lúc xe còn đang hiệu chuẩn gyro (~2 s đầu sau khi bật nguồn) cũng được: xe nhớ lần bấm và chạy ngay khi hiệu chuẩn xong.
- Bấm SW1 khi đang chạy = dừng. Bấm lại ngay sau khi dừng: xe ghi map lượt vừa rồi vào flash (~0,6 s) rồi mới chạy lượt mới, map không bị mất.
- Muốn bật lại START_FIX: xóa dòng đó. Muốn tự chạy không cần SW1: thêm `-DSTATIC_ROUTE_AUTO_START_MS=1500`.
- Cũng tạm tắt dừng khi kẹt bánh: `-DSTATIC_ROUTE_STALL_STOP=0.0f` (hoặc `$SET,STALL_STOP,0/1` lúc chạy). Bánh không quay / quay ngược không còn làm xe dừng `WHEEL_L/R_STALL_DIR`; xe đứng yên quá 4,5 s vẫn dừng `NO_TRACK_PROGRESS`. Xóa dòng đó để bật lại.
- Cũng tạm bật **ưu tiên về đích**: `-DSTATIC_ROUTE_GOAL_FIRST=1`. Các lỗi kiểm tra / né vật (`NO_AVOID_PATH`, `OBSTACLE_TOO_CLOSE`, `OBSTACLE_STOP`, `OFF_PATH`, `RANGE_STALE`, `OBSTACLE_MAP_FULL`, `WHEEL_SLIP`, `GYRO_ENCODER_DISAGREE`, `NO_TRACK_PROGRESS`, `TURN_NO_PROGRESS`, lỡ GOAL) chỉ báo `#WARN,<lý do>` một lần mỗi lượt, xe vẫn chạy tới GOAL. Vẫn dừng khi: SW1 / `$STOP`, lỗi MPU / encoder, `CONTROL_TIMEOUT`. Xe có thể đâm vào hộp thật mà nó không né được, và nếu kẹt thì vẫn đẩy (motor/TB6612 nóng: bấm SW1). Xóa dòng đó để bật lại.
- Cấu hình lộ trình trong ZIP dùng 450 CPS và hiệu chuẩn bánh trái/phải 5,666/5,124 xung/mm, khoảng cách hai bánh 90 mm.

## Sau mỗi lượt chạy: đọc map, xem chỗ chậm / lắc / va và vì sao

Xe tự lưu lượt chạy cuối vào flash (map v2): mỗi điểm có vị trí, 4 cảm biến, PWM + tốc độ thật + tốc độ yêu cầu của từng bánh, độ lệch đường, pha và đoạn đang chạy; tối đa 8 lần **va chạm / suýt va** (`src/static_route/hits.h`: cảm biến thẳng thấy vật < 9 cm, gia tốc kế bắt va đập, bánh bị chặn, trượt, bị xoay lệch, đứng yên 4,5 s), các cảnh báo đáng lẽ đã dừng xe, và cú va đập lớn nhất (`#MAP_ACCEL`, dùng để chỉnh ngưỡng `BumpG`). Đọc ra không cần UART / Bluetooth:

```bash
~/.platformio/penv/bin/python tools/read_map_stlink.py   # cắm ST-LINK (xe không bị reset)
~/.platformio/penv/bin/python tools/read_map.py          # hoặc qua dây USB–UART
python3 tools/map_report.py logs/map-....txt             # phân tích lại một file map / log cũ
```

Map được lưu vào `logs/map-<ngày-giờ>.txt`, chép vào clipboard, rồi `tools/map_report.py` in bảng từng đoạn (thời gian, tốc độ trung bình, lệch đường, lắc qua lại, PWM tối đa, % thời gian bánh hết PWM / không theo kịp), chỗ chậm và vì sao (kế hoạch giảm tốc, motor hết lực hay bánh chưa kịp), từng lần va và vì sao (hộp gần nhất, độ lệch, cảm biến), gợi ý lệnh `$SET,...` và ghi tất cả vào **`LICH_SU_CHAY.md`** (mỗi lượt một lần). Web (`Đọc map đã lưu`) vẽ dấu va chạm có giải thích, tô màu đường theo tốc độ và có thẻ **Phân tích lượt**. Map v1 của firmware cũ vẫn đọc được (ít dữ liệu hơn). Firmware đang dùng 97,5 % flash (61,9 / 62 KB): thêm tính năng mới phải bớt chỗ khác.

## Sa bàn web: mô phỏng, chỉnh tham số, điều khiển xe
Mở `tools/web/sa_ban.html` bằng **Chrome hoặc Edge** (task VS Code `Web - Mo sa ban`).
- **Mô phỏng.** Trang Sa bàn sử dụng mô hình JavaScript từ bản web. Các thiết lập ban đầu của giao diện lấy theo xe. Chế độ ưu tiên về đích và ghi flash thuộc firmware C++.
- **Xe thật.** Bấm **Kết nối BLE** với module BLE UART hoặc **Kết nối cổng COM** khi dùng dây USB–UART hay Bluetooth Classic. Trang theo dõi tự đọc encoder, gyro và VL53 bằng `$SENSORS`.
- **Mở log:** xem lại log UART đã lưu (của xe hoặc của mô phỏng C++).
- **Xuất cấu hình:** sinh `build_flags` cho `platformio.ini` từ các giá trị đang chỉnh.
- Chart.js 4.4.1 được đóng gói trong `tools/web/vendor/`. Các trang web và dữ liệu mẫu dùng được ngoại tuyến.

### Lệnh gửi xe (UART hoặc Bluetooth, mỗi lệnh một dòng)
Dấu `$` không bắt buộc và không phân biệt hoa thường: gõ `map`, `ping`, `range` trong Doc Serial là được.
| Lệnh | Tác dụng |
|---|---|
| `$PING` | `#PONG,<trạng thái>` |
| `$GET` | in mọi `#PARAM,TÊN,GIÁ_TRỊ,MIN,MAX` và `#STATE` |
| `$SET,TÊN,GIÁ_TRỊ` | đổi tham số khi xe **không chạy** (đang chạy: `#ERR,BUSY`; ngoài giới hạn: `#ERR,RANGE`) |
| `$DEFAULTS` | về giá trị lúc build |
| `$START` / `$STOP` | như bấm SW1 để chạy / dừng (`REMOTE_STOP`) |
| `$REBOOT` | khởi động lại (không khi đang chạy) |
| `$CAL,START` / `$CAL,STOP` | hiệu chuẩn bằng tay khi chờ START, động cơ tắt: in `#CAL` / `#CAL_DONE,ms,xung_trái,xung_phải,góc_gyro` |
| `$MAP` | đọc map lượt gần nhất từ flash: `#MAP_BEGIN` … `#MAP_END` (chưa có: `#MAP_EMPTY`); không khi đang chạy |
| `$RANGE` | `#RANGE,r0,r1,r2,r3` số đọc thô 4 VL53 (mm, -1 = không có vật), để đo offset; không khi đang chạy |

### Map lưu trong flash (xem lại sau khi chạy)
Sau mỗi lượt (về đích / lỗi / STOP), khoảng 0,6 s sau khi xe dừng, firmware ghi map của lượt đó vào flash (trang 62–63, 2 KB) và in `#MAP_SAVED,<số điểm>,OK`. Map còn nguyên khi tắt nguồn và khi nạp lại code (chỉ mất khi xóa toàn bộ chip). Trong lúc ghi (~0,6 s sau khi kết thúc) xe từ chối START (`#ERR,SAVING`).
- Nội dung: vị trí xe mỗi 200 ms (lượt dài thì giãn thành 400 ms…, tối đa 144 điểm) kèm 4 khoảng cách VL53 đã trừ offset, vật cản đã xác nhận, tham số của lượt, kết quả, và `#BEAM_FIT` (sai số từng tia so với hộp cố định).
- Trong trang **Theo dõi xe**, bấm **Đọc bản đồ đã lưu** sau khi xe dừng. **Lưu log** xuất dữ liệu đang xem. **Mở log** đọc lại cả log UART và các tệp bản đồ trong `logs/`.
- Dữ liệu `#BEAM_FIT` có trong log. Có thể gửi `$SET,RANGE_OFS_i,giá_trị` cho từng cảm biến khi xe dừng.
- Flash chương trình bị giới hạn 62 KB (`board_upload.maximum_size = 63488`) để không đè lên map; hiện dùng ~58 KB (đã thay `sinf`/`cosf`/`tanf` của newlib bằng bản gọn trong `test_static_route.cpp`, bớt ~5 KB), còn ~5 KB. Trang 63 cũng là EEPROM của firmware thi đấu cũ `xe_full`: nạp `xe_full` thì mất map (và ngược lại, map đè lên hiệu chuẩn đã lưu của `xe_full`).

### Lọc tiếng vọng sàn (cảm biến chúc xuống)
VL53L0X nhìn theo hình nón ~25°. Cảm biến lắp thấp hoặc chúc xuống (giá lắp lỏng, rung lên xuống) sẽ thấy **mặt sàn** ở ~150–300 mm và báo khoảng cách đó thay cho hộp phía sau. Không lọc thì sàn thành vật lạ giả, xe dừng `NO_AVOID_PATH`.
- Lúc START, mỗi cảm biến có số đọc trung bình ≤ `FLOOR_MAX_MM` (mặc định 360) mà không khớp hộp cố định nào (lệch > 25 mm) được coi là **sàn**; in `#FLOOR,f0,f1,f2,f3` (mm, 0 = không thấy sàn).
- Khi chạy: số đọc trong khoảng `[sàn − FLOOR_MARGIN, FLOOR_MAX_MM]` bị bỏ qua (`FLOOR_MARGIN` mặc định 40 mm); mức sàn tự bám theo khi cảm biến rung. Vật gần hơn sàn quá `FLOOR_MARGIN` vẫn là vật thật (dừng khẩn, né).
- Giới hạn: sàn che những gì ở xa hơn nó. Cảm biến thấy sàn ở 150 mm chỉ thấy vật trong ~110 mm, nên gặp vật lạ trên đường xe sẽ **dừng an toàn** thay vì lượn né; `START_FIX`/`RANGE_FIX` cũng ít dữ liệu hơn. Cách sửa gốc là ngửa cảm biến lên ~10° để sàn ra khỏi tầm 650 mm. `$SET,FLOOR_MAX_MM,0` tắt bộ lọc.

### Hiệu chuẩn bánh xe (làm trước khi thi)
Trên web, mục *Hiệu chuẩn bánh xe → Đo bằng tay*:
1. **Đẩy thẳng:** đặt xe trên vạch, *Bắt đầu đo*, đẩy xe thẳng bằng tay đúng 1000 mm (đo bằng thước), *Kết thúc*. Web tính số xung/mm từng bánh và cảnh báo nếu hai bánh lệch > 2% hoặc đẩy bị quay.
2. **Xoay tại chỗ** (sau bước 1): xoay xe quanh tâm hai bánh đúng 2 vòng, web tính khoảng cách 2 bánh và so với gyro.
3. *Áp dụng kết quả* → cập nhật các cờ hiệu chuẩn riêng từng bánh và khoảng cách hai bánh vào `platformio.ini` → nạp lại.
Lặp lại 2–3 lần, lấy trung bình. Trên mô phỏng, chỉ lệch 2% số xung/mm là xe cách GOAL thật 21 mm dù tự báo đã về đích.

Tham số chỉnh được lúc chạy (`src/static_route/tuning.h`): `CRUISE_CPS` 200–700, `APPROACH_CPS`, `AVOID_CPS`, `LAT_ACCEL`, `LATERAL_GAIN`, `HEADING_GAIN`, `FILLET_MM`, `SAFE_MARGIN`, `DETECT_MM`, `GYRO_SCALE`, `START_FIX`, `RANGE_FIX`, `SYNC_GAIN`, `RANGE_OFS_0..3` (offset từng VL53, mm, trừ vào số đọc), `FLOOR_MAX_MM`, `FLOOR_MARGIN` (lọc tiếng vọng sàn). Giá trị nằm trong RAM: khởi động lại là về mặc định, muốn cố định thì dán `build_flags` từ trang web. Hiệu chuẩn bánh là hằng số lúc build: `-DMAP_NAM_COUNTS_PER_MM_L=…f -DMAP_NAM_COUNTS_PER_MM_R=…f -DMAP_NAM_TRACK_MM=…f`.

### Menu test linh kiện (test_all)

Nạp mục 3 của `1_NAP_CODE_XE.bat` (env `test_all`). Trong Universal Monitor, panel riêng có nút cho từng phím menu (`h`, `1`–`9`, `a`–`d`, `0`, `r`, `+`/`-`, `x` hủy); kết quả PASS/FAIL hiện trong Firmware Inspector. Web **không tự gửi lệnh** tới firmware này (phím `D` sẽ chạy motor). Dùng terminal: `pio device monitor -e test_all -p COMx`.

### Module Bluetooth và UART
Module của xe (ghi HC-05) là loại **BLE UART** (GATT, dịch vụ FFE0…) → nối bằng **Kết nối BLE** (Web Bluetooth). Nối TXD module → PA10, RXD module → PA9, GND chung; không cắm đồng thời dây USB–UART vào PA9/PA10. Mọi firmware dùng **một baud** `[uart] baud = 38400` trong `platformio.ini` (macro `UT_BAUD`). Module Bluetooth Classic SPP thật (không GATT) không dùng được Web Bluetooth: ghép đôi trong hệ điều hành rồi dùng **Kết nối Serial**.

### Công cụ phát triển
- `tools/run_host_tests.py`: build và chạy 104 kịch bản mô phỏng C++ (52 kịch bản × 400 và 700 CPS) và chạy các ca kiểm tra mô hình web (task `Mo phong - Chay toan bo test`, Ctrl+Shift+P → *Run Test Task*). Cần GCC (`winget install --id BrechtSanders.WinLibs.POSIX.UCRT -e`) và Node.js (`winget install --id OpenJS.NodeJS.LTS -e`).
- Claude Code: gõ `/kiem-tra` để build cả hai firmware, chạy toàn bộ test và nhận báo cáo tiếng Việt (`.claude/skills/kiem-tra`).
- Extension gợi ý (`.vscode/extensions.json`): PlatformIO, Serial Monitor, Codex, Claude Code, Python.

## Vị trí các file
- `src/test_static_route.cpp`: firmware đang phát triển. Xe chạy 5 node **liên tục, ôm cua** (không dừng–xoay), bám đường tham chiếu bo cung tại N1..N3, và **né vật cản mượt** bằng cách dịch ngang đường tham chiếu (lên dốc cosin – giữ – về), dùng 4 cảm biến VL53L0X đầu xe. Giữ nguyên bộ PI bánh, odometry và mọi lớp bảo vệ của bản TEST_LOTRINH gốc.
- `src/static_route/path.h`: dựng đường tham chiếu (đoạn thẳng + cung tròn R = `STATIC_ROUTE_FILLET_MM`, mặc định 150 mm), chiếu vị trí xe lên đường.
- `src/static_route/avoid.h`: bộ nhớ vật cản (hút vào hộp cố định/ứng viên của MAP nếu điểm đo cách ≤ 45 mm, gộp các ước lượng của cùng một hộp; hộp cố định không chiếm bộ nhớ), lập đường né và kiểm tra va chạm bằng **hình chữ nhật thân xe 130 × 100 mm** theo đúng hướng xe với hộp cố định, vùng cấm, biên MAP. Hướng và độ cong của đường né tính chính xác cả trên cung tròn. Khi chưa thấy vật ngẫu nhiên nào, cả 4 ô ứng viên được coi là có thể bị chiếm.
- `src/static_route/tuning.h`: 9 tham số chỉnh được lúc chạy, giới hạn của từng tham số.
- `tools/web/`: sa bàn web (`sa_ban.html`), bộ mô phỏng JS (`sim.js`), bộ đọc log UART (`uart.js`), đối chiếu JS–C++ (`check_sim.js`).
- `src/navigation/range_sensors.h`: driver 4 VL53L0X không chặn vòng lặp (bus I2C2 PB11/PB10, XSHUT PA2..PA5, địa chỉ 0x30..0x33). Vị trí lắp cảm biến lấy theo firmware thi đấu cũ (J8..J11: 2 tia thẳng ±25 mm, 2 tia chéo ±35,43°, cách tâm 45 mm về trước) — **cần đo lại trên xe thật** và sửa `Mounts[]` trong `test_static_route.cpp` nếu khác. Thứ tự 0..3 phải khớp XSHUT PA2..PA5; kiểm bằng `diagnostics/test_vl53.cpp`.
- `include/map_config.h`: MAP 5 node đã thống nhất, tọa độ mm, START (300,-65), N1 (120,390), N2 (605,915), N3 (1600,570), GOAL (1600,-100). `src/static_route/config.h` dùng trực tiếp các node của header này, không còn bảng waypoint thứ hai. MAP 130 x 100 mm, margin 15 mm là thông số đã thống nhất trước đó; header cũ trong ZIP ghi 136 x 116 mm, cần đo xe thật. Kích thước MAP không được dùng để đảm bảo tránh va chạm trong firmware test này.
- `src/static_route/config.h`: dung sai, tham số quay/dừng, thời gian điều khiển.
- `src/navigation/`: driver/pin và hiệu chuẩn dùng bởi test lộ trình. `wheel_calibration.h` mặc định 4.5 count/mm, track 90 mm, chưa hiệu chuẩn thực tế. Encoder TIM2/TIM3, dấu -1/+1.
- `src/diagnostics/`: các chương trình thử phần cứng độc lập. `test_encoder_raw.cpp` lấy bản PWM cố định từ clone lồng; `test_motor_pi.cpp` lấy bản PI trong thư mục ngoài, đổi mặc định từ PIVOT_RIGHT 200 sang FORWARD 200 để tránh quay ngoài ý muốn. Bật đúng chế độ khi thử. `test_led.cpp` vốn là `main.cpp` của dự án cũ.
- `src/competition_legacy/`: giữ riêng các firmware thi đấu cũ (`hybrid_2laps.cpp`, `xe_full.cpp` cùng module `bluetooth.cpp`); chưa ghép với PI/lộ trình mới. Không nạp chúng để thử lộ trình 5 node. `bluetooth.cpp` không có setup/loop độc lập.
- `test/`: test mô phỏng C++ trên máy tính, không phải firmware để nạp.
- `tools/`: script chọn đúng env theo file đang mở và vẽ log UART.
- `platformio.ini`: cấu hình duy nhất, mặc định `test_static_route`, các env có bộ lọc riêng. Platform ststm32@20.0.0. Mục `[uart]` là cấu hình baud trung tâm (38400) cho mọi env. Không dùng đường dẫn COM cố định.
- `src/telemetry/universal_telemetry.h`: thư viện Universal Telemetry dùng chung (header-only, không heap). `src/firmware_mau.cpp`: mẫu cho firmware mới (env `auto`).
- `tools/web/universal_monitor.html` + `ut_protocol.js` (bộ phân tích), `ut_transport.js` (BLE/Serial/tự nối lại), `ut_monitor.js` (giao diện), `ut_sim.js` (dữ liệu mô phỏng), `test_ut_protocol.js` (kiểm thử Node).

## Chọn firmware
Mọi env dùng baud `[uart] baud` (38400). Bảng dữ liệu từng firmware: [docs/UNIVERSAL_TELEMETRY.md](docs/UNIVERSAL_TELEMETRY.md#bang-firmware).

| Menu | File | PlatformIO env |
|---:|---|---|
| 1 | test_static_route.cpp | test_static_route |
| 2 | dieu_khien_web.cpp | dieu_khien_web |
| 3 | diagnostics/test_all.cpp | test_all |
| 4 | diagnostics/test_encoder_raw.cpp | test_encoder |
| 5 | diagnostics/test_motor_pi.cpp | test_motor_pi |
| 6 | diagnostics/test_mpu.cpp | test_mpu |
| 7 | diagnostics/test_vl53.cpp | test_vl53 |
| 8 | diagnostics/test_vl53_encoder.cpp | test_vl53_encoder |
| 9 | diagnostics/test_distance.cpp | test_distance |
| 10 | competition_legacy/hybrid_2laps.cpp | hybrid_2laps |
| 11 | competition_legacy/xe_full.cpp (+ bluetooth.cpp) | xe_full |
| 12 | diagnostics/test_led.cpp | test_led |
| 13 | firmware_mau.cpp (hoặc file đang mở) | auto |

Dùng PlatformIO terminal nếu cần:
```
pio run -e test_static_route
pio run -e test_static_route -t upload
pio device monitor -p COM4 -b 38400
```
Thay COM4 bằng cổng thật. Các task nạp, monitor chưa được chạy trên Windows hoặc macOS trong phiên này.

## Tốc độ
Trong `src/test_static_route.cpp`, `STATIC_ROUTE_CRUISE_CPS` mặc định 400 CPS/bánh; gần GOAL giới hạn `ApproachCps` 200 CPS, trong vùng né `AvoidCps` 300 CPS. Tốc độ được tính trước theo độ cong phía trước 350 mm (gia tốc ngang ≤ 300 mm/s², bánh ngoài không vượt giới hạn CPS) nên xe giảm tốc **trước** khi vào cua/né. Sau khi chạy đúng dưới tải, có thể build với `-DSTATIC_ROUTE_CRUISE_CPS=700.0f`.

## Né vật cản — cách hoạt động và giới hạn
- 3 lần đo trúng liên tiếp (khoảng cách ≤ 650 mm) mới xác nhận một vật. Vật trùng hộp cố định hoặc ô ứng viên của MAP được gắn đúng tên (`FIXED`/`RANDOM`), vật lạ là `UNKNOWN`.
- Hộp cố định không bao giờ làm xe né: đường tham chiếu đã được kiểm tra, **thân xe** cách mọi hộp cố định, vùng cấm và cả 4 ô ứng viên ≥ 23,7 mm (khe an toàn yêu cầu 15 mm). Vì vậy **vật ngẫu nhiên ở bất kỳ ô nào trong 4 ô đều không chắn lộ trình hiện tại** — xe đi qua không cần né.
- Vật chắn đường: xe dịch ngang đủ để tâm xe cách tâm hộp ≥ 125 mm, lên dốc dài 100..300 mm (bán kính cong ≥ 100 mm), giữ ±100 mm quanh hộp rồi về đường cũ. Kế hoạch được tinh chỉnh khi ước lượng tốt hơn và **chốt** khi xe vào dốc hoặc còn cách hộp 320 mm.
- Không có chỗ lách (ví dụ hộp đặt giữa hành lang N1→N2: mỗi bên chỉ còn ~50 mm cho xe rộng 100 mm): xe dừng an toàn từ xa với `NO_AVOID_PATH`. Thấy quá muộn: `OBSTACLE_TOO_CLOSE`. Tia thẳng thấy vật lạ quá gần: `OBSTACLE_STOP` (ngưỡng 90 mm cộng quãng trôi theo tốc độ, với giả định giảm tốc khi thả trôi 300 mm/s², **cần đo trên sàn thật**). Mất dữ liệu cảm biến > 100 ms: `RANGE_STALE`. Bộ nhớ vật cản đầy: `OBSTACLE_MAP_FULL`.
- Báo cáo cuối có `#MAX_CONTROL_US`: thời gian vòng điều khiển lâu nhất đo **trên xe thật**. Nếu gần 10 000 µs thì việc lập đường né đang quá nặng cho STM32.
- Build `-DSTATIC_ROUTE_NO_RANGE` để thử bám đường mà không cần cảm biến.

## Log UART (38400 = `[uart] baud`)
- Lúc khởi động: `#HELLO,STATIC_ROUTE,2,UT1,38400,...` (Universal Telemetry; trang cũ vẫn đọc được), sau đó `#ID,...` mỗi 2 s. Lệnh `$ID` trả `#ID` ngay. Mỗi lượt chạy in lại toàn bộ `#PARAM` sau `#ROUTE_STARTED`.
- `#PATH_SEG,i,X0,Y0,H0_DEG,LEN,RADIUS` — đường tham chiếu, in lúc START (RADIUS 0 = thẳng, + = rẽ trái).
- CSV mỗi 100 ms: 16 cột cũ + `S_MM` (quãng đường dọc tham chiếu), `OFFSET_MM` (độ dịch né, + = trái), `RANGE0..3` (mm, -1 = không có vật). `PHASE` là `ALIGN`/`TRACK`/`AVOID`/`SETTLE`.
- `#WAYPOINT_START/END,...` khi đi qua từng node (giữa cung bo).
- `#OBSTACLE,ID,KIND,X,Y,S,LAT` khi xác nhận vật; `#AVOID,ID,SIDE,OFFSET,S0,S1,S2,S3` khi lập kế hoạch né và lần nữa khi chốt (dòng sau cùng là kế hoạch thật); `#AVOID_FAIL,ID,REASON`.
- Báo cáo cuối như cũ (`#ROUTE_FINISHED`/`#ROUTE_FAULT`, `#STOP_REASON`, ...). Lỗi khởi tạo cảm biến in `#RANGE_READY_MASK`.
- Vẽ log: `python tools/plot_route_test.py log.csv -o run.png` (cần matplotlib + shapely) — vẽ cả hộp MAP, đường bo cung, vật phát hiện và đường né.

## Kiểm thử và sao lưu
Xem `VERIFICATION.md`. Bản ZIP gốc không bị sửa. `NhungProject_Archive.zip` là gói nguồn cũ tách riêng, bao gồm cả bản clone lồng và firmware C riêng; không chứa `.git`, `.pio`, build binary hoặc cache. Giữ ZIP gốc nếu cần lịch sử Git và các binary gốc. Không tự chép thư mục archive vào project sạch. Không merge/push/xóa nhánh trên GitHub trong thao tác này. Nếu muốn đưa bản sạch vào Git, hãy dùng nhánh mới sau khi build và kiểm tra các thay đổi, không ghi đè repository hiện tại.

## Định vị bằng VL53 (localize.h)

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `GYRO_SCALE` | 1.0 | Hệ số nhân tốc độ quay gyro. Trang web → Hiệu chỉnh → "Xoay tại chỗ" N vòng → Áp dụng (tự gửi `$SET`). |
| `START_FIX` | 1 | Lúc chờ SW1, trung bình 4 tia rồi khớp với hộp cố định 1–5 để tính lệch đặt xe (±50 mm, ±15°). |
| `RANGE_FIX` | 1 | Lúc chạy, tia trúng mặt hộp cố định sẽ hiệu chỉnh x, y, góc (Kalman vô hướng, tối đa 4 mm và 0.5° mỗi mẫu). |

Log UART:
- `#PLACE,OK|FAR|NO_DATA,dx,dy,dgóc,số_tia,rms`: in mỗi 1 s khi chờ, xem xe đặt lệch bao nhiêu.
- `#START_POSE,...`: giá trị dùng khi START. Nếu `FAR` thì xe giữ vị trí danh định.
- `#POSE_FIX,n,dx,dy`: tổng hiệu chỉnh trong 1 s.

Kết quả mô phỏng:
- Đặt lệch 20 mm, 15 mm, 4°: sai số ở GOAL 4.8 mm (`place`).
- Bánh xe và gyro cùng sai 2%: sai số ở GOAL 31 mm khi bật sửa, 55 mm khi tắt (`drift` / `drift-nofix`). Đoạn cuối không thấy hộp cố định nào, nên vẫn cần `$CAL` và `GYRO_SCALE`.

Giới hạn: sai số offset của VL53 (khoảng ±10 mm) vào thẳng kết quả `START_FIX`. Nếu `#PLACE` báo lệch đều khi xe đã đặt chuẩn, tắt bằng `$SET,START_FIX,0`.

## Đồng bộ 2 bánh (SYNC_GAIN)
- `SYNC_GAIN` mặc định 3, đặt 0 để tắt. Mỗi chu kỳ so số xung "đáng lẽ có" với số xung thật của từng bánh. Bánh nào tụt lại thì được bù tốc độ, mức bù tối đa 30% tốc độ của bánh chậm hơn.
- Log: `#SYNC,<mm>` mỗi 1 s, `#MAX_SYNC_MM` ở báo cáo cuối. Mô phỏng motor phải yếu hơn 15%: lệch 1.3 mm khi bật, 8.5 mm khi tắt.
- Nâng bánh khỏi mặt đất thì firmware báo `GYRO_ENCODER_DISAGREE`. Đây là chủ ý: phải chạy thử trên sàn.
