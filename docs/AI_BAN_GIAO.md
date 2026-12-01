# Bàn giao cho AI: đã làm được gì, đang ở đâu, làm tiếp thế nào

Dành cho AI (Claude, Codex, ...) mở dự án lần đầu hoặc tiếp tục phiên làm việc. Đọc file này, rồi `CLAUDE.md` (quy tắc bắt buộc), rồi [CODE_NE_VAT_CAN.md](CODE_NE_VAT_CAN.md) (bản đồ code né vật cản). Cập nhật cuối: **2/12/2026**, nhánh `ne-vat-can-v2` trên GitHub (`origin`), không có bản nào được nạp từ phiên này.

## 1. Mục tiêu và người dùng
- Xe 2 bánh STM32F103C8T6 (Blue Pill) dự thi: chạy từ START (300, −65) hướng 90° tới vạch đích y = 0 (x 1200–1800) trên sa bàn có 13 hộp cố định (T1–T13), 4 hộp ở vị trí ngẫu nhiên (T14–T17, `include/map_config.h`), vùng cấm (x 600–1200, y 0–600) và **một vật lạ** gần cuối (người dùng có thể đặt vật của họ ngay sau vạch). Xe chỉ đi tiến; mũi xe phải qua vạch; không chạm hộp / vùng cấm; **không dừng giữa chừng** (trừ khi tới đích hoặc xe lỗi).
- Người dùng nói tiếng Việt, Windows viết + nạp (ST-Link), web đọc qua BLE / UART. Họ sẽ chạy **map thật** ở ngày thi / ngày thử; sân nhà chỉ tương đương.

## 2. Quy tắc người dùng đã đặt (đừng vi phạm)
1. **Không nạp xe** trừ khi người dùng gõ "NẠP" (nói rõ env). Không tự `git push` (lần push 2/12 là do người dùng yêu cầu rõ). Không dùng `--force`.
2. **Đóng băng bản đã chạy được**: V3, V4, V4 né không sửa logic; phát triển tiếp ở V5. Chỉ chú thích / dữ liệu sân được đổi (kiểm `firmware.bin` không đổi).
3. **Dữ liệu sân thật áp cho MỌI bản V1–V5, nhưng chỉ khi người dùng nói "đây là map mới"**; map cũ luôn được lưu dự phòng (`docs/map_*`). Xem mục 6.
4. **Xe chỉ dừng khi tới đích hoặc xe lỗi** (mất encoder / cảm biến, bánh kẹt), KHÔNG dừng vì vật cản (`NO_STOP` của V5). Đừng thêm hành vi giữ / dừng mới vì vật cản.
5. Tune để **sai số bám tuyến thấp**, chịu được encoder không chính xác (2 bánh thỉnh thoảng nhích ra), thêm bộ lọc khi có lợi.
6. Mỗi bản mới / đóng băng một bản: cập nhật mô tả ở `README.md` gốc, `docs/CODE_NE_VAT_CAN.md` mục 2.1 và README thư mục bản đó.
7. Thông tin cá nhân của người dùng (tên, email) là riêng tư: không đưa vào dịch vụ ngoài.

## 3. Đã làm được gì (theo thứ tự)
| Bản | Nội dung | Kết quả trên xe thật |
|---|---|---|
| V1 `ne_vat_can` | Bám lộ trình đẩy tay 73 điểm, né mọi vật trước mũi, vật thứ 2 rẽ phải luôn | chạy tốt (30/11) |
| V2 `ne_vat_can_v2` | Biết map, phân biệt hộp đã biết / vật lạ, đánh giá 2 cung né, chế độ đẩy tay PUSH | giữ nguyên |
| V3 `ne_vat_can_v3` | Không dừng hẳn (giữ xe, tự chạy lại), vùng cảnh giác x ≥ 900, đổi tuyến R1–R4, LOC tùy chọn | khá tốt, ít va chạm (30/11); đóng băng |
| V4 `ne_vat_can_v4` | Lộ trình mới (1/12), vật sau vạch, LOC + đặt 0 cảm biến lúc chờ, `ESC_TURN`, log chẩn đoán | `_loc` đã nạp 1–2/12; bản lưu |
| V4 né `ne_vat_can_v4_tich_hop_ne` | `SIDE_PREF` (phía né theo hộp), `HOLD_MAX` 0,45 | chạy khá (2/12); đóng băng, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02` |
| **V5 `ne_vat_can_v5`** | Bộ lái bù hệ số bánh (`DIFF_COMP`, `ADAPT_COMP`, `YAW_LEAD`), **`NO_STOP`**, né nhẹ 4 tia (`NUDGE`), vùng T1–T13 chỉ né nhẹ (`ZONE_A_REACTIVE`), đổi tuyến T14–T17, `tools/route_tool.py` | **chưa nạp xe**, mới mô phỏng |
| **V5_SPEED `ne_vat_can_v5_speed`** | Bản sao V5, chỉ đổi `v5_config.h`: `TARGET_L` 2000 CPS (V5 1500; trưa 1/12 nâng từ 1700 theo yêu cầu), `TARGET_R` 1827, `WHEEL_CAP_CPS` 2350, hệ số né / về / cảnh giác nhân 1500/2000; góc J9 / J10 ±10° (số đo người dùng) | **chưa nạp xe**; 2000 CPS chưa kiểm thử mô phỏng (người dùng không cần); ở 1700 + góc 0° PASS hết |
| **V6 `ne_vat_can_v6`** | Bản sao V5_SPEED + `V6_REPLAY 1`: chạy lại lộ trình đẩy tay, KHÔNG đưa số đo VL53 vào brain (chỉ #RC), LOC tắt, không vùng cảnh giác / đổi tuyến. `V6_ROUTES[]` (v6_route.h) tới 5 lộ trình, hiện có lộ trình TH24 (hộp ô 2 + 4, vẽ trên map), các cặp khác chờ ảnh / log. Chọn: `$ROUTE,<i>` hoặc giữ SW1 ≥ 3 s (LED nhay i+1 lần), event `ROUTE_SEL`. Map sân thật 1/12 `v6_map_san.h` (chỉ V6). Flash 63428 B | **chưa nạp xe**; test `ne_vat_can_v5_nostop` biên dịch được nhưng 2 FAIL (kịch bản vật lạ, V6 không né) |

Vì sao có V5 (đo từ log thật 2/12): xe thật chỉ tạo ~55 % chênh tốc độ 2 bánh, trễ ~0,22 s → cắt cua rồi văng; xe đứng ở T5 / chờ ở T11 khi START lệch (hộp trong map bị coi là vật lạ); người dùng không muốn xe dừng vì vật cản.

Công cụ đã làm: `tools/route_tool.py` (log đẩy tay `#MAPPT` → lộ trình cho V1–V5; `--all`, `--archive`, `--restore`, `--list`, tự lưu map cũ), `docs/map_nha_2026-12-01/` (map sân nhà đã lưu), `docs/ban_*/` (bản đóng băng + ghi chú; `firmware.bin` của V4 né trong `docs/ban_v4_tich_hop_ne_chay_kha_2026-12-02/` có SHA-256 `f32d166c…9e4a`, build lại từ nguồn ra đúng chuỗi này), test mô phỏng `test/ne_vat_can_v5_{host,detour,nostop}.cpp`.

## 4. Trạng thái hiện tại
- Git: nhánh làm việc `wip-v5-local` (local) = `origin/ne-vat-can-v2`. Tag trên GitHub: `ne-vat-can-v3-chay-tot-2026-11-30`, `ne-vat-can-v4-2026-12-01`, `ne-vat-can-v4-ne-chay-kha-2026-12-02`, `ne-vat-can-v4-tich-hop-ne-2026-12-01`.
- Build: mọi env `ne_vat_can*` build được. Flash (giới hạn 65536 B): V4 61352 B, V4 né 61992 B, **V5 chính 64844 B (chỉ còn 692 B trống: thêm tính năng phải cắt chỗ khác)**, V5_SPEED 64872 B (99,0 %; lệnh nạp `pio run -e ne_vat_can_v5_speed -t upload`; không có test giữ xe, dùng `ne_vat_can_v5_giu` nếu cần).
- Test: `python tools/run_host_tests.py --no-web` → mọi test V5 PASS (3 mô hình bánh: lý tưởng, xe thật 0,22 s / 0,55, pin đầy 0,22 s / 0,85); chỉ còn **16 lỗi `static_route` có từ trước** (400 / 700 CPS), không liên quan.
- Số liệu mô phỏng V5 (thân xe bi quan 70/50/55/55, mô hình xe thật): đặt lệch START ±30 mm ±3°: 27 / 27 về đích (giữ xe cũ: 10 / 27), nhưng 20–23 lượt quệt hộp; vật lạ ở T14–T17: 4 / 4 ca và lưới 56 ô cuối sân về đích, 0 chạm; 138 vị trí vật đặt thẳng trên tuyến: 138 / 138 về đích, **chạm 102** (đoạn x < 900: 84 / 84 chạm vì khe giữa hộp hẹp; đoạn cuối 18 / 54).

## 5. Chưa kiểm / giới hạn đã biết
- **Toàn bộ V5 chưa chạy trên xe.** Bộ tự thích nghi dựa trên log 2/12 (1 bộ pin, 1 sân).
- Kích thước xe và vị trí 4 mắt VL53 chưa đo (`CAR_*`, `TRACK_MM`, `TOF_MOUNT_*` là giả định, `GEOM_MEASURED 0`).
- `NO_STOP` có thể quệt vật khi hết chỗ né; nếu thi thấy quệt tệ hơn đứng thì nạp `ne_vat_can_v5_giu`.
- Vật lạ ở cửa hành lang cuối (x 1250–1350, y ≈ 550) không có chỗ né.
- Pin yếu (< ~6 V) làm xe reset / mất BLE / thiếu PWM: kiểm tra pin trước khi nghi code.
- Phép đếm chạm trong mô phỏng dùng khe ≤ 0,01 mm (chặt hơn phép `< 0` cũ).

## 6. Việc kế tiếp (chờ người dùng)
1. Người dùng nạp thử: nói "NẠP" + env. Đề xuất `ne_vat_can_v5`; dự phòng `ne_vat_can_v5_cd`, `ne_vat_can_v5_speed` (nhanh hơn, kiểm pin trước; PWM_MAX 130 có thể chạm trần khi pin yếu), `_cu`, `_giu`, `ne_vat_can_v4_ne`. Lệnh: `pio run -e <env> -t upload` (PlatformIO ở `~/.platformio/penv/Scripts/pio.exe`).
2. **Khi người dùng báo "đây là map mới" và gửi log đẩy tay (`#MAPPT`)**: chạy `python tools/route_tool.py <log> --gap 28 --write --all` (tự lưu map cũ vào `docs/map_cu_<ngày_giờ>/`); rồi build mọi env của từng bản, `python tools/run_host_tests.py --no-web`, kiểm lại `*_detour.h` và `include/map_config.h`; báo từng bản đã cập nhật chưa. Khôi phục: `python tools/route_tool.py --restore docs/<thư mục>`.
3. Sau khi có log chạy thật V5: đối chiếu `#RC` / `#EVT` (`ESC`, `FORCED`, `NUDGE`, `REROUTE`, `TOO_CLOSE`, `NOPATH`), chỉnh `v5_config.h`, nạp từng thay đổi một.
4. Đo kích thước xe + vị trí VL53 rồi điền `v5_config.h`.

## 7. Mẹo môi trường
- Windows + Git Bash: không có `python3` / numpy; dùng `~/.platformio/penv/Scripts/python.exe`. g++ (WinLibs) có sẵn cho test host.
- Test V5 chạy từng chương trình riêng, đặt mô hình bánh bằng biến môi trường `SIM_LAG`, `SIM_DIFF_GAIN` (xem `tools/run_host_tests.py`).
- Dòng `#HELLO` ≤ 120 ký tự (tên env ngắn, vd `ne_vat_can_v4_ne`).
- Cảnh báo clang "Arduino.h not found" trong IDE là nhiễu (thiếu include path), không phải lỗi build.
- Web đọc xe: `tools/web/universal_monitor.html` (mã khóa `2712`); quy tắc firmware để web đọc được ở `CLAUDE.md`.
