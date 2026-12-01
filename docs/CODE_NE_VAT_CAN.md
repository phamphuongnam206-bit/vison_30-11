# Bản đồ code "né vật cản" (ne_vat_can) — đọc file này trước

Dành cho người mới mở dự án: mỗi phiên bản nằm ở đâu, dùng để làm gì, đang ở trạng thái nào, và nạp / kiểm tra thế nào.

## 1. Bài toán
Xe 2 bánh (STM32F103C8T6 Blue Pill, 4 cảm biến khoảng cách VL53, encoder, gyro) chạy từ START tới vạch đích trên sa bàn có 13 hộp cố định (T1–T13), 4 hộp ở vị trí ngẫu nhiên (T14–T17, `include/map_config.h`), vùng cấm (x 600–1200, y 0–600) và **một vật lạ** chưa biết gần cuối. Mũi xe phải qua vạch y = 0 (x 1200–1800). Xe chỉ đi tiến (không lùi, không xoay tại chỗ), không được dừng giữa chừng và không được chạm hộp / vạch cấm. Tọa độ sa bàn (mm): START (300, −65), hướng 90° = đi lên (+y).

## 2. Các phiên bản (từ cũ đến mới)

### 2.1 Mỗi bản là code về cái gì (đọc nhanh)
Bản nào cũng làm một việc: đưa xe từ START tới vạch đích và né vật. Khác nhau ở **biết bao nhiêu về sân** và **làm gì khi hết chỗ né**. Đường tiến hóa: V1 (không biết sân) → V2 (biết map, đánh giá 2 cung) → V3 (không dừng hẳn, đổi tuyến) → V4 (lộ trình mới, định vị nhẹ) → V4 né (phía né ưu tiên) → V5 (bộ lái đúng với xe thật, không dừng vì vật cản).

- **V1 `ne_vat_can` — bản đầu.** Bám lộ trình đẩy tay 73 điểm (`ROUTE_ENABLE 1`) hoặc đi thẳng. Máy trạng thái `STRAIGHT → OUT` (ôm cua sang làn né) `→ BACK` (về đường cũ) `→ TURN → FINAL`. Thấy vật thẳng trước mũi 15–18 cm thì né sang phía thoáng hơn; vật thứ 2 thì không né nữa mà rẽ phải luôn. **Không biết bản đồ**: hộp cố định cũng bị coi là vật cản (mô phỏng: né nhầm hộp 3 rồi dừng). Vật quá gần, né quá lâu, kẹt bánh, mất ToF → dừng hẳn.
- **V2 `ne_vat_can_v2` — biết bản đồ.** So 4 tia VL53 với map (13 hộp cố định + 4 vị trí ngẫu nhiên + vùng cấm): số đo khớp map = hộp đã biết, không né; ngắn hơn map dự kiến = **vật lạ**, mới né. Trước khi đánh lái tính **2 cung né (trái / phải)** bằng hình học thân xe rồi chọn cung còn chỗ; hết chỗ → dừng `NO_ROOM`. Vì kích thước xe chưa đo nên mặc định `LOG_ONLY` (phanh, dừng trước vật, chỉ ghi phía sẽ né); chỉ khi `GEOM_MEASURED 1` mới tự lái. Có chế độ **đẩy tay (PUSH)**: motor tắt, người đẩy xe dọc lộ trình, bộ não chỉ đánh giá và ghi log.
- **V3 `ne_vat_can_v3` — không dừng hẳn + chiến thuật cuối sân.** (1) Hết chỗ / vật quá gần chỉ **giữ xe** (`STOP_BEFORE`), sau 1,5 s thử khe nhỏ hơn (`RELAX`), tự chạy lại khi vật biến mất; (2) tự lái bật; (3) **vùng cảnh giác** từ x ≥ 900 (gần T12 / T14): chạy chậm hơn, nhìn xa hơn, ôm cua sớm; (4) **đổi tuyến** R1–R4: vật lạ chắn tuyến chính ở cuối sân thì sang hành lang phải (x ≈ 1600) rồi qua vạch; (5) định vị nhẹ theo map (LOC) có sẵn nhưng tắt (env `_loc` bật); (6) tốc độ 1500 CPS, hạ cả 2 bánh khi một bánh chạm trần PWM. Chạy khá tốt trên xe 30/11 → **đóng băng**.
- **V4 `ne_vat_can_v4` — bản sao V3, sửa theo log thật 1–2/12.** Lộ trình mới (đẩy tay 1/12, 117 điểm, tối ưu khe với hộp); vật nằm **sau vạch** không còn bị coi là vật chắn (xe dừng khi mũi qua vạch, `GOAL_EXTRA_MM`); LOC kèm **đặt 0 cảm biến lúc đứng chờ ở START** (VL53 đo dài hơn map ~25 mm; env `_loc`); `ESC_TURN` (hộp đã biết ở góc trước mũi → bò + rẽ gắt thay vì đứng); log chẩn đoán (`LOC`, `CAL`, `NOPATH`, `TOO_CLOSE`); `sin` / `cos` / `atan2` gọn (bớt ~4 KB flash). `ne_vat_can_v4_loc` đã nạp và chạy thật → **bản lưu**.
- **V4 tích hợp né `ne_vat_can_v4_tich_hop_ne` ("V4 né vật cản") — V4 + chỉnh né rút ra từ log và đẩy tay.** Mỗi hộp T có **phía né ưu tiên** (`SIDE_PREF`: phía xa hộp đó, để còn quay về tuyến); `HOLD_MAX` 0,45 để cua gắt trước T11 bám kịp; kiểu né học từ người đẩy tay (thử nghiệm, tắt). Chạy khá trên xe 2/12 → **đóng băng**; là bản dự phòng khi V5 chưa kiểm xe.
- **V5 `ne_vat_can_v5` — đang phát triển, chưa nạp xe.** Bản sao V4 né, sửa 3 vấn đề đo được từ log 2/12: (1) xe **cắt cua** rồi văng (xe thật chỉ tạo ~55 % chênh tốc độ 2 bánh, trễ 0,22 s) → bộ lái bù hệ số + dự báo hướng + tự thích nghi; (2) **đứng lại ở T5 / chờ ở T11** khi đặt START lệch → hộp trong map ở vùng T1–T13 có dung sai, chỉ né nhẹ; (3) yêu cầu **không dừng vì vật cản** (`NO_STOP`: chỉ dừng khi tới đích hoặc xe lỗi; hết chỗ né thì bò + rẽ gắt, có thể quệt vật; env `_giu` giữ xe như cũ). Thêm đổi tuyến cho vật lạ ở T14–T17 (4 ca + lưới 56 ô cuối sân trong mô phỏng) và lộ trình tạo từ log bằng `tools/route_tool.py`.
- **V5_SPEED `ne_vat_can_v5_speed` — bản sao V5 chạy nhanh hơn, chưa nạp xe.** Chỉ khác `v5_config.h`: `TARGET_L` 1500 → 2000 CPS (+33 %, trưa 1/12; trước 1700), `TARGET_R` 1370 → 1827, `WHEEL_CAP_CPS` 1850 → 2350; các hệ số `AVOID_SPEED_RATIO` 0,3375, `BACK_SPEED_RATIO` / `KNOWN_SLOW` 0,4125, `VIG_SPEED` 0,45 (nhân 1500/2000); góc J9 / J10 ±10° (V5: 0°) để né / quay về / gần hộp / vùng cảnh giác vẫn cùng tốc độ tuyệt đối như V5. Flash 64872 B (99,0 %). Xem `src/ne_vat_can_v5_speed/README.md`.
- **`do_map` — công cụ, không phải bản né.** Đẩy xe bằng tay, in lộ trình `#MAPPT` để làm file `*_route.h`.

Mỗi thư mục bản có `README.md` riêng; mô tả ngắn cũng nằm ở `README.md` gốc (mục "Code né vật cản"). Khi tạo bản mới hoặc đóng băng một bản, sửa trạng thái ở cả ba nơi.

### 2.2 Mã nguồn, env, trạng thái
| Phiên bản | Mã nguồn | Env (`pio run -e <env> -t upload`) | Trạng thái |
|---|---|---|---|
| `ne_vat_can` (bản đầu) | `src/ne_vat_can.cpp`, `ne_vat_can_core.h`, `ne_vat_can_config.h`, `ne_vat_can_route.h` | `ne_vat_can` | **Giữ nguyên**, chạy tốt trên xe (commit `d42ea39`, lộ trình đẩy tay 73 điểm) |
| V2 | `src/ne_vat_can_v2/` | `ne_vat_can_v2`, `ne_vat_can_v2_thang` | Giữ nguyên. Đánh giá 2 cung, chế độ LOG_ONLY, đẩy tay (PUSH), đi thẳng 100 cm |
| V3 | `src/ne_vat_can_v3/` | `ne_vat_can_v3`, `ne_vat_can_v3_loc`, `ne_vat_can_v3_thang` | **ĐÓNG BĂNG, đã nạp, chạy khá tốt** (commit `a6ba9f5`, tag `ne-vat-can-v3-chay-tot-2026-11-30`, ghi chú `docs/ban_v3_chay_tot_2026-11-30/`). Không sửa nữa |
| V4 | `src/ne_vat_can_v4/` | `ne_vat_can_v4`, `ne_vat_can_v4_loc`, `ne_vat_can_v4_loc_cua`, `ne_vat_can_v4_thang` | **Bản lưu** (commit `c43d9c0`, tag `ne-vat-can-v4-2026-12-01`, ghi chú `docs/ban_v4_tich_hop_ne_2026-12-01/`). `ne_vat_can_v4_loc` đã nạp và chạy thật. Không sửa nữa |
| V4 tích hợp né | `src/ne_vat_can_v4_tich_hop_ne/` | `ne_vat_can_v4_ne`, `ne_vat_can_v4_ne_thang` | **ĐÓNG BĂNG, đã nạp, chạy khá** (commit `0c22687`, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02`, ghi chú `docs/ban_v4_tich_hop_ne_chay_kha_2026-12-02/`). Bản sao V4 + `HOLD_MAX` 0,45 (cua gắt T11) + phía né ưu tiên theo hộp T (`SIDE_PREF`). Không sửa logic nữa (chỉ cập nhật dữ liệu lộ trình khi có sân thật mới, xem quy tắc dưới) |
| **V5** | `src/ne_vat_can_v5/` (README trong thư mục) | `ne_vat_can_v5`, `_cd`, `_cu`, `_giu`, `_thang` | **Nơi phát triển tiếp (2/12).** Bản sao V4 tích hợp né + bộ lái bù hệ số bánh / dự báo hướng / tự thích nghi (xe thật chỉ tạo ~55 % chênh tốc độ, trễ 0,22 s) + **KHÔNG DỪNG** (`NO_STOP`: chỉ dừng khi tới đích hoặc xe lỗi) + né nhẹ 4 tia + vùng T1–T13 chỉ né nhẹ + đổi tuyến T14–T17 + lộ trình đọc từ log bằng `tools/route_tool.py`. **Chưa nạp xe** |
| **V5_SPEED** | `src/ne_vat_can_v5_speed/` (README trong thư mục) | `ne_vat_can_v5_speed` | Bản sao V5, `TARGET_L` 2000 CPS (V5: 1500), hệ số né / về / vùng cảnh giác nhân 1500/2000. **Chưa nạp xe**, 2000 chưa kiểm thử |
| **V6** | `src/ne_vat_can_v6/` (README trong thư mục) | `ne_vat_can_v6` | Chạy lại lộ trình đẩy tay, bỏ qua VL53, nhiều lộ trình + menu (`$ROUTE`, SW1 ≥ 3 s), map riêng `v6_map_san.h`, file `v6_*.h`. Có lộ trình TH24. **Chưa nạp xe** |
| `do_map` | `src/do_map.cpp` | `do_map` | Công cụ: đẩy xe bằng tay, in lộ trình `#MAPPT` để dán vào `*_route.h` |

Quy tắc làm việc: bản đã chạy tốt trên xe thì **commit + tag rồi đóng băng**; phát triển tiếp ở một bản sao mới (V2 → V3 → V4 → V4 tích hợp né → V5). Không tự nạp xe, không tự push.

**Ngoại lệ do người dùng yêu cầu (2/12): DỮ LIỆU SÂN THẬT áp cho TẤT CẢ phiên bản (V1, V2, V3, V4, V4 tích hợp né, V5), không chỉ bản mới nhất. Chỉ ghi map mới khi người dùng nói rõ "đây là map mới"; map cũ luôn được LƯU DỰ PHÒNG.** Map sân nhà đang dùng đã lưu ở `docs/map_nha_2026-12-01/` (lộ trình, tuyến dự phòng, `map_config.h`; khôi phục: `python tools/route_tool.py --restore docs/map_nha_2026-12-01`). Khi người dùng đẩy tay / chạy lại map thật rồi báo là map mới và gửi log: `python tools/route_tool.py <log> --gap 28 --write --all` TỰ lưu map đang dùng vào `docs/map_cu_<ngày_giờ>/` (hoặc `--name <tên>`), rồi ghi cùng 1 lộ trình (và bảng `SIDE_PREF` cho bản có dùng) vào `ne_vat_can_route.h` (V1), `v2_route.h`, `v3_route.h`, `v4_route.h` (V4), `v4_route.h` (V4 tích hợp né), `v5_route.h`; `--list` xem các map đã lưu; sau đó kiểm lại từng bản (`pio run -e <env>` cho mọi env của bản đó + `python tools/run_host_tests.py --no-web`), cập nhật `include/map_config.h` nếu vị trí hộp đổi và kiểm lại tuyến dự phòng `*_detour.h`. Chỉ đổi file dữ liệu (lộ trình, bảng, vị trí hộp); logic điều khiển của bản đóng băng (bộ lái, ngưỡng, `FF_STRAIGHT` ...) KHÔNG đổi.

Tên file / env của bản "tích hợp né" cố ý ngắn (`ne_vat_can_v4_ne`) vì dòng `#HELLO` / `#ID` tối đa 120 ký tự; thư mục để tên dài cho dễ tìm.

## 3. Trong mỗi phiên bản V2 … V5 có gì (V4 là ví dụ; V1 là các file `src/ne_vat_can*.{cpp,h}`)
| File | Làm gì |
|---|---|
| `ne_vat_can_v4*.cpp` | Phần cứng + máy trạng thái: động cơ, encoder, gyro (MPU), 4 VL53, SW1, LED, đọc lệnh `$GO $PUSH $STOP ...`, vòng điều khiển, gửi `#RC` / `#EVT` (telemetry `src/telemetry/universal_telemetry.h`) |
| `v4_core.h` | **Bộ não** (không phụ thuộc Arduino, chạy được trên máy tính để test): phân loại số đo (hộp đã biết hay vật lạ), đánh giá 2 cung né trái / phải, giữ xe (không dừng hẳn), vùng cảnh giác, đổi tuyến R1–R4, định vị nhẹ theo map (LOC), bộ lái bám tuyến |
| `v4_config.h` | Mọi thông số (tốc độ `TARGET_L/R`, ngưỡng `EVAL_MM`, `BLOCK_MM`, hình học xe `CAR_*`, vị trí VL53 `TOF_MOUNT_*`, `LOC_*`, `ESC_TURN`, `FF_STRAIGHT` ...). Mỗi thông số có chú thích |
| `v4_route.h` | **Lộ trình chính** (điểm x, y trên sa bàn, khoảng 117 điểm) |
| `v4_map.h` | Đổi vị trí hộp trong `include/map_config.h` sang tọa độ odometry lúc bấm SW1 |
| `v4_detour.h` | 4 tuyến dự phòng R1–R4 (sang hành lang phải khi vật lạ chặn hành lang trái) + `armMainRoute()` |

Test (chạy trên máy tính, không cần xe): `test/ne_vat_can_v4_sim.h` (mô phỏng xe + 4 tia + hộp), `ne_vat_can_v4_host.cpp` (né cục bộ, thiếu dữ liệu ToF), `ne_vat_can_v4_detour.cpp` (đổi tuyến, 4 trường hợp + lưới 56 ô cuối sân), `ne_vat_can_v4_map.cpp`, `ne_vat_can_v4_nudge.cpp` (xe trôi / đặt lệch / hộp lệch; `-s` in 1 dòng tóm tắt). Bản tích hợp né dùng lại đúng các test này với `-Isrc/ne_vat_can_v4_tich_hop_ne`. Chạy tất cả: `python tools/run_host_tests.py --no-web` (16 lỗi `static_route` có từ trước, không liên quan).

## 4. Đọc log của xe
`#RC,ms,mode,X,Y,hướng×10,encL,encR,cpsL,cpsR,gz×10,pwmL,pwmR,J8,J9,J10,J11,tgtL,tgtR,nhãn` — X, Y là vị trí trên sa bàn (mm), hướng tính bằng độ ×10 (90° = lên); J8 trái chéo (35,4°), J9 trái thẳng, J10 phải thẳng, J11 phải chéo (đều nhìn về phía trước); −1 = không có số đo. 5 dòng mỗi giây. Mode: `CALIB`, `READY`, `STRAIGHT`, `DECIDE`, `AVOID_OUT`, `AVOID_BACK`, `TURN_RIGHT`, `FINAL`, `DONE`, `STOP`.
Sự kiện `#EVT`: `OBS` (thấy vật lạ), `DECIDE`, `STOP_BEFORE` (giữ xe), `TOO_CLOSE d v K=ab` (K = tia J9 / J10 coi là hộp đã biết), `NOPATH` (không có tuyến dự phòng, chữ cái = lý do), `REROUTE` (đổi tuyến), `RELAX`, `LOC dx,dy` (định vị kéo xe bao nhiêu), `CAL b8,b9,b10,b11` (số đo VL53 dài hơn map bao nhiêu mm lúc đứng ở START), `GOAL` / `DONE`. Ở chế độ đẩy tay các sự kiện có thêm chữ `PUSH`.

## 5. Chạy thử trên xe
- Nạp: `pio run -e <env> -t upload` (ST-Link, Windows). Env đã chạy sân thật nhiều lượt: `ne_vat_can_v4_loc` và **`ne_vat_can_v4_ne`** (đã chạy khá, 2/12). Bản đang phát triển: **`ne_vat_can_v5`** (chưa nạp; dự phòng `ne_vat_can_v5_cd`, `ne_vat_can_v5_cu`; muốn xe GIỮ khi hết chỗ né: `ne_vat_can_v5_giu`).
- Sân thật mới (ngày chạy map thật): đẩy `do_map`, gửi log → `python tools/route_tool.py <log> --gap 28 --write --all` (xem quy tắc ở mục 2) → kiểm lại mọi bản → nạp.
- Chạy: đặt xe ở START (mũi hướng lên), đứng yên ~2 s (`CALIB`), bấm **SW1 ngắn = chạy thật**; **giữ SW1 ≥ 1 s = đẩy tay (PUSH)**, motor tắt, bộ não chỉ đánh giá và ghi log; bấm SW1 = dừng.
- Đẩy lộ trình mới: nạp `do_map`, bấm SW1, đẩy xe, bấm SW1; dán các dòng `#MAPPT` vào `v4_route.h`, rồi tối ưu khe với hộp.
- Thử né 1 vật: `ne_vat_can_v4_ne_thang` (không map, đi thẳng 100 cm rồi né). Ghi vị trí vật bằng thước khi gửi log.
- So sánh A/B ở sân thật: `ne_vat_can_v4_loc` (V4) với `ne_vat_can_v4_ne`.

## 6. Những điều đã biết (đừng làm lại)
- **Xe cắt vào trong khúc cua** 14–28 mm (log thật + mô phỏng): bộ lái P theo hướng + 0,5 × góc rẽ của tuyến. Là nguyên nhân chính của các lần quệt T11 / T12 / vạch cấm sau T12. Xem `FF_STRAIGHT` trong `v4_config.h` (0,5; thử 0,3 trên xe 2/12 không tốt hơn: bánh trong giảm tốc chậm ~0,5 s).
- Số đo VL53 luôn **dài hơn map +15 … +45 mm** lúc đứng ở START → định vị theo map (LOC) phải đặt 0 trước (`START_CAL`); LOC không đặt 0 làm xe bị hút vào hộp.
- Đường đẩy tay cho xe tự chạy phải **rộng hơn** đường người đẩy: xe tự chạy lệch tuyến vài chục mm. Đừng dùng thẳng đường đẩy tay (sát hộp hơn) làm tuyến.
- Học kiểu né từ đẩy tay (9 lượt né T3, 2/12): thông số né của xe nằm trong khoảng của người; khác ở chỗ người lệch vừa đủ và chọn mép gần, xe chỉ có 2 tia thẳng hình nón nên không biết mép nào gần (bằng chứng đối xứng). `LANE_FIT` / `TIE_NEED` thử nhưng không đổi kết quả đo được (tắt).
- Đã thử và bỏ ở V4 / V4 tích hợp né: phình hộp khi phân loại, né nhẹ bằng 4 tia (`NUDGE_*`), `ZONE_A_REACTIVE`, LOC chỉ ở đoạn đầu. **V5 đưa lại** né nhẹ + `ZONE_A_REACTIVE` (đã sửa: vùng T1–T13 chỉ nhận hộp trong map theo dung sai 120 / 140 mm, né nhẹ TẮT trong vùng cảnh giác và trên tuyến dự phòng) và LOC chỉ sau 60 mm đầu; xem `src/ne_vat_can_v5/README.md`.
- Phép đếm chạm trong mô phỏng phải dùng khe ≤ 0 (phép cũ `< 0` bỏ sót ca xe đè lên hộp).
- **Chưa đo**: kích thước xe (mũi / đuôi → trục bánh, mép trái / phải, rộng cơ sở) và vị trí 4 mắt VL53 → `CAR_*`, `TRACK_MM`, `TOF_MOUNT_*`, `TOF_ZERO_MM` vẫn là giả định (`GEOM_MEASURED` 0). Đẩy tay không chạm dù tính ra khe 0 mm: mô hình xe có vẻ rộng hơn xe thật.
- Flash: mọi env V3 / V4 đặt `board_upload.maximum_size = 65536` (dùng cả trang 62–63); V4 61352 B (93,6 %), V4 tích hợp né 61992 B (94,6 %), V5 chính 64844 B (98,9 %).
