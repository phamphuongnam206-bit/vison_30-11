# Bản đồ code "né vật cản" (ne_vat_can) — đọc file này trước

Dành cho người mới mở dự án: mỗi phiên bản nằm ở đâu, dùng để làm gì, đang ở trạng thái nào, và nạp / kiểm tra thế nào.

## 1. Bài toán
Xe 2 bánh (STM32F103C8T6 Blue Pill, 4 cảm biến khoảng cách VL53, encoder, gyro) chạy từ START tới vạch đích trên sa bàn có 13 hộp cố định (T1–T13), 4 hộp ở vị trí ngẫu nhiên (T14–T17, `include/map_config.h`), vùng cấm (x 600–1200, y 0–600) và **một vật lạ** chưa biết gần cuối. Mũi xe phải qua vạch y = 0 (x 1200–1800). Xe chỉ đi tiến (không lùi, không xoay tại chỗ), không được dừng giữa chừng và không được chạm hộp / vạch cấm. Tọa độ sa bàn (mm): START (300, −65), hướng 90° = đi lên (+y).

## 2. Các phiên bản (từ cũ đến mới)
| Phiên bản | Mã nguồn | Env (`pio run -e <env> -t upload`) | Trạng thái |
|---|---|---|---|
| `ne_vat_can` (bản đầu) | `src/ne_vat_can.cpp`, `ne_vat_can_core.h`, `ne_vat_can_config.h`, `ne_vat_can_route.h` | `ne_vat_can` | **Giữ nguyên**, chạy tốt trên xe (commit `d42ea39`, lộ trình đẩy tay 73 điểm) |
| V2 | `src/ne_vat_can_v2/` | `ne_vat_can_v2`, `ne_vat_can_v2_thang` | Giữ nguyên. Đánh giá 2 cung, chế độ LOG_ONLY, đẩy tay (PUSH), đi thẳng 100 cm |
| V3 | `src/ne_vat_can_v3/` | `ne_vat_can_v3`, `ne_vat_can_v3_loc`, `ne_vat_can_v3_thang` | **ĐÓNG BĂNG, đã nạp, chạy khá tốt** (commit `a6ba9f5`, tag `ne-vat-can-v3-chay-tot-2026-11-30`, ghi chú `docs/ban_v3_chay_tot_2026-11-30/`). Không sửa nữa |
| V4 | `src/ne_vat_can_v4/` | `ne_vat_can_v4`, `ne_vat_can_v4_loc`, `ne_vat_can_v4_loc_cua`, `ne_vat_can_v4_thang` | **Bản lưu** (commit `c43d9c0`, tag `ne-vat-can-v4-2026-12-01`, ghi chú `docs/ban_v4_tich_hop_ne_2026-12-01/`). `ne_vat_can_v4_loc` đã nạp và chạy thật. Không sửa nữa |
| V4 tích hợp né | `src/ne_vat_can_v4_tich_hop_ne/` | `ne_vat_can_v4_ne`, `ne_vat_can_v4_ne_thang` | **ĐÓNG BĂNG, đã nạp, chạy khá** (commit `0c22687`, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02`, ghi chú `docs/ban_v4_tich_hop_ne_chay_kha_2026-12-02/`). Bản sao V4 + `HOLD_MAX` 0,45 (cua gắt T11) + phía né ưu tiên theo hộp T (`SIDE_PREF`). Không sửa logic nữa (chỉ cập nhật dữ liệu lộ trình khi có sân thật mới, xem quy tắc dưới) |
| **V5** | `src/ne_vat_can_v5/` (README trong thư mục) | `ne_vat_can_v5`, `_cd`, `_cu`, `_giu`, `_thang` | **Nơi phát triển tiếp (2/12).** Bản sao V4 tích hợp né + bộ lái bù hệ số bánh / dự báo hướng / tự thích nghi (xe thật chỉ tạo ~55 % chênh tốc độ, trễ 0,22 s) + **KHÔNG DỪNG** (`NO_STOP`: chỉ dừng khi tới đích hoặc xe lỗi) + né nhẹ 4 tia + vùng T1–T13 chỉ né nhẹ + đổi tuyến T14–T17 + lộ trình đọc từ log bằng `tools/route_tool.py`. **Chưa nạp xe** |
| `do_map` | `src/do_map.cpp` | `do_map` | Công cụ: đẩy xe bằng tay, in lộ trình `#MAPPT` để dán vào `*_route.h` |

Quy tắc làm việc: bản đã chạy tốt trên xe thì **commit + tag rồi đóng băng**; phát triển tiếp ở một bản sao mới (V2 → V3 → V4 → V4 tích hợp né → V5). Không tự nạp xe, không tự push.

**Ngoại lệ do người dùng yêu cầu (2/12): DỮ LIỆU SÂN THẬT áp cho TẤT CẢ phiên bản (V1, V2, V3, V4, V4 tích hợp né, V5), không chỉ bản mới nhất. Chỉ ghi map mới khi người dùng nói rõ "đây là map mới"; map cũ luôn được LƯU DỰ PHÒNG.** Map sân nhà đang dùng đã lưu ở `docs/map_nha_2026-12-01/` (lộ trình, tuyến dự phòng, `map_config.h`; khôi phục: `python tools/route_tool.py --restore docs/map_nha_2026-12-01`). Khi người dùng đẩy tay / chạy lại map thật rồi báo là map mới và gửi log: `python tools/route_tool.py <log> --gap 28 --write --all` TỰ lưu map đang dùng vào `docs/map_cu_<ngày_giờ>/` (hoặc `--name <tên>`), rồi ghi cùng 1 lộ trình (và bảng `SIDE_PREF` cho bản có dùng) vào `ne_vat_can_route.h` (V1), `v2_route.h`, `v3_route.h`, `v4_route.h` (V4), `v4_route.h` (V4 tích hợp né), `v5_route.h`; `--list` xem các map đã lưu; sau đó kiểm lại từng bản (`pio run -e <env>` cho mọi env của bản đó + `python tools/run_host_tests.py --no-web`), cập nhật `include/map_config.h` nếu vị trí hộp đổi và kiểm lại tuyến dự phòng `*_detour.h`. Chỉ đổi file dữ liệu (lộ trình, bảng, vị trí hộp); logic điều khiển của bản đóng băng (bộ lái, ngưỡng, `FF_STRAIGHT` ...) KHÔNG đổi.

Tên file / env của bản "tích hợp né" cố ý ngắn (`ne_vat_can_v4_ne`) vì dòng `#HELLO` / `#ID` tối đa 120 ký tự; thư mục để tên dài cho dễ tìm.

## 3. Trong mỗi phiên bản V2 / V3 / V4 có gì (V4 là ví dụ)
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
- Flash: mọi env V3 / V4 đặt `board_upload.maximum_size = 65536` (dùng cả trang 62–63); V4 tích hợp né 61776 B (94,3 %).
