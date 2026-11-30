# V3 (`ne_vat_can_v3`) — không dừng hẳn, vùng cảnh giác, đổi tuyến

**Trạng thái: ĐÓNG BĂNG, đã nạp, chạy khá tốt trên xe (30/11)** — commit `a6ba9f5`, tag `ne-vat-can-v3-chay-tot-2026-11-30`, ghi chú `docs/ban_v3_chay_tot_2026-11-30/`. Không sửa logic. Bản đồ mọi phiên bản: [docs/CODE_NE_VAT_CAN.md](../../docs/CODE_NE_VAT_CAN.md). `#HELLO` = `NE_VAT_CAN_V3`.

## Là code về cái gì
V2 + các thay đổi sau (V2 vẫn nguyên):
1. **Không dừng hẳn**: `TOO_CLOSE` / `NO_ROOM` / `NO_SIDE_DATA` / `AVOID_TIMEOUT` chỉ **giữ xe** (`STOP_BEFORE`), sau 1,5 s thử khe nhỏ hơn (`RELAX`), tự chạy lại khi vật biến mất. Mất ToF thẳng > 300 ms thì chạy chậm, > 1,5 s mới dừng.
2. **Tự lái bật** mặc định (`V3_AUTO_STEER 1`; hình học xe vẫn là số giả định, có cộng `GEOM_MARGIN_MM`).
3. **Vùng cảnh giác** từ x ≥ 900 (gần T12 / T14): tốc độ ×0,6, nhìn xa hơn, ôm cua sớm.
4. **Đổi tuyến** (`v3_detour.h`, R1–R4): vật lạ chắn tuyến chính trong vùng cảnh giác → sang hành lang phải (x ≈ 1600) rồi qua vạch.
5. **Định vị nhẹ theo map (LOC)**: có sẵn nhưng TẮT (env `_loc` bật).
6. Sau lần chạy thật 30/11: tốc độ 2000 → 1500 CPS, giới hạn hệ số lái theo tốc độ, bánh ngoài chạm trần PWM thì hạ cả 2 bánh, tự thoát sang tuyến dự phòng khi bị giữ lâu.

## Env
| Env | Nội dung |
|---|---|
| `ne_vat_can_v3` | Chính (LOC tắt), ~99 % của 64 KB (dùng cả trang flash 62–63, không lưu map) |
| `ne_vat_can_v3_loc` | Bật LOC để so sánh |
| `ne_vat_can_v3_thang` | Không map, đi thẳng 100 cm rồi né |

## File
`ne_vat_can_v3.cpp` · `v3_core.h` · `v3_config.h` · `v3_map.h` · `v3_route.h` · `v3_detour.h` (4 tuyến dự phòng R1–R4).

## Kết quả
- Xe thật 30/11 (tốc độ 1500): "khá tốt, ít va chạm"; còn vài ca xe đứng lại không tìm được đường (chưa có log).
- Mô phỏng: 4 ca vật lạ T14–T17 về đích; lưới 56 ô cuối sân 55 về đích; đặt lệch START ±30 mm / ±3° chỉ 7 / 27 về đích (LOC tắt).

Nạp lại bản tốt: `pio run -e ne_vat_can_v3 -t upload`. Test: `test/ne_vat_can_v3_{host,detour,nudge}.cpp`. Dữ liệu sân (`v3_route.h`) chỉ đổi khi có map mới (`tools/route_tool.py --all`).
