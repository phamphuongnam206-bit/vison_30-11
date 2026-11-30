# V4 (`ne_vat_can_v4`) — bản sao V3, sửa theo log thật 1–2/12

**Trạng thái: bản lưu, không sửa logic** — commit `c43d9c0`, tag `ne-vat-can-v4-2026-12-01`, ghi chú `docs/ban_v4_tich_hop_ne_2026-12-01/`. `ne_vat_can_v4_loc` đã nạp và chạy thật. Bản kế tiếp: V4 né (`src/ne_vat_can_v4_tich_hop_ne/`), rồi V5. Bản đồ mọi phiên bản: [docs/CODE_NE_VAT_CAN.md](../../docs/CODE_NE_VAT_CAN.md). `#HELLO` = `NE_VAT_CAN_V4`.

## Là code về cái gì
Bắt đầu là bản sao y hệt V3 (V3 đóng băng), rồi:
1. **Lộ trình mới** (đẩy tay 1/12, 117 điểm, đã tối ưu khe với hộp ≥ 28 mm).
2. **Vật nằm sau vạch** không còn bị coi là vật chắn: xe chạy thêm `GOAL_EXTRA_MM` 70 và dừng khi mũi đã qua vạch.
3. **LOC + đặt 0 cảm biến lúc đứng chờ ở START** (`START_CAL`): VL53 đo dài hơn map ~25 mm lúc đứng ở START, không đặt 0 thì LOC kéo xe vào hộp. LOC tắt mặc định, env `_loc` bật.
4. `ESC_TURN`: hộp đã biết ở góc trước mũi mà tuyến rẽ ra xa → bò chậm + rẽ gắt thay vì đứng.
5. Log chẩn đoán: `LOC dx,dy`, `CAL`, `NOPATH`, `TOO_CLOSE d v K=ab`.
6. `sin` / `cos` / `atan2` gọn (`Ne::fsin`, `fcos`, `fatan2`): bớt ~4 KB flash, kết quả mô phỏng như V3.

## Env
| Env | Nội dung | Flash |
|---|---|---|
| `ne_vat_can_v4` | LOC tắt | 61352 B (93,6 %) |
| `ne_vat_can_v4_loc` | LOC + đặt 0 cảm biến: **bản đã nạp thật** | — |
| `ne_vat_can_v4_loc_cua` | Thử `FF_STRAIGHT` 0,35 (giảm cắt cua), chưa nạp xe | — |
| `ne_vat_can_v4_thang` | Không map, đi thẳng 100 cm rồi né | — |

## File
`ne_vat_can_v4.cpp` · `v4_core.h` · `v4_config.h` · `v4_map.h` · `v4_route.h` · `v4_detour.h`.

Test: `test/ne_vat_can_v4_{host,detour,map,nudge}.cpp` + `ne_vat_can_v4_sim.h`. Dữ liệu sân (`v4_route.h`) chỉ đổi khi có map mới (`tools/route_tool.py --all`).
