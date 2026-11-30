# V2 (`ne_vat_can_v2`) — biết bản đồ, né vật lạ bằng 2 cung

**Trạng thái: giữ nguyên, không sửa** (bản chạy ổn, dùng để so sánh). Bản đồ mọi phiên bản: [docs/CODE_NE_VAT_CAN.md](../../docs/CODE_NE_VAT_CAN.md). `#HELLO` = `NE_VAT_CAN_V2`.

## Là code về cái gì
V1 (`src/ne_vat_can.cpp`) coi mọi vật trước mũi là vật cản, kể cả hộp có sẵn trong map. **V2 biết sa bàn**:
- Bám lộ trình đẩy tay 73 điểm (`v2_route.h`).
- So 4 tia VL53 với map (13 hộp cố định + 4 vị trí ngẫu nhiên + vùng cấm): khớp map = hộp đã biết, không né; ngắn hơn map dự kiến = **vật lạ**, mới né.
- Trước khi đánh lái tính **2 cung né (trái / phải)** bằng hình học thân xe, chọn cung còn chỗ. Hết chỗ → dừng `NO_ROOM`.
- `GEOM_MEASURED 0` (kích thước xe chưa đo) = `LOG_ONLY`: xe phanh, dừng trước vật, chỉ ghi phía sẽ né. `GEOM_MEASURED 1` mới tự lái.
- Chế độ **đẩy tay (PUSH)**: giữ SW1 ≥ 1 s rồi thả (hoặc `$PUSH`), motor tắt, người đẩy xe dọc lộ trình, bộ não chỉ đánh giá và ghi log.

## Env
| Env | Nội dung |
|---|---|
| `ne_vat_can_v2` | Chính: bám lộ trình, né vật lạ (flash ~95,8 %) |
| `ne_vat_can_v2_thang` | `-DROUTE_ENABLE=0`: không map, đi thẳng 100 cm rồi né → về đường → rẽ phải → `FINAL_MM` → dừng (vùng thử trống `TEST_FIELD_*` là giả định) |

## File
`ne_vat_can_v2.cpp` (phần cứng, máy trạng thái, PUSH, telemetry) · `v2_core.h` (bộ não) · `v2_config.h` (thông số có chú thích) · `v2_map.h` (hộp trong `include/map_config.h` → tọa độ odometry) · `v2_route.h` (lộ trình).

## Giới hạn (mô phỏng) → V3 sửa
Lộ trình đi sát hộp 3 / 14 (khe ~13 mm); hành lang không đủ chỗ vòng qua hộp lạ thì dừng `NO_ROOM`; đặt lệch START ±30 mm / ±3° (27 kiểu) chỉ 4 / 27 về đích. V3 thêm giữ xe + tự chạy lại + đổi tuyến.

Test: `test/ne_vat_can_v2_host.cpp` (`-DGEOM_MEASURED=1`), `test/ne_vat_can_v2_map.cpp`; chạy `python tools/run_host_tests.py --no-web`. Dữ liệu sân (`v2_route.h`) chỉ đổi khi có map mới (`tools/route_tool.py --all`), logic không đổi.
