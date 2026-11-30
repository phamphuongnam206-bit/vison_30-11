# V4 tích hợp né (`ne_vat_can_v4_tich_hop_ne`)

**Đây là nơi phát triển tiếp của firmware né vật cản.** Bắt đầu là bản sao y hệt V4 (`src/ne_vat_can_v4/`, commit `c43d9c0`, tag `ne-vat-can-v4-tich-hop-ne-2026-12-01`); V4 và V3 (`src/ne_vat_can_v3/`) giữ nguyên, không sửa.

Mục tiêu của bản này: tích hợp **kiểu né** học từ người đẩy tay (khi gặp một vật: lệch sớm hay muộn, lệch bao nhiêu, quay về tuyến ra sao, cho mượt) và giảm **cắt cua** (xe tự chạy cắt vào trong khúc cua 14–28 mm).

Xem bản đồ chung của mọi phiên bản: [`docs/CODE_NE_VAT_CAN.md`](../../docs/CODE_NE_VAT_CAN.md).

## File
| File | Làm gì |
|---|---|
| `ne_vat_can_v4_ne.cpp` | Phần cứng, máy trạng thái, chế độ đẩy tay (PUSH), telemetry. `#HELLO` = `NE_VAT_CAN_V4_NE` |
| `v4_core.h` | Bộ não (phân loại vật lạ / hộp đã biết, đánh giá 2 cung, giữ xe, đổi tuyến, LOC, bộ lái) |
| `v4_config.h` | Mọi thông số (có chú thích) |
| `v4_route.h` | Lộ trình chính (117 điểm) |
| `v4_map.h` | Hộp trong `include/map_config.h` → tọa độ odometry |
| `v4_detour.h` | Tuyến dự phòng R1–R4 + `armMainRoute()` |

Tên file header vẫn là `v4_*.h` (giống V4) để dùng lại các test `test/ne_vat_can_v4_*.cpp` bằng cách đổi `-I`.

## Env
| Env | Nội dung | Flash |
|---|---|---|
| `ne_vat_can_v4_ne` | **Chính**: LOC bật + đặt 0 cảm biến lúc đứng chờ ở START (như `ne_vat_can_v4_loc` đã nạp thật) | 61776 B (94,3 %) |
| `ne_vat_can_v4_ne_cua` | Như trên + `FF_STRAIGHT` 0,35 (giảm cắt cua) — chưa nạp xe thật | 61780 B |
| `ne_vat_can_v4_ne_thang` | Không map, đi thẳng 100 cm rồi né — để thử né 1 vật | 59384 B (90,6 %) |

Nạp: `pio run -e ne_vat_can_v4_ne -t upload`. Test: `python tools/run_host_tests.py --no-web` (có vòng test "V4 tích hợp né").

## Quy ước làm việc
- Mọi thay đổi mới vào thư mục này. **Không** sửa `src/ne_vat_can_v3/`, `src/ne_vat_can_v4/` và các env của chúng (đã chạy thật).
- Mỗi thay đổi hành vi: có test mô phỏng, rồi nạp xe từng thay đổi một (V3 lần đầu chạy tệ vì đổi nhiều thứ cùng lúc).
- Khi một bản chạy tốt trên xe thật: commit + tag + thêm `docs/ban_<tên>_<ngày>/README.md`.

## Việc đang chờ
1. Dữ liệu đẩy tay né 1 vật (nạp `ne_vat_can_v4_ne_thang`, vào PUSH, nhắm vào mép trái / mép phải / giữa vật, ghi vị trí vật bằng thước) → chỉnh các tham số né (`COMMIT_MM`, `EVAL_MM`, `AVOID_*`, `REJOIN_LOOKAHEAD_MM`, `HUG_WIDTH_MM` ...).
2. Quyết định có đưa `FF_STRAIGHT` 0,35 vào env chính hay không (mô phỏng: số lượt chạm hộp 62 → 37, nhưng 1 ca né cục bộ còn khe 12 mm).
3. Chạy sân thật: xin `#RC` + `#EVT` (`CAL`, `LOC`, `TOO_CLOSE`, `NOPATH`), ghi vật nào bị chạm.
4. Đo kích thước xe và vị trí 4 mắt VL53, điền `v4_config.h`, đặt `GEOM_MEASURED` 1.
