# V4 tích hợp né (`ne_vat_can_v4_tich_hop_ne`)

**Đây là nơi phát triển tiếp của firmware né vật cản.** Bắt đầu là bản sao y hệt V4 (`src/ne_vat_can_v4/`, commit `c43d9c0`, tag `ne-vat-can-v4-2026-12-01`); V4 và V3 (`src/ne_vat_can_v3/`) giữ nguyên, không sửa.

Mục tiêu của bản này: giảm **cắt cua** (xe tự chạy cắt vào trong khúc cua 14–28 mm) và tích hợp **kiểu né** học từ người đẩy tay (khi gặp một vật: lệch sớm hay muộn, lệch bao nhiêu, quay về tuyến ra sao).

## Khác V4 (đã tích hợp)
| Thay đổi | Trạng thái | Kết quả đo |
|---|---|---|
| `FF_STRAIGHT` 0,3 (V4: 0,5), `v4_config.h` | **BẬT** | Mô phỏng 133 lượt có sai số, LOC bật: chạm hộp 62 → 29 (bias 0), 64 → 48 (bias +25 mm), 63 → 42 (bias +15); về đích 91 → 88 / 106 → 103 / 99 → 99. Lưới 56 ô cuối sân: LOC tắt 51 → 56, LOC bật 48 → 55 về đích, 0 chạm; 4 trường hợp vật lạ 3 → 4 về đích. Log thật: xe cắt vào trong cua 14–28 mm, mô phỏng tái hiện 12 mm trung bình / 26 mm tối đa ở 0,5 và 1–2 mm ở 0,3 |
| `LANE_FIT` (làn né = cần + 20 mm thay vì ≥ `hugWidth`) | tắt | Không đổi kết quả đo được |
| `TIE_NEED` (2 cung đều được: chọn phía lệch ít hơn) | tắt | Không đổi kết quả đo được |

**Học từ 9 lượt đẩy tay né 1 vật (T3, 2/12):** thông số né của xe (bắt đầu lệch khi mũi cách mặt vật 175–230 mm, bán kính cong nhỏ nhất 86 mm, góc quay 45–55°) nằm trong khoảng bạn làm (40–205 mm; 66–190 mm; 45–60°). Khác ở chỗ: bạn lệch vừa đủ qua mép gần (56–86 mm) còn xe lệch 150–200 mm và hay chọn phía trái. Nguyên nhân: bạn thấy được mép vật, còn xe chỉ có 2 tia thẳng hình nón ±12,5° nên không biết mép nào gần hơn (bằng chứng đối xứng). Hai thử nghiệm ở bảng trên không giải được điều đó; cần thêm bằng chứng cạnh vật (J8 / J11) mới cải thiện được.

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
| `ne_vat_can_v4_ne` | **Chính**: LOC bật + đặt 0 cảm biến lúc đứng chờ ở START + giảm cắt cua (`FF_STRAIGHT` 0,3). Chưa nạp xe thật. So sánh A/B với `ne_vat_can_v4_loc` (bản V4 đã nạp) | ~61,8 KB (94,3 %) |
| `ne_vat_can_v4_ne_thang` | Không map, đi thẳng 100 cm rồi né — để thử né 1 vật | 59384 B (90,6 %) |

Nạp: `pio run -e ne_vat_can_v4_ne -t upload`. Test: `python tools/run_host_tests.py --no-web` (có vòng test "V4 tích hợp né").

## Quy ước làm việc
- Mọi thay đổi mới vào thư mục này. **Không** sửa `src/ne_vat_can_v3/`, `src/ne_vat_can_v4/` và các env của chúng (đã chạy thật).
- Mỗi thay đổi hành vi: có test mô phỏng, rồi nạp xe từng thay đổi một (V3 lần đầu chạy tệ vì đổi nhiều thứ cùng lúc).
- Khi một bản chạy tốt trên xe thật: commit + tag + thêm `docs/ban_<tên>_<ngày>/README.md`.

## Việc đang chờ
1. Dữ liệu đẩy tay né 1 vật (nạp `ne_vat_can_v4_ne_thang`, vào PUSH, nhắm vào mép trái / mép phải / giữa vật, ghi vị trí vật bằng thước) → chỉnh các tham số né (`COMMIT_MM`, `EVAL_MM`, `AVOID_*`, `REJOIN_LOOKAHEAD_MM`, `HUG_WIDTH_MM` ...).
2. Nạp `ne_vat_can_v4_ne` ở sân thật, so với `ne_vat_can_v4_loc` (cùng LOC): quệt T11 / T12 / vạch cấm có giảm không.
3. Chạy sân thật: xin `#RC` + `#EVT` (`CAL`, `LOC`, `TOO_CLOSE`, `NOPATH`), ghi vật nào bị chạm.
4. Đo kích thước xe và vị trí 4 mắt VL53, điền `v4_config.h`, đặt `GEOM_MEASURED` 1.
