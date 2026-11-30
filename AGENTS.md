# Hướng dẫn cho AI agent (Codex, Claude, ...)

1. Đọc [docs/AI_BAN_GIAO.md](docs/AI_BAN_GIAO.md): đã làm được gì, trạng thái hiện tại, việc kế tiếp.
2. Đọc [CLAUDE.md](CLAUDE.md): quy tắc bắt buộc của dự án (telemetry, flash, ràng buộc).
3. Đọc [docs/CODE_NE_VAT_CAN.md](docs/CODE_NE_VAT_CAN.md): bản đồ code né vật cản V1 → V5.

Quy tắc nhanh: không nạp xe khi chưa có lệnh "NẠP"; không sửa logic bản đóng băng (V3, V4, V4 né); phát triển ở `src/ne_vat_can_v5/`; xe không được dừng vì vật cản; map thật chỉ ghi khi người dùng nói "đây là map mới" (và map cũ phải được lưu).
