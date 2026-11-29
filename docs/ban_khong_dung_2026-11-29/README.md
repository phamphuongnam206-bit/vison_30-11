# Firmware 05:3x + bo dieu kien dung (STATIC_ROUTE_NO_STOP), 29/11/2026

Nhu docs/ban_0530_2026-11-29, them -DSTATIC_ROUTE_NO_STOP: loi giua duong (MPU_*, ENCODER_JUMP, CONTROL_TIMEOUT, STUCK)
chi gui #WARN,<ten> mot lan, khong cat motor, xe chay tiep. Van dung: SW1/$STOP, ve dich. 63180 B. Di cung web 05:26.

Cap nhat 29/11 16:xx: MPU mat du lieu giua duong (MPU_STALE/MPU_READ) -> tat motor, dung yen, khoi dong lai MPU
5 lan/s; MPU co mau moi la chay tiep lo trinh (truoc do xe chay mu: vi tri dung yen ma banh van quay).
#WARN toi da 2 dong/s. Bo kiem tra STUCK. 63192 B. Host test: 12 loi giong het ban 05:3x (co san, khong do sua).

Cap nhat 16:2x: MPU mat mau -> xen ke reset han MPU (0x6B=0x80) va cau hinh lai, 200 ms/lan. Bo nhanh CONTROL_TIMEOUT trong control() (vong treo > 65 ms vao nhanh MPU_STALE: tat motor + reset MPU). 63192 B.

Cap nhat 16:3x: uu tien chay theo map - START->N1->N2 khong ne vat, vat tu giua N2-N3 (S >= 1688 mm) moi ne (STATIC_ROUTE_AVOID_FROM_MM). Vat la chi tinh khi < 70 mm (STATIC_ROUTE_OBSTACLE_MM); hop co dinh / POSE_FIX van 650 mm.
