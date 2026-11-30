#pragma once
// ================================================
//            ROBOT TUNING CONFIGURATION
//   Firmware 3duong_v1 (src/3duong_v1/3duong_v1.cpp, env 3duong_v1): 3 lo trinh, ban nap 02:41 30/11/2026
//   (nguoi dung: "chay kha ok") + KHONG re vao vung cam + KHONG dung giua duong (NO_STOP).
//   Code chinh ne_vat_can (src/ne_vat_can*.h) la ban KHAC - sua o day khong anh huong code chinh.
// ================================================
#include <stdint.h>

// ================ KHONG DUNG GIUA DUONG (3duong_v1, 30/11/2026) ======
// Nguoi dung: "bo het cac dieu kien dung, dieu kien khoa banh". 1 = chi SW1, $STOP va ve dich (GOAL) moi dung xe:
//   HARD_STOP (vat < HARD_STOP_MM truoc mui) -> chi bao HARD_NEAR, chay tiep
//   TOO_CLOSE (vat la < BLOCK_MM, khong doi duoc lo trinh) -> lui AVOID_REVERSE_MM roi ne phia thoang hon
//   NO_ROOM (khong lan ne nao du rong) -> ne lan "it chat nhat", KHONG BAO GIO chon lan cham vien / vung cam neu con lan khac
//   AVOID_TIMEOUT (ne qua AVOID_TIMEOUT_MS) -> thoi ne, quay ve lo trinh
//   TOF_STALE (2 cam bien thang mat so) / STALL_L, STALL_R (banh ket) -> chi bao #EVT,WARN, chay tiep
// Van giu: cat motor khi CHUONG TRINH TREO > DEADMAN_MS (tu chay lai khi het treo; khong co thi xe chay mu theo PWM cu).
// 0 = dung han nhu ban 02:41.
#ifndef NO_STOP
#define NO_STOP               1
#endif
// NO_STOP + ban do: lui (lui ne / lui roi ne lai / con troi lui khi doi chieu) la lui MU (sau xe khong co cam bien) - lap
// lai nhieu lan thi duoi xe troi dan vao vung cam / hop (mo phong 2 vat: 12 ca vung cam). Diem sau duoi xe (giua + 2 goc)
// them TAIL_LOOK_MM cach VIEN / VUNG CAM / HOP T1..T17 / VAT LA da ghi (ban do) < TAIL_EDGE_MM -> thoi lui ngay, chuyen
// sang tien / ne (KHONG dung). Lui ve cho re (bam lo trinh) khong xet: lo trinh da tranh vat.
#define TAIL_LOOK_MM          30.0f
#define TAIL_EDGE_MM          15.0f

// ================ ENCODER TUNE ==================

#define CPM_L                 6.043f
#define CPM_R                 5.498f

#define ENC_SIGN_L            (-1)
#define ENC_SIGN_R            1

#define ENC_LEFT_SCALE        1.000000f
#define ENC_RIGHT_SCALE       1.000000f

#define ENC_YAW_SCALE         0.935065f   // huong tu encoder (khi mat gyro) x he so nay
#define ENC_YAW_TOLERANCE     2.0f        // deg/s: gyro va encoder lech hon -> bao #EVT,YAW_MISMATCH (chi bao)

#define TRACK_MM              90.0f


// ================ PI MOTOR TUNE =================

#define KP_L                  0.017f
#define KI_L                  0.078f

#define KP_R                  0.022f
#define KI_R                  0.085f

#define I_MAX                 40.0f

#define TARGET_L              2000        // CPS khi di thang (~330 mm/s; banh phai TARGET_R: cung toc do mm/s)
#define TARGET_R              1827

#define FF_L                  1.0f
#define FF_R                  1.0f


// ================ MOTOR CONFIG ==================

#define PWM_MAX               130
#define RAMP                  1500        // CPS/s: doi toc do dich toi da

#define DUTY_RISE             120         // PWM/s
#define DUTY_FALL             400

#define PIVOT_CPS             360         // (khong dung: firmware nay khong xoay tai cho)
#define ARC_INNER             0.35f       // (khong dung: khi ne dung AVOID_ARC_INNER)

#define STALL_PWM             45
#define STALL_MS              800
#define DEADMAN_MS            400         // vong dieu khien treo qua muc nay -> cat motor (SysTick)


// ================ GYRO TUNE =====================

// Trang thai: OK
// Tin hieu khi dung yen: -1 den +1
// Chua du du lieu de tune GYRO_BIAS (firmware tu do bias 1,5 s khi bat, xe dung yen)
// Chua du du lieu de tune GYRO_YAW_SCALE

#define GYRO_SIGN             1.0f
#define GYRO_SCALE            1.0f

#define HOLD_GAIN             8.0f        // CPS / do lech huong (x toc do/400)
#define HOLD_MAX              0.3f        // bu huong toi da khi di thang = phan cua toc do


// ================ TOF SENSOR TUNE ===============

#define TOF_COUNT             4           // 0 trai cheo J8, 1 trai thang J9, 2 phai thang J10, 3 phai cheo J11

#define TOF_OBSTACLE_MM       300         // vat gan hon: bao #EVT,OBSTACLE_SEEN (chi bao)
#define TOF_INVALID_VALUE     (-1)

#define TOF_MEDIAN_SIZE       3
#define TOF_CONFIRM_COUNT     2           // so mau moi lien tiep < nguong de bat dau ne
#define CLEAR_CONFIRM_COUNT   3           // so mau moi lien tiep > nguong nha de coi la da qua vat

#define TOF_HYSTERESIS_MM     30
#define TOF_MAX_MM            1200
#define TOF_STALE_MS          150

#define TOF_WARNING_MM        400
#define TOF_SLOW_MM           450         // vat thang phia truoc < muc nay: giam toc dan toi AVOID_SPEED_RATIO (chay nhanh: giam som)
#define BLOCK_MM              90          // vat thang < muc nay (qua gan, khong kip ne): dung han


// Hieu chuan rieng tung ToF: so do = (RAW - OFFSET) x SCALE = khoang cach tu DAU XE (mm).
// Khong bu OFFSET va SCALE hai lan: moi nguong ben duoi la mm THAT tu dau xe (da tru OFFSET).
// OFFSET tinh tu lan do: khoang cach thuc te 185 mm -> ToF1 214.03, ToF2 216.50, ToF3 251.10, ToF4 231.60
// (1 khoang cach: chi OFFSET, SCALE = 1. Do them o khoang cach khac de co SCALE.)

static float TOF_SCALE[4] = {
    1.0f,
    1.0f,
    1.0f,
    1.0f
};

static float TOF_OFFSET[4] = {
    29.0f,    // 214.03 - 185
    31.5f,    // 216.50 - 185
    66.1f,    // 251.10 - 185
    46.6f     // 231.60 - 185
};


// Nguong bat dau ne rieng tung ToF (mm that tu dau xe). Ne trong khoang 15..18 cm:
// 2 cam bien thang ne khi vat <= 180 mm. Cam bien cheo (35 do) thay ca vat BEN CANH duong:
// vat o 180 mm theo tia cheo nam lech ~130 mm khoi tam xe (khong dung xe) -> chi ne khi <= 120 mm.

static uint16_t AVOID_START_TOF[4] = {
    120,
    180,
    180,
    120
};


// Nguong xac nhan vat can da ra xa (= START + TOF_HYSTERESIS_MM)

static uint16_t AVOID_CLEAR_TOF[4] = {
    150,
    210,
    210,
    150
};

#define AVOID_MIN_MM          150         // ne binh thuong khi vat 150..180 mm; < 150 van ne (them bao #EVT,LATE)


// ================ OBSTACLE AVOIDANCE =============

#define AVOID_SPEED_RATIO     0.45f       // toc do khi ne / re = 0,45 x 2000 = 900 CPS (1050 dam trong mo phong)
#define AVOID_ARC_INNER       0.5f        // banh trong >= 0,5 x banh ngoai: om cua muot, khong xoay tai cho
#define AVOID_TURN_DEG        45.0f       // lech huong toi da so voi duong khi ne

#define WALL_TARGET_MM        160.0f      // xe ne sang ngang cach duong cu bao nhieu (tam xe)
#define WALL_KP               1.0f        // cam bien cheo phia vat thay vat gan hon WALL_TARGET: day ra them KP x (thieu hut)

#define AVOID_TIMEOUT_MS      8000        // ne qua lau -> dung han (AVOID_TIMEOUT)
#define AVOID_DEFAULT_SIDE    (+1)        // J9 / J10 doc nhu nhau (vat giua duong): +1 ne trai, -1 ne phai
#define AVOID_REVERSE_MM      100.0f      // dang ne ma vat thang < BLOCK_MM (chon sai phia): lui toi da bay nhieu roi ne phia kia
#define REVERSE_SPEED_RATIO   1.0f        // toc do lui = muc nay x toc do ne
#define REVERSE_TURN_DEG      20.0f       // vua lui vua xoay mui sang phia moi toi goc nay (so voi duong); dat goc thi thoi lui som


// ================ PATH REJOIN ====================
#define REJOIN_LOOKAHEAD_MM   150.0f      // pure pursuit: nham diem tren duong (hoac lan ne) cach truoc bao nhieu
#define REJOIN_XY_TOL_MM      15.0f       // ve lai duong khi lech ngang < muc nay ...
#define REJOIN_YAW_TOL_DEG    3.0f        // ... va lech huong < muc nay
// Doan quay ve duong (AVOID_BACK): om cua gat hon luc ne de ve nhanh
#define BACK_LOOKAHEAD_MM     80.0f       // nham diem tren duong cong quay ve cach truoc bao nhieu
#define BACK_TURN_DEG         55.0f       // lech huong toi da khi quay ve
#define BACK_ARC_INNER        0.3f        // san an toan: banh trong >= muc nay x banh ngoai khi quay ve (duong cong S binh thuong khong cham san)
#define BACK_LEN_MM           250.0f      // quay ve theo duong cong chu S (cosin) dai bay nhieu: lon = mem hon, nho = ve nhanh hon
#define BACK_SPEED_RATIO      0.55f       // toc do khi quay ve = muc nay x TARGET (vat da o phia sau)


// ================ HINH DANG XE / VAT / DUONG =====
#define CAR_FRONT_MM          70.0f       // dau xe truoc truc banh
#define CAR_REAR_MM           50.0f       // duoi xe sau truc banh
#define OBSTACLE_DEPTH_MM     100.0f      // vat (hop) dai bao nhieu theo huong di
#define PASS_MARGIN_MM        20.0f       // qua het vat them bao nhieu moi bat dau quay ve
#define TURN_AT_MM            1000.0f     // khong gap vat thu 2: di bay nhieu (tinh tu cho bam SW1, theo huong ban dau) thi re phai
#define TURN_ON_OBSTACLE      1           // da ne bay nhieu vat thi vat KE TIEP -> re phai luon (khong ne). 0 = khong dung
#define TURN_RIGHT_DEG        90.0f       // re phai bao nhieu do (om cua)
#define TURN_ARC_INNER        0.3f        // banh trong >= muc nay x banh ngoai khi re phai
#define FINAL_MM              400.0f      // re xong di thang bay nhieu roi dung
#define TELEMETRY_MS          200         // 5 dong/giay: vua suc BLE

// ================ LO TRINH (bam duong da ghi) ======
#define ROUTE_ENABLE          1           // 1: bam lo trinh src/ne_vat_can_route.h (START -> dich), ne vat, dung o GOAL
                                          // 0: di thang, re phai (TURN_AT_MM / vat thu 2), FINAL_MM
#define ROUTE_HUG_WIDTH_MM    220.0f      // lo trinh: vat nam xeo so voi huong di nen can vong ne rong hon (mo phong: 200 sat)
#define ROUTE_START_X         300.0f      // tu the xe luc bam SW1 tren he toa do cua lo trinh (= START)
#define ROUTE_START_Y         -65.0f
#define ROUTE_START_DEG       90.0f

// ================ CANH BAN DO (che do lo trinh) ======
// include/map_config.h: T1..T13 co dinh, vung cam (gach cheo), tuong. Vat da biet / nam canh lo trinh: khong ne.
#define MAP_GUARD             1           // 1: bat canh ban do (src/ne_vat_can_map.h)
#define KNOWN_TOL_MM          40.0f       // diem cham cach vat da biet <= muc nay (+ 25% khoang do: non cam bien) = vat da biet
#define CORRIDOR_MM           60.0f       // vat la cach duong tam lo trinh <= muc nay moi ne (nua xe 50 + 10)
#define CAR_CLEAR_MM          60.0f       // lan ne: tam xe cach vien / vung cam / vat co dinh >= muc nay
#define MIN_HUG_MM            130.0f      // ban do bat thu hep vong ne toi da toi muc nay
#define HARD_STOP_MM          40.0f       // bat ky vat gi (ke ca vat da biet) truoc mui < muc nay: dung han (NO_STOP: chi bao)
#define ALL_BOXES_FIXED       1           // 1: T1..T17 DEU CO DINH (luon co mat) - vat da biet, lan ne tranh ca T14..T17
                                          // 0: T14..T17 khong tinh la vat da biet (thay o do = vat la)
// Vat NGAU NHIEN chi nam trong 2 O VANG (o goc phai + o dich): x 1200..1800, y 0..1200 (sa ban), khong biet cho nao.
#define RANDOM_ZONE_X0        1200.0f
#define RANDOM_ZONE_X1        1800.0f
#define RANDOM_ZONE_Y0        0.0f
#define RANDOM_ZONE_Y1        1200.0f
#define RANDOM_ZONE_MARGIN_MM 20.0f       // diem cham noi rong muc nay van tinh la trong o vang (sai so odometry)
#define OBJ_SEE_MM            450.0f      // vat la trong o vang thay o <= muc nay (tinh tu tam cam bien) moi ghi vi tri
#define REROUTE_MAX_BACK_MM   900.0f      // lui ve cho re toi da bay nhieu (xa hon: khong lui, ne / dung)

// ================ TOC DO CHE DO LO TRINH ======
// Duong thang chay ROUTE_SPEED_CPS; truoc khuc cua gat cham dan toi ROUTE_CURVE_CPS; ne / quay ve / lui giu toc do da
// kiem tren xe (tham chieu AVOID_REF_CPS). Mo phong sa ban (lo trinh 1): ban 30/11 (2000 CPS) 9,9 s, lech ngang max 22 mm;
// 2600 / 2300 + tang toc gan dich 7,0 s, lech ngang max 21 mm, khe ho toi vat co dinh khong doi.
#define ROUTE_SPEED_CPS       2600.0f     // SPEED_CPS che do lo trinh (~430 mm/s; feedforward ~ PWM 84 < PWM_MAX 130)
#define ROUTE_CURVE_CPS       2300.0f     // CURVE_CPS: toc do o khuc cua gat (~380 mm/s; 2000 = toc do ban 30/11)
#define AVOID_REF_CPS         2000.0f     // ne / quay ve / lui = ti le x min(SPEED_CPS, muc nay): 0,45 x 2000 = 900 CPS
#define CURVE_LOOK_MM         400.0f      // nhin truoc bay nhieu tim khuc cua (du quang giam toc theo RAMP)
#define CURVE_C0              0.06f       // doi huong / 100 mm (rad) <= muc nay: coi nhu thang (~3,4 do)
#define CURVE_C1              0.22f       // >= muc nay (~12,6 do / 100 mm, ban kinh ~450 mm): cua gat -> CURVE_CPS
#define SLOW_MM_PER_CPS       0.25f       // chay nhanh hon AVOID_REF_CPS: vung giam toc dai them (mm / CPS): 2600 -> 600 mm
#define KNOWN_SLOW_MM         120.0f      // vat da biet (khop ban do: tuong / hop ben canh lo trinh) xa hon muc nay khong lam
                                          // giam toc (gan hon van giam; vat la / so do khong khop ban do: giam nhu cu)

// ================ TANG TOC GAN DICH (che do lo trinh + ban do) ======
// Con <= GOAL_BOOST_MM toi dich, dang di thang, lo trinh phia truoc thang, 2 cam bien thang khong thay vat la
// (so do khop voi khoang cach toi tuong / vat co dinh theo ban do) -> toc do x GOAL_BOOST (toi da BOOST_MAX_CPS).
// Thay vat la -> thoi tang toc ngay, giam toc / ne / doi duong nhu cu.
#define GOAL_BOOST            1.3f        // x SPEED_CPS (1 = tat): 2600 -> 3000 CPS (tran) ~ 500 mm/s
#define GOAL_BOOST_MM         600.0f      // tang toc trong doan cuoi dai bay nhieu
#define BOOST_MAX_CPS         3000.0f     // tran toc do khi tang toc (feedforward ~ PWM 95 < PWM_MAX)
#define BOOST_MAX_TURN_DEG    12.0f       // lo trinh phia truoc doi huong it hon muc nay moi tang toc
#define BOOST_TOL_MM          60.0f       // so do ngan hon khoang cach theo ban do qua muc nay = co vat la
