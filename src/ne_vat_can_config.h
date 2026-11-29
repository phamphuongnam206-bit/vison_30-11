#pragma once
// ================================================
//            ROBOT TUNING CONFIGURATION
//   Firmware ne_vat_can.cpp (env ne_vat_can): bam SW1 -> di thang,
//   gap vat can 15..18 cm -> om cua ne muot -> quay lai duong cu.
// ================================================
#include <stdint.h>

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
