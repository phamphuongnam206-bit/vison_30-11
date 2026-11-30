#pragma once
// ================================================
//            ROBOT TUNING CONFIGURATION
//   Firmware V2: src/ne_vat_can_v2/ne_vat_can_v2.cpp (env ne_vat_can_v2). Nap: pio run -e ne_vat_can_v2 -t upload
//   Ban sao cua src/ne_vat_can_config.h (ban chay tot d42ea39): MOI thong so dieu khien giu nguyen.
//   Phan them cua V2: cuoi file ("V2: ...").
// ================================================
#include <stdint.h>

// ================ ENCODER TUNE ==================

#define CPM_L                 6.043f
#define CPM_R                 5.498f

#define ENC_SIGN_L            (-1)
#define ENC_SIGN_R            1

#define ENC_LEFT_SCALE        1.000000f
#define ENC_RIGHT_SCALE       1.000000f

#define ENC_YAW_SCALE         1.142857f   // huong tu encoder (khi mat gyro) x he so nay. 30/11: re 90 do that quay ~110 do (NO_GYRO) -> 0,935065 x 110/90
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
// Kich thuoc xe: xem muc "V2: KICH THUOC XE" cuoi file (CAR_FRONT_MM / CAR_REAR_MM / CAR_LEFT_MM / CAR_RIGHT_MM)
#define OBSTACLE_DEPTH_MM     100.0f      // vat (hop) dai bao nhieu theo huong di
#define PASS_MARGIN_MM        20.0f       // qua het vat them bao nhieu moi bat dau quay ve
#define TURN_AT_MM            1000.0f     // khong gap vat thu 2: di bay nhieu (tinh tu cho bam SW1, theo huong ban dau) thi re phai
#define TURN_ON_OBSTACLE      1           // da ne bay nhieu vat thi vat KE TIEP -> re phai luon (khong ne). 0 = khong dung
#define TURN_RIGHT_DEG        90.0f       // re phai bao nhieu do (om cua)
#define TURN_ARC_INNER        0.3f        // banh trong >= muc nay x banh ngoai khi re phai
#define FINAL_MM              400.0f      // re xong di thang bay nhieu roi dung
#define TELEMETRY_MS          200         // 5 dong/giay: vua suc BLE

// ================ LO TRINH (bam duong da ghi) ======
#ifndef ROUTE_ENABLE                      // env ne_vat_can_v2_thang: -DROUTE_ENABLE=0
#define ROUTE_ENABLE          1           // 1: bam lo trinh src/ne_vat_can_v2/v2_route.h (START -> dich), ne vat, dung o GOAL
                                          // 0: di thang TURN_AT_MM (100 cm), gap vat thi ne roi ve duong, re phai, FINAL_MM, dung
#endif
// Che do di thang (ROUTE_ENABLE 0): khong co map -> khai bao VUNG THU TRONG quanh duong (tinh tu cho bam SW1, x toi truoc,
// y trai). V2 chi coi vung nay la "da biet" (ngoai vung: khong ne vao). GIA DINH: trong vung khong co gi ngoai hop thu.
#define TEST_FIELD_LEFT_MM    400.0f      // trong ben trai duong
#define TEST_FIELD_RIGHT_MM   600.0f      // trong ben phai (rong hon: doan re phai + FINAL_MM)
#define TEST_FIELD_BACK_MM    300.0f      // sau cho bam SW1
#define TEST_FIELD_AHEAD_MM   (TURN_AT_MM + 400.0f)   // toi truoc
#define ROUTE_HUG_WIDTH_MM    220.0f      // lo trinh: vat nam xeo so voi huong di nen can vong ne rong hon (mo phong: 200 sat)
#define ROUTE_START_X         300.0f      // tu the xe luc bam SW1 tren he toa do cua lo trinh (= START)
#define ROUTE_START_Y         -65.0f
#define ROUTE_START_DEG       90.0f


// =====================================================================================================
//   V2: KICH THUOC XE  (goc = TRUNG DIEM TRUC 2 BANH, x toi truoc, y sang trai)
//   Tinh ca banh, ga cam bien va moi chi tiet nho ra. Dung cho hinh chu nhat than xe xoay theo huong xe.
//   !!! CHUA DO TREN XE THAT: 70 / 50 la so cua ban cu (d42ea39), 55 / 55 la so cua mo phong host.
// =====================================================================================================
#define CAR_FRONT_MM          70.0f       // goc -> diem truoc nhat
#define CAR_REAR_MM           50.0f       // goc -> diem sau nhat
#define CAR_LEFT_MM           55.0f       // goc -> mep trai ngoai cung (banh / than / ga)
#define CAR_RIGHT_MM          55.0f       // goc -> mep phai ngoai cung

// =====================================================================================================
//   V2: VI TRI 4 VL53 (cung goc toa do). !!! CHUA DO: = gia dinh cua mo phong host (test/ne_vat_can_v2_sim.h)
//   So do da hieu chinh (RAW - OFFSET) = khoang cach tu "diem 0" nam tren tia, cach cam bien TOF_ZERO_MM.
//   Vat o: cam bien + (so do + TOF_ZERO_MM) x huong tia. KHONG cong them CAR_FRONT_MM (tranh bu 2 lan).
//   Cam bien thang hieu chinh voi tuong truoc dau xe -> TOF_ZERO_MM = CAR_FRONT_MM - TOF_MOUNT_X.
//   Cam bien cheo: can biet luc do 185 mm dat vat THEO TIA hay dat tuong truoc dau xe (chua ro).
// =====================================================================================================
static const float TOF_MOUNT_X[4]   = {45.0f, 45.0f, 45.0f, 45.0f};      // mm truoc goc
static const float TOF_MOUNT_Y[4]   = {25.0f, 25.0f, -25.0f, -25.0f};    // mm, + = trai
static const float TOF_ANGLE_DEG[4] = {35.43f, 0.0f, 0.0f, -35.43f};     // J8 trai cheo, J9, J10, J11 phai cheo
static const float TOF_ZERO_MM[4]   = {25.0f, 25.0f, 25.0f, 25.0f};
#ifndef TOF_HALF_FOV_DEG
#define TOF_HALF_FOV_DEG      12.5f       // nua non VL53L0X (25 do): vat co the nam bat ky dau tren cung
#endif

// 1 sau khi da DO va DIEN so that cho 2 muc tren. 0: V2 chi DANH GIA + GHI LOG quyet dinh, roi giam toc va
// DUNG truoc vat (khong tu danh lai) - an toan khi hinh hoc con la gia dinh.
#ifndef GEOM_MEASURED
#define GEOM_MEASURED         0
#endif
#define V2_AUTO_STEER         GEOM_MEASURED   // tu danh lai chi khi hinh hoc da do (test host: -DGEOM_MEASURED=1, mo phong dung so tren)
#define GEOM_MARGIN_MM        (GEOM_MEASURED ? 0.0f : 15.0f)   // hinh hoc chua do: can them khe ho

// =====================================================================================================
//   V2: QUYET DINH NE (y tuong Navigator cua Micromouse: chi vat KHONG co trong map moi la vat la,
//   chi ne khi vat chan doan duong sap chay; danh gia 2 cung truoc khi danh lai)
// =====================================================================================================
#define EVAL_MM               450         // vat la trong hanh lang than xe, cach dau xe <= muc nay: bat dau danh gia 2 cung
#define COMMIT_MM             180         // co cung kha thi: bat dau om cua khi vat cach dau xe <= muc nay (= moc ne ban cu);
                                          // som hon (AVOID_PLAN ... early=ROOM) neu doi them 1 vong danh gia se mat cung kha thi
#define AVOID_GAP_MM          15.0f       // khe ho toi thieu than xe <-> vat la (du doan ca luc vao, qua vat, nhap lai). Do toi
                                          // DAM DIEM bao thu (vat o bat ky dau tren cung non) nen khe that thuong lon hon. 15 = muc
                                          // test ban cu yeu cau. + GEOM_MARGIN_MM khi hinh hoc chua do
#define PASS_GAP_MM           10.0f       // vat la ben canh: than xe bam tuyen con khe >= muc nay (+GEOM_MARGIN) -> khong ne
#define KNOWN_GAP_MM          5.0f        // khe ho toi thieu voi hop CO TRONG MAP (tuyen day tay di sat hop 3 / 14 chi ~13 mm)
#define LANE_MAX_MM           300.0f      // lech toi da khoi tuyen khi ne
#define CURVE_LANE_RATIO      0.6f        // lan ne phia TRONG khuc cua <= muc nay x ban kinh cong (gan tam cong: s nhay coc)
#define LANE_STEP_MM          30.0f       // cung bi chan boi hop trong map: thu lan hep hon / rong hon tung buoc nay
// -1 (FAR: ngoai tam / ERR: loi do), mau cu, kenh tat = CHUA BIET: khong bao gio la bang chung "thoang".
// Vung ngoai tuyen chi "da biet" nho MAP (hop, vung cam, bien san). Khong co map -> moi cung = NO_SIDE_DATA.
#define OBSTACLE_MAX_WIDTH_MM 100.0f      // GIA DINH: vat la la 1 hop <= 100 mm (nhu hop tren map); thay 1 phan mat -> mo rong
#define KNOWN_BLOCK_MM        45          // hop TRONG MAP o thang truoc gan hon muc nay khi bam tuyen: dung han (vat la: BLOCK_MM)
#define OUT_BLOCK_MM          45          // dang om cua / quay ve: tia thang < muc nay = dung han. Thap hon BLOCK_MM vi luc re ra xa,
                                          // tia thang cham goc hop dang ne la binh thuong (mo phong: xem "tia thang min khi ne" trong test)
#define EVIDENCE_MAX_MM       600.0f      // so do xa hon: khong ghi vao bo nho vat (chi dung de xoa diem cu)
#ifndef CONFIRM_RANGE_MM
#define CONFIRM_RANGE_MM      320.0f      // so do vat la o tam <= muc nay (tinh tu cam bien, cung non lech <= +-71 mm) moi thanh
                                          // DIEM VAT (dung de quyet dinh danh lai). Xa hon: chi "nghi co vat" (OBS, giam toc, phanh
                                          // neu toi moc phanh van chua co bang chung gan) - mep non o xa lech qua nhieu
#endif
#define EVIDENCE_FRESH_MS     300         // diem vat dung de om cua phai co mau moi trong khoang nay
#ifndef OBS_SLOW
#define OBS_SLOW              1           // J9 / J10 nghi co vat chan tuyen (<= EVAL_MM): giam ngay ve toc do ne (ban cu: giam dan 450 -> 180)
#endif
#define CARVE_TOL_MM          25.0f       // so do HOP LE d cua 1 kenh: xoa diem cu (cua bat ky kenh) trong non, gan hon d - muc nay
#define FAR_RETRACT_MM        300.0f      // kenh bao ma 4 "khong co vat trong tam nhin" >= 2 mau lien tiep: chi RUT LAI diem nghi
                                          // do CHINH kenh do tao (trong non, gan hon muc nay). Khong dung cho kenh khac, khong
                                          // dung de xac nhan cung ne thoang. 0 = tat (hop canh tuyen se bi coi la chan tuyen).
#define MERGE_MM              25.0f       // 2 diem vat gan hon muc nay = 1 diem (dem so lan thay)
#define MEM_AGE_MS            5000        // diem vat cu hon: bo
#define MAP_KNOWN_ENABLE      1           // 1: dung 13 hop co dinh + 4 vi tri ngau nhien trong include/map_config.h
#define MAP_MARGIN_MM         40.0f       // diem do cach hop / vung cam / bien san < muc nay = la vat do (sai so odometry)
#define SHORT_MARGIN_MM       40.0f       // Micromouse: mau chi la vat LA khi ngan hon so do du kien tu map (5 tia trong non)
#define SHORT_RANGE_TOL       0.08f       // ... hon SHORT_MARGIN_MM + muc nay x so do du kien
#define ARENA_Y_MIN_MM        (-250)      // GIA DINH: bien duoi san (vung START / dich nam duoi y = 0); map_config.h khong ghi
#define DECIDE_SPEED          0.6f        // chua co cung kha thi: toc do = muc nay x toc do ne
#define DECIDE_STOP_MM        100.0f      // chua co cung kha thi: phanh theo quang dung, dung han khi vat cach dau xe <= muc nay
#define EVAL_PERIOD_MS        60          // danh gia lai toi da moi chu ky nay
#define ROLL_LAG_S            0.12f       // du doan: banh tre bay nhieu giay (PI + DUTY_RISE)
#define ROLL_BUDGET           250         // toi da bay nhieu phep kiem tra khe ho / buoc dieu khien (Blue Pill khong FPU; uoc tinh
                                          // ~12 us / phep -> ~3 ms / buoc 10 ms). Du doan dai hon: lam tiep o buoc sau
// V2 KHONG co doan lui / thu lai (REVERSE / RETRY cua ban cu): chon sai phia / qua gan -> dung han TOO_CLOSE.
