#pragma once
// ================================================
//            ROBOT TUNING CONFIGURATION
//   Firmware V6 (chay lai lo trinh, bo qua VL53): src/ne_vat_can_v6/ne_vat_can_v6.cpp (env ne_vat_can_v6). Nap: pio run -e ne_vat_can_v6 -t upload
//   (tach tu V5_SPEED; TUNE 2 BANH CU giu nguyen: CPM, PI tung banh, ti le TARGET_R / TARGET_L, bang tien tiep)
//   Ban sao cua src/ne_vat_can_config.h (ban chay tot d42ea39): MOI thong so dieu khien giu nguyen.
//   Phan them cua V3: cuoi file ("V3: ...").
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

#ifndef V6_REPLAY
#define V6_REPLAY             1           // V6: chay lai lo trinh day tay, BO QUA VL53 (khong ne vat). 0 = nhu V5_SPEED
#endif
#ifndef TARGET_L
#define TARGET_L              1700        // V6: se tang toc sau khi co log day tay. V5_SPEED: 1700 CPS (~281 mm/s, V5 1500). Mo phong 3 mo hinh banh: 1850 / 2000 truot test (troi encoder khong qua vach, cham vat la T14..T17)
#endif
#ifndef TARGET_R
#define TARGET_R              1553        // banh phai: cung toc do mm/s (ti le 1370 / 1500 cua V5)
#endif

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

#ifndef HOLD_GAIN
#define HOLD_GAIN             10.0f        // CPS / do lech huong (x toc do/400)
#endif
#ifndef HOLD_MAX
#define HOLD_MAX              0.45f       // bu huong toi da khi di thang = phan cua toc do (ban kinh cong nho nhat ~ 45 x (1+r) / (1-r), r = (1-h)/(1+h): 0,3 -> 150 mm, 0,45 -> 100 mm)
#endif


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

#define AVOID_SPEED_RATIO     0.40f       // V5_SPEED: x 1500/1700 -> cung toc do tuyet doi nhu V5 (V5: 0.45f) // toc do khi ne / re = 0,45 x 2000 = 900 CPS (1050 dam trong mo phong)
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
#ifndef REJOIN_LOOKAHEAD_MM
#define REJOIN_LOOKAHEAD_MM   150.0f      // pure pursuit: nham diem tren duong (hoac lan ne) cach truoc bao nhieu
#endif
#define REJOIN_XY_TOL_MM      15.0f       // ve lai duong khi lech ngang < muc nay ...
#define REJOIN_YAW_TOL_DEG    3.0f        // ... va lech huong < muc nay
// Doan quay ve duong (AVOID_BACK): om cua gat hon luc ne de ve nhanh
#ifndef BACK_LOOKAHEAD_MM
#define BACK_LOOKAHEAD_MM     80.0f       // nham diem tren duong cong quay ve cach truoc bao nhieu
#endif
#define BACK_TURN_DEG         55.0f       // lech huong toi da khi quay ve
#define BACK_ARC_INNER        0.3f        // san an toan: banh trong >= muc nay x banh ngoai khi quay ve (duong cong S binh thuong khong cham san)
#define BACK_LEN_MM           250.0f      // quay ve theo duong cong chu S (cosin) dai bay nhieu: lon = mem hon, nho = ve nhanh hon
#define BACK_SPEED_RATIO      0.485f       // V5_SPEED: x 1500/1700 -> cung toc do tuyet doi nhu V5 (V5: 0.55f) // toc do khi quay ve = muc nay x TARGET (vat da o phia sau)


// ================ HINH DANG XE / VAT / DUONG =====
// Kich thuoc xe: xem muc "V3: KICH THUOC XE" cuoi file (CAR_FRONT_MM / CAR_REAR_MM / CAR_LEFT_MM / CAR_RIGHT_MM)
#define OBSTACLE_DEPTH_MM     100.0f      // vat (hop) dai bao nhieu theo huong di
#define PASS_MARGIN_MM        20.0f       // qua het vat them bao nhieu moi bat dau quay ve
#define TURN_AT_MM            1000.0f     // khong gap vat thu 2: di bay nhieu (tinh tu cho bam SW1, theo huong ban dau) thi re phai
#define TURN_ON_OBSTACLE      1           // da ne bay nhieu vat thi vat KE TIEP -> re phai luon (khong ne). 0 = khong dung
#define TURN_RIGHT_DEG        90.0f       // re phai bao nhieu do (om cua)
#define TURN_ARC_INNER        0.3f        // banh trong >= muc nay x banh ngoai khi re phai
#define FINAL_MM              400.0f      // re xong di thang bay nhieu roi dung
#define TELEMETRY_MS          200         // 5 dong/giay: vua suc BLE

// ================ LO TRINH (bam duong da ghi) ======
#ifndef ROUTE_ENABLE                      // env ne_vat_can_v5_thang: -DROUTE_ENABLE=0
#define ROUTE_ENABLE          1           // 1: bam lo trinh src/ne_vat_can_v5/v5_route.h (START -> dich), ne vat, dung o GOAL
                                          // 0: di thang TURN_AT_MM (100 cm), gap vat thi ne roi ve duong, re phai, FINAL_MM, dung
#endif
// Che do di thang (ROUTE_ENABLE 0): khong co map -> khai bao VUNG THU TRONG quanh duong (tinh tu cho bam SW1, x toi truoc,
// y trai). V3 chi coi vung nay la "da biet" (ngoai vung: khong ne vao). GIA DINH: trong vung khong co gi ngoai hop thu.
#define TEST_FIELD_LEFT_MM    400.0f      // trong ben trai duong
#define TEST_FIELD_RIGHT_MM   600.0f      // trong ben phai (rong hon: doan re phai + FINAL_MM)
#define TEST_FIELD_BACK_MM    300.0f      // sau cho bam SW1
#define TEST_FIELD_AHEAD_MM   (TURN_AT_MM + 400.0f)   // toi truoc
#define ROUTE_HUG_WIDTH_MM    220.0f      // lo trinh: vat nam xeo so voi huong di nen can vong ne rong hon (mo phong: 200 sat)
#define ROUTE_START_X         300.0f      // tu the xe luc bam SW1 tren he toa do cua lo trinh (= START)
#define ROUTE_START_Y         -65.0f
#define ROUTE_START_DEG       90.0f


// =====================================================================================================
//   V3: KICH THUOC XE  (goc = TRUNG DIEM TRUC 2 BANH, x toi truoc, y sang trai)
//   Tinh ca banh, ga cam bien va moi chi tiet nho ra. Dung cho hinh chu nhat than xe xoay theo huong xe.
//   !!! CHUA DO TREN XE THAT: 70 / 50 la so cua ban cu (d42ea39), 55 / 55 la so cua mo phong host.
// =====================================================================================================
#ifndef CAR_FRONT_MM
#define CAR_FRONT_MM          70.0f       // goc -> diem truoc nhat
#endif
#ifndef CAR_REAR_MM
#define CAR_REAR_MM           50.0f       // goc -> diem sau nhat
#endif
#ifndef CAR_LEFT_MM
#define CAR_LEFT_MM           55.0f       // goc -> mep trai ngoai cung (banh / than / ga)
#endif
#ifndef CAR_RIGHT_MM
#define CAR_RIGHT_MM          55.0f       // goc -> mep phai ngoai cung
#endif

// =====================================================================================================
//   V3: VI TRI 4 VL53 (cung goc toa do). !!! CHUA DO: = gia dinh cua mo phong host (test/ne_vat_can_v5_sim.h)
//   So do da hieu chinh (RAW - OFFSET) = khoang cach tu "diem 0" nam tren tia, cach cam bien TOF_ZERO_MM.
//   Vat o: cam bien + (so do + TOF_ZERO_MM) x huong tia. KHONG cong them CAR_FRONT_MM (tranh bu 2 lan).
//   Cam bien thang hieu chinh voi tuong truoc dau xe -> TOF_ZERO_MM = CAR_FRONT_MM - TOF_MOUNT_X.
//   Cam bien cheo: can biet luc do 185 mm dat vat THEO TIA hay dat tuong truoc dau xe (chua ro).
// =====================================================================================================
static const float TOF_MOUNT_X[4]   = {45.0f, 45.0f, 45.0f, 45.0f};      // mm truoc goc
static const float TOF_MOUNT_Y[4]   = {25.0f, 25.0f, -25.0f, -25.0f};    // mm, + = trai
// V5_SPEED: goc THAT do nguoi dung cung cap (2/12): J8 cheo trai 35,43, J9 cheo trai ~10, J10 cheo phai ~10, J11 cheo phai 35,43
// (V5 van coi J9 / J10 nhin thang 0 do). + = trai.
static const float TOF_ANGLE_DEG[4] = {35.43f, 10.0f, -10.0f, -35.43f};  // J8 trai cheo, J9 trai 10, J10 phai 10, J11 phai cheo
static const float TOF_ZERO_MM[4]   = {25.0f, 25.0f, 25.0f, 25.0f};
#ifndef TOF_HALF_FOV_DEG
#define TOF_HALF_FOV_DEG      12.5f       // nua non VL53L0X (25 do): vat co the nam bat ky dau tren cung
#endif

// 1 sau khi da DO va DIEN so that cho 2 muc tren. 0: V3 chi DANH GIA + GHI LOG quyet dinh, roi giam toc va
// DUNG truoc vat (khong tu danh lai) - an toan khi hinh hoc con la gia dinh.
#ifndef GEOM_MEASURED
#define GEOM_MEASURED         0
#endif
#ifndef V4_AUTO_STEER
#define V4_AUTO_STEER         1               // 30/11: tu danh lai BAT mac dinh (hinh hoc xe van la so GIA DINH: GEOM_MARGIN_MM cong them khe ho
                                              // khi GEOM_MEASURED = 0). -DV4_AUTO_STEER=0: LOG_ONLY (chi ghi, giu xe truoc vat)
#endif
#define GEOM_MARGIN_MM        (GEOM_MEASURED ? 0.0f : 15.0f)   // hinh hoc chua do: can them khe ho

// =====================================================================================================
//   V3: QUYET DINH NE (y tuong Navigator cua Micromouse: chi vat KHONG co trong map moi la vat la,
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
// ================ V3.1 (30/11): KHONG DUNG HAN - thi that dua tay vao xe dang chay bi tru diem rat nang ================
#define HOLD_RELAX_MS         1500        // giu xe truoc vat (chua co cung / thieu du lieu) qua muc nay: thu khe ho nho hon (HOLD_GAP_MM)
#define HOLD_GAP_MM           8.0f        // khe ho toi thieu sau khi het HOLD_RELAX_MS (bo qua GEOM_MARGIN_MM, KNOWN_GAP, PASS_GAP)
#define CLOSE_RELEASE_MM      15          // tia thang < BLOCK_MM: giu xe cho toi khi > BLOCK_MM + muc nay
#define TOF_STALE_SLOW_MS     300         // 2 cam bien thang mat mau qua muc nay: chay cham STALE_SPEED
#define TOF_STALE_STOP_MS     1500        // ... qua muc nay (cam bien chet that): dung han
#define STALE_SPEED           0.35f
// ================ V3 (30/11): VUNG CANH GIAC (tu T14), NHIN XA, DOI TUYEN ================
#define VIG_FROM_X_MM         900.0f      // tuyen chinh: tu cho x sa ban >= muc nay (gan T12 / T14) xe CANH GIAC
#define VIG_SPEED             0.53f        // V5_SPEED: x 1500/1700 -> cung toc do tuyet doi nhu V5 (V5: 0.6f) // toc do trong vung canh giac = muc nay x toc do chay (ngoai vung: giu toc do, hop trong map khong ha toc)
#define VIG_EVAL_MM           800         // trong vung: vat la chan tuyen cach dau xe <= muc nay: bat dau danh gia (ngoai vung: EVAL_MM)
#define VIG_COMMIT_MM         320         // trong vung: om cua som hon cho muot (ngoai vung: COMMIT_MM)
#define VIG_CONFIRM_MM        600.0f      // trong vung: so do vat la <= muc nay thanh diem vat (ngoai vung: CONFIRM_RANGE_MM)
#define VIG_EVIDENCE_MM       1000.0f     // trong vung: so do xa hon khong ghi vao bo nho vat (ngoai vung: EVIDENCE_MAX_MM)
#ifndef LOC_ENABLE
#define LOC_ENABLE            0           // V6: TAT (khong co so do ToF). V5: dinh vi nhe theo map + dat 0 cam bien o START BAT mac dinh (V4 ne da chay kha tren xe voi LOC bat)
#endif                                    // Log 2/12: khong dat 0 thi LOC keo vi tri theo lech ~25 mm cua cam bien -> xe bi hut ve phia hop 2 ben (quet T5, T12, vung cam).
                                          // Mo phong (so do doc dai hon that 25 mm): LOC khong dat 0 -> luot chuan cham T14, 55 / 133; dat 0 + LOC ca lo trinh 103 / 133; tat LOC 96 / 133.
#ifndef LOC_GATE_MM
#define LOC_GATE_MM           60.0f       // chi dung so do lech map <= muc nay (xa hon = vat la / hop khac, khong dung)
#endif
#define LOC_RANGE_MM          900.0f      // chi dung hop cach cam bien <= muc nay
#ifndef LOC_GAIN
#define LOC_GAIN              0.12f       // moi mau: keo (dx, dy) 12 % do lech (V3: 15 %)
#endif
#ifndef LOC_MAX_MM
#define LOC_MAX_MM            105.0f      // dich toi da (V3: 120)
#endif
#ifndef GAIN_SPEED_CAP
#define GAIN_SPEED_CAP        1500.0f     // he so khuech dai bo lai tinh theo toc do toi da muc nay (CPS): chong dao dong / rung o toc do cao
#endif
#ifndef WHEEL_CAP_CPS
#define WHEEL_CAP_CPS         2050.0f     // V5_SPEED: TARGET_L + 350 (V5: 1850)
// banh ngoai muon qua muc nay: ha ca 2 banh giu ti le (PWM_MAX 130 khong ra 2600 CPS khi pin yeu)
#endif
#ifndef KNOWN_SLOW
#define KNOWN_SLOW            0.485f       // V5_SPEED: x 1500/1700 -> cung toc do tuyet doi nhu V5 (V5: 0.55f) // hop trong map phia truoc < TOF_SLOW_MM: ha toc toi muc nay (vat la: AVOID_SPEED)
#endif
// ================ V3.2 (30/11): NE NHE bang 4 tia rieng (T1..T13 va ca doan cuoi) ================
// Doc log chay that 30/11: so do khop map +-10..25 mm, xe lech trai tuyen 20..50 mm, suot T5 (J8 22 mm), T11 (J8 7 mm), goc T15 (J8 / J9 50 mm).
// Tia gan hop -> doi muc lech ngang cua tuyen (yTarget) vai chuc mm, tu tu (NUDGE_RATE_MMPS): ben trai gan -> sang phai, ben phai gan -> sang trai,
// 2 ben bang nhau -> di giua. Khong bao gio lech vao hop map / vung cam (cho lech tinh theo map: NUDGE_MAP_GAP_MM). -DNUDGE_ENABLE=0: tat.
#ifndef NUDGE_ENABLE
#define NUDGE_ENABLE          1           // V5: BAT (khong dung + ne nhe bang 4 tia: mo phong NO_STOP: cham hop + vung cam 163 -> 129 / 266 luot co sai so; V4 ne cu tat vi flash)
#endif
#ifndef NUDGE_IN_VIGIL
#define NUDGE_IN_VIGIL        0           // 1: cung ne nhe trong vung canh giac (x sa ban >= 900, T12..T17); 0: tat (xe giu dung tuyen, doi tuyen / ne vat la tinh toan rieng)
#endif
#ifndef NUDGE_ON_DETOUR
#define NUDGE_ON_DETOUR       0           // 1: cung ne nhe khi dang chay tuyen du phong R1..R4 (mac dinh TAT: mo phong cho thay lech them lam xe quet T14 / T15)
#endif
#ifndef NUDGE_MAX_MM
#define NUDGE_MAX_MM          20.0f       // lech ngang toi da khoi tuyen (mm)
#endif
#ifndef NUDGE_RATE_MMPS
#define NUDGE_RATE_MMPS       120.0f      // toc do doi lech ngang toi da (mm / s): 30 mm trong 0,25 s
#endif
#ifndef NUDGE_DIAG_MM
#define NUDGE_DIAG_MM         140.0f      // J8 / J11: so do < muc nay bat dau day (ap luc 0 ...
#endif
#ifndef NUDGE_DIAG_FULL_MM
#define NUDGE_DIAG_FULL_MM    40.0f       // ... 1 khi so do <= muc nay)
#endif
#ifndef NUDGE_STRAIGHT_MM
#define NUDGE_STRAIGHT_MM     200.0f      // J9 / J10 (nhin thang): bat dau day
#endif
#ifndef NUDGE_STRAIGHT_FULL_MM
#define NUDGE_STRAIGHT_FULL_MM 70.0f
#endif
#ifndef ZONE_A_TOL_MM
#define ZONE_A_TOL_MM         120.0f      // V5: vung T1..T13: so do ngan hon du kien toi muc nay van la hop trong map (xe dat lech / hop lech); ngan hon nua = vat la that
#endif
#ifndef ZONE_A_NEAR_MM
#define ZONE_A_NEAR_MM        140.0f      // V5: vung T1..T13: diem do cach hop / vung cam / bien san < muc nay cung la hop trong map (hop that lech, xe lech); xa hon moi la vat la
#endif
#ifndef ZONE_A_REACTIVE
#define ZONE_A_REACTIVE       1           // 1: truoc vung canh giac (T1..T13) moi so do coi la hop trong map: chi ne nhe, khong danh gia cung ne / NO_ROOM
#endif
#ifndef NUDGE_STRAIGHT_W
#define NUDGE_STRAIGHT_W      1.0f        // trong so tia thang (J9 / J10) so voi tia cheo
#endif
#ifndef NUDGE_MAP_GAP_MM
#define NUDGE_MAP_GAP_MM      8.0f        // lech ngang khong lam than xe cach hop map / vung cam < muc nay
#endif
#define NUDGE_LOOK_PTS        4           // kiem cho lech tai diem tuyen hien tai va diem truoc xe nay x 20 mm
#define NUDGE_ROOM_STEP_MM    6.0f
#define NUDGE_LOG_MM          12.0f       // ghi su kien NUDGE khi lech >= muc nay (toi da 1 lan / 0,7 s)
#ifndef GOAL_EXTRA_MM
#define GOAL_EXTRA_MM         70.0f       // V4: xe chay them nhieu mm sau diem cuoi lo trinh roi moi dung (mo phong: tam xe dung ~ y -58, duoi xe 50 mm -> CA THAN XE qua vach)
#endif                                    // (log 1/12: xe dung khi tam toi vach, than con de len vach). Tuong / mep ban sau vach o ~y -148: mui xe dung cach ~20 mm
#ifndef END_OBJ_IGNORE_MM
#define END_OBJ_IGNORE_MM     35.0f       // V4 tich hop ne: vat co MAT TRUOC nam SAU vach it nhat muc nay (mm) = khong lien quan (khong ne / doi tuyen / giu xe de ne): xe chay toi cach vat END_STOP_MM roi GOAL.
                                          // Log 2/12: vat nguoi dung o y -41..-85: V4 (nguong = vach + 85) khi thi bo qua khi thi khong -> OBS / OBS_GONE chap chon, doi tuyen R2 nham, hoac DECIDE NO_ROOM dung o mui qua vach 32 mm
#endif
#ifndef END_ZONE_MM
#define END_ZONE_MM           150.0f      // vung cuoi: tu diem cuoi lo trinh lui ve truoc muc nay (mui xe cach vach ~220 mm)
#endif
#ifndef END_STOP_MM
#define END_STOP_MM           20.0f       // trong vung cuoi: giu xe khi vat phia truoc cach mui xe < muc nay (ngoai vung: KNOWN_BLOCK_MM 45 / BLOCK_MM 90)
#endif
#ifndef END_PAST_MM
#define END_PAST_MM           55.0f       // giu xe trong vung cuoi ma tam xe da toi <= muc nay truoc diem cuoi (mui xe da qua vach >= 15 mm = 70 - 55): coi la toi dich (GOAL).
                                          // V4: 25 (mui qua 45 mm): vat nguoi dung o y -69 giu xe o mui qua 32 mm, DECIDE NO_ROOM mai mai, khong ve dich (log 2/12)
#endif
#ifndef START_CAL
#define START_CAL             1           // V4: dat 0 so do cam bien luc dung o START (calibrateStart): tru lech ~25 mm doc thay trong log that 2/12
#endif
#ifndef START_CAL_MAX_MM
#define START_CAL_MAX_MM      60.0f       // tia nao lech map hon muc nay luc START (vat la, tay nguoi): bo qua tia do
#endif
#ifndef LOC_UNTIL_S_MM
#define LOC_UNTIL_S_MM        0.0f        // V4: > 0 = dinh vi nhe chi chay o doan dau lo trinh (s < muc nay, T1..T3) roi dong bang; 0 = chay ca lo trinh (mo phong: ca lo trinh + dat 0 o START tot nhat 103 / 133, doan dau 74 / 133, tat LOC 96 / 133)
#endif
#ifndef ESC_TURN
#define ESC_TURN              1           // V4: giu xe vi hop trong map o goc truoc mui + tuyen re ra xa hop: bo cham, re gat thay vi dung han (log 2/12: dung o T11)
#endif
// V4: he so "nhin truoc khuc cua" khi bam TUYEN CHINH (hWant += FF_STRAIGHT x goc re cua tuyen trong REJOIN_LOOKAHEAD_MM). V3 = 0,5.
// Log chay that 1/12-2/12 (757 mau, 6 luot): xe CAT VAO PHIA TRONG khuc cua 14-28 mm o cua R ~250-300 mm (cua truoc T11, cua sau T12 sat vung cam, cua giua T3 / T5).
// Giai thich: bo lai la P theo huong (HOLD_GAIN), can lech huong 2250 / R do (R mm) de ban kinh dung, ma 0,5 x goc re cho 4000 / R do -> thua, phai bu bang lech ngang vao trong.
// V4 TICH HOP NE: 0,3 (V4 = 0,5) KET HOP voi DIFF_COMP / YAW_LEAD ben duoi. Lan nap 2/12 chi doi FF 0,3 (khong bu): khong tot hon vi bo lai khi do chi con ~55 % do loi; sau khi do mo hinh xe that tu log (xem DIFF_COMP)
// va quet tham so tren mo hinh do duoc, bo (DIFF_COMP 1,6, YAW_LEAD 0,45 s, HOLD_GAIN 10, FF 0,3) cho: sai so bam tuyen RMS 7,7 -> 4,5 mm, toi da 26 -> 12 mm; 133 luot co sai so: cham hop 128 -> 85, vung cam 19 -> 8;
// test host / detour qua tren CA mo hinh ly tuong va mo hinh xe that (V4 cu khong qua tren mo hinh xe that).
#ifndef FF_STRAIGHT
#define FF_STRAIGHT           0.3f
#endif
// 2/12 hoc tu 9 luot day tay ne 1 vat (T3): nguoi day LECH VUA DU (56-86 mm khi xuat phat gan mep) va chon phia MEP GAN; xe lech 150-200 mm va hay chon phia trai mac dinh.
// 2 thu nghiem duoi day KHONG cho loi ich do duoc (xe chi co 2 tia thang hinh non +-12,5 do: vat nam lech ngay truoc mui thi khong phan biet duoc mep nao gan hon, "can" tinh tu bang chung
// doi xung) nen TAT mac dinh; giu lai de thu khi co them bang chung canh (J8 / J11): LANE_FIT 1: lan ne = can + LANE_EXTRA_MM (toi thieu LANE_MIN_MM) thay vi max(can, hugWidth);
// TIE_NEED 1: ca 2 cung deu kha thi + hai phia "can" chenh >= TIE_NEED_MM -> chon phia lech it hon (thay vi khe lon hon).
// V4 TICH HOP NE (yeu cau nguoi dung 2/12): moi hop T co PHIA NE UU TIEN (xa hop do: T1 -> phai, T3 / T9 / T12 -> trai ...; bang tinh tu hinh hoc tuyen trong v6_route.h). Khi vat la nam gan hop T
// (<= SIDE_PREF_REACH_MM doc tuyen) va ca 2 cung deu kha thi -> chon phia uu tien NGAY (khong cho mau moi, khong chon theo khe lon hon). Vat gan T14..T17 van co the doi tuyen (R1..R4) khi het cho.
#ifndef SIDE_PREF
#define SIDE_PREF             1
#endif
#define SIDE_PREF_REACH_MM    400.0f

// V4 TICH HOP NE (2/12): MO HINH XE DO TU LOG THAT (1314 mau, 11 luot, ARX): lenh chenh toc do 2 banh -> chenh thuc co DO TRE ~0,22 s va HE SO TINH chi ~0,5-0,66 (ne 0,49 / V4 0,66; pin yeu hon -> thap hon),
// gyro = 1,0 x chenh banh thuc (hinh hoc dung, TRACK 90 dung). Nghia la bo lai P chi co ~55 % do loi thiet ke, ban kinh cua nho nhat thuc ~200-240 mm (thiet ke 100-150): cua gat (T11: R ~100 mm) luon troi ra ngoai.
// DIFF_COMP: nhan chenh toc do 2 banh khi BAM TUYEN (Mode::Straight) voi he so nay de bu (1,0 = V4). YAW_LEAD: bo loc DU BAO huong (tru toc do quay da loc x YAW_LEAD_S giay khoi sai so huong) chong troi do tre.
#ifndef LOC_FROM_S_MM
#define LOC_FROM_S_MM         60.0f
#endif
#ifndef DIFF_COMP
#define DIFF_COMP             1.6f
#endif
#ifndef YAW_LEAD_ON
#define YAW_LEAD_ON           1
#endif
#ifndef YAW_LEAD_S
#define YAW_LEAD_S            0.45f
#endif
#ifndef YAW_LEAD_TAU_S
#define YAW_LEAD_TAU_S        0.08f
#endif

// TU THICH NGHI he so bu (ADAPT_COMP 1): xe tu uoc luong he so tinh G cua banh trong luc chay = toc do quay gyro / lenh chenh toc do 2 banh (da tre TAU_P_S, loc TAU_A_S), chi khi bam tuyen va quay du manh (|u| > ADAPT_U_MIN),
// cap nhat cham (TAU_G_S) va chan [ADAPT_G_MIN, ADAPT_G_MAX]; he so bu = ADAPT_TARGET / G (chan [COMP_MIN, COMP_MAX]). Pin / san khac -> khong can chinh lai. 0 = dung DIFF_COMP co dinh.
#ifndef ADAPT_COMP
#define ADAPT_COMP            1
#endif
#ifndef ADAPT_G0
#define ADAPT_G0              0.55f       // G ban dau (do tu log that 2/12: 0,49 - 0,66)
#endif
#ifndef ADAPT_TARGET
#define ADAPT_TARGET          0.88f       // muc tieu G x he so bu (1,6 x 0,55 = 0,88: hoi non hon 1 cho an toan)
#endif
#define ADAPT_G_MIN           0.30f
#define ADAPT_G_MAX           1.20f
#define COMP_MIN              1.0f
#define COMP_MAX              2.2f
#define ADAPT_U_MIN           0.30f       // rad/s: lenh quay (da loc) toi thieu de cap nhat
#define TAU_P_S               0.22f       // do tre banh (log that)
#define TAU_A_S               0.60f
#define TAU_G_S               2.50f

// V5 KHONG DUNG (NO_STOP 1): xe CHI dung khi toi dich hoac khi LOI XE (mat cam bien thang qua TOF_STALE_STOP_MS, banh ket STALL, mat encoder / gyro), KHONG dung / giu xe vi vat can (yeu cau nguoi dung 2/12).
// Bi chan (TOO_CLOSE / NO_ROOM / NO_SIDE_DATA): bo cham CREEP_CPS va quay ra ben THOANG hon (ESC); het cung ne va vat cach mui <= FORCE_DIST_MM: ne CUONG BUC phia tot hon (FORCED).
#ifndef NO_STOP
#define NO_STOP               1
#endif
#define CREEP_CPS             300.0f      // toc do toi thieu khi bi chan (DECIDE khong con phanh toi 0)
#define FORCE_MIN_SCORE_MM    30.0f       // chi ne cuong buc khi 1 ben da danh gia thieu khe <= muc nay so voi yeu cau
#define FORCE_DIST_MM         140.0f      // het cung kha thi ma vat da cach mui <= muc nay: ne cuong buc (cung COMMIT_MM 180: danh gia con thoi gian thu khe nho hon RELAX)

#ifndef LANE_FIT
#define LANE_FIT              0
#endif
#define LANE_EXTRA_MM         20.0f
#define LANE_MIN_MM           70.0f
#ifndef TIE_NEED
#define TIE_NEED              0
#endif
#define TIE_NEED_MM           25.0f
#define ESC_SPEED_CPS         300.0f      // toc do bo (CPS) khi re gat
#define ESC_ERR_DEG           6.0f        // chi khi tuyen muon re >= muc nay (do) ra xa hop
#define ESC_MIN_MM            12.0f       // tia thang con < muc nay: van giu han
#define ESCAPE_MS             800         // giu xe qua muc nay (vung canh giac): tu thoat bang tuyen du phong
#define ESCAPE_GRACE_MS       1200        // sau khi thoat: khong giu lai vi tia thang sat vat trong khoang nay (xe di cham ra xa)
#define DETOUR_MAX            2           // so lan doi tuyen toi da moi luot
#define DET_EVAL_MS           50          // kiem tra "vat chan tuyen -> doi tuyen" toi da moi chu ky nay
#define DETOUR_LOOK_MM        900.0f      // vat chan tuyen = bang chung vat la trong hanh lang than xe, phia truoc <= muc nay (tu dau xe)
#define DETOUR_KNOWN_GAP_MM   5.0f        // doan noi xe -> dinh re nhanh phai cach hop map / vung cam >= muc nay (tuyen chinh o cua hanh lang chi ~ 6-14 mm)
#define DETOUR_MAXP           16          // so dinh toi da cua 1 tuyen du phong (+ vi tri xe)
#define DETOUR_JOIN_MM        40.0f       // dinh re nhanh phai nam truoc xe it nhat muc nay (lech huong <= 60 do)
#define DETOUR_EXTRA_MM       10.0f       // khe ho them khi chon tuyen du phong (cong nua be rong xe + yeu cau khe)
#define HOLD_MAX_DETOUR       0.45f       // di tuyen du phong: bu huong toi da (ban kinh cong ~ 45 / muc nay = 100 mm; thuong 0,3 -> 150 mm)
#ifndef ROLL_LAG_S
#define ROLL_LAG_S            0.12f       // du doan: banh tre bay nhieu giay (PI + DUTY_RISE)
#endif
#define ROLL_BUDGET           250         // toi da bay nhieu phep kiem tra khe ho / buoc dieu khien (Blue Pill khong FPU; uoc tinh
                                          // ~12 us / phep -> ~3 ms / buoc 10 ms). Du doan dai hon: lam tiep o buoc sau
// V3 KHONG co doan lui / thu lai (REVERSE / RETRY cua ban cu): chon sai phia / qua gan -> dung han TOO_CLOSE.
