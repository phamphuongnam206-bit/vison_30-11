// dieu_khien_web.cpp: lai xe tu trang web tools/web/dieu_khien.html (W A S D) va xem cam bien.
//
// 2 che do (chon tren web):
//   DRIVE: lai bang W A S D. W/S di thang (gyro giu huong, bu motor yeu), A/D xoay tai cho,
//          W+A / W+D vua di vua re. Nha phim la xe dung. Mat lenh 0,4 s cung tu dung.
//   HAND : motor tat han (STBY = LOW). Day / xoay xe bang tay de xem encoder, gyro, VL53.
// Ca 2 che do deu gui len web 5 lan/giay: vi tri xe tu tinh, 2 encoder, MPU6050, 4 VL53L0X, PWM.
// An toan: ToF (navigation/tof_filter.h): median 3 mau tung cam bien, chan tien khi 2 mau moi lien tiep < BLOCK_* (1 mau < TOF_NEAR_MM
//          chan ngay), giam toc khi vat < TOF_SLOW_MM (#RC flags BLOCK / SLOW); -1 / -2 khong phai duong trong;
//          banh duoc cap PWM ma khong quay 0,8 s thi dung han (STALL), nha phim de mo lai;
//          vong lap bi treo > 100 ms thi SysTick cat STBY.
// DKW_NO_LOCK 1 (env dieu_khien_web, 1/12/2026, yeu cau nguoi dung "lenh web chi phoi het, khong khoa banh"):
//          BO chan tien / giam toc vi ToF (VL53 van doc + gui web), BO khoa STALL, lenh lai luc dang CALIB -> chay ngay
//          (huong tu encoder, tu do lai gyro khi xe dung yen 1,5 s). GIU: mat lenh > DEADMAN_MS thi dung (nha phim / rot BLE),
//          SysTick cat STBY khi vong lap treo. -DDKW_NO_LOCK=0 = ban cu (co khoa).
//
// Nap: menu 1_NAP_CODE_XE.bat (muc 2) hoac pio run -e dieu_khien_web -t upload.
// Baud: platformio.ini [uart] baud (UT_BAUD), giong module Bluetooth BLE.
// Universal Telemetry: #HELLO,DIEU_KHIEN_WEB,... luc khoi dong, #ID moi 2 s, $ID -> #ID.
// Lenh (moi lenh 1 dong): $D,<tien -1/0/1>,<re -1/0/1 (+ la trai)>  $MODE,DRIVE|HAND
//   $SPEED,<CPS 200..1500>  $STOP  $ZERO (ve START)  $CALIB (do lai gyro, xe dung yen)  $PING
// Gui len: #RC,ms,mode,x,y,yaw*10,encL,encR,cpsL,cpsR,gyro*10,pwmL,pwmR,r0,r1,r2,r3,tgtL,tgtR,flags
//   rI = mm, -1 khong thay vat, -2 cam bien hong.
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "static_route/telemetry.h"
#include "navigation/range_sensors.h"
#include "navigation/tof_filter.h"
#define UT_EXTERNAL_SINK   // UT dung chung hang doi tx cua file nay (utSink o cuoi file)
#define UT_MAX_META 0      // so lieu da nam trong #RC (Web tu giai ma)
#include "telemetry/universal_telemetry.h"

#ifndef WEB_BAUD
#define WEB_BAUD UT_BAUD   // platformio.ini [uart] baud (trung tam)
#endif
#ifndef DKW_NO_LOCK
#define DKW_NO_LOCK 0      // 1: khong khoa banh (xem dau file); env dieu_khien_web dat 1
#endif
#ifndef WEB_SEND_MS
#define WEB_SEND_MS 200    // 5 lan/giay: vua suc BLE
#endif

namespace Web {
constexpr float Pi = 3.14159265f, Rad = Pi/180.0f;
#include "navigation/wheel_calibration.h"
#include "navigation/board_pins.h"
uint8_t mpu = 0;
#include "navigation/encoder_imu.h"
using StaticRoute::TxQueue;
using StaticRoute::Decimal;

float bound(float v, float lo, float hi) { return fmaxf(lo, fminf(hi, v)); }
float wrap(float a) { while (a > Pi) a -= 2*Pi; while (a < -Pi) a += 2*Pi; return a; }

// ---- settings ----
constexpr float StartX = 300, StartY = -65, StartH = 90*Rad;  // START of include/map_config.h
// PWM toi da va toc do tang PWM: tang cham de motor khong keo dong dot ngot lam sut nguon
// (sut nguon = module Bluetooth mat ket noi hoac STM32 khoi dong lai).
// PI rieng tung banh + toc do dich rieng (tinh chinh 29/11): 600 / 548 CPS = cung ~99 mm/s
// (banh trai 6,040 xung/mm, phai 5,520). Day la mac dinh luc bat xe; MOI thong so ben duoi sua duoc luc chay
// tu web (dieu_khien.html, khung Tinh chinh): $SET,<TEN>,<so> (RAM: tat xe la mat, web tu gui lai), $GET, $DEFAULTS.
// $SPEED,<cps> = TARGET_L, TARGET_R doi theo cung ti le.
constexpr float DefKpL = 0.018f, DefKiL = 0.082f;   // da tune tren web 29/11
constexpr float DefKpR = 0.018f, DefKiR = 0.081f;
constexpr float DefTargetL = 600.0f, DefTargetR = 548.0f;
float kp[2] = {DefKpL, DefKpR}, ki[2] = {DefKiL, DefKiR};
float iMax = 40;                                    // I_MAX: tran phan tich phan (PWM)
float ff[2] = {1, 1};                               // FF_L / FF_R: nhan bang PWM tien tiep (feedforward)
float speedCps = DefTargetL, targetR = DefTargetR;  // TARGET_L / TARGET_R (CPS khi di thang)
float cpm[2] = {CountsPerMm[0], CountsPerMm[1]};    // CPM_L / CPM_R xung/mm (vi tri xe)
float rampCps = 1500;                               // RAMP: doi toc do dich toi da CPS/s (khoi dong / dung em)
float pivotCps = 360;                               // PIVOT_CPS: banh khi xoay tai cho (A/D), <= 0,8 x TARGET_L
float arcInner = 0.35f;                             // ARC_INNER: banh trong / banh ngoai khi vua di vua re
// PWM toi da va toc do tang PWM: tang cham de motor khong keo dong dot ngot lam sut nguon
// (sut nguon = module Bluetooth mat ket noi hoac STM32 khoi dong lai).
float pwmMax = 130, dutyRise = 120, dutyFall = 400; // PWM_MAX (0..255), DUTY_RISE / DUTY_FALL (PWM/s)
float holdGain = 8.0f;                              // HOLD_GAIN: CPS moi do lech huong khi di thang (gyro giu huong)
float holdMax = 0.3f;                               // HOLD_MAX: bu huong toi da = phan cua toc do
float trackMm = Track;                              // TRACK_MM: khoang cach 2 banh (huong tu encoder khi mat gyro)
float blockMm = 180;                                // BLOCK_MM: cong tac chung chan tien (0 = tat); nguong that = BLOCK_* tung cam bien
Tof::Config tofCfg;                                 // BLOCK_L_DIAG/L/R/R_DIAG, HYSTERESIS_MM, TOF_*: xem navigation/tof_filter.h
float tofLog = 0;                                   // TOF_LOG: 1 = gui #TOF (RAW, FILTERED, STATUS, AGE_MS) 3 lan/giay
float stallPwm = 45, stallMs = 800;                 // STALL_PWM / STALL_MS: co PWM ma banh dung qua lau -> dung
float deadmanMs = 400;                              // DEADMAN_MS: mat lenh lai qua lau -> xe tu dung
constexpr uint32_t ControlMs = 10;

// Forward steady-state PWM (bench, from test_static_route.cpp); reverse uses the same table.
float feedforward(unsigned i, float cps) {
    const float c[] = {0, 200, 400, 700, 2000};
    const float pl[] = {0, 12.5f, 16.5f, 25.5f, 63.5f}, pr[] = {0, 15.5f, 20.5f, 29.5f, 67.5f};
    const float *p = i ? pr : pl;
    for (unsigned k = 1; k < 5; ++k)
        if (cps <= c[k]) return p[k-1] + (p[k]-p[k-1])*(cps-c[k-1])/(c[k]-c[k-1]);
    return p[4] + (p[4]-p[3])*(cps-c[4])/(c[4]-c[3]);
}

enum class Mode : uint8_t { Calib, Drive, Hand };
Mode mode = Mode::Calib;
TxQueue tx;

struct Wheel {
    float cps = 0, target = 0, ramp = 0, integral = 0, duty = 0;
    int applied = 0, dir = 0;
    uint32_t lastTick = 0;
    void stop() { target = ramp = integral = duty = 0; applied = dir = 0; }
    int output(unsigned i, float dt, uint32_t now) {
        ramp += bound(target-ramp, -rampCps*dt, rampCps*dt);
        if (fabsf(ramp) < 20 && fabsf(target) < 1) { integral = duty = 0; applied = dir = 0; lastTick = now; return 0; }
        const int sign = ramp > 0 ? 1 : -1;
        if (dir != sign) { dir = sign; integral = 0; duty = 0; lastTick = now; }
        const float mag = fabsf(ramp), err = mag - sign*cps;
        integral = bound(integral + ki[i]*err*dt, -iMax, iMax);
        const float want = ff[i]*feedforward(i, mag) + kp[i]*err + integral;
        duty = bound(want, fmaxf(0, duty-dutyFall*dt), fminf(pwmMax, duty+dutyRise*dt));
        applied = sign*int(lroundf(duty));
        return applied;
    }
} wheels[2];

// ---- state ----
float gyroBias = 0, yawRate = 0, x = StartX, y = StartY, h = StartH, hold = StartH;
int32_t encTotal[2]{};
uint16_t prevCount[2]{};
int cmdFwd = 0, cmdTurn = 0;
uint32_t cmdAt = 0, lastControl = 0, sendAt = 0;
uint32_t gyroAt = 0, calibAt = 0, imuFixAt = 0;  // mau MPU moi nhat, luc bat dau CALIB, lan cuu MPU gan nhat
bool gyroOk = false, imuReset = false, imuLost = false;
bool stallLatched = false, blocked = false;
const char *note = "CALIB";

// ---- motors (same wiring as test_static_route.cpp) ----
volatile bool armed = false;
volatile uint32_t guardAt = 0;
int lastSign[2]{};
extern "C" void HAL_SYSTICK_Callback(void) {
    if (armed && HAL_GetTick()-guardAt > 100) { GPIOB->BRR = 1U; armed = false; }  // STBY low
}
void cutDrive() {
    GPIOB->BRR = 1U; armed = false;
    analogWrite(Pwm[0], 0); analogWrite(Pwm[1], 0);
    lastSign[0] = lastSign[1] = 0;
}
void writeMotors(int l, int r, uint32_t now) {
    if (!l && !r) { cutDrive(); return; }
    const int d[] = {l, r};
    for (int i = 0; i < 2; ++i) {
        const int s = (d[i] > 0) - (d[i] < 0);
        if (s != lastSign[i]) analogWrite(Pwm[i], 0);
        lastSign[i] = s;
        const bool high1 = d[i] && ((d[i] > 0) == (i == 1));
        digitalWrite(In1[i], high1 ? HIGH : LOW);
        digitalWrite(In2[i], d[i] && !high1 ? HIGH : LOW);
        analogWrite(Pwm[i], abs(d[i]));
    }
    guardAt = now; armed = true;
    digitalWrite(PB0, HIGH);
}
void stopAll() { for (auto &w : wheels) w.stop(); cutDrive(); }

// ---- gyro ----
bool readGyro(float &dps) {
    uint8_t data[16]{};
    if (!readRegs(Wire, mpu, 0x3a, data, sizeof(data)) || !(data[0] & 1U)) return false;
    dps = int16_t((uint16_t(data[13]) << 8) | data[14])/131.0f;
    return true;
}
// MPU im lang > 300 ms: xen ke reset han (0x6B=0x80) va cau hinh lai, 200 ms/lan, o MOI che do.
// (Sut nguon khi motor chay lam MPU tu khoi dong lai o che do ngu -> khong con mau moi.)
// initImu() do khong thay MPU thi de mpu = 0x6A: khi do reset ca 0x68 va 0x69.
void reviveImu(uint32_t now) {
    if (now-gyroAt <= 300 || now-imuFixAt < 200) return;
    imuFixAt = now; imuReset = !imuReset;
    if (!imuReset) { if (initImu()) writeReg(Wire, mpu, 0x38, 1); }
    else if (mpu == 0x68 || mpu == 0x69) writeReg(Wire, mpu, 0x6b, 0x80);
    else { writeReg(Wire, 0x68, 0x6b, 0x80); writeReg(Wire, 0x69, 0x6b, 0x80); }
}
struct Bias {  // 1.5 s still -> bias; any movement starts over
    unsigned n = 0; float sum = 0, lo = 0, hi = 0;
    bool sample(float raw, bool moved) {
        if (moved || fabsf(raw) > 8) { n = 0; return false; }
        if (!n) { sum = 0; lo = hi = raw; }
        lo = fminf(lo, raw); hi = fmaxf(hi, raw);
        if (hi-lo > 1.8f) { n = 0; return false; }
        sum += raw;
        if (++n < 150) return false;
        gyroBias = sum/n; n = 0;
        return true;
    }
} bias;

int16_t delta16(uint16_t a, uint16_t b) { return int16_t(uint16_t(a-b)); }
int toInt(const char *p) {  // small atoi
    int sign = 1, v = 0;
    if (*p == '-') { sign = -1; ++p; } else if (*p == '+') ++p;
    while (*p >= '0' && *p <= '9') v = v*10 + (*p++ - '0');
    return sign*v;
}
int rangeOf(unsigned i, uint32_t now) {
    if (!(RangeSensors::readyMask() & (1U << i))) return -2;
    const RangeSensors::Reading &r = RangeSensors::get(i);
    return RangeSensors::fresh(i, now) && r.mm != RangeSensors::NoTarget ? int(r.mm) : -1;
}
Tof::Sensor tofS[Tof::Count];
float slowF = 1;
void updateTof(uint32_t now) {
    for (unsigned i = 0; i < Tof::Count; ++i) {
        const RangeSensors::Reading &r = RangeSensors::get(i);
        tofS[i].update(tofCfg, i, (RangeSensors::readyMask() & (1U << i)) != 0, r.mm, r.at, RangeSensors::NoTarget);
    }
    slowF = Tof::slowFactor(tofCfg, tofS, now);
}
void tofReset() { for (auto &t : tofS) { t.reset(); t.have = false; } slowF = 1; }
const char *modeName() { return mode == Mode::Drive ? "DRIVE" : mode == Mode::Hand ? "HAND" : "CALIB"; }

// ---- driving: W A S D -> wheel targets ----
void setTargets(uint32_t now) {
    if (mode != Mode::Drive || stallLatched || now-cmdAt > deadmanMs) { wheels[0].target = wheels[1].target = 0; hold = h; return; }
    int fwd = cmdFwd;
#if !DKW_NO_LOCK
    blocked = fwd > 0 && blockMm > 0 && Tof::blockAhead(tofCfg, tofS, cmdTurn);
    if (blocked) fwd = 0;
#endif
    float l = 0, r = 0;
    // banh phai: TARGET_R/TARGET_L (600 -> 548 CPS, gan RIGHT_RATIO 5,520/6,040 = 0,91391)
    const float v = speedCps, kr = targetR/speedCps;
    if (fwd && !cmdTurn) {                        // straight: gyro holds the heading
        const float err = wrap(hold-h)/Rad;         // + : car turned right, steer left
        const float diff = bound(holdGain*err*(v/400.0f), -holdMax*v, holdMax*v);
        l = fwd*v - diff; r = fwd*v*kr + diff*kr;
    } else if (fwd) {                             // arc: inner wheel slower
        const float in = fwd*v*arcInner, out = fwd*v;
        l = cmdTurn > 0 ? in : out; r = (cmdTurn > 0 ? out : in)*kr;
        hold = h;
    } else if (cmdTurn) {                         // pivot in place, + = left
        const float p = fminf(0.8f*v, pivotCps);
        l = -cmdTurn*p; r = cmdTurn*p*kr;
        hold = h;
    } else hold = h;
#if !DKW_NO_LOCK
    if (fwd > 0 && slowF < 1) { l *= slowF; r *= slowF; }  // vat o gan (TOF_SLOW_MM): giam toc dan, khong doi toc do goc
#endif
    wheels[0].target = l; wheels[1].target = r;
}

void send(uint32_t now) {
    char line[200];
    snprintf(line, sizeof(line), "#RC,%lu,%s,%ld,%ld,%ld,%ld,%ld,%d,%d,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%s\r\n",
             (unsigned long)now, modeName(), lroundf(x), lroundf(y), lroundf(h/Rad*10),
             (long)encTotal[0], (long)encTotal[1], int(lroundf(wheels[0].cps)), int(lroundf(wheels[1].cps)),
             lroundf(yawRate/Rad*10), wheels[0].applied, wheels[1].applied,
             rangeOf(0, now), rangeOf(1, now), rangeOf(2, now), rangeOf(3, now),
             int(lroundf(wheels[0].ramp)), int(lroundf(wheels[1].ramp)),
             mode == Mode::Calib ? "CALIB" : stallLatched ? "STALL" : blocked ? "BLOCK" : (!DKW_NO_LOCK && cmdFwd > 0 && slowF < 1) ? "SLOW" : note);
    tx.push(line, true);
}
// #TOF,ms, roi moi cam bien (trai cheo, trai thang, phai thang, phai cheo): raw,filtered,status,age_ms,hw
// raw = mm tho (-1 khong co mau hop le, -2 cam bien tat), filtered = median 3 mau sau OFFSET/SCALE (-1 chua co),
// age_ms = tuoi mau moi nhat, hw = ma trang thai VL53 (11 = hop le, 255 chua doc). Chi gui khi TOF_LOG = 1.
void sendTof(uint32_t now) {
    char line[200]; int n = snprintf(line, sizeof(line), "#TOF,%lu", (unsigned long)now);
    for (unsigned i = 0; i < Tof::Count; ++i) {
        const Tof::Sensor &t = tofS[i];
        n += snprintf(line + n, sizeof(line) - n, ",%d,%d,%s,%lu,%u", t.ready ? t.raw : -2, int(lroundf(t.filt)),
                      Tof::statusName(t.status(tofCfg, now)), (unsigned long)t.ageMs(now), unsigned(RangeSensors::lastStatus[i]));
    }
    snprintf(line + n, sizeof(line) - n, "\r\n");
    tx.push(line, true);
}

void control(uint32_t now) {
    const float dt = (now-lastControl)*0.001f;
    lastControl = now;
    float raw = 0;
    const bool fresh = readGyro(raw);
    const uint16_t cnt[] = {uint16_t(TIM3->CNT), uint16_t(TIM2->CNT)};
    int ticks[2];
    for (int i = 0; i < 2; ++i) {
        ticks[i] = EncoderSign[i]*delta16(cnt[i], prevCount[i]);
        prevCount[i] = cnt[i];
        encTotal[i] += ticks[i];
        wheels[i].cps += dt/(0.05f+dt)*(ticks[i]/fmaxf(dt, 0.001f) - wheels[i].cps);
        if (ticks[i]) wheels[i].lastTick = now;
    }
    if (fresh) gyroAt = now;
    reviveImu(now);
    if (mode == Mode::Calib) {
        stopAll();
        if (fresh && bias.sample(raw, ticks[0] || ticks[1])) {
            mode = Mode::Drive; note = "OK"; hold = h; gyroOk = true; imuLost = false;
            tx.push("#RC_READY\r\n");
        }
#if DKW_NO_LOCK
        if (mode == Mode::Calib && (cmdFwd || cmdTurn) && now-cmdAt <= deadmanMs) {
            // web ra lenh lai luc dang do gyro: chay NGAY, huong tu encoder; dung yen 1,5 s thi tu do lai gyro (nhanh !gyroOk ben duoi)
            mode = Mode::Drive; note = "NO_GYRO"; hold = h; gyroOk = false; gyroBias = 0; bias = Bias{};
            tx.push("#WARN,CALIB_SKIPPED\r\n");
            tx.push("#RC_READY\r\n");
            return;
        }
#endif
        if (mode == Mode::Calib && now-calibAt > 4000 && now-gyroAt > 300) {
            // MPU van im sau 4 s: van cho lai, huong xe tinh bang encoder (kem chinh xac hon gyro).
            mode = Mode::Drive; note = "NO_GYRO"; hold = h; gyroOk = false; gyroBias = 0;
            tx.push("#WARN,NO_GYRO\r\n");
            tx.push("#RC_READY\r\n");
        }
        return;
    }
    // Bao web khi MPU mat / co lai mau (moi lan doi 1 dong, khong lap lai).
    if (!fresh && !imuLost && now-gyroAt > 300) { imuLost = true; note = "NO_GYRO"; tx.push("#WARN,MPU_LOST\r\n"); }
    if (fresh && imuLost) { imuLost = false; if (gyroOk) note = "OK"; tx.push("#RC_GYRO_OK\r\n"); }
    // Vao NO_GYRO luc khoi dong ma sau do MPU chay lai: tu do lai bias khi xe dung yen 1,5 s.
    if (!gyroOk && fresh &&
        bias.sample(raw, ticks[0] || ticks[1] || wheels[0].applied || wheels[1].applied)) {
        gyroOk = true; note = "OK"; tx.push("#RC_GYRO_OK\r\n");
    }
    // MPU mat mau > 100 ms (hoac chua hieu chuan duoc): huong tu 2 encoder thay cho gyro
    const bool useGyro = gyroOk && now-gyroAt <= 100;
    if (fresh) yawRate = (raw-gyroBias)*Rad*GyroSign*GyroScale;
    // pose: distance from the encoders, heading from the gyro (still = no drift)
    const float dl = ticks[0]/cpm[0], dr = ticks[1]/cpm[1];
    if (!useGyro) yawRate = (dr-dl)/trackMm/fmaxf(dt, 0.001f);
    const bool still = !ticks[0] && !ticks[1] && fabsf(yawRate) < 0.6f*Rad;
    const float dh = still ? 0 : yawRate*dt;
    const float ds = 0.5f*(dl+dr);
    x += ds*cosf(h + 0.5f*dh); y += ds*sinf(h + 0.5f*dh); h = wrap(h + dh);

    if (mode == Mode::Hand) { stopAll(); return; }
    setTargets(now);
#if !DKW_NO_LOCK
    // stall: PWM applied, wheel not turning
    for (int i = 0; i < 2; ++i)
        if (!stallLatched && wheels[i].duty > stallPwm && now-wheels[i].lastTick > stallMs) {
            stallLatched = true; stopAll();
            tx.push(i ? "#WARN,STALL_R\r\n" : "#WARN,STALL_L\r\n");
        }
    if (stallLatched) { stopAll(); return; }
#endif
    const int l = wheels[0].output(0, dt, now), r = wheels[1].output(1, dt, now);
    writeMotors(l, r, now);
}

// ---- commands ----
char rx[48]; unsigned rxLen = 0;
void reply(const char *a, const char *b) { char line[64]; snprintf(line, sizeof(line), "#%s,%s\r\n", a, b); tx.push(line); }

// ---- tinh chinh tu web: $GET -> #PARAM,TEN,GIA_TRI,MIN,MAX moi thong so; $SET,TEN,GIA_TRI -> #PARAM,...;
// $DEFAULTS -> ve mac dinh luc bat xe. Gia tri nam trong RAM (tat xe la mat, web tu gui lai).
struct Param { const char *name; float *v; float lo, hi, def; };
Param params[] = {
    {"KP_L", &kp[0], 0, 0.5f, DefKpL}, {"KI_L", &ki[0], 0, 2, DefKiL},
    {"KP_R", &kp[1], 0, 0.5f, DefKpR}, {"KI_R", &ki[1], 0, 2, DefKiR},
    {"TARGET_L", &speedCps, 200, 1500, DefTargetL}, {"TARGET_R", &targetR, 150, 1500, DefTargetR},
    {"CPM_L", &cpm[0], 3, 9, CountsPerMm[0]}, {"CPM_R", &cpm[1], 3, 9, CountsPerMm[1]},
    // (chi so 4, 5 = TARGET_L / TARGET_R: $SPEED gui lai 2 dong nay)
    {"I_MAX", &iMax, 0, 120, 40}, {"FF_L", &ff[0], 0, 2, 1}, {"FF_R", &ff[1], 0, 2, 1},
    {"RAMP", &rampCps, 100, 6000, 1500}, {"PIVOT_CPS", &pivotCps, 80, 1200, 360}, {"ARC_INNER", &arcInner, 0, 1, 0.35f},
    {"PWM_MAX", &pwmMax, 30, 255, 130}, {"DUTY_RISE", &dutyRise, 10, 2000, 120}, {"DUTY_FALL", &dutyFall, 10, 4000, 400},
    {"HOLD_GAIN", &holdGain, 0, 60, 8}, {"HOLD_MAX", &holdMax, 0, 1, 0.3f}, {"TRACK_MM", &trackMm, 50, 150, Track},
    {"BLOCK_MM", &blockMm, 0, 600, 180}, {"STALL_PWM", &stallPwm, 10, 255, 45}, {"STALL_MS", &stallMs, 100, 5000, 800},
    {"DEADMAN_MS", &deadmanMs, 150, 2000, 400},
    // ---- ToF (tof_filter.h): doi duoc luc chay, khong can nap lai ----
    {"BLOCK_L_DIAG", &tofCfg.blockMm[0], 0, 600, 150}, {"BLOCK_L", &tofCfg.blockMm[1], 0, 600, 180},
    {"BLOCK_R", &tofCfg.blockMm[2], 0, 600, 180}, {"BLOCK_R_DIAG", &tofCfg.blockMm[3], 0, 600, 150},
    {"HYSTERESIS_MM", &tofCfg.hystMm, 0, 200, 30},
    {"TOF_OFS_L_DIAG", &tofCfg.offsetMm[0], -100, 100, 0}, {"TOF_OFS_L", &tofCfg.offsetMm[1], -100, 100, 0},
    {"TOF_OFS_R", &tofCfg.offsetMm[2], -100, 100, 0}, {"TOF_OFS_R_DIAG", &tofCfg.offsetMm[3], -100, 100, 0},
    {"TOF_SCALE_L_DIAG", &tofCfg.scale[0], 0.5f, 1.5f, 1}, {"TOF_SCALE_L", &tofCfg.scale[1], 0.5f, 1.5f, 1},
    {"TOF_SCALE_R", &tofCfg.scale[2], 0.5f, 1.5f, 1}, {"TOF_SCALE_R_DIAG", &tofCfg.scale[3], 0.5f, 1.5f, 1},
    {"TOF_SLOW_MM", &tofCfg.slowMm, 0, 800, 250}, {"TOF_WARNING_MM", &tofCfg.warnMm, 0, 1200, 400},
    {"TOF_MAX_MM", &tofCfg.maxMm, 100, 1200, 1200}, {"TOF_STALE_MS", &tofCfg.staleMs, 50, 1000, 150},
    {"TOF_NEAR_MM", &tofCfg.nearMm, 0, 300, 90}, {"TOF_SLOW_PCT", &tofCfg.slowPct, 10, 100, 40},
    {"TOF_CONFIRM", &tofCfg.confirm, 1, 3, 2}, {"TOF_DIAG_USE", &tofCfg.diagUse, 0, 1, 1}, {"TOF_LOG", &tofLog, 0, 1, 0},
};
constexpr unsigned ParamCount = sizeof(params)/sizeof(params[0]), FirstTofParam = 24;
unsigned getIdx = ParamCount;  // $GET / $DEFAULTS: gui tung thong so (60 ms/dong) de BLE khong nghen
uint32_t getAt = 0;
float parseF(const char *p) {  // so thap phan don gian: -12.345 (khong dung strtof)
    float sign = 1, v = 0, scale = 0;
    if (*p == '-') { sign = -1; ++p; } else if (*p == '+') ++p;
    for (; *p; ++p) {
        if (*p == '.' || *p == ',') { if (scale) break; scale = 1; continue; }
        if (*p < '0' || *p > '9') break;
        v = v*10 + (*p - '0');
        if (scale) scale *= 10;
    }
    return sign*(scale ? v/scale : v);
}
void fmtF(char *out, float v) {  // toi da 5 chu so thap phan, bo so 0 thua
    long n = lroundf(fabsf(v)*100000.0f);
    char *p = out;
    if (v < 0 && n) *p++ = '-';
    p += sprintf(p, "%ld", n/100000);
    long frac = n%100000;
    if (frac) {
        char d[7]; sprintf(d, ".%05ld", frac);
        for (int k = 5; k > 1 && d[k] == '0'; --k) d[k] = 0;
        strcpy(p, d);
    }
}
void sendParam(const Param &q) {
    char a[16], b[16], c[16], line[72];
    fmtF(a, *q.v); fmtF(b, q.lo); fmtF(c, q.hi);
    snprintf(line, sizeof(line), "#PARAM,%s,%s,%s,%s\r\n", q.name, a, b, c);
    tx.push(line);
}
void setSpeed(float v) {  // TARGET_L moi: TARGET_R doi cung ti le (giu xe di thang)
    v = bound(v, 200, 1500);
    targetR = bound(targetR*v/speedCps, 150, 1500);
    speedCps = v;
}
void handle(char *s, uint32_t now) {
    char *f[4]{}; int n = 0;
    f[n++] = s;                                   // split on ',' (no strtok: it drags in stdio)
    for (char *p = s; *p && n < 4; ++p) if (*p == ',') { *p = 0; f[n++] = p+1; }
    if (!strcmp(f[0], "$D") && n >= 3) {
        cmdFwd = constrain(toInt(f[1]), -1, 1); cmdTurn = constrain(toInt(f[2]), -1, 1); cmdAt = now;
        if (!cmdFwd && !cmdTurn) stallLatched = false;  // keys released: stall guard re-armed
    } else if (!strcmp(f[0], "$MODE") && n >= 2) {
#if DKW_NO_LOCK
        if (mode == Mode::Calib) { note = "NO_GYRO"; gyroOk = false; gyroBias = 0; bias = Bias{}; tx.push("#RC_READY\r\n"); }   // bo qua do gyro
#else
        if (mode == Mode::Calib) { reply("ERR", "CALIB"); return; }
#endif
        mode = !strcmp(f[1], "HAND") ? Mode::Hand : Mode::Drive;
        cmdFwd = cmdTurn = 0; stallLatched = false; stopAll(); hold = h;
        reply("MODE", modeName());
    } else if (!strcmp(f[0], "$SPEED") && n >= 2) {
        setSpeed(toInt(f[1]));
        char v[12]; snprintf(v, sizeof(v), "%d", int(speedCps)); reply("SPEED", v);
        sendParam(params[4]); sendParam(params[5]);
    } else if (!strcmp(f[0], "$GET")) {
        getIdx = 0;
    } else if (!strcmp(f[0], "$SET") && n >= 3) {
        Param *q = nullptr;
        for (auto &p : params) if (!strcmp(p.name, f[1])) q = &p;
        if (!q) { reply("ERR", "PARAM"); return; }
        const float v = bound(parseF(f[2]), q->lo, q->hi);
        if (q->v == &speedCps) setSpeed(v); else *q->v = v;
        if (q < &params[FirstTofParam]) { for (auto &w : wheels) w.integral = 0; }  // he so moi: bat dau lai phan I
        else tofReset();                                                            // ToF doi: loc / trang thai chan tinh lai
        sendParam(*q);
        if (q->v == &speedCps) sendParam(params[5]);
    } else if (!strcmp(f[0], "$DEFAULTS")) {
        for (auto &q : params) *q.v = q.def;
        tofReset(); getIdx = 0;
    } else if (!strcmp(f[0], "$STOP")) {
        cmdFwd = cmdTurn = 0; stopAll(); reply("ACK", "STOP");
    } else if (!strcmp(f[0], "$ZERO")) {
        x = StartX; y = StartY; h = hold = StartH; encTotal[0] = encTotal[1] = 0; reply("ACK", "ZERO");
    } else if (!strcmp(f[0], "$CALIB")) {
        stopAll(); mode = Mode::Calib; bias = Bias{}; calibAt = now; reply("ACK", "CALIB");
    } else if (!strcmp(f[0], "$PING")) reply("PONG", modeName());
    else if (!strcmp(f[0], "$ID")) UT::sendId();
    else reply("ERR", "UNKNOWN_COMMAND");
}
void serviceRx(uint32_t now) {
    for (int k = 0; k < 24 && Serial.available() > 0; ++k) {
        const int c = Serial.read();
        if (c == '\n' || c == '\r') { if (rxLen) { rx[rxLen] = 0; handle(rx, now); } rxLen = 0; }
        else if (rxLen < sizeof(rx)-1) rx[rxLen++] = char(c);
        else rxLen = 0;
    }
}

void lowOut(uint32_t pin) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
void begin() {
    lowOut(PB0);
    digitalWrite(PC13, HIGH); pinMode(PC13, OUTPUT);
    analogWriteResolution(8);
    for (int i = 0; i < 2; ++i) { lowOut(In1[i]); lowOut(In2[i]); lowOut(Pwm[i]); analogWrite(Pwm[i], 0); }
    for (uint32_t pin : Shut) lowOut(pin);
    Serial.setRx(PA10); Serial.setTx(PA9); Serial.begin(WEB_BAUD, SERIAL_8N1);
    tx.push("#RC_HELLO,dieu_khien_web\r\n");          // giu cho tools/web/dieu_khien.html
    UT::begin("DIEU_KHIEN_WEB", DKW_NO_LOCK ? "1-nolock" : "1", "ENC|IMU|TOF4|MOTOR|DRIVE", false);
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
    if (!initEncoders()) tx.push("#WARN,ENCODER_INIT\r\n");
    if (!initImu() || !writeReg(Wire, mpu, 0x38, 1)) tx.push("#WARN,MPU_INIT\r\n");
    RangeSensors::begin();  // a missing sensor only shows as -2, the car still drives
    char line[40]; snprintf(line, sizeof(line), "#RC_VL53_MASK,%u\r\n", unsigned(RangeSensors::readyMask()));
    tx.push(line);
    prevCount[0] = uint16_t(TIM3->CNT); prevCount[1] = uint16_t(TIM2->CNT);
    lastControl = calibAt = millis();
}
void loop() {
    const uint32_t now = millis();
    serviceRx(now);
    RangeSensors::poll(now);
    updateTof(now);
    if (now-lastControl >= ControlMs) control(now);
    if (now-sendAt >= WEB_SEND_MS) { sendAt = now; send(now); }
    static uint32_t tofAt = 0;
    if (tofLog > 0.5f && now-tofAt >= 300) { tofAt = now; sendTof(now); }
    if (getIdx < ParamCount && now-getAt >= 60 && tx.count < 600) { getAt = now; sendParam(params[getIdx++]); }
    UT::g.state = modeName();
    UT::service();
    // LED: fast blink while calibrating, slow in HAND, on in DRIVE
    const bool led = mode == Mode::Calib ? (now/100)%2 : mode == Mode::Hand ? (now/500)%2 : true;
    digitalWrite(PC13, led ? LOW : HIGH);
    const int room = Serial.availableForWrite();
    if (room > 0 && tx.count) {
        unsigned n = tx.contiguous();
        if (n > unsigned(room)) n = unsigned(room);
        if (n > 32) n = 32;
        tx.consume(Serial.write((const uint8_t*)tx.data + tx.head, n));
    }
}
}  // namespace Web

bool utSink(const char *line, bool important) { Web::tx.push(line, !important); return true; }
void setup() { Web::begin(); }
void loop() { Web::loop(); }
