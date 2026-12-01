// ne_vat_can_v6.cpp: FIRMWARE V6 (env ne_vat_can_v6) = CHAY LAI LO TRINH DAY TAY o toc do cao, BO QUA VL53 (khong ne vat; V6_REPLAY 1 trong v6_config.h).
//   Co toi 5 lo trinh (moi cap o hop 12 / 13 / 14 / 23 / 24 mot lo trinh): chon bang lenh $ROUTE,<i> hoac giu SW1 >= 3 s (LED nhay i+1 lan). Map san rieng: v6_map_san.h.
//   VL53 van duoc doc de web xem (#RC) nhung KHONG dua vao brain. V6 tach tu V5_SPEED, file rieng v6_*.h (v6_core.h, v6_config.h, v6_route.h, v6_map.h, v6_detour.h, v6_map_san.h); giu tune 2 banh cu.
//   Lo trinh hien co: TH24 (hop o o 2 va 4). Phan duoi la mo ta V5 (nguon goc).
// (V5) FIRMWARE V5 (env ne_vat_can_v5) = V4 tich hop ne (commit 0c22687, tag ne-vat-can-v4-ne-chay-kha-2026-12-02: DONG BANG, chay kha tren xe) + BO LAI BU HE SO BANH + BO LOC DU BAO + TU THICH NGHI + sua vat sau vach.
//   Noi TICH HOP kieu ne hoc duoc tu day tay (ne 1 vat: lech som hay muon, lech bao nhieu, quay ve tuyen ra sao) + giam cat cua. Ten file / env ngan vi dong #HELLO toi da 120 ky tu.
//   (trai / phai) truoc khi danh lai; vat co trong map (13 hop + 4 vi tri ngau nhien + vung cam) thi khong coi la vat la.
// Logic V6: v6_core.h (+ v6_config.h, v6_map.h, v6_route.h, v6_detour.h, v6_map_san.h) trong thu muc nay. Ban cu giu nguyen.
//
// KHONG DUNG (NO_STOP 1, mac dinh V5; yeu cau nguoi dung 2/12): xe CHI dung khi toi dich hoac khi XE LOI (TOF_STALE: 2 tia thang mat mau > TOF_STALE_STOP_MS,
//   STALL_L / STALL_R: banh co PWM ma khong co xung encoder, lenh SW1 / $STOP). Het cho ne: bo cham (CREEP_CPS) + re ra ben thoang (ESC) + ne cuong buc (FORCED), co the QUET vat.
//   Env ne_vat_can_v5_giu (NO_STOP=0) = che do GIU xe nhu V4 ne.
// AUTO_STEER (V4_AUTO_STEER 1, mac dinh): tu danh lai; hinh hoc xe van la so GIA DINH (GEOM_MEASURED 0 -> GEOM_MARGIN_MM cong them khe ho). -DV4_AUTO_STEER=0: LOG_ONLY (chi ghi phia se ne, giu xe).
//   Moi lan chay xe bao #EVT,<ms>,V6_MODE,<AUTO_STEER|LOG_ONLY|PUSH>.
// CHE DO DAY TAY (PUSH): motor TAT, nguoi day xe doc lo trinh, V3 chi danh gia + ghi log.
//   Bat dau: giu SW1 >= 1 s luc READY / STOP (bat dau khi nha), hoac lenh $PUSH. Bam SW1 ngan / $GO = chay that.
//   Ket thuc: bam SW1 (STOP) hoac toi dich (GOAL). Dang chay bam SW1 = dung ngay. LED nhay 4 Hz; #RC cot cuoi = PUSH.
// #EVT cua V3: OBS (thay vat la), STAY (vat chan tuyen, o lai tuyen), SIDE_L / SIDE_R (phia chon), AVOID_PLAN (ke hoach ne),
//   DECIDE (chua co cung kha thi: cham + phanh), STOP_BEFORE (dung truoc vat), RESUME, OBS_GONE (vat bien mat),
//   REJOIN_AT (vao lai tuyen), TOO_CLOSE (qua gan), V6_MODE, STEP_US (thoi gian brain.step moi lan chay), MAP (so hop trong map).
//   Su kien co diem kem them " @mx;my" = toa do sa ban.
// Trinh tu: bat nguon, de xe NAM YEN ~1,5 s (LED nhay nhanh: do bias gyro) -> LED nhay cham = SAN SANG.
// Web: tools/web/xem_xe.html (BLE / COM). #RC 5 lan/giay (dinh dang nhu ne_vat_can). Lenh: $GO, $PUSH, $STOP, $PING, $ID, $GET, $SET, $DEFAULTS, $SPEED.
// Nap: pio run -e ne_vat_can_v5 -t upload  (LOC bat + dat 0 cam bien o START + bo lai moi); _cd: he so bu CO DINH 1,6; _cu: bo lai cu cua V4 ne (de so sanh / du phong); _giu: che do GIU xe (NO_STOP=0); _thang: khong map, di thang 100 cm roi ne
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../static_route/telemetry.h"
#include "../navigation/range_sensors.h"
#define UT_EXTERNAL_SINK   // UT dung chung hang doi tx (utSink o cuoi file)
#define UT_MAX_META 0      // so lieu nam trong #RC (web tu giai ma)
#include "../telemetry/universal_telemetry.h"
#include "v6_core.h"
#include "v6_route.h"
#include "v6_map.h"
#include "v6_detour.h"

namespace App {
using Ne::Rad;
#include "../navigation/board_pins.h"
uint8_t mpu = 0;
#include "../navigation/encoder_imu.h"
using StaticRoute::TxQueue;

constexpr uint32_t ControlMs = 10;
constexpr float StartX = 300, StartY = -65;   // START tren sa ban (include/map_config.h): de web ve xe tren ban do
constexpr int EncSign[2] = {ENC_SIGN_L, ENC_SIGN_R};
constexpr float Cpm[2] = {CPM_L / ENC_LEFT_SCALE, CPM_R / ENC_RIGHT_SCALE};
constexpr float Kp[2] = {KP_L, KP_R}, Ki[2] = {KI_L, KI_R}, Ff[2] = {FF_L, FF_R};

TxQueue tx;
Ne::Brain brain;
Ne::Route route;   // ROUTE_ENABLE: lo trinh da ghi (src/ne_vat_can_route.h)
bool routeOn = false;
Ne::Pose pose;
enum class State : uint8_t { Calib, Ready, Run, Stop };
State state = State::Calib;
bool pushMode = false;   // day tay: motor tat, chi danh gia + ghi log
uint32_t stepMaxUs = 0, stepOver = 0;   // thoi gian brain.step moi lan chay

// ---- banh: PI + tien tiep (bang do tren ban, nhu dieu_khien_web), PWM tang <= DUTY_RISE, giam <= DUTY_FALL
float feedforward(unsigned i, float cps) {
    const float c[] = {0, 200, 400, 700, 2000};
    const float pl[] = {0, 12.5f, 16.5f, 25.5f, 63.5f}, pr[] = {0, 15.5f, 20.5f, 29.5f, 67.5f};
    const float *p = i ? pr : pl;
    for (unsigned k = 1; k < 5; ++k)
        if (cps <= c[k]) return p[k-1] + (p[k]-p[k-1])*(cps-c[k-1])/(c[k]-c[k-1]);
    return p[4] + (p[4]-p[3])*(cps-c[4])/(c[4]-c[3]);
}
struct Wheel {
    float cps = 0, target = 0, integral = 0, duty = 0;
    int applied = 0, dir = 0;
    uint32_t lastTick = 0;
    void stop() { target = integral = duty = 0; applied = dir = 0; }
    int output(unsigned i, float dt, uint32_t now) {
        if (fabsf(target) < 20) { integral = duty = 0; applied = dir = 0; lastTick = now; return 0; }
        const int sign = target > 0 ? 1 : -1;
        if (dir != sign) { dir = sign; integral = 0; duty = 0; lastTick = now; }
        const float mag = fabsf(target), err = mag - sign*cps;
        integral = Ne::clampf(integral + Ki[i]*err*dt, -I_MAX, I_MAX);
        const float want = Ff[i]*feedforward(i, mag) + Kp[i]*err + integral;
        duty = Ne::clampf(want, fmaxf(0, duty - DUTY_FALL*dt), fminf(PWM_MAX, duty + DUTY_RISE*dt));
        applied = sign*int(lroundf(duty));
        return applied;
    }
} wheels[2];

// ---- motor (cung day noi voi dieu_khien_web.cpp). SysTick: vong lap treo > DEADMAN_MS -> STBY thap.
volatile bool armed = false;
volatile uint32_t guardAt = 0;
int lastSign[2]{};
extern "C" void HAL_SYSTICK_Callback(void) {
    if (armed && HAL_GetTick() - guardAt > DEADMAN_MS) { GPIOB->BRR = 1U; armed = false; }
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

// ---- gyro: bias khi dung yen 1,5 s; MPU im > 300 ms -> xen ke reset han / cau hinh lai (sut nguon lam MPU ngu)
float gyroBias = 0, yawRate = 0;
uint32_t gyroAt = 0, imuFixAt = 0, calibAt = 0;
bool gyroOk = false, imuReset = false, mismatchSent = false;
uint32_t mismatchSince = 0;
bool readGyro(float &dps) {
    uint8_t data[16]{};
    if (!readRegs(Wire, mpu, 0x3a, data, sizeof(data)) || !(data[0] & 1U)) return false;
    dps = int16_t((uint16_t(data[13]) << 8) | data[14]) / 131.0f;
    return true;
}
void reviveImu(uint32_t now) {
    if (now - gyroAt <= 300 || now - imuFixAt < 200) return;
    imuFixAt = now; imuReset = !imuReset;
    if (!imuReset) { if (initImu()) writeReg(Wire, mpu, 0x38, 1); }
    else if (mpu == 0x68 || mpu == 0x69) writeReg(Wire, mpu, 0x6b, 0x80);
    else { writeReg(Wire, 0x68, 0x6b, 0x80); writeReg(Wire, 0x69, 0x6b, 0x80); }
}
struct Bias {
    unsigned n = 0; float sum = 0, lo = 0, hi = 0;
    bool sample(float raw, bool moved) {
        if (moved || fabsf(raw) > 8) { n = 0; return false; }
        if (!n) { sum = 0; lo = hi = raw; }
        lo = fminf(lo, raw); hi = fmaxf(hi, raw);
        if (hi - lo > 1.8f) { n = 0; return false; }
        sum += raw;
        if (++n < 150) return false;
        gyroBias = sum / n; n = 0;
        return true;
    }
} bias;

// ---- trang thai
int32_t encTotal[2]{};
uint16_t prevCount[2]{};
int16_t tofLast[Ne::Count] = {-2, -2, -2, -2};   // V6: so do moi nhat (mm; -1 khong thay vat) chi de gui #RC
uint32_t tofLastAt[Ne::Count]{};
uint32_t lastControl = 0, sendAt = 0, tofSeen[Ne::Count]{}, tofLostAt = 0;
const char *stopWhy = "";
bool tofWarned = false;
const char *stateName() {
    if (state == State::Calib) return "CALIB";
    if (state == State::Ready) return "READY";
    if (state == State::Stop) return brain.mode == Ne::Mode::Done ? "DONE" : "STOP";
    return Ne::modeName(brain.mode);
}
void event(const char *name, const char *detail) {
    char line[140]; snprintf(line, sizeof(line), "#EVT,%lu,%s,%s\r\n", (unsigned long)millis(), name, detail);
    tx.push(line);
}
// V6: chon lo trinh (chi luc READY / STOP). Dung lai tuyen + dich (P.goalAt) theo lo trinh moi.
uint8_t blinkLeft = 0; uint32_t blinkAt = 0;   // LED nhay (i+1) lan sau khi chon, khong delay
void routeSelEvent() {
    char d[48]; const int i = v6RouteSel();
    snprintf(d, sizeof(d), "%d %s %d_MM", i, V6_ROUTES[i].name, int(route.length()));
    event("ROUTE_SEL", d);
}
void applyRoute() {
    routeOn = Ne::armMainRoute(route, brain, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    if (routeOn) Ne::P.goalAt = route.length() - 10 + GOAL_EXTRA_MM;
}
bool selectRoute(int i, uint32_t now) {
    if (state != State::Ready && state != State::Stop) return false;
    if (i < 0 || i >= V6_ROUTE_COUNT) { UT::log('E', "ROUTE_INDEX"); return false; }
    v6RouteSel() = uint8_t(i); applyRoute(); routeSelEvent();
    blinkLeft = uint8_t(i + 1); blinkAt = now;
    return true;
}
void startRun(uint32_t now, bool push = false) {
    pose = Ne::Pose{}; encTotal[0] = encTotal[1] = 0; route.idx = 0;
#if ROUTE_ENABLE
    if (routeOn) Ne::armMainRoute(route, brain, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);   // V3: lan truoc co the da DOI TUYEN: dung lai tuyen chinh
#endif
    for (auto &w : wheels) w.stop();
    pushMode = push; brain.observe = push;
    brain.start(now); brain.calibrateStart(); mismatchSent = false;   // V4: dat 0 cam bien luc dung o START
    stepMaxUs = 0; stepOver = 0;
    state = State::Run; tofLostAt = 0; tofWarned = false;
    event("RUN_START", push ? "PUSH" : gyroOk ? "GYRO" : "NO_GYRO");
    routeSelEvent();   // V6: log ghi ro lo trinh nao dang chay
    event("V6_MODE", push ? "PUSH" : brain.autoSteer ? "AUTO_STEER" : "LOG_ONLY");
}
void stopRun(const char *why) {
    stopAll();
    if (brain.mode != Ne::Mode::Done) brain.stop(why);
    stopWhy = why; state = State::Stop;
    event(brain.mode == Ne::Mode::Done ? "DONE" : "STOP", why);
    char t[56]; snprintf(t, sizeof(t), "max=%lu over10ms=%lu checks=%lu", (unsigned long)stepMaxUs, (unsigned long)stepOver, (unsigned long)brain.maxChecksPerStep);
    event("STEP_US", t);
    pushMode = false;
}

void control(uint32_t now) {
    const float dt = (now - lastControl) * 0.001f;
    lastControl = now;
    float raw = 0;
    const bool fresh = readGyro(raw);
    const uint16_t cnt[] = {uint16_t(TIM3->CNT), uint16_t(TIM2->CNT)};
    int ticks[2];
    for (int i = 0; i < 2; ++i) {
        ticks[i] = EncSign[i] * int16_t(uint16_t(cnt[i] - prevCount[i]));
        prevCount[i] = cnt[i];
        encTotal[i] += ticks[i];
        wheels[i].cps += dt / (0.05f + dt) * (ticks[i] / fmaxf(dt, 0.001f) - wheels[i].cps);
        if (ticks[i]) wheels[i].lastTick = now;
    }
    if (fresh) gyroAt = now;
    reviveImu(now);
    if (state == State::Calib) {
        stopAll();
        if (fresh && bias.sample(raw, ticks[0] || ticks[1])) {
            gyroOk = true; state = State::Ready; UT::status("READY", "PRESS_SW1");
        } else if (now - calibAt > 4000 && now - gyroAt > 300) {
            gyroOk = false; gyroBias = 0; state = State::Ready;   // khong co MPU: huong xe tu encoder
            UT::status("READY", "NO_GYRO"); event("WARN", "NO_GYRO");
        }
        return;
    }
    if (!gyroOk && fresh && state != State::Run && bias.sample(raw, ticks[0] || ticks[1])) gyroOk = true;  // MPU co lai

    // ---- vi tri: quang duong tu encoder, huong tu gyro (mat gyro > 100 ms: encoder x ENC_YAW_SCALE)
    const float dl = ticks[0] / Cpm[0], dr = ticks[1] / Cpm[1];
    const float encRate = (dr - dl) / TRACK_MM / fmaxf(dt, 0.001f) * ENC_YAW_SCALE;
    const bool useGyro = gyroOk && now - gyroAt <= 100;
    if (fresh) yawRate = (raw - gyroBias) * Rad * GYRO_SIGN * GYRO_SCALE;
    if (!useGyro) yawRate = encRate;
    if (state == State::Run && useGyro && fabsf(yawRate - encRate) / Rad > ENC_YAW_TOLERANCE) {
        if (!mismatchSince) mismatchSince = now;
        else if (!mismatchSent && now - mismatchSince > 500) { mismatchSent = true; event("YAW_MISMATCH", "GYRO_ENC"); }
    } else mismatchSince = 0;
    const bool still = !ticks[0] && !ticks[1] && fabsf(yawRate) < 0.6f * Rad;
    const float dh = still ? 0 : yawRate * dt, ds = 0.5f * (dl + dr);
    pose.x += ds * Ne::fcos(pose.h + 0.5f * dh); pose.y += ds * Ne::fsin(pose.h + 0.5f * dh); pose.h = Ne::wrap(pose.h + dh);

    if (state != State::Run) { stopAll(); return; }
    // ---- an toan: 2 cam bien thang khong co so moi > 300 ms -> dung (khong chay mu)
    // 30/11 (V3): mat mau 2 cam bien thang -> chay cham (STALE_SPEED), chi dung han khi mat that su lau (thi that: dung giua duong bi tru diem)
#if !V6_REPLAY   // V6: bo qua ToF: khong bao gio TOF_STALE
    if (!brain.tof[1].fresh(now) && !brain.tof[2].fresh(now)) {
        if (!tofLostAt) tofLostAt = now;
        const uint32_t lost = now - tofLostAt;
        brain.tofStale = lost > TOF_STALE_SLOW_MS && !pushMode;
        if (lost > TOF_STALE_STOP_MS) {
            if (!pushMode) { stopRun("TOF_STALE"); return; }
            if (!tofWarned) { tofWarned = true; event("WARN", "TOF_STALE"); }
        }
    } else { tofLostAt = 0; brain.tofStale = false; }
#endif
    // Lo trinh: tu the so voi lo trinh (quang duong, lech ngang, lech huong) + do cong phia truoc
    float turnAhead = 0;
    Ne::Pose pc = pose; pc.x += brain.dx; pc.y += brain.dy;   // V3: vi tri odometry + dich keo ve map (dinh vi nhe): xe / hop dat lech van bam dung tuyen
    const Ne::Pose rel = routeOn ? route.project(pc, REJOIN_LOOKAHEAD_MM, turnAhead) : pc;
    const uint32_t t0 = micros();
    const Ne::Command c = brain.step(rel, now, dt, turnAhead, &pc, routeOn ? &route : nullptr);
    const uint32_t us = micros() - t0;
    if (us > stepMaxUs) stepMaxUs = us;
    if (us > 10000) ++stepOver;
    while (const char *e = brain.popEvent()) {
        char d[110];
        if (brain.evtHasPt)
            snprintf(d, sizeof(d), "%s @%ld;%ld", brain.evtDetail, lroundf(StartX - brain.evtY), lroundf(StartY + brain.evtX));
        else snprintf(d, sizeof(d), "%s", brain.evtDetail);
        event(e, d);
    }
    if (brain.mode == Ne::Mode::Stop || brain.mode == Ne::Mode::Done) { stopRun(brain.why); return; }
    if (pushMode) { stopAll(); return; }   // day tay: khong bao gio ra lenh motor, khong kiem STALL
    wheels[0].target = c.l; wheels[1].target = c.r;
    for (int i = 0; i < 2; ++i)
        if (wheels[i].duty > STALL_PWM && now - wheels[i].lastTick > STALL_MS) { stopRun(i ? "STALL_R" : "STALL_L"); return; }
    writeMotors(wheels[0].output(0, dt, now), wheels[1].output(1, dt, now), now);
}

// ---- VL53: mau moi -> bo loc trong brain (OFFSET / SCALE, median, xac nhan)
void serviceTof(uint32_t now) {
    RangeSensors::poll(now);
    for (unsigned i = 0; i < Ne::Count; ++i) {
#if V6_REPLAY
        if (!(RangeSensors::readyMask() & (1U << i))) continue;
#else
        if (!(RangeSensors::readyMask() & (1U << i))) { brain.tof[i].ok = false; continue; }
#endif
        const RangeSensors::Reading &r = RangeSensors::get(i);
        if (!r.at || r.at == tofSeen[i]) continue;
        tofSeen[i] = r.at;
#if V6_REPLAY
        tofLast[i] = r.mm == RangeSensors::NoTarget ? int16_t(-1) : int16_t(r.mm); tofLastAt[i] = now;   // chi de #RC, KHONG vao brain
        continue;
#endif
        if (r.mm == RangeSensors::NoTarget) brain.tof[i].sample(i, TOF_INVALID_VALUE, r.at, RangeSensors::lastStatus[i]);
        else brain.tof[i].sample(i, int(r.mm), r.at, 11);
    }
}
int tofOut(unsigned i, uint32_t now) {  // cho #RC: mm tu dau xe, -1 khong thay vat, -2 cam bien tat
    if (!(RangeSensors::readyMask() & (1U << i))) return -2;
#if V6_REPLAY
    return now - tofLastAt[i] > TOF_STALE_MS ? -1 : tofLast[i];
#else
    const float v = brain.tof[i].value(now);
    return v > 0 ? int(lroundf(v)) : -1;
#endif
}
// #RC (dinh dang cua dieu_khien.html): vi tri tren sa ban = START + duong di thang huong len (90 do)
void send(uint32_t now) {
    char line[200];
    const float mx = StartX - (pose.y + brain.dy), my = StartY + (pose.x + brain.dx), yaw = 90.0f + pose.h / Rad;
    const char *flag = state == State::Calib ? "CALIB" : state == State::Stop ? stopWhy : pushMode ? "PUSH" : stateName();
    snprintf(line, sizeof(line), "#RC,%lu,%s,%ld,%ld,%ld,%ld,%ld,%d,%d,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%s\r\n",
             (unsigned long)now, stateName(), lroundf(mx), lroundf(my), lroundf(yaw * 10),
             (long)encTotal[0], (long)encTotal[1], int(lroundf(wheels[0].cps)), int(lroundf(wheels[1].cps)),
             lroundf(yawRate / Rad * 10), wheels[0].applied, wheels[1].applied,
             tofOut(0, now), tofOut(1, now), tofOut(2, now), tofOut(3, now),
             int(lroundf(wheels[0].target)), int(lroundf(wheels[1].target)), flag);
    tx.push(line, true);
}

// ---- thong so chinh tu web (dieu_khien.html, khung Tinh chinh): $GET -> #PARAM,TEN,GIA_TRI,MIN,MAX moi thong so;
// $SET,TEN,GIA_TRI -> #PARAM,...; $DEFAULTS -> ve ne_vat_can_config.h; $SPEED,<cps> = SPEED_CPS (thanh toc do).
// Gia tri nam trong RAM (Ne::P): tat xe la mat, web tu gui lai ban da luu khi noi lai.
// V3: chi giu thong so hay chinh (toc do, khe ho, lan ne); thong so cung ne / vung canh giac: v6_config.h (tiet kiem flash).
struct Param { const char *name; float *v; float lo, hi, def; };
Param params[] = {
    {"SPEED_CPS", &Ne::P.speed, 300, 2600, TARGET_L},                         // toc do di thang
    {"AVOID_SPEED", &Ne::P.avoidSpeed, 0.2f, 1.0f, AVOID_SPEED_RATIO},        // toc do ne / re (x SPEED_CPS)
    {"HUG_WIDTH_MM", &Ne::P.hugWidth, 100, 300, WALL_TARGET_MM},             // do rong vong om cua khi ne
#if !ROUTE_ENABLE
    {"TURN_AT_MM", &Ne::P.turnAt, 300, 20000, TURN_AT_MM},                    // re phai sau bay nhieu (chi env _thang)
    {"FINAL_MM", &Ne::P.finalMm, 0, 2000, FINAL_MM},                         // re xong di bay nhieu (chi env _thang)
#endif
    {"AVOID_GAP_MM", &Ne::P.avoidGap, 5, 80, AVOID_GAP_MM},                  // V3: khe ho toi thieu than xe <-> vat la
    {"PASS_GAP_MM", &Ne::P.passGap, 0, 60, PASS_GAP_MM},                     // V3: khe ho de khong can ne
    {"LANE_MAX_MM", &Ne::P.laneMax, 150, 400, LANE_MAX_MM},                  // V3: lech toi da khoi tuyen
};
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
void fmtF(char *out, float v) {  // toi da 3 chu so thap phan, bo so 0 thua
    long n = lroundf(fabsf(v)*1000.0f);
    char *p = out;
    if (v < 0 && n) *p++ = '-';
    p += sprintf(p, "%ld", n/1000);
    if (const long frac = n % 1000) {
        char d[6]; sprintf(d, ".%03ld", frac);
        for (int k = 3; k > 1 && d[k] == '0'; --k) d[k] = 0;
        strcpy(p, d);
    }
}
void sendParam(const Param &q) {
    char a[16], b[16], c[16], line[72];
    fmtF(a, *q.v); fmtF(b, q.lo); fmtF(c, q.hi);
    snprintf(line, sizeof(line), "#PARAM,%s,%s,%s,%s\r\n", q.name, a, b, c);
    tx.push(line);
}

// ---- lenh
char rx[40]; unsigned rxLen = 0;
void handle(char *s, uint32_t now) {
    char *f[3]{}; int n = 0;
    f[n++] = s;
    for (char *p = s; *p && n < 3; ++p) if (*p == ',') { *p = 0; f[n++] = p + 1; }
    if (!strcmp(f[0], "$GO")) { if (state == State::Ready || state == State::Stop) startRun(now); }
    else if (!strcmp(f[0], "$PUSH")) { if (state == State::Ready || state == State::Stop) startRun(now, true); }
    else if (!strcmp(f[0], "$ROUTE") && n >= 2) selectRoute(int(parseF(f[1])), now);
    else if (!strcmp(f[0], "$STOP")) { if (state == State::Run) stopRun("CMD_STOP"); }
    else if (!strcmp(f[0], "$PING")) { char l[40]; snprintf(l, sizeof(l), "#PONG,%s\r\n", stateName()); tx.push(l); }
    else if (!strcmp(f[0], "$ID")) UT::sendId();
    else if (!strcmp(f[0], "$GET")) { for (const auto &q : params) sendParam(q); }
    else if (!strcmp(f[0], "$DEFAULTS")) { for (auto &q : params) *q.v = q.def; for (const auto &q : params) sendParam(q); }
    else if ((!strcmp(f[0], "$SET") && n >= 3) || (!strcmp(f[0], "$SPEED") && n >= 2)) {
        const bool speed = f[0][1] == 'S' && f[0][2] == 'P';
        Param *q = nullptr;
        for (auto &p : params) if (!strcmp(p.name, speed ? "SPEED_CPS" : f[1])) q = &p;
        if (!q) { tx.push("#ERR,PARAM\r\n"); return; }
        *q->v = Ne::clampf(parseF(speed ? f[1] : f[2]), q->lo, q->hi);
        sendParam(*q);
    }
    // $D, $MODE... cua trang lai tay: bo qua (khong tra loi de khong lam day BLE)
}
void serviceRx(uint32_t now) {
    for (int k = 0; k < 24 && Serial.available() > 0; ++k) {
        const int c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (rxLen && rxLen < sizeof(rx)) { rx[rxLen] = 0; handle(rx, now); }
            rxLen = 0;
        } else if (rxLen < sizeof(rx)) rx[rxLen++] = char(c);
        else rxLen = sizeof(rx);  // dong qua dai: bo ca dong toi khi xuong dong
    }
}
// SW1 (PB1, keo len): nhan xuong = bat dau / dung
void serviceButton(uint32_t now) {
    // Ready / Stop: nha SW1: < 1 s = chay that, 1..3 s = day tay (PUSH), >= 3 s = chon lo trinh ke tiep (vong tron, khong chay). Run: nhan xuong = dung ngay.
    static bool prev = false, armedStart = false; static uint32_t changedAt = 0, downAt = 0;
    const bool down = digitalRead(SwitchPin) == LOW;
    if (down == prev || now - changedAt < 40) return;
    changedAt = now; prev = down;
    if (down) {
        if (state == State::Run) stopRun("SW1");
        else if (state == State::Ready || state == State::Stop) { armedStart = true; downAt = now; }
        return;
    }
    if (!armedStart) return;
    armedStart = false;
    if (state != State::Ready && state != State::Stop) return;
    if (now - downAt >= 3000) selectRoute((v6RouteSel() + 1) % V6_ROUTE_COUNT, now);
    else startRun(now, now - downAt >= 1000);
}

void lowOut(uint32_t pin) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
void begin() {
    lowOut(PB0);
    digitalWrite(PC13, HIGH); pinMode(PC13, OUTPUT);
    pinMode(SwitchPin, INPUT_PULLUP);
    analogWriteResolution(8);
    for (int i = 0; i < 2; ++i) { lowOut(In1[i]); lowOut(In2[i]); lowOut(Pwm[i]); analogWrite(Pwm[i], 0); }
    for (uint32_t pin : Shut) lowOut(pin);
    Serial.setRx(PA10); Serial.setTx(PA9); Serial.begin(UT_BAUD, SERIAL_8N1);
    UT::begin("NE_VAT_CAN_V6", "6", "ENC|IMU|TOF4|MOTOR|AVOID", false);
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
    if (!initEncoders()) event("WARN", "ENCODER_INIT");
    if (!initImu() || !writeReg(Wire, mpu, 0x38, 1)) event("WARN", "MPU_INIT");
    RangeSensors::begin();
    char m[8]; snprintf(m, sizeof(m), "%u", unsigned(RangeSensors::readyMask()));
    event("VL53_MASK", m);   // 15 = ca 4 cam bien chay
    prevCount[0] = uint16_t(TIM3->CNT); prevCount[1] = uint16_t(TIM2->CNT);
    lastControl = calibAt = millis();
#if ROUTE_ENABLE
    // Che do lo trinh: dung o cuoi lo trinh (GOAL), khong re phai, ne moi vat, vong ne rong hon (vat nam xeo)
    applyRoute();   // tuyen dang chon (mac dinh 0) + (V5: vung canh giac + tuyen du phong)
    if (routeOn) {
        Ne::P.turnAt = 20000; Ne::P.turnOnObstacle = 0;
        Ne::P.hugWidth = ROUTE_HUG_WIDTH_MM;
        char l[16]; snprintf(l, sizeof(l), "%d_MM", int(route.length())); event("ROUTE", l); routeSelEvent();
        static Ne::KnownRect known[Ne::KnownMax];   // setMap giu con tro: mang phai static
        Ne::KnownRect arena;
        const int kn = Ne::buildKnownMap(known, arena, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
#if MAP_KNOWN_ENABLE
        brain.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
#endif
        char mk[16]; snprintf(mk, sizeof(mk), "%d_RECT", kn); event("MAP", mk);
    } else event("WARN", "ROUTE_EMPTY");
#else
    // Di thang TURN_AT_MM: vung thu trong quanh duong = "map" (khong co hop), de V3 biet 2 ben cung ne co cho
    brain.setMap(nullptr, 0, -TEST_FIELD_BACK_MM, -TEST_FIELD_RIGHT_MM, TEST_FIELD_AHEAD_MM, TEST_FIELD_LEFT_MM);
    char fl[40]; snprintf(fl, sizeof(fl), "L%d_R%d_LEN%d", int(TEST_FIELD_LEFT_MM), int(TEST_FIELD_RIGHT_MM), int(TURN_AT_MM));
    event("FIELD", fl);
#endif
    for (auto &q : params) q.def = *q.v;   // $DEFAULTS = gia tri luc khoi dong (theo che do)
    UT::status("CALIB", "KEEP_STILL");
}
void loop() {
    const uint32_t now = millis();
    serviceRx(now);
    serviceButton(now);
    serviceTof(now);
    if (now - lastControl >= ControlMs) control(now);
    if (now - sendAt >= TELEMETRY_MS) { sendAt = now; send(now); }
    UT::g.state = stateName();
    UT::service();
    // LED: nhay nhanh = do gyro, nhay cham = san sang, sang = dang chay, nhay kep = dung
    const bool led = state == State::Calib ? (now / 100) % 2
                   : state == State::Ready ? (now / 500) % 2
                   : state == State::Run ? (pushMode ? (now / 125) % 2 : true) : (now % 1000) < 300 && (now / 150) % 2;
    // V6: sau khi chon lo trinh nhay (i+1) lan: moi lan 200 ms sang + 200 ms tat
    bool ledOut = led;
    if (blinkLeft) {
        const uint32_t t = now - blinkAt;
        if (t >= 400UL * blinkLeft) blinkLeft = 0;
        else ledOut = t % 400 < 200;
    }
    digitalWrite(PC13, ledOut ? LOW : HIGH);
    const int room = Serial.availableForWrite();
    if (room > 0 && tx.count) {
        unsigned n = tx.contiguous();
        if (n > unsigned(room)) n = unsigned(room);
        if (n > 32) n = 32;
        tx.consume(Serial.write((const uint8_t *)tx.data + tx.head, n));
    }
}
}  // namespace App

bool utSink(const char *line, bool important) { App::tx.push(line, !important); return true; }
void setup() { App::begin(); }
void loop() { App::loop(); }
