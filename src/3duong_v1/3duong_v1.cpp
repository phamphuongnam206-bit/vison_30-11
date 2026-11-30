// 3duong_v1.cpp (env 3duong_v1): CODE RIENG, khong phai code chinh ne_vat_can. = ne_vat_can.cpp ban nap 02:41 30/11/2026
// (3 lo trinh, nguoi dung: "chay kha ok"; dung lai tu git stash bang cach bo cac sua sau 02:41) + 2 cai tien:
//   - lo trinh KHONG re phai theo TURN_AT_MM tu web (truoc: re xuong vung cam, dam T9);
//   - NO_STOP: chi SW1 / $STOP / ve dich moi dung xe (xem src/3duong_v1/ne_vat_can_config.h).
// Moi header nam trong src/3duong_v1/ (ke ca map_config.h) -> sua o day khong anh huong code chinh.
//
// ne_vat_can.cpp: bam SW1 -> xe di thang; gap vat can 15..18 cm -> om cua ne muot -> quay lai duong cu.
//
// Thong so: src/3duong_v1/ne_vat_can_config.h. Lo-gic (di thang / ne / quay ve): src/3duong_v1/ne_vat_can_core.h,
// kiem thu mo phong: g++ -O2 -std=c++17 -Isrc/3duong_v1 -Isrc test/3duong_v1_host.cpp -o 3duong_v1_host && ./3duong_v1_host
//
// Trinh tu: bat nguon, de xe NAM YEN ~1,5 s (LED nhay nhanh: do bias gyro) -> LED nhay cham = SAN SANG.
//   Bam SW1: xe di thang tu cho dang dung (huong luc bam = duong can di). Bam lan nua: dung.
//   Di TURN_AT_MM (gap vat thi ne) -> re phai TURN_RIGHT_DEG -> di FINAL_MM -> dung (DONE). Vat qua gan / ne qua lau / ket banh / mat ToF: dung han (STOP).
// Web: tools/web/dieu_khien.html hoac xem_xe.html (BLE / COM). Xe gui #RC 5 lan/giay (vi tri tren sa ban
//   tinh tu START, 4 VL53 DA HIEU CHINH = mm tu dau xe, encoder, gyro, PWM, trang thai) + #EVT khi ne.
//   Lenh: $GO (= bam SW1 khi san sang), $STOP, $PING, $ID. Lenh lai tay cua dieu_khien.html bi bo qua.
// Nap: pio run -e 3duong_v1 -t upload
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "static_route/telemetry.h"
#include "navigation/range_sensors.h"
#define UT_EXTERNAL_SINK   // UT dung chung hang doi tx (utSink o cuoi file)
#define UT_MAX_META 0      // so lieu nam trong #RC (web tu giai ma)
#include "telemetry/universal_telemetry.h"
#include "ne_vat_can_core.h"
#include "ne_vat_can_route.h"
#include "ne_vat_can_map.h"

namespace App {
using Ne::Rad;
#include "navigation/board_pins.h"
uint8_t mpu = 0;
#include "navigation/encoder_imu.h"
using StaticRoute::TxQueue;

constexpr uint32_t ControlMs = 10;
constexpr float StartX = 300, StartY = -65;   // START tren sa ban (include/map_config.h): de web ve xe tren ban do
constexpr int EncSign[2] = {ENC_SIGN_L, ENC_SIGN_R};
constexpr float Cpm[2] = {CPM_L / ENC_LEFT_SCALE, CPM_R / ENC_RIGHT_SCALE};
constexpr float Kp[2] = {KP_L, KP_R}, Ki[2] = {KI_L, KI_R}, Ff[2] = {FF_L, FF_R};

TxQueue tx;
Ne::Brain brain;
Ne::RouteSet routes;    // ROUTE_ENABLE: lo trinh 1 + 2 + 3 (src/ne_vat_can_route.h) + canh ban do (ne_vat_can_map.h)
bool routeOn = false;
Ne::Pose pose;
enum class State : uint8_t { Calib, Ready, Run, Stop };
State state = State::Calib;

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
uint32_t lastControl = 0, sendAt = 0, tofSeen[Ne::Count]{}, tofLostAt = 0;
bool tofWarned = false, stallWarned[2]{};   // NO_STOP: da bao WARN TOF_STALE / STALL (bao 1 lan moi dot)
const char *stopWhy = "";
const char *stateName() {
    if (state == State::Calib) return "CALIB";
    if (state == State::Ready) return "READY";
    if (state == State::Stop) return brain.mode == Ne::Mode::Done ? "DONE" : "STOP";
    return Ne::modeName(brain.mode);
}
void event(const char *name, const char *detail) {
    char line[80]; snprintf(line, sizeof(line), "#EVT,%lu,%s,%s\r\n", (unsigned long)millis(), name, detail);
    tx.push(line);
}
void startRun(uint32_t now) {
    pose = Ne::Pose{}; encTotal[0] = encTotal[1] = 0; routes.reset();
    for (auto &w : wheels) w.stop();
    brain.start(now); brain.late = false; mismatchSent = false;
    state = State::Run; tofLostAt = 0; tofWarned = false; stallWarned[0] = stallWarned[1] = false;
    event("RUN_START", gyroOk ? "GYRO" : "NO_GYRO");
}
void stopRun(const char *why) {
    stopAll();
    if (brain.mode != Ne::Mode::Done) brain.stop(why);
    stopWhy = why; state = State::Stop;
    event(brain.mode == Ne::Mode::Done ? "DONE" : "STOP", why);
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
    pose.x += ds * cosf(pose.h + 0.5f * dh); pose.y += ds * sinf(pose.h + 0.5f * dh); pose.h = Ne::wrap(pose.h + dh);

    if (state != State::Run) { stopAll(); return; }
    // ---- an toan: 2 cam bien thang khong co so moi > 300 ms -> dung (khong chay mu)
    //      NO_STOP: chi bao #EVT,WARN,TOF_STALE 1 lan (co so moi roi mat lai thi bao lai), xe chay tiep theo lo trinh
    if (!brain.tof[1].fresh(now) && !brain.tof[2].fresh(now)) {
        if (!tofLostAt) tofLostAt = now;
#if NO_STOP
        else if (now - tofLostAt > 300 && !tofWarned) { tofWarned = true; event("WARN", "TOF_STALE"); }
#else
        else if (now - tofLostAt > 300) { stopRun("TOF_STALE"); return; }
#endif
    } else { tofLostAt = 0; tofWarned = false; }
    // Lo trinh: tu the so voi lo trinh (quang duong, lech ngang, lech huong) + do cong phia truoc
    float turnAhead = 0;
    const Ne::Pose rel = routeOn ? routes.active->project(pose, REJOIN_LOOKAHEAD_MM, turnAhead) : pose;
    if (routeOn) routes.onStep(rel.x, brain.mode == Ne::Mode::Straight);
    const Ne::Command c = brain.step(rel, now, dt, turnAhead, routeOn ? routes.active->turnBehind : 0.0f,
                                     routeOn ? routes.active->curveAhead : 0.0f);
    if (brain.evt) {
        if (routeOn && !strcmp(brain.evt, "REROUTED")) routes.onRerouted();   // lui xong: doi sang lo trinh da chon
        event(brain.evt, brain.evtDetail);
        if (brain.late && (!strcmp(brain.evt, "AVOID_LEFT") || !strcmp(brain.evt, "AVOID_RIGHT"))) { event("LATE", brain.evtDetail); brain.late = false; }
        brain.evt = nullptr;
    }
    if (routeOn && routes.msg[0]) { event("ROUTE", routes.msg); routes.msg[0] = 0; }   // R2_AHEAD / R3_REROUTED ...
    static bool boostWas = false;   // tang toc gan dich: bao luc bat / tat
    if (brain.boosting != boostWas) { boostWas = brain.boosting; event("BOOST", boostWas ? "ON" : "OFF"); }
    if (brain.mode == Ne::Mode::Stop || brain.mode == Ne::Mode::Done) { stopRun(brain.why); return; }
    wheels[0].target = c.l; wheels[1].target = c.r;
    // banh ket (PWM > STALL_PWM ma khong co xung > STALL_MS): NO_STOP -> chi bao #EVT,WARN,STALL_L / STALL_R 1 lan, chay tiep
    for (int i = 0; i < 2; ++i) {
        if (wheels[i].duty > STALL_PWM && now - wheels[i].lastTick > STALL_MS) {
#if NO_STOP
            if (!stallWarned[i]) { stallWarned[i] = true; event("WARN", i ? "STALL_R" : "STALL_L"); }
#else
            stopRun(i ? "STALL_R" : "STALL_L"); return;
#endif
        } else if (now - wheels[i].lastTick <= STALL_MS) stallWarned[i] = false;   // banh quay lai
    }
    writeMotors(wheels[0].output(0, dt, now), wheels[1].output(1, dt, now), now);
}

// ---- VL53: mau moi -> bo loc trong brain (OFFSET / SCALE, median, xac nhan)
void serviceTof(uint32_t now) {
    RangeSensors::poll(now);
    for (unsigned i = 0; i < Ne::Count; ++i) {
        if (!(RangeSensors::readyMask() & (1U << i))) { brain.tof[i].ok = false; continue; }
        const RangeSensors::Reading &r = RangeSensors::get(i);
        if (!r.at || r.at == tofSeen[i]) continue;
        tofSeen[i] = r.at;
        const int raw = r.mm == RangeSensors::NoTarget ? TOF_INVALID_VALUE : int(r.mm);
        bool ignore = false, known = false;
        if (routeOn && state == State::Run) {   // canh ban do: vat da biet / ben canh lo trinh -> khong ne; ghi vat la
            float s = 0, d = 0; routes.active->frenetOf(pose.x, pose.y, s, d);
            ignore = routes.onSample(pose, i, raw > 0 ? (float(raw) - TOF_OFFSET[i]) * TOF_SCALE[i] : -1.0f, s);
            known = routes.known[i];
            if (routes.msg[0]) { event("ROUTE", routes.msg); routes.msg[0] = 0; }   // OBJ_x_y: vat la o (x, y) sa ban
        }
        brain.tof[i].sample(i, raw, r.at, ignore, known);
    }
}
int tofOut(unsigned i, uint32_t now) {  // cho #RC: mm tu dau xe, -1 khong thay vat, -2 cam bien tat
    if (!(RangeSensors::readyMask() & (1U << i))) return -2;
    const float v = brain.tof[i].value(now);
    return v > 0 ? int(lroundf(v)) : -1;
}
// #RC (dinh dang cua dieu_khien.html): vi tri tren sa ban = START + duong di thang huong len (90 do)
void send(uint32_t now) {
    char line[200];
    const float mx = StartX - pose.y, my = StartY + pose.x, yaw = 90.0f + pose.h / Rad;
    const char *flag = state == State::Calib ? "CALIB" : state == State::Stop ? stopWhy : stateName();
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
struct Param { const char *name; float *v; float lo, hi, def; };
Param params[] = {
    {"SPEED_CPS", &Ne::P.speed, 300, 3000, TARGET_L},                         // toc do di thang (lo trinh: ROUTE_SPEED_CPS)
    {"CURVE_CPS", &Ne::P.curveSpeed, 300, 3000, TARGET_L},                    // lo trinh: toc do o khuc cua gat
    {"GOAL_BOOST", &Ne::P.goalBoost, 1.0f, 1.6f, GOAL_BOOST},                 // gan dich, phia truoc trong: x toc do
    {"GOAL_BOOST_MM", &Ne::P.boostMm, 0, 1500, GOAL_BOOST_MM},                // tang toc trong doan cuoi dai bay nhieu
    {"AVOID_SPEED", &Ne::P.avoidSpeed, 0.2f, 1.0f, AVOID_SPEED_RATIO},        // toc do ne / re (x min(SPEED_CPS, 2000))
    {"HUG_WIDTH_MM", &Ne::P.hugWidth, 100, 300, WALL_TARGET_MM},             // do rong vong om cua khi ne
    {"AVOID_TURN_DEG", &Ne::P.avoidTurnDeg, 20, 70, AVOID_TURN_DEG},        // lech huong toi da khi ne
    {"AVOID_INNER", &Ne::P.avoidInner, 0.1f, 0.9f, AVOID_ARC_INNER},         // banh trong / banh ngoai khi ne
    {"BACK_LEN_MM", &Ne::P.backLen, 100, 800, BACK_LEN_MM},                  // duong cong S quay ve
    {"BACK_SPEED", &Ne::P.backSpeed, 0.2f, 1.0f, BACK_SPEED_RATIO},          // toc do quay ve (x min(SPEED_CPS, 2000))
    {"REVERSE_SPEED", &Ne::P.reverseSpeed, 0.2f, 1.5f, REVERSE_SPEED_RATIO}, // toc do lui tim duong khac (x toc do ne)
    {"REVERSE_MM", &Ne::P.reverseMm, 40, 300, AVOID_REVERSE_MM},             // lui toi da
    {"REVERSE_TURN_DEG", &Ne::P.reverseTurnDeg, 0, 45, REVERSE_TURN_DEG},    // vua lui vua xoay mui
    {"TURN_AT_MM", &Ne::P.turnAt, 300, 20000, TURN_AT_MM},                    // re phai sau bay nhieu
    {"FINAL_MM", &Ne::P.finalMm, 0, 2000, FINAL_MM},                         // re xong di bay nhieu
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
    static bool prev = false; static uint32_t changedAt = 0;
    const bool down = digitalRead(SwitchPin) == LOW;
    if (down == prev || now - changedAt < 40) return;
    changedAt = now; prev = down;
    if (!down) return;
    if (state == State::Ready || state == State::Stop) startRun(now);
    else if (state == State::Run) stopRun("SW1");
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
    UT::begin("NE_VAT_CAN", "1", "ENC|IMU|TOF4|MOTOR|AVOID", false);
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
    if (!initEncoders()) event("WARN", "ENCODER_INIT");
    if (!initImu() || !writeReg(Wire, mpu, 0x38, 1)) event("WARN", "MPU_INIT");
    RangeSensors::begin();
    char m[8]; snprintf(m, sizeof(m), "%u", unsigned(RangeSensors::readyMask()));
    event("VL53_MASK", m);   // 15 = ca 4 cam bien chay
    prevCount[0] = uint16_t(TIM3->CNT); prevCount[1] = uint16_t(TIM2->CNT);
    lastControl = calibAt = millis();
#if ROUTE_ENABLE
    // Che do lo trinh: dung o cuoi lo trinh (GOAL), khong re phai, ne moi vat, vong ne rong hon (vat nam xeo).
    // Toc do: duong thang ROUTE_SPEED_CPS, khuc cua ROUTE_CURVE_CPS, gan dich tang toc (ne_vat_can_config.h).
    routeOn = routes.build(ROUTE_POINTS, ROUTE_POINT_COUNT, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    if (routeOn) {
        routes.addAlt(1, ROUTE2_TAIL, ROUTE2_TAIL_COUNT, ROUTE_BRANCH_X, ROUTE_BRANCH_Y);     // vong tren T14
        routes.addAlt(2, ROUTE3_TAIL, ROUTE3_TAIL_COUNT, ROUTE3_BRANCH_X, ROUTE3_BRANCH_Y);   // dai y ~ 680
        Ne::P.goalAt = routes.r[0].length() - 10; Ne::P.turnAt = 20000; Ne::P.turnOnObstacle = 0;
        Ne::P.hugWidth = ROUTE_HUG_WIDTH_MM;
        Ne::P.speed = ROUTE_SPEED_CPS; Ne::P.curveSpeed = ROUTE_CURVE_CPS;
#if MAP_GUARD
        brain.laneFn = Ne::laneCb; brain.laneCtx = &routes.guard;
        brain.laneScoreFn = Ne::laneScoreCb;   // NO_STOP: khong lan nao an toan -> lan it chat nhat (khong cham vung cam)
        brain.edgeFn = Ne::tailEdgeCb; brain.edgeCtx = &routes.guard;   // NO_STOP: lui ma duoi sat vien / vung cam -> thoi lui
        brain.rerouteFn = Ne::rerouteCb; brain.rerouteCtx = &routes;
        brain.boostFn = Ne::boostCb; brain.boostCtx = &routes;
#endif
        char l[48]; snprintf(l, sizeof(l), "R1_%d_R2_%d_AT_%d_R3_%d_AT_%d", int(routes.r[0].length()), int(routes.r[1].length()),
                             int(routes.sDiv[1]), int(routes.r[2].length()), int(routes.sDiv[2]));
        event("ROUTE", l);
    } else event("WARN", "ROUTE_EMPTY");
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
                   : state == State::Run ? true : (now % 1000) < 300 && (now / 150) % 2;
    digitalWrite(PC13, led ? LOW : HIGH);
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
