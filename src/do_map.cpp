// do_map.cpp: DO MAP bang tay (motor TAT). Ghi duong xe di de xe khac chay lai (ne_vat_can, ROUTE_ENABLE).
//
// Trinh tu:
//   Bat nguon, de xe NAM YEN ~1,5 s (LED nhay nhanh: do bias gyro) -> LED NHAY CHAM = san sang.
//   Dat xe o START (mui huong len), bam SW1 -> LED SANG LIEN TUC = dang do map: day tay xe theo duong muon di.
//   Bam SW1 lan nua -> ket thuc: gui #MAP_END roi NGUNG log, LED nhay cham lai.
//   Log #MAP_BEGIN / #MAPPT / #MAP_END chi duoc gui trong cua so giua hai lan bam SW1.
//   Muon do lai: bam SW1 (xe coi cho dang dung la START).
// Web (dieu_khien.html): ban do + vi tri xe 5 lan/giay (#RC), bam 📋 "Du lieu xe gui len" de sao chep log.
// Dong #MAPPT,i,x,y,huong: x, y = mm tren he toa do sa ban (START 300, -65, huong 90 do) - giong
//   src/ne_vat_can_route.h: dan cac cap {x, y} vao do (giu dong START dau tien) la xe chay lai duoc.
// Lenh: $GO / $STOP (= bam SW1), $MAP (in lai map vua do), $PING, $ID.
// Thong so banh / gyro: src/ne_vat_can_config.h. Nap: pio run -e do_map -t upload
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "static_route/telemetry.h"
#include "navigation/range_sensors.h"
#define UT_EXTERNAL_SINK   // UT dung chung hang doi tx (utSink o cuoi file)
#define UT_MAX_META 0
#include "telemetry/universal_telemetry.h"
#include "ne_vat_can_config.h"

namespace DoMap {
constexpr float Pi = 3.14159265f, Rad = Pi / 180.0f;
#include "navigation/board_pins.h"
uint8_t mpu = 0;
#include "navigation/encoder_imu.h"
using StaticRoute::TxQueue;

constexpr float StartX = 300, StartY = -65, StartH = 90 * Rad;   // START tren sa ban
constexpr float StepMm = 20;          // ghi 1 diem moi 20 mm xe di (hoac quay > 15 do tai cho)
constexpr int MaxPts = 400;           // 400 x 20 mm = 8 m
constexpr uint32_t ControlMs = 10, SendMs = 200, DumpMs = 50;  // in map: 20 dong/giay (khong lam day BLE)
constexpr int EncSign[2] = {ENC_SIGN_L, ENC_SIGN_R};
constexpr float Cpm[2] = {CPM_L / ENC_LEFT_SCALE, CPM_R / ENC_RIGHT_SCALE};

TxQueue tx;
enum class State : uint8_t { Calib, Ready, Rec };
State state = State::Calib;
float x = StartX, y = StartY, h = StartH, yawRate = 0, gyroBias = 0, dist = 0;
int16_t px[MaxPts], py[MaxPts], ph[MaxPts];   // diem da ghi: mm, mm, huong x10 (do)
int npts = 0, dumpAt = -1;                    // dumpAt >= 0: dang in map (dong ke tiep)
bool full = false;
float lastX = 0, lastY = 0, lastH = 0;
int32_t encTotal[2]{};
uint16_t prevCount[2]{};
uint32_t lastControl = 0, sendAt = 0, dumpTick = 0, gyroAt = 0, imuFixAt = 0, calibAt = 0, recAt = 0;
bool gyroOk = false, imuReset = false;

float wrap(float a) { while (a > Pi) a -= 2 * Pi; while (a < -Pi) a += 2 * Pi; return a; }
void push(const char *l) { tx.push(l); }
void event(const char *name, const char *detail) {
    char line[80]; snprintf(line, sizeof(line), "#EVT,%lu,%s,%s\r\n", (unsigned long)millis(), name, detail);
    tx.push(line);
}

// ---- gyro: bias khi dung yen 1,5 s; MPU im > 300 ms -> xen ke reset han / cau hinh lai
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

void addPoint() {
    if (npts >= MaxPts) { if (!full) { full = true; event("WARN", "MAP_FULL"); } return; }
    px[npts] = int16_t(lroundf(x)); py[npts] = int16_t(lroundf(y)); ph[npts] = int16_t(lroundf(h / Rad * 10));
    if (state == State::Rec) {
        char l[64];
        const int16_t hd = ph[npts];
        snprintf(l, sizeof(l), "#MAPPT,%d,%d,%d,%s%d.%d\r\n", npts, px[npts], py[npts],
                 hd < 0 ? "-" : "", abs(hd) / 10, abs(hd) % 10);
        push(l);  // gui diem ngay luc dang do; khong doi den sau khi bam dung
    }
    ++npts; lastX = x; lastY = y; lastH = h;
}
void startRec(uint32_t now) {
    x = StartX; y = StartY; h = StartH; dist = 0; npts = 0; full = false; dumpAt = -1;
    encTotal[0] = encTotal[1] = 0;
    state = State::Rec; recAt = now;
    push("#MAP_BEGIN,0,0,START,300,-65,90\r\n");
    addPoint();   // diem dau = START
    UT::status("REC", "PUSH_BY_HAND");
    event("REC_START", gyroOk ? "GYRO" : "NO_GYRO");
}
void stopRec() {
    if (npts == 0 || px[npts - 1] != int16_t(lroundf(x)) || py[npts - 1] != int16_t(lroundf(y))) addPoint();  // diem cuoi = dich
    char d[40]; snprintf(d, sizeof(d), "%d_PTS_%ld_MM", npts, lroundf(dist));
    event("REC_STOP", d);
    UT::status("READY", "MAP_DONE");
    char end[48]; snprintf(end, sizeof(end), "#MAP_END,%d,%ld\r\n", npts, lroundf(dist)); push(end);
    state = State::Ready;
    dumpAt = -1;  // khong in lai sau khi dung; $MAP van co the in lai khi nguoi dung yeu cau
}
// In map: #MAP_BEGIN,so_diem,quang_duong_mm  /  #MAPPT,i,x,y,huong_do  /  #MAP_END,so_diem
void serviceDump(uint32_t now) {
    if (dumpAt < 0 || now - dumpTick < DumpMs || tx.count > 1500) return;
    dumpTick = now;
    char l[64];
    if (dumpAt == 0) {
        snprintf(l, sizeof(l), "#MAP_BEGIN,%d,%ld,START,300,-65,90\r\n", npts, lroundf(dist)); push(l);
    }
    if (dumpAt < npts) {
        const int16_t hd = ph[dumpAt];
        snprintf(l, sizeof(l), "#MAPPT,%d,%d,%d,%s%d.%d\r\n", dumpAt, px[dumpAt], py[dumpAt],
                 hd < 0 ? "-" : "", abs(hd) / 10, abs(hd) % 10);
        push(l); ++dumpAt;
    } else {
        snprintf(l, sizeof(l), "#MAP_END,%d\r\n", npts); push(l);
        dumpAt = -1;
    }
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
    }
    if (fresh) gyroAt = now;
    reviveImu(now);
    if (state == State::Calib) {
        if (fresh && bias.sample(raw, ticks[0] || ticks[1])) {
            gyroOk = true; state = State::Ready; UT::status("READY", "PRESS_SW1");
        } else if (now - calibAt > 4000 && now - gyroAt > 300) {
            gyroOk = false; gyroBias = 0; state = State::Ready;   // khong co MPU: huong xe tu encoder
            UT::status("READY", "NO_GYRO"); event("WARN", "NO_GYRO");
        }
        return;
    }
    if (!gyroOk && fresh && state == State::Ready && bias.sample(raw, ticks[0] || ticks[1])) gyroOk = true;
    // vi tri: quang duong tu encoder, huong tu gyro (mat gyro > 100 ms: encoder x ENC_YAW_SCALE)
    const float dl = ticks[0] / Cpm[0], dr = ticks[1] / Cpm[1];
    const bool useGyro = gyroOk && now - gyroAt <= 100;
    if (fresh) yawRate = (raw - gyroBias) * Rad * GYRO_SIGN * GYRO_SCALE;
    if (!useGyro) yawRate = (dr - dl) / TRACK_MM / fmaxf(dt, 0.001f) * ENC_YAW_SCALE;
    const bool still = !ticks[0] && !ticks[1] && fabsf(yawRate) < 0.6f * Rad;
    const float dh = still ? 0 : yawRate * dt, ds = 0.5f * (dl + dr);
    x += ds * cosf(h + 0.5f * dh); y += ds * sinf(h + 0.5f * dh); h = wrap(h + dh);
    if (state == State::Rec) {
        dist += fabsf(ds);
        if (hypotf(x - lastX, y - lastY) >= StepMm || fabsf(wrap(h - lastH)) > 15 * Rad) addPoint();
    }
}

int tofOut(unsigned i, uint32_t now) {  // mm tu dau xe (da tru OFFSET), -1 khong thay vat, -2 cam bien tat
    if (!(RangeSensors::readyMask() & (1U << i))) return -2;
    const RangeSensors::Reading &r = RangeSensors::get(i);
    if (!RangeSensors::fresh(i, now) || r.mm == RangeSensors::NoTarget) return -1;
    const float v = (float(r.mm) - TOF_OFFSET[i]) * TOF_SCALE[i];
    return v > 0 ? int(lroundf(v)) : 1;
}
const char *stateName() { return state == State::Calib ? "CALIB" : state == State::Rec ? "REC" : "READY"; }
// #RC (dinh dang dieu_khien.html): web ve xe tren ban do trong luc do
void send(uint32_t now) {
    char line[200];
    snprintf(line, sizeof(line), "#RC,%lu,%s,%ld,%ld,%ld,%ld,%ld,0,0,%ld,0,0,%d,%d,%d,%d,%d,0,%s\r\n",
             (unsigned long)now, stateName(), lroundf(x), lroundf(y), lroundf(h / Rad * 10),
             (long)encTotal[0], (long)encTotal[1], lroundf(yawRate / Rad * 10),
             tofOut(0, now), tofOut(1, now), tofOut(2, now), tofOut(3, now), npts,
             state == State::Calib ? "CALIB" : state == State::Rec ? "REC" : "READY");
    tx.push(line, true);
}

// ---- SW1 (PB1, keo len) va lenh
void toggle(uint32_t now) {
    if (state == State::Ready) startRec(now);
    else if (state == State::Rec) stopRec();
}
void serviceButton(uint32_t now) {
    static bool prev = false; static uint32_t changedAt = 0;
    const bool down = digitalRead(SwitchPin) == LOW;
    if (down == prev || now - changedAt < 40) return;
    changedAt = now; prev = down;
    if (down) toggle(now);
}
char rx[24]; unsigned rxLen = 0;
void handle(const char *s, uint32_t now) {
    if (!strcmp(s, "$GO")) { if (state == State::Ready) startRec(now); }
    else if (!strcmp(s, "$STOP")) { if (state == State::Rec) stopRec(); }
    else if (!strcmp(s, "$MAP")) { if (state != State::Rec && npts) dumpAt = 0; }
    else if (!strcmp(s, "$PING")) { char l[32]; snprintf(l, sizeof(l), "#PONG,%s\r\n", stateName()); tx.push(l); }
    else if (!strcmp(s, "$ID")) UT::sendId();
    // $D, $GET, $SET... cua trang lai tay: bo qua
}
void serviceRx(uint32_t now) {
    for (int k = 0; k < 24 && Serial.available() > 0; ++k) {
        const int c = Serial.read();
        if (c == '\n' || c == '\r') { if (rxLen && rxLen < sizeof(rx)) { rx[rxLen] = 0; handle(rx, now); } rxLen = 0; }
        else if (rxLen < sizeof(rx)) rx[rxLen++] = char(c);
        else rxLen = sizeof(rx);
    }
}

void lowOut(uint32_t pin) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
void begin() {
    lowOut(PB0);   // TB6612 STBY thap: motor tat suot chuong trinh
    digitalWrite(PC13, HIGH); pinMode(PC13, OUTPUT);
    pinMode(SwitchPin, INPUT_PULLUP);
    for (int i = 0; i < 2; ++i) { lowOut(In1[i]); lowOut(In2[i]); lowOut(Pwm[i]); }
    for (uint32_t pin : Shut) lowOut(pin);
    Serial.setRx(PA10); Serial.setTx(PA9); Serial.begin(UT_BAUD, SERIAL_8N1);
    UT::begin("DO_MAP", "1", "ENC|IMU|TOF4|MAP", false);
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
    if (!initEncoders()) event("WARN", "ENCODER_INIT");
    if (!initImu() || !writeReg(Wire, mpu, 0x38, 1)) event("WARN", "MPU_INIT");
    RangeSensors::begin();
    prevCount[0] = uint16_t(TIM3->CNT); prevCount[1] = uint16_t(TIM2->CNT);
    lastControl = calibAt = millis();
    UT::status("CALIB", "KEEP_STILL");
}
void loop() {
    const uint32_t now = millis();
    serviceRx(now);
    serviceButton(now);
    RangeSensors::poll(now);
    if (now - lastControl >= ControlMs) control(now);
    if (state == State::Rec && now - sendAt >= SendMs) { sendAt = now; send(now); }
    serviceDump(now);
    UT::g.state = stateName();
    if (state == State::Rec) UT::service();
    // LED: nhay nhanh = do gyro (de yen), nhay cham = san sang, SANG LIEN TUC = dang do map
    const bool led = state == State::Calib ? (now / 100) % 2 : state == State::Ready ? (now / 500) % 2 : true;
    digitalWrite(PC13, led ? LOW : HIGH);
    const int room = Serial.availableForWrite();
    if (room > 0 && tx.count) {
        unsigned n = tx.contiguous();
        if (n > unsigned(room)) n = unsigned(room);
        if (n > 32) n = 32;
        tx.consume(Serial.write((const uint8_t *)tx.data + tx.head, n));
    }
}
}  // namespace DoMap

bool utSink(const char *line, bool important) { DoMap::tx.push(line, !important); return true; }
void setup() { DoMap::begin(); }
void loop() { DoMap::loop(); }
