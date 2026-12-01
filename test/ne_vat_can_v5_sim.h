#pragma once
#include <cstdlib>
// Mo phong xe + 4 VL53 + hop (dung chung: test/ne_vat_can_v5_host.cpp, test/ne_vat_can_v5_map.cpp).
// Mac dinh dung core V4 (src/ne_vat_can_v5/v5_core.h); -DSIM_OLD_CORE: core ban cu (src/ne_vat_can_core.h) de so sanh.
// GIA DINH MO PHONG (chua do tren xe): cam bien 45 mm truoc truc banh, ngang +-25 mm, goc 0 / +-35.43 do, non 25 do (5 tia),
// so do = khoang cach tu cam bien - 25 + OFFSET (sau khi tru OFFSET = mm tu "diem 0" cach cam bien 25 mm = dau xe).
// Than xe CAR_FRONT / CAR_REAR / CAR_LEFT / CAR_RIGHT. Banh: tre 0,12 s. Khong mo phong san / phan xa / truot banh.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#ifdef SIM_OLD_CORE
#include "ne_vat_can_core.h"
#define SIM_DECIDE
#ifndef CAR_LEFT_MM
#define CAR_LEFT_MM 55.0f
#define CAR_RIGHT_MM 55.0f
#endif
#else
#include "v5_core.h"
#define SIM_DECIDE || br.mode == Mode::Decide
#endif

namespace Sim {
using namespace Ne;
struct Box { float cx, cy, half; };      // he toa do luc bam SW1 (x = huong xe luc xuat phat, y trai)
constexpr float MountX = 45, MountY[4] = {25, 25, -25, -25}, Zero = 25;
#ifdef SIM_OLD_CORE
constexpr float MountDeg[4] = {35.43f, 0, 0, -35.43f};
#else
static const float (&MountDeg)[4] = TOF_ANGLE_DEG;   // goc tia lay tu config cua ban dang test (V5: 0 do, V5_SPEED: J9 / J10 +-10 do)
#endif

inline float rayBox(float ox, float oy, float a, const Box &b) {
    const float dx = cosf(a), dy = sinf(a);
    float t0 = 0, t1 = 1e9f;
    const float lo[2] = {b.cx - b.half, b.cy - b.half}, hi[2] = {b.cx + b.half, b.cy + b.half}, o[2] = {ox, oy}, d[2] = {dx, dy};
    for (int k = 0; k < 2; ++k) {
        if (fabsf(d[k]) < 1e-6f) { if (o[k] < lo[k] || o[k] > hi[k]) return -1; continue; }
        float ta = (lo[k] - o[k]) / d[k], tb = (hi[k] - o[k]) / d[k];
        if (ta > tb) { const float t = ta; ta = tb; tb = t; }
        t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
        if (t0 > t1) return -1;
    }
    return t0;
}
inline float boxDist(float x, float y, const Box &b) {
    const float dx = fmaxf(0, fabsf(x - b.cx) - b.half), dy = fmaxf(0, fabsf(y - b.cy) - b.half);
    return hypotf(dx, dy);
}
// khe ho nho nhat giua vien xe (hinh chu nhat xoay theo huong) va hop; < 0 = cham
inline float carGap(const Pose &p, const Box &b) {
    float g = 1e9f;
    const float c0 = cosf(p.h), s0 = sinf(p.h);
    for (float u = -CAR_REAR_MM; u <= CAR_FRONT_MM; u += 5) for (float v : {-CAR_RIGHT_MM, CAR_LEFT_MM})
        g = fminf(g, boxDist(p.x + u * c0 - v * s0, p.y + u * s0 + v * c0, b));
    for (float v = -CAR_RIGHT_MM; v <= CAR_LEFT_MM; v += 5) for (float u : {-CAR_REAR_MM, CAR_FRONT_MM})
        g = fminf(g, boxDist(p.x + u * c0 - v * s0, p.y + u * s0 + v * c0, b));
    // tam hop nam trong xe
    const float dx = b.cx - p.x, dy = b.cy - p.y, u = dx * c0 + dy * s0, v = -dx * s0 + dy * c0;
    if (u > -CAR_REAR_MM && u < CAR_FRONT_MM && v > -CAR_RIGHT_MM && v < CAR_LEFT_MM) g = -1;
    return g;
}

struct Event { float t, x, y, s, d, speed; std::string name, detail; bool hasPt; float px, py; };
struct Trace {
    std::vector<Pose> path;          // moi 50 ms (he toa do SW1)
    std::vector<Event> events;
    std::vector<float> boxGap;       // khe ho nho nhat voi tung hop
    std::vector<std::string> log;    // dong giong firmware (#RC 5 lan/s + #EVT) cho thu web
    std::string end, why;
    float minGap = 1e9f, maxAbsY = 0, minRatio = 1, minWheel = 1e9f, finalY = 0, finalH = 0, s = 0, t = 0;
    int avoids = 0; bool rejoined = false, reversed = false, negWheel = false;
    float maxSJump = 0;              // s (lo trinh) nhay lon nhat giua 2 buoc (nhap lai dung doan: nho)
    uint32_t maxChecks = 0;
    float minStraightOut = 1e9f;     // tia thang (J9 / J10) nho nhat khi dang OUT / BACK
    bool has(const char *n) const { for (const auto &e : events) if (e.name == n) return true; return false; }
    const Event *first(const char *n) const { for (const auto &e : events) if (e.name == n) return &e; return nullptr; }
    int count(const char *n) const { int k = 0; for (const auto &e : events) k += e.name == n; return k; }
};

struct Options {
    int coneRays = 2;                // tia moi ben truc (2: +-12.5 do)
    Route *route = nullptr;
    unsigned deadMask = 0;           // bit i: kenh i tat (khong bao gio co mau)
    unsigned staleMask = 0;          // bit i: kenh i ngung gui mau sau staleAfterMs
    uint32_t staleAfterMs = 0;
    unsigned errMask = 0;            // bit i: kenh i luon loi do (-1, ma 7: tin hieu yeu)
    bool push = false;               // day tay: Brain::observe, xe van chay theo lenh (mo phong nguoi day dung tuyen)
    bool verbose = false;
    bool makeLog = false;
    float startMapX = 300, startMapY = -65;   // #RC: vi tri tren sa ban = START + (x len, y trai) nhu firmware
    int maxSteps = 6000;
    int holdEndSteps = 500;          // V4: giu xe (khong dung han) lien tuc chung nay buoc (10 ms) -> ket thuc mo phong end = "HOLD"
    // V4.2: xe THAT troi so voi odometry (xe tin la dang di thang, thuc te quay them) - do/met di duoc, + = troi sang TRAI.
    // Log that 30/11: xe lech trai 20-50 mm so voi tuyen, so do bi / hop gan hon map 10-25 mm.
    float odoDriftDegPerM = 0;
    float rangeBiasMm = 0;           // V4: moi so do VL53 doc DAI HON that muc nay (log 2/12: ~ +25 mm luc dung o START)
    bool calAtStart = true;          // V4: nhu firmware: nap vai mau luc dung o START roi Brain::calibrateStart()
};

inline Trace run(Brain &br, const std::vector<Box> &boxes, const Options &o = Options()) {
    Trace r;
    r.boxGap.assign(boxes.size(), 1e9f);
    Pose p;   // tu the THAT (cam bien, cham hop)
    Pose e;   // tu the odometry xe TIN (bo dieu khien dung cai nay); trung p khi odoDriftDegPerM = 0
    float wl = 0, wr = 0;

#ifndef SIM_DIFF_GAIN
#define SIM_DIFF_GAIN 1.0f
#endif
#ifndef SIM_LAG
#define SIM_LAG 0.12f   // do tre dap ung toc do banh (s); log that 2/12: banh trong giam toc ~0,5 s (troi theo da) -> thu SIM_LAG=0.4..0.5
#endif
    const float dt = 0.01f;
    const float lag = getenv("SIM_LAG") ? float(atof(getenv("SIM_LAG"))) : SIM_LAG;            // moi truong: quet nhieu mo hinh banh trong 1 lan chay
    const float dGain = getenv("SIM_DIFF_GAIN") ? float(atof(getenv("SIM_DIFF_GAIN"))) : SIM_DIFF_GAIN;
    uint32_t now = 1000;
    if (o.route) o.route->idx = 0;
#ifndef SIM_OLD_CORE
    br.observe = o.push;
#endif
    br.start(now);
#ifndef SIM_OLD_CORE
    if (o.calAtStart) {   // xe dung cho o START: 3 vong mau 4 tia (khong nhieu), roi dat 0 cam bien
        for (int rep = 0; rep < 3; ++rep) for (unsigned i = 0; i < 4; ++i) {
            const float sx = MountX, sy = MountY[i];
            float best = -1;
            for (const Box &b : boxes) for (int c = -o.coneRays; c <= o.coneRays; ++c) {
                const float d = rayBox(sx, sy, (MountDeg[i] + c * 6.25f) * Rad, b);
                if (d >= 0 && (best < 0 || d < best)) best = d;
            }
            int raw = -1;
            if (best >= 0 && best < 1150) raw = int(lroundf(best - Zero + TOF_OFFSET[i] + o.rangeBiasMm));
            br.tof[i].sample(i, raw, now, VL53_NO_TARGET);
        }
        br.calibrateStart();
        for (unsigned i = 0; i < 4; ++i) br.tof[i].pending = false;
    }
#endif
    float lastS = 0;
    bool endLogged = false, held = false;
    int holdSteps = 0;
    char line[200];
    auto mapXY = [&](float x, float y, float &mx, float &my) { mx = o.startMapX - y; my = o.startMapY + x; };
    if (o.makeLog) { snprintf(line, sizeof(line), "#EVT,%u,RUN_START,%s", now, o.push ? "PUSH" : "GYRO"); r.log.push_back(line); }
    for (int k = 0; k < o.maxSteps && br.mode != Mode::Stop && br.mode != Mode::Done; ++k, now += 10) {
        for (unsigned i = 0; i < 4; ++i) {
            if ((k + i * 2) % 3) continue;   // 1 mau / 30 ms moi cam bien, lech pha
            if (o.deadMask >> i & 1) { br.tof[i].ok = false; continue; }
            if ((o.staleMask >> i & 1) && now - 1000 >= o.staleAfterMs) continue;
            const float sx = p.x + MountX * cosf(p.h) - MountY[i] * sinf(p.h), sy = p.y + MountX * sinf(p.h) + MountY[i] * cosf(p.h);
            float best = -1;
            for (const Box &b : boxes) for (int c = -o.coneRays; c <= o.coneRays; ++c) {
                const float d = rayBox(sx, sy, p.h + (MountDeg[i] + c * 6.25f) * Rad, b);
                if (d >= 0 && (best < 0 || d < best)) best = d;
            }
            int raw = -1;
            if (best >= 0 && best < 1150) raw = int(lroundf(best - Zero + TOF_OFFSET[i] + ((k * 7 + i * 3) % 7) - 3 + o.rangeBiasMm));
#ifdef SIM_OLD_CORE
            br.tof[i].sample(i, (o.errMask >> i & 1) ? -1 : raw, now);
#else
            if (o.errMask >> i & 1) br.tof[i].sample(i, -1, now, 7);
            else br.tof[i].sample(i, raw, now, VL53_NO_TARGET);
#endif
        }
        float ta = 0;
#ifdef SIM_OLD_CORE
        const Pose pc = p;
#else
        Pose pc = e; pc.x += br.dx; pc.y += br.dy;   // V4: uoc luong vi tri keo ve map (xe dat lech); xe THAT van o p
#endif
        const Pose q = o.route ? o.route->project(pc, REJOIN_LOOKAHEAD_MM, ta) : pc;
        if (k > 0) r.maxSJump = fmaxf(r.maxSJump, fabsf(q.x - lastS));
        lastS = q.x;
        const Mode before = br.mode;
#ifdef SIM_OLD_CORE
        const Command c = br.step(q, now, dt, ta);
#else
        const Command c = br.step(q, now, dt, ta, &pc, o.route);
#endif
        if (br.mode == Mode::Out && before != Mode::Out) ++r.avoids;
        if (br.mode == Mode::Reverse) r.reversed = true;
        if (c.l < 0 || c.r < 0) r.negWheel = true;
        if (br.mode != Mode::Stop && br.mode != Mode::Done && br.speed > 100) r.minWheel = fminf(r.minWheel, fminf(c.l, c.r));
#ifdef SIM_OLD_CORE
        for (const char *e = br.evt; e; e = nullptr, br.evt = nullptr) {
            const bool hp = false; const float ex = 0, ey = 0;
#else
        while (const char *e = br.popEvent()) {
            const bool hp = br.evtHasPt; const float ex = br.evtX, ey = br.evtY;
#endif
            r.events.push_back({(now - 1000) / 1000.0f, p.x, p.y, q.x, q.y, br.speed, e, br.evtDetail, hp, ex, ey});
            if (o.verbose) std::printf("    t=%5.2f s=%6.1f d=%6.1f h=%5.1f  %s %s\n", (now - 1000) / 1000.0, q.x, q.y, q.h / Rad, e, br.evtDetail);
            if (!strcmp(e, "REJOINED")) r.rejoined = true;
            if (o.makeLog) {
                std::string d = br.evtDetail;
                if (hp) { float mx, my; mapXY(ex, ey, mx, my); char t[32]; snprintf(t, sizeof(t), " @%ld;%ld", lroundf(mx), lroundf(my)); d += t; }
                snprintf(line, sizeof(line), "#EVT,%u,%s,%s", now, e, d.c_str()); r.log.push_back(line);
            }
        }
        if (o.makeLog && !endLogged && (br.mode == Mode::Stop || br.mode == Mode::Done)) {   // nhu firmware stopRun(): su kien truoc #RC
            endLogged = true;
            snprintf(line, sizeof(line), "#EVT,%u,%s,%s", now, br.mode == Mode::Done ? "DONE" : "STOP", br.why); r.log.push_back(line);
        }
        if (br.mode == Mode::Out || br.mode == Mode::Back)
            for (unsigned i : {1u, 2u}) { const float v = br.tof[i].value(now); if (v > 0) r.minStraightOut = fminf(r.minStraightOut, v); }
        if (br.mode == Mode::Out || br.mode == Mode::Back SIM_DECIDE) {
            const float kr = float(TARGET_R) / TARGET_L, a = fabsf(c.l), b = fabsf(c.r / kr);
            const float lo = fminf(a, b), hi = fmaxf(a, b);
            if (hi > 50) r.minRatio = fminf(r.minRatio, lo / hi);
        }
        // V4: xe dung yen vi DECIDE / TOO_CLOSE (giu, khong dung han) qua holdEndSteps buoc: ket thuc mo phong de khoi cho het gio
        if (br.speed < 1.0f && ((br.why[0] && !strcmp(br.why, "TOO_CLOSE")) SIM_DECIDE)) ++holdSteps; else holdSteps = 0;
        if (o.holdEndSteps > 0 && holdSteps >= o.holdEndSteps) { held = true; break; }
        // SIM_DIFF_GAIN: banh THAT chi tao ra ~50-65 % chenh toc do 2 banh ma lenh yeu cau (log that 2/12: ARX 1314 mau, tau 0,23 s, he so tinh 0,49 ne / 0,66 V4, R2 0,89)
        float tl = c.l, tr = c.r;
        if (dGain != 1.0f) {
            const float vl = c.l / CPM_L, vr = c.r / CPM_R, m = 0.5f * (vl + vr);
            tl = (m + dGain * (vl - m)) * CPM_L; tr = (m + dGain * (vr - m)) * CPM_R;
        }
        wl += (tl - wl) * dt / lag; wr += (tr - wr) * dt / lag;
        const float dl = wl / CPM_L * dt, dr = wr / CPM_R * dt, dh = (dr - dl) / TRACK_MM, ds = 0.5f * (dl + dr);
        const float dhTrue = dh + o.odoDriftDegPerM * Rad * 0.001f * ds;   // that: quay them (troi); odometry chi thay dh
        p.x += ds * cosf(p.h + 0.5f * dhTrue); p.y += ds * sinf(p.h + 0.5f * dhTrue); p.h = wrap(p.h + dhTrue);
        e.x += ds * cosf(e.h + 0.5f * dh); e.y += ds * sinf(e.h + 0.5f * dh); e.h = wrap(e.h + dh);
        for (size_t b = 0; b < boxes.size(); ++b) {
            const float g = carGap(p, boxes[b]);
            r.boxGap[b] = fminf(r.boxGap[b], g); r.minGap = fminf(r.minGap, g);
        }
        { float t2; const Pose q2 = o.route ? o.route->project(p, REJOIN_LOOKAHEAD_MM, t2) : p; r.maxAbsY = fmaxf(r.maxAbsY, fabsf(q2.y)); }
        if (k % 5 == 0) r.path.push_back(p);
        if (o.makeLog && k % 20 == 0) {   // #RC giong firmware (dinh dang dieu_khien.html / xem_xe.html)
            float mx, my; mapXY(p.x, p.y, mx, my);
            int tv[4];
            for (int i = 0; i < 4; ++i) { const float v = br.tof[i].value(now); tv[i] = !br.tof[i].ok ? -2 : v > 0 ? int(lroundf(v)) : -1; }
            snprintf(line, sizeof(line), "#RC,%u,%s,%ld,%ld,%ld,0,0,%d,%d,0,%d,%d,%d,%d,%d,%d,%d,%d,%s", now, modeName(br.mode), lroundf(mx), lroundf(my),
                     lroundf((90.0f + p.h / Rad) * 10), int(wl), int(wr), int(wl / 20), int(wr / 20), tv[0], tv[1], tv[2], tv[3], int(c.l), int(c.r),
                     modeName(br.mode));
            r.log.push_back(line);
        }
        r.t = (now - 1000) / 1000.0f;
    }
    r.path.push_back(p);
    r.end = br.mode == Mode::Done ? "DONE" : br.mode == Mode::Stop ? "STOP" : held ? "HOLD" : "TIMEOUT_SIM";
    r.why = br.why;
#ifndef SIM_OLD_CORE
    r.maxChecks = br.maxChecksPerStep;
#endif
    if (o.makeLog && !endLogged) { snprintf(line, sizeof(line), "#EVT,%u,STOP,%s", now, r.end == "DONE" ? r.why.c_str() : r.end == "HOLD" ? "HOLD" : "TIMEOUT_SIM"); r.log.push_back(line); }
    float t3; const Pose qe = o.route ? o.route->project(p, REJOIN_LOOKAHEAD_MM, t3) : p;
    r.finalY = qe.y; r.finalH = qe.h / Rad; r.s = qe.x;
    return r;
}
}  // namespace Sim
