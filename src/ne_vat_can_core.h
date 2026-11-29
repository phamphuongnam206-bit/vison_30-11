#pragma once
// Lo-gic ne vat can cho ne_vat_can.cpp: khong dung Arduino, chay duoc tren may tinh (test/ne_vat_can_host.cpp).
//
// He toa do: luc bam SW1 xe o (0, 0), huong 0 = duong thang can di (+x). y > 0 = ben trai.
// Moi buoc dieu khien: Brain::step(tu the xe, gio) -> toc do dich 2 banh (CPS).
//
//   STRAIGHT  di theo duong y = 0 (pure pursuit, nham truoc REJOIN_LOOKAHEAD_MM), gyro giu huong.
//             Vat thang truoc < TOF_SLOW_MM: giam toc dan. TOF_CONFIRM_COUNT mau moi lien tiep cua 1 cam bien
//             < AVOID_START_TOF[i] -> chon phia thoang hon, chuyen OUT.
//   OUT       lan ne y = +-WALL_TARGET_MM: xe om cua (banh trong >= AVOID_ARC_INNER x banh ngoai, lech huong
//             <= AVOID_TURN_DEG) sang lan ne, chay song song qua vat. Cam bien cheo phia vat thay vat gan hon
//             WALL_TARGET_MM -> day lan ne ra them (WALL_KP). Duoi xe qua het vat + PASS_MARGIN_MM va cam bien
//             cheo phia vat da thoang CLEAR_CONFIRM_COUNT mau -> BACK.
//   BACK      lan dich y = 0: om cua ve duong cu; lech ngang < REJOIN_XY_TOL_MM va lech huong < REJOIN_YAW_TOL_DEG
//             -> STRAIGHT. Gap vat moi trong luc ve -> ne tiep (OUT).
//   TURN      om cua re phai TURN_RIGHT_DEG (banh trong >= TURN_ARC_INNER x banh ngoai) khi:
//             - gap vat KE TIEP sau khi da ne TURN_ON_OBSTACLE vat (vat thu 2): khong ne, re phai luon; hoac
//             - di duoc TURN_AT_MM tinh tu cho bam SW1 (theo duong ban dau), dang STRAIGHT hoac dang quay ve
//               (BACK, da qua vat). Dang vong qua vat (OUT) -> re ngay khi qua vat.
//   FINAL     re xong: di thang FINAL_MM theo huong moi roi dung (DONE "FINISHED").
//   STOP      dung han: vat thang < BLOCK_MM (khong kip ne), ne qua AVOID_TIMEOUT_MS.
//   DONE      re xong va di het FINAL_MM.
#include <math.h>
#include <stdint.h>
#include "ne_vat_can_config.h"

namespace Ne {
constexpr float Pi = 3.14159265f, Rad = Pi / 180.0f;
constexpr unsigned Count = TOF_COUNT;
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
inline float wrap(float a) { while (a > Pi) a -= 2 * Pi; while (a < -Pi) a += 2 * Pi; return a; }

struct Pose { float x = 0, y = 0, h = 0; };

// Thong so doi duoc LUC CHAY (web: $GET / $SET, xem ne_vat_can.cpp). Mac dinh = ne_vat_can_config.h.
// Xe chi giu trong RAM: tat nguon la ve mac dinh (web tu gui lai ban da luu).
struct Params {
    float speed = TARGET_L;                    // SPEED_CPS: toc do di thang (CPS banh trai; phai theo ti le TARGET_R/TARGET_L)
    float avoidSpeed = AVOID_SPEED_RATIO;      // AVOID_SPEED: toc do khi ne / re = phan cua SPEED_CPS
    float hugWidth = WALL_TARGET_MM;           // HUG_WIDTH_MM: do rong vong om cua khi ne (tam xe cach duong cu)
    float avoidTurnDeg = AVOID_TURN_DEG;       // AVOID_TURN_DEG: lech huong toi da khi ne
    float avoidInner = AVOID_ARC_INNER;        // AVOID_INNER: banh trong >= muc nay x banh ngoai khi ne
    float backLen = BACK_LEN_MM;               // BACK_LEN_MM: duong cong S quay ve dai bay nhieu
    float backSpeed = BACK_SPEED_RATIO;        // BACK_SPEED: toc do quay ve = phan cua SPEED_CPS
    float reverseSpeed = REVERSE_SPEED_RATIO;  // REVERSE_SPEED: toc do lui tim duong khac = phan cua toc do ne
    float reverseMm = AVOID_REVERSE_MM;        // REVERSE_MM: lui toi da bay nhieu
    float reverseTurnDeg = REVERSE_TURN_DEG;   // REVERSE_TURN_DEG: vua lui vua xoay mui toi goc nay
    float turnAt = TURN_AT_MM;                 // TURN_AT_MM: khong gap vat 2, di bay nhieu thi re phai
    float finalMm = FINAL_MM;                  // FINAL_MM: re xong di bay nhieu roi dung
    float turnOnObstacle = TURN_ON_OBSTACLE;   // gap vat thu (n+1) -> re phai (0 = luon ne)
    float goalAt = 0;                          // > 0: di toi muc nay (theo lo trinh) thi dung "GOAL"
};
static Params P;

// Lo trinh bat ky (che do ROUTE): diem cach deu Step mm, lam muot, huong tung diem. Toa do "local" = he toa do
// odometry cua xe luc bam SW1 (goc tai xe, huong 0 = mui xe). project(): tu the xe -> tu the "Frenet"
// (x = quang duong doc lo trinh, y = lech ngang, + ben trai, h = lech huong so voi tiep tuyen) de Brain dung
// y nhu duong thang; turnAhead = lo trinh doi huong bao nhieu trong lookahead (bu do cong).
struct Route {
    static constexpr int Max = 220;
    static constexpr float Step = 20.0f;
    float x[Max], y[Max], th[Max];
    int n = 0, idx = 0;
    float length() const { return n > 1 ? (n - 1) * Step : 0; }
    // pts: he toa do sa ban; (sx, sy, sh): tu the xe luc bam SW1 tren sa ban (thuong = START, diem dau lo trinh)
    bool build(const float (*pts)[2], int m, float sx, float sy, float sh) {
        const float c = cosf(sh), s = sinf(sh);
        auto loc = [&](int i, float &lx, float &ly) {
            const float dx = pts[i][0] - sx, dy = pts[i][1] - sy;
            lx = dx * c + dy * s; ly = -dx * s + dy * c;
        };
        n = 0; idx = 0;
        if (m < 2) return false;
        float ax, ay; loc(0, ax, ay); x[0] = ax; y[0] = ay; n = 1;
        float need = Step;  // con bao nhieu mm toi diem lay mau tiep theo
        for (int i = 1; i < m && n < Max; ++i) {
            float bx, by; loc(i, bx, by);
            const float L = hypotf(bx - ax, by - ay);
            float t = 0;
            while (L - t >= need && n < Max) { t += need; x[n] = ax + (bx - ax) * t / L; y[n] = ay + (by - ay) * t / L; ++n; need = Step; }
            need -= L - t;
            ax = bx; ay = by;
        }
        // lam muot (log day tay co rung): 6 lan [1 2 1]/4, giu diem dau (xe dat o do) va diem cuoi (dich)
        for (int pass = 0; pass < 6; ++pass) {
            float px = x[0], py = y[0];
            for (int i = 1; i + 1 < n; ++i) {
                const float cx = x[i], cy = y[i];
                x[i] = 0.25f * (px + 2 * cx + x[i + 1]); y[i] = 0.25f * (py + 2 * cy + y[i + 1]);
                px = cx; py = cy;
            }
        }
        for (int i = 0; i < n; ++i) {
            const int a = i > 0 ? i - 1 : 0, b = i + 1 < n ? i + 1 : n - 1;
            th[i] = atan2f(y[b] - y[a], x[b] - x[a]);
        }
        return n >= 2;
    }
    Pose project(const Pose &w, float look, float &turnAhead) {
        int best = idx; float bd = 1e18f;
        const int lo = idx > 10 ? idx - 10 : 0, hi = idx + 60 < n ? idx + 60 : n;   // chi tim quanh cho cu: khong nhay
        for (int i = lo; i < hi; ++i) {
            const float dx = w.x - x[i], dy = w.y - y[i], d = dx * dx + dy * dy;
            if (d < bd) { bd = d; best = i; }
        }
        idx = best;
        const float tx = cosf(th[best]), ty = sinf(th[best]), dx = w.x - x[best], dy = w.y - y[best];
        Pose f;
        f.x = best * Step + dx * tx + dy * ty;
        f.y = -dx * ty + dy * tx;
        f.h = wrap(w.h - th[best]);
        int j = best + int(look / Step); if (j > n - 1) j = n - 1;
        turnAhead = wrap(th[j] - th[best]);
        return f;
    }
};

// Loc 1 cam bien: (RAW - OFFSET) x SCALE, median TOF_MEDIAN_SIZE mau, dem mau gan / xa lien tiep.
struct Tof {
    float win[TOF_MEDIAN_SIZE] = {};
    uint8_t n = 0, next = 0, near = 0, clear = 0;
    float mm = -1;          // da loc (mm that tu dau xe), -1 chua co / khong thay vat
    uint32_t at = 0;        // luc co mau moi nhat
    bool ok = false;        // cam bien chay
    void reset() { n = next = near = clear = 0; mm = -1; }
    // raw < 0: khong thay vat trong tam (khong vao bo loc, tinh la "thoang")
    void sample(unsigned i, int raw, uint32_t now) {
        at = now; ok = true;
        if (raw < 0 || raw > TOF_MAX_MM) { mm = -1; n = 0; near = 0; if (clear < 255) ++clear; return; }
        float v = (float(raw) - TOF_OFFSET[i]) * TOF_SCALE[i];
        if (v < 1) v = 1;
        win[next] = v; next = uint8_t((next + 1) % TOF_MEDIAN_SIZE); if (n < TOF_MEDIAN_SIZE) ++n;
        float s[TOF_MEDIAN_SIZE];
        for (unsigned k = 0; k < n; ++k) s[k] = win[k];
        for (unsigned a = 1; a < n; ++a) for (unsigned b = a; b > 0 && s[b - 1] > s[b]; --b) { const float t = s[b]; s[b] = s[b - 1]; s[b - 1] = t; }
        mm = n == 2 ? s[0] : s[n / 2];  // 2 mau: lay so gan hon (an toan)
        // xac nhan bang MAU MOI (khong phai median) de phan ung nhanh; median dung cho giam toc / thoang
        if (v < AVOID_START_TOF[i]) { if (near < 255) ++near; } else near = 0;
        if (v >= AVOID_CLEAR_TOF[i]) { if (clear < 255) ++clear; } else clear = 0;
    }
    bool fresh(uint32_t now) const { return ok && now - at <= TOF_STALE_MS; }
    float value(uint32_t now) const { return fresh(now) ? mm : -1; }  // -1: khong co so tin duoc
};

enum class Mode : uint8_t { Straight, Out, Back, Reverse, Turn, Final, Stop, Done };
inline const char *modeName(Mode m) {
    static const char *const n[] = {"STRAIGHT", "AVOID_OUT", "AVOID_BACK", "REVERSE", "TURN_RIGHT", "FINAL", "STOP", "DONE"};
    return n[uint8_t(m)];
}

struct Command { float l = 0, r = 0; };  // CPS banh trai / phai

class Brain {
public:
    Tof tof[Count];
    Mode mode = Mode::Done;
    int side = 0;              // +1 ne sang trai, -1 ne sang phai
    float yTarget = 0, obsEnd = 0, speed = 0, slow = 1;
    uint32_t avoidAt = 0;
    const char *why = "";      // ly do STOP / DONE
    // Su kien cho firmware gui (#EVT): ten + chi tiet; firmware doc roi xoa (evt = nullptr)
    const char *evt = nullptr; char evtDetail[48] = "";

    void start(uint32_t now) {
        mode = Mode::Straight; side = 0; yTarget = 0; speed = 0; slow = 1; why = ""; avoidAt = now;
        avoided = false; rejoinX = 0; avoidCount = 0; obs2 = false;
        for (auto &t : tof) { t.near = 0; t.clear = 0; }
    }
    void stop(const char *reason) { mode = Mode::Stop; why = reason; speed = 0; }

    // p: tu the so voi duong can di (duong thang: odometry; lo trinh: Route::project). turnAhead: lo trinh
    // doi huong bao nhieu trong lookahead (0 khi duong thang) -> cong vao huong muon de vao cua dung luc.
    Command step(const Pose &p, uint32_t now, float dt, float turnAhead = 0) {
        pathTurn = turnAhead;
        Command c;
        if (mode == Mode::Stop || mode == Mode::Done) { speed = 0; return c; }
        const float hDeg = wrap(p.h) / Rad;
        const float s1 = tof[1].value(now), s2 = tof[2].value(now);
        const float ahead = minPos(s1, s2);   // vat thang phia truoc gan nhat (-1 khong co)

        if (mode == Mode::Turn && fabsf(wrap(-TURN_RIGHT_DEG * Rad - p.h)) < REJOIN_YAW_TOL_DEG * Rad) {
            mode = Mode::Final; fx = p.x; fy = p.y; note("FINAL", p.x);
        }
        if (mode == Mode::Final && hypotf(p.x - fx, p.y - fy) >= P.finalMm) {
            mode = Mode::Done; why = "FINISHED"; note("FINISHED", p.y); return c;
        }
        // vat thang < BLOCK_MM: khong dam vao. Dang ne lan dau (chon sai phia: mat phang cua hop lam J9 / J10 doc nhu
        // nhau nen khong biet hop lech ben nao) -> lui AVOID_REVERSE_MM roi ne phia ben kia. Con lai: dung han.
        if (mode != Mode::Reverse && ahead > 0 && ahead < BLOCK_MM) {
            if (mode == Mode::Out && !flipped) {
                // Lui va xoay mui sang phia moi (-side): duoi vung ve phia cu, lui xong mui da huong san de ne lai
                mode = Mode::Reverse; rx = p.x; ry = p.y; hHold = -side * P.reverseTurnDeg * Rad; note("REVERSE", ahead);
            }
            else { stop("TOO_CLOSE"); note("TOO_CLOSE", ahead); return c; }
        }
        const float backed = hypotf(p.x - rx, p.y - ry);
        if (mode == Mode::Reverse && (backed >= P.reverseMm ||
                                      (backed >= 0.5f * P.reverseMm && fabsf(wrap(hHold - p.h)) < 5 * Rad))) {
            side = -side; flipped = true; mode = Mode::Out; avoidAt = now; hStart = p.h;
            for (auto &t : tof) t.near = 0;
            note(side > 0 ? "RETRY_LEFT" : "RETRY_RIGHT", p.x);
        }

        if (mode == Mode::Straight || mode == Mode::Back) {
            const int hit = trigger(now);
            if (hit >= 0) {
                // Vat thu 2 (da ne 1 vat roi): khong ne nua, re phai luon (TURN -> FINAL -> dung)
                if (P.turnOnObstacle > 0.5f && avoidCount >= P.turnOnObstacle) {
                    mode = Mode::Turn; side = 0; yTarget = 0; obs2 = true;
                    for (auto &t : tof) t.near = 0;
                    note("TURN_RIGHT_OBS2", tof[hit].mm);
                } else beginAvoid(p, hit, now);
            }
        }
        if (mode == Mode::Out) {
            if (now - avoidAt > AVOID_TIMEOUT_MS) { stop("AVOID_TIMEOUT"); note("AVOID_TIMEOUT", p.x); return c; }
            const unsigned diag = side > 0 ? 3 : 0, straightSide = side > 0 ? 2 : 1;  // cam bien phia vat
            float push = 0;
            const float dv = tof[diag].value(now);
            if (dv > 0 && dv < P.hugWidth) push = clampf(WALL_KP * (P.hugWidth - dv), 0, 100);
            yTarget = side * (P.hugWidth + push);
            const bool passed = p.x - CAR_REAR_MM * cosf(p.h) >= obsEnd + PASS_MARGIN_MM;
            const bool sideClear = tof[diag].clear >= CLEAR_CONFIRM_COUNT || !tof[diag].fresh(now) ||
                                   tof[diag].value(now) < 0;
            const float sv = tof[straightSide].value(now);
            if (passed && sideClear && !(sv > 0 && sv < AVOID_CLEAR_TOF[straightSide])) {
                mode = Mode::Back; yTarget = 0; bx0 = p.x; by0 = p.y; note("AVOID_BACK", p.x);
            }
        }
        if (mode == Mode::Back && fabsf(p.y) < REJOIN_XY_TOL_MM && fabsf(hDeg) < REJOIN_YAW_TOL_DEG) {
            mode = Mode::Straight; side = 0; avoided = true; rejoinX = p.x; note("REJOINED", p.x);
        }
        // Lo trinh (goalAt > 0): toi cuoi lo trinh -> dung GOAL (dang vong qua vat thi doi qua vat da)
        if (P.goalAt > 0 && (mode == Mode::Straight || mode == Mode::Back) && p.x >= P.goalAt) {
            mode = Mode::Done; why = "GOAL"; note("GOAL", p.x); return c;
        }
        // Diem re phai: TURN_AT_MM tu START (theo huong ban dau). Dang quay ve (da qua vat) cung re luon.
        if ((mode == Mode::Straight || mode == Mode::Back) && p.x >= P.turnAt) { mode = Mode::Turn; side = 0; yTarget = 0; note("TURN_RIGHT", p.x); }

        // ---- toc do goc: giam toc khi vat thang < TOF_SLOW_MM, khi ne = AVOID_SPEED_RATIO; doi toc do <= RAMP CPS/s
        slow = 1;
        if ((mode == Mode::Straight || mode == Mode::Final) && ahead > 0 && ahead < TOF_SLOW_MM) {
            const float span = float(TOF_SLOW_MM) - AVOID_START_TOF[1];
            slow = clampf(P.avoidSpeed + (1 - P.avoidSpeed) * (ahead - AVOID_START_TOF[1]) / (span > 1 ? span : 1),
                          P.avoidSpeed, 1);
        }
        if (mode != Mode::Straight && mode != Mode::Final) slow = P.avoidSpeed;  // ne, lui, re: cham
        if (mode == Mode::Back) slow = P.backSpeed;  // vat da o sau: ve duong nhanh hon, banh trong khong roi vung chet
        const float want = mode == Mode::Reverse ? -P.speed * P.avoidSpeed * P.reverseSpeed : P.speed * slow;
        const float stepMax = RAMP * dt;
        speed += clampf(want - speed, -stepMax, stepMax);

        // ---- lai: nham diem cach truoc REJOIN_LOOKAHEAD_MM tren lan yTarget; lech huong <= AVOID_TURN_DEG.
        // Lui: giu nguyen huong luc bat dau lui (lui thang).
        // Quay ve (BACK): nham gan hon (BACK_LOOKAHEAD_MM), lech toi BACK_TURN_DEG, om cua gat hon (BACK_ARC_INNER).
        const bool back = mode == Mode::Back;
        const float look = back ? BACK_LOOKAHEAD_MM : REJOIN_LOOKAHEAD_MM, turnMax = (back ? BACK_TURN_DEG : P.avoidTurnDeg) * Rad;
        float hWant = mode == Mode::Reverse ? hHold : clampf(atan2f(yTarget - p.y, look), -turnMax, turnMax);
        if (back) {  // bam duong cong chu S (cosin) tu lane ne ve duong cu trong BACK_LEN_MM: vao tiep tuyen, khong giat
            const float xa = p.x + look;
            const float u = clampf((xa - bx0) / P.backLen, 0, 1);
            const float ya = by0 * 0.5f * (1 + cosf(Pi * u));
            hWant = clampf(atan2f(ya - p.y, look), -turnMax, turnMax);
        }
        // bu do cong: diem nham cach truoc "look" tren duong cong lech ~ 1/2 goc doi huong trong doan do
        if (mode == Mode::Straight || mode == Mode::Out || mode == Mode::Back) hWant += 0.5f * turnAhead;
        if (mode == Mode::Turn || mode == Mode::Final) hWant = -TURN_RIGHT_DEG * Rad;  // huong moi sau khi re phai
        const float errDeg = wrap(hWant - p.h) / Rad;        // + : can quay trai
        const float v = speed, av = fabsf(v);
        float lim = HOLD_MAX * av;
        if (mode == Mode::Out || mode == Mode::Reverse) lim = av * (1 - P.avoidInner) / (1 + P.avoidInner);  // trong/ngoai >= ARC_INNER
        if (back) lim = av * (1 - BACK_ARC_INNER) / (1 + BACK_ARC_INNER);
        if (mode == Mode::Turn) lim = av * (1 - TURN_ARC_INNER) / (1 + TURN_ARC_INNER);
        const float diff = clampf(HOLD_GAIN * errDeg * (av / 400.0f), -lim, lim);  // lui cung chieu: (r - l) quyet dinh quay
        const float kr = float(TARGET_R) / float(TARGET_L);   // banh phai: cung mm/s voi banh trai
        c.l = v - diff;
        c.r = (v + diff) * kr;
        return c;
    }

private:
    static float minPos(float a, float b) { return a > 0 && b > 0 ? fminf(a, b) : a > 0 ? a : b; }
    void note(const char *name, float v) {
        evt = name;
        const long n = lroundf(v);
        char *p = evtDetail; long a = n < 0 ? -n : n; char tmp[12]; int k = 0;
        do { tmp[k++] = char('0' + a % 10); a /= 10; } while (a && k < 11);
        if (n < 0) *p++ = '-';
        while (k) *p++ = tmp[--k];
        *p = 0;
    }
    // Cam bien nao da du TOF_CONFIRM_COUNT mau moi < nguong (va con moi): tra chi so, -1 neu khong
    int trigger(uint32_t now) const {
        int best = -1; float bestMm = 1e9f;
        for (unsigned i = 0; i < Count; ++i) {
            if (!tof[i].fresh(now) || tof[i].near < TOF_CONFIRM_COUNT) continue;
            const float v = tof[i].mm;
            if (v > 0 && v < bestMm) { bestMm = v; best = int(i); }
        }
        return best;
    }
    void beginAvoid(const Pose &p, int hit, uint32_t now) {
        // Chon phia ne. Mat phang cua hop thuong lam J9 va J10 doc BANG NHAU (non 25 do cua 2 cam bien cung cham mat
        // hop) -> chi tin khi chenh >= 10 mm; khong thi xem cam bien cheo; van hoa -> AVOID_DEFAULT_SIDE.
        auto far = [&](unsigned i) { const float v = tof[i].value(now); return v > 0 ? v : 9999.0f; };
        // Hoa: lo trinh dang cong (> ~5 do trong lookahead) -> ne vao PHIA TRONG khuc cua (ngan hon, de du cho);
        // duong thang -> AVOID_DEFAULT_SIDE.
        side = pathTurn > 0.09f ? +1 : pathTurn < -0.09f ? -1 : AVOID_DEFAULT_SIDE;
        if (far(1) + 10 <= far(2)) side = -1;        // vat lech trai -> ne phai
        else if (far(2) + 10 <= far(1)) side = +1;   // vat lech phai -> ne trai
        else if (far(0) + 10 <= far(3)) side = -1;   // cheo trai thay vat gan hon
        else if (far(3) + 10 <= far(0)) side = +1;
        hStart = p.h; flipped = false;
        // mat truoc vat: x tam xe + dau xe + khoang do (tia cheo: chieu len huong di)
        const float d = tof[hit].mm * ((hit == 0 || hit == 3) ? cosf(35.43f * Rad) : 1.0f);
        const float front = p.x + (CAR_FRONT_MM + d) * cosf(p.h);
        obsEnd = front + OBSTACLE_DEPTH_MM;
        yTarget = side * P.hugWidth;
        mode = Mode::Out; avoidAt = now; ++avoidCount;
        for (auto &t : tof) t.near = 0;
        note(side > 0 ? "AVOID_LEFT" : "AVOID_RIGHT", tof[hit].mm);
        if (tof[hit].mm < AVOID_MIN_MM) late = true;
    }
    float hStart = 0;          // huong luc bat dau ne
    float rx = 0, ry = 0, hHold = 0;  // diem + huong luc bat dau lui
    float bx0 = 0, by0 = 0;           // diem bat dau quay ve (dau duong cong chu S)
    float pathTurn = 0;               // lo trinh doi huong trong lookahead (rad, + re trai): chon phia ne khi hoa
    bool avoided = false;             // da ne xong (ve duong) it nhat 1 lan
    uint8_t avoidCount = 0;           // so vat da ne (lui + ne lai cung 1 vat: van la 1)
public:
    bool obs2 = false;                // lan re phai nay do gap vat thu 2
private:
    float rejoinX = 0, fx = 0, fy = 0;  // x luc ve duong lan cuoi; diem bat dau doan FINAL
    bool flipped = false;      // lan ne nay da doi phia
public:
    bool late = false;         // lan ne vua roi bat dau muon (< AVOID_MIN_MM): firmware bao #EVT,LATE
};
}  // namespace Ne
