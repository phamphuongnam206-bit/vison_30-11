#pragma once
// NE_VAT_CAN_V2 - lo-gic ne vat (khong dung Arduino, chay duoc tren may tinh: test/ne_vat_can_v2_host.cpp).
// Phat trien tu src/ne_vat_can_core.h (ban chay tot d42ea39): giu bo lai OUT / BACK (duong cong S), REJOINED, GOAL va moi
// thong so dieu khien. Thay phan QUYET DINH theo y tuong Navigator cua Micromouse 4452731 (detectBlocks / isNewBlockHit /
// predictedRange: chi vat KHONG co trong map va dung tren doan sap chay moi phai tranh), khong dung A*: thu 2 cung bang chinh
// bo om cua cua xe. Route::project tim cuc bo lien tuc (khong nhay coc s o khuc cua gat).
//
//  1. Mau VL53 HOP LE: so voi so do DU KIEN tu map (5 tia trong non, hop + vung cam): khong ngan hon du kien = vat da biet.
//     Vat la o tam <= CONFIRM_RANGE_MM -> 3 diem tren cung non (truc, +-TOF_HALF_FOV_DEG) o toa do odometry: cam bien +
//     (so do + TOF_ZERO_MM) x huong tia (so do da la mm tu dau xe: khong cong CAR_FRONT_MM lan nua). Xa hon: chi "nghi co
//     vat" (diem tren truc) -> OBS, giam toc, phanh; khong dung de danh lai.
//     Mau HOP LE cua 1 kenh xoa diem cu nam TRONG non kenh do ma gan hon so do; lan do moi cua kenh thay cung cu cua chinh no.
//     -1 (FAR ma 4 / ERR ma khac), mau cu, kenh tat = CHUA BIET: khong la bang chung "thoang", khong xoa diem cua kenh khac
//     (FAR lap lai chi rut lai nghi van / diem do CHINH kenh do tao).
//  2. J9 / J10 thay vat la (xac nhan >= TOF_CONFIRM_COUNT mau) trong hanh lang than xe, cach dau xe <= EVAL_MM -> OBS, danh gia
//     (may trang thai, moi buoc dieu khien <= ROLL_BUDGET phep kiem tra; khong sin / cos / sqrt trong vong du doan):
//       STAY : bam tuyen, hinh chu nhat than xe (CAR_FRONT/REAR/LEFT/RIGHT_MM) xoay theo huong moi 20 mm, khe voi vat la >=
//              PASS_GAP_MM + GEOM_MARGIN_MM -> bam tuyen tiep (hop ben canh tuyen). J8 / J11 khong mo danh gia.
//       L / R: du doan CHINH bo lai cua step(): vao cua -> qua vat -> BACK -> REJOINED, lan +-w (w = max(HUG_WIDTH_MM, can de
//              qua vat); GAP thi thu rong dan, bi hop map chan thi hep / rong dan). Dat khi: khe vat la >= AVOID_GAP_MM +
//              GEOM_MARGIN_MM ca doan, khe hop map / vung cam / bien san >= KNOWN_GAP_MM, nhap lai duoc, w <= LANE_MAX_MM va
//              <= CURVE_LANE_RATIO x ban kinh cong (phia trong cua), co map, kenh cheo + thang phia do song, mau moi, khong ERR.
//     Ca 2 dat: khe lon hon (chenh >= 10 mm); hoa -> cho mau moi neu con kip, roi luat ban cu (J9/J10, J8/J11), phia trong
//     khuc cua, AVOID_DEFAULT_SIDE. Om cua khi vat <= COMMIT_MM (180 = moc ban cu), som hon neu doi them 1 vong se mat cung.
//  3. Chua co cung: toi moc phai phanh -> DECIDE (phanh theo quang dung, danh gia lai voi mau moi); vat <= DECIDE_STOP_MM ->
//     dung han: NO_ROOM (2 ben thieu cho) / NO_SIDE_DATA (thieu du lieu) / TOO_CLOSE (vat hien ra qua sat).
//     autoSteer = false (GEOM_MEASURED = 0): chi ghi phia du dinh (AVOID_PLAN ... LOG_ONLY), dung truoc vat (LOG_ONLY).
//     observe = true (day tay, motor tat): khong dung, chi danh gia + ghi log (PUSH).
//  4. Chay toi: khong lui, khong xoay tai cho; 2 banh >= 0; do cong <= AVOID_INNER / BACK_ARC_INNER (nhu ban cu).
//     Dang om cua / quay ve ma tia thang < OUT_BLOCK_MM: dung han TOO_CLOSE (ban cu: lui roi ne phia kia).
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "v2_config.h"

namespace Ne {
constexpr float Pi = 3.14159265f, Rad = Pi / 180.0f;
constexpr unsigned Count = TOF_COUNT;
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
inline float wrap(float a) { while (a > Pi) a -= 2 * Pi; while (a < -Pi) a += 2 * Pi; return a; }

struct Pose { float x = 0, y = 0, h = 0; };

// Thong so doi duoc LUC CHAY (web: $GET / $SET). Mac dinh = v2_config.h (phan dieu khien = ban chay tot).
struct Params {
    float speed = TARGET_L;
    float avoidSpeed = AVOID_SPEED_RATIO;
    float hugWidth = WALL_TARGET_MM;
    float avoidTurnDeg = AVOID_TURN_DEG;
    float avoidInner = AVOID_ARC_INNER;
    float backLen = BACK_LEN_MM;
    float backSpeed = BACK_SPEED_RATIO;
    float reverseSpeed = REVERSE_SPEED_RATIO;  // V2 khong lui: giu ten de web khong bao loi thong so
    float reverseMm = AVOID_REVERSE_MM;
    float reverseTurnDeg = REVERSE_TURN_DEG;
    float turnAt = TURN_AT_MM;
    float finalMm = FINAL_MM;
    float turnOnObstacle = TURN_ON_OBSTACLE;
    float goalAt = 0;
    float evalMm = EVAL_MM;          // V2
    float commitMm = COMMIT_MM;
    float avoidGap = AVOID_GAP_MM;
    float passGap = PASS_GAP_MM;
    float laneMax = LANE_MAX_MM;
};
static Params P;

// Lo trinh (giong ban cu) + frenet(): chieu 1 diem len lo trinh KHONG doi idx; world(): Frenet -> odometry.
struct Route {
    static constexpr int Max = 220;
    static constexpr float Step = 20.0f;
    float x[Max], y[Max], th[Max], c[Max], sn[Max];   // c / sn: cos / sin cua th (tinh san cho du doan)
    int n = 0, idx = 0;
    float length() const { return n > 1 ? (n - 1) * Step : 0; }
    bool build(const float (*pts)[2], int m, float sx, float sy, float sh) {
        const float c = cosf(sh), s = sinf(sh);
        auto loc = [&](int i, float &lx, float &ly) {
            const float dx = pts[i][0] - sx, dy = pts[i][1] - sy;
            lx = dx * c + dy * s; ly = -dx * s + dy * c;
        };
        n = 0; idx = 0;
        if (m < 2) return false;
        float ax, ay; loc(0, ax, ay); x[0] = ax; y[0] = ay; n = 1;
        float need = Step;
        for (int i = 1; i < m && n < Max; ++i) {
            float bx, by; loc(i, bx, by);
            const float L = hypotf(bx - ax, by - ay);
            float t = 0;
            while (L - t >= need && n < Max) { t += need; x[n] = ax + (bx - ax) * t / L; y[n] = ay + (by - ay) * t / L; ++n; need = Step; }
            need -= L - t;
            ax = bx; ay = by;
        }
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
            this->c[i] = cosf(th[i]); sn[i] = sinf(th[i]);
        }
        return n >= 2;
    }
    // V2: tim CUC BO lien tuc tu cho cu (di toi / lui khi diem ke ben gan hon). Ban cu tim gan nhat trong [idx-10, idx+60]:
    // xe lech ~220 mm vao phia trong khuc cua gat (lech > ban kinh cua) thi nhay coc s toi ~200 mm (cat goc, nhap sai doan).
    Pose project(const Pose &w, float look, float &turnAhead) {
        auto d2 = [&](int i) { const float dx = w.x - x[i], dy = w.y - y[i]; return dx * dx + dy * dy; };
        int best = idx < n ? idx : n - 1;
        for (int k = 0; k < 60 && best + 1 < n && d2(best + 1) <= d2(best); ++k) ++best;
        for (int k = 0; k < 10 && best > 0 && d2(best - 1) < d2(best); ++k) --best;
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
    void frenet(float wx, float wy, int lo, int hi, float &s, float &d, float &tx, float &ty) const {
        if (lo < 0) lo = 0;
        if (hi > n) hi = n;
        int best = lo; float bd = 1e18f;
        for (int i = lo; i < hi; ++i) {
            const float dx = wx - x[i], dy = wy - y[i], dd = dx * dx + dy * dy;
            if (dd < bd) { bd = dd; best = i; }
        }
        tx = cosf(th[best]); ty = sinf(th[best]);
        const float dx = wx - x[best], dy = wy - y[best];
        s = best * Step + dx * tx + dy * ty;
        d = -dx * ty + dy * tx;
    }
    Pose world(float s, float d, float h) const {
        int i = int(s / Step);
        if (i < 0) i = 0;
        if (i > n - 1) i = n - 1;
        const float u = s - i * Step, c = cosf(th[i]), sn = sinf(th[i]);
        Pose w;
        w.x = x[i] + u * c - d * sn; w.y = y[i] + u * sn + d * c; w.h = th[i] + h;
        return w;
    }
};

// Trang thai 1 mau VL53 (V2 tach rieng de chan doan; #RC van gui -1 cho ca FAR va ERR)
enum class TofKind : uint8_t { Valid, Far, Err };
constexpr uint8_t VL53_VALID = 11, VL53_NO_TARGET = 4;

// Loc 1 cam bien (giong ban cu) + last / kind / status / pending cho V2.
struct Tof {
    float win[TOF_MEDIAN_SIZE] = {};
    uint8_t n = 0, next = 0, near = 0, clear = 0, farRun = 0;   // farRun: so mau FAR lien tiep
    float mm = -1, last = -1;
    uint32_t at = 0;
    bool ok = false, pending = false;
    TofKind kind = TofKind::Err;
    uint8_t status = 0xFF;   // ma trang thai VL53 cua mau moi nhat (11 hop le, 4 khong co vat, 7 tin hieu yeu, 10 qua gan...)
    void reset() { n = next = near = clear = farRun = 0; mm = last = -1; pending = false; }
    // raw < 0: khong co so do hop le; st: ma trang thai VL53 (4 / >1200 mm = FAR, con lai = ERR)
    void sample(unsigned i, int raw, uint32_t now, uint8_t st = VL53_NO_TARGET) {
        at = now; ok = true; pending = true; status = raw >= 0 ? VL53_VALID : st;
        if (raw < 0 || raw > TOF_MAX_MM) {
            kind = raw > TOF_MAX_MM || st == VL53_NO_TARGET || st == VL53_VALID ? TofKind::Far : TofKind::Err;
            farRun = kind == TofKind::Far ? uint8_t(farRun < 255 ? farRun + 1 : 255) : 0;
            mm = -1; last = -1; n = 0; near = 0;
            if (clear < 255) ++clear;
            return;
        }
        kind = TofKind::Valid; farRun = 0;
        float v = (float(raw) - TOF_OFFSET[i]) * TOF_SCALE[i];
        if (v < 1) v = 1;
        last = v;
        win[next] = v; next = uint8_t((next + 1) % TOF_MEDIAN_SIZE); if (n < TOF_MEDIAN_SIZE) ++n;
        float s[TOF_MEDIAN_SIZE];
        for (unsigned k = 0; k < n; ++k) s[k] = win[k];
        for (unsigned a = 1; a < n; ++a) for (unsigned b = a; b > 0 && s[b - 1] > s[b]; --b) { const float t = s[b]; s[b] = s[b - 1]; s[b - 1] = t; }
        mm = n == 2 ? s[0] : s[n / 2];
        if (v < AVOID_START_TOF[i]) { if (near < 255) ++near; } else near = 0;
        if (v >= AVOID_CLEAR_TOF[i]) { if (clear < 255) ++clear; } else clear = 0;
    }
    bool fresh(uint32_t now) const { return ok && now - at <= TOF_STALE_MS; }
    float value(uint32_t now) const { return fresh(now) ? mm : -1; }
};

// Giu thu tu cu (web / log doc ten), V2 them DECIDE o cuoi.
enum class Mode : uint8_t { Straight, Out, Back, Reverse, Turn, Final, Stop, Done, Decide };
inline const char *modeName(Mode m) {
    static const char *const n[] = {"STRAIGHT", "AVOID_OUT", "AVOID_BACK", "REVERSE", "TURN_RIGHT", "FINAL", "STOP", "DONE", "DECIDE"};
    return n[uint8_t(m)];
}

struct Command { float l = 0, r = 0; };
// Vat da biet (he toa do odometry luc bam SW1): hop co dinh, vi tri hop ngau nhien, vung cam. Hinh chu nhat thang truc.
struct KnownRect { float x0, y0, x1, y1; };

class Brain {
public:
    Tof tof[Count];
    Mode mode = Mode::Done;
    int side = 0;
    float yTarget = 0, obsEnd = 0, speed = 0, slow = 1;
    uint32_t avoidAt = 0;
    const char *why = "";
    char evtDetail[72] = "";
    bool evtHasPt = false; float evtX = 0, evtY = 0;   // su kien kem 1 diem (odometry): firmware doi ra toa do sa ban
    bool obs2 = false, late = false;
    bool observe = false;   // day tay (motor tat): khong dung, khong om cua, chi danh gia + ghi log
    bool autoSteer = V2_AUTO_STEER != 0;   // false: chi ghi phia du dinh, dung truoc vat (LOG_ONLY). Firmware: theo GEOM_MEASURED
    // thong ke cho test / log thoi gian tinh
    uint32_t rollouts = 0, rectChecks = 0, maxChecksPerStep = 0;

    // Map: hop / vung cam (rect), san [x0..x1] x [y0..y1]. Khong goi = khong co map -> cung ne thieu du lieu (NO_MAP).
    void setMap(const KnownRect *r, int n, float x0, float y0, float x1, float y1) {
        known = r; knownN = n; ax0 = x0; ay0 = y0; ax1 = x1; ay1 = y1; hasMap = true;
    }

    void start(uint32_t now) {
        mode = Mode::Straight; side = 0; yTarget = 0; speed = 0; slow = 1; why = ""; avoidAt = now;
        avoidCount = 0; obs2 = false; late = false; memN = 0; evalStage = 0; evalAt = 0; committed = false;
        obsLogged = stayLogged = stopLogged = closeLogged = false; decideWhy = ""; pushRoom = 0; lane = 0; evQ = evN = 0;
        for (auto &f : farSus) f = Far();
        for (auto &r : res) r = Cand();
        job = Job(); latencyMm = 15; evalCycleMs = 100; fastSide = 0; pick = 0; checkKind = 0; nChecks = iCheck = 0; checkOk = true;
        tries[0] = tries[1] = tries[2] = 0; obsDist = 0; needL = needR = 0; closeEvidence = false; earlyWhy = ""; obsEnd = 0;
        cacheH = 1e9f; kapNow = 0; bx0 = by0 = 0; fx = fy = 0; hStart = 0;
        lastSig = 0; lastPick = 0; planOnly = false; rollouts = rectChecks = maxChecksPerStep = 0;
        for (unsigned i = 0; i < Count; ++i) { tof[i].near = 0; tof[i].clear = 0; tof[i].pending = false; clearCnt[i] = 0; lastKnown[i] = false; unkRun[i] = 0; }
    }
    void stop(const char *reason) { mode = Mode::Stop; why = reason; speed = 0; }
    const char *popEvent() {
        if (!evN) return nullptr;
        const Ev &e = ev[evQ]; evQ = uint8_t((evQ + 1) % EvMax); --evN;
        memcpy(evtDetail, e.detail, sizeof(evtDetail));
        evtHasPt = e.hasPt; evtX = e.x; evtY = e.y;
        return e.name;
    }

    // p: tu the so voi duong can di (Route::project). world: tu the odometry (nullptr = p, duong thang).
    Command step(const Pose &p, uint32_t now, float dt, float turnAhead = 0, const Pose *world = nullptr, const Route *route = nullptr) {
        pathTurn = turnAhead; rt = route; stepChecks = 0; lastNow = now;
        const Pose W = world ? *world : p;
        Command c;
        if (mode == Mode::Stop || mode == Mode::Done) { speed = 0; return c; }
        for (unsigned i = 0; i < Count; ++i) if (tof[i].pending) { tof[i].pending = false; ingest(i, p, W, now); }
        prune(p, now);
        const float hDeg = wrap(p.h) / Rad;
        const float s1 = tof[1].value(now), s2 = tof[2].value(now);
        const float ahead = minPos(s1, s2);

        if (mode == Mode::Turn && fabsf(wrap(-TURN_RIGHT_DEG * Rad - p.h)) < REJOIN_YAW_TOL_DEG * Rad) {
            mode = Mode::Final; fx = p.x; fy = p.y; note("FINAL", p.x);
        }
        if (mode == Mode::Final && hypotf(p.x - fx, p.y - fy) >= P.finalMm) {
            mode = Mode::Done; why = "FINISHED"; note("FINISHED", p.y); return c;
        }
        // vat thang qua gan: dung han (V2 khong lui). Hop trong map: nguong KNOWN_BLOCK_MM (tuyen day tay di sat hop).
        const bool turning = mode == Mode::Out || mode == Mode::Back;
        const float blockAt = turning ? OUT_BLOCK_MM : (lastKnown[1] || lastKnown[2]) && mode == Mode::Straight ? KNOWN_BLOCK_MM : BLOCK_MM;
        if (ahead > 0 && ahead < blockAt) {
            if (!observe) { stop("TOO_CLOSE"); fmt("TOO_CLOSE", "%ld v=%ld", lroundf(ahead), lroundf(speed)); return c; }
            if (!closeLogged) { closeLogged = true; fmt("TOO_CLOSE", "%ld PUSH", lroundf(ahead)); }
        } else closeLogged = false;

        // ---- vat la chan doan sap chay (J9 / J10): danh gia 2 cung
        float block = -1e9f;
        if (mode == Mode::Straight || mode == Mode::Back || mode == Mode::Decide) {
            block = blockingAhead(p);
            if (block > -1e8f && block <= P.evalMm) {
                if (!obsLogged) { obsLogged = true; logObs(p, block); }
                if (!evalStage && now - evalAt >= EVAL_PERIOD_MS) beginEval(p, now, block);
                if (evalStage) runEval(p, now);
                // toi moc phai phanh ma lan danh gia gan nhat CHUA co cung kha thi: DECIDE (phanh theo quang dung, danh gia lai)
                if (mode == Mode::Straight && !lastPick && block <= brakePoint()) enterDecide(decideWhy[0] ? decideWhy : "WAIT");
                if (mode == Mode::Decide && block <= DECIDE_STOP_MM) {
                    // chua danh gia xong (vat hien ra qua sat) = TOO_CLOSE
                    // FAR_ONLY (vat chi thay tu xa, chua xac nhan o gan) = thieu du lieu
                    const char *w = !decideWhy[0] || !strcmp(decideWhy, "WAIT") ? "TOO_CLOSE" : !strcmp(decideWhy, "FAR_ONLY") ? "NO_SIDE_DATA" : decideWhy;
                    if (!observe) { fmt("STOP_BEFORE", "%s d=%ld v=%ld", w, lroundf(block), lroundf(speed)); stop(w); return c; }
                    if (!stopLogged) { stopLogged = true; fmt("STOP_BEFORE", "%s d=%ld PUSH", w, lroundf(block)); }
                }
            } else {
                evalStage = 0;
                if (mode == Mode::Decide) { mode = Mode::Straight; noteText("OBS_GONE", ""); }
                obsLogged = stayLogged = stopLogged = false; lastSig = 0; decideWhy = ""; lastPick = 0; planOnly = false;
            }
        }
        if (mode == Mode::Out) {
            if (now - avoidAt > AVOID_TIMEOUT_MS) { stop("AVOID_TIMEOUT"); note("AVOID_TIMEOUT", p.x); return c; }
            const unsigned diag = side > 0 ? 3 : 0, straightSide = side > 0 ? 2 : 1;  // cam bien phia vat
            float push = 0;
            const float dv = tof[diag].value(now);
            if (dv > 0 && dv < P.hugWidth && !lastKnown[diag]) push = clampf(WALL_KP * (P.hugWidth - dv), 0, pushRoom);
            yTarget = side * (lane + push);
            const bool passed = p.x - CAR_REAR_MM * cosf(p.h) >= obsEnd + PASS_MARGIN_MM;
            const bool sideClear = clearCnt[diag] >= CLEAR_CONFIRM_COUNT || !tof[diag].fresh(now);
            const float sv = tof[straightSide].value(now);
            if (passed && sideClear && !(sv > 0 && sv < AVOID_CLEAR_TOF[straightSide] && !lastKnown[straightSide])) {
                mode = Mode::Back; yTarget = 0; bx0 = p.x; by0 = p.y; note("AVOID_BACK", p.x);
            }
        }
        if (mode == Mode::Back && fabsf(p.y) < REJOIN_XY_TOL_MM && fabsf(hDeg) < REJOIN_YAW_TOL_DEG) {
            mode = Mode::Straight; side = 0; committed = false; note("REJOINED", p.x);
            fmtPt("REJOIN_AT", W, "s=%ld y=%ld", lroundf(p.x), lroundf(p.y));
        }
        if (P.goalAt > 0 && (mode == Mode::Straight || mode == Mode::Back || mode == Mode::Decide) && p.x >= P.goalAt) {
            mode = Mode::Done; why = "GOAL"; note("GOAL", p.x); return c;
        }
        if ((mode == Mode::Straight || mode == Mode::Back) && p.x >= P.turnAt) { mode = Mode::Turn; side = 0; yTarget = 0; note("TURN_RIGHT", p.x); }

        // ---- toc do (ban cu) + DECIDE: cham + phanh theo quang dung toi DECIDE_STOP_MM
        slow = 1;
        if ((mode == Mode::Straight || mode == Mode::Final) && ahead > 0 && ahead < TOF_SLOW_MM) {
            const float span = float(TOF_SLOW_MM) - AVOID_START_TOF[1];
            slow = clampf(P.avoidSpeed + (1 - P.avoidSpeed) * (ahead - AVOID_START_TOF[1]) / (span > 1 ? span : 1),
                          P.avoidSpeed, 1);
        }
        if (mode != Mode::Straight && mode != Mode::Final) slow = P.avoidSpeed;
#if OBS_SLOW
        if (mode == Mode::Straight && block > -1e8f && block <= P.evalMm && !observe) slow = fminf(slow, P.avoidSpeed);   // nghi chan tuyen: cham ngay
#endif
        if (mode == Mode::Back) slow = P.backSpeed;
        float want = P.speed * slow;
        if (mode == Mode::Decide && !observe) {
            want = P.speed * P.avoidSpeed * DECIDE_SPEED;
            if (block > -1e8f) want = fminf(want, brakeSpeed(block - DECIDE_STOP_MM));
        }
        const float stepMax = RAMP * dt;
        speed += clampf(want - speed, -stepMax, stepMax);

        // ---- lai (ban cu)
        const bool back = mode == Mode::Back;
        const float look = back ? BACK_LOOKAHEAD_MM : REJOIN_LOOKAHEAD_MM, turnMax = (back ? BACK_TURN_DEG : P.avoidTurnDeg) * Rad;
        float hWant = clampf(atan2f(yTarget - p.y, look), -turnMax, turnMax);
        if (back) {
            const float xa = p.x + look;
            const float u = clampf((xa - bx0) / P.backLen, 0, 1);
            const float ya = by0 * 0.5f * (1 + cosf(Pi * u));
            hWant = clampf(atan2f(ya - p.y, look), -turnMax, turnMax);
        }
        if (mode == Mode::Straight || mode == Mode::Out || mode == Mode::Back || mode == Mode::Decide) hWant += 0.5f * turnAhead;
        if (mode == Mode::Turn || mode == Mode::Final) hWant = -TURN_RIGHT_DEG * Rad;
        const float errDeg = wrap(hWant - p.h) / Rad;
        const float v = speed, av = fabsf(v);
        float lim = HOLD_MAX * av;
        if (mode == Mode::Out) lim = av * (1 - P.avoidInner) / (1 + P.avoidInner);
        if (back) lim = av * (1 - BACK_ARC_INNER) / (1 + BACK_ARC_INNER);
        if (mode == Mode::Turn) lim = av * (1 - TURN_ARC_INNER) / (1 + TURN_ARC_INNER);
        const float diff = clampf(HOLD_GAIN * errDeg * (av / 400.0f), -lim, lim);
        const float kr = float(TARGET_R) / float(TARGET_L);
        kapNow = av > 50 ? 2 * diff / (av * TRACK_MM) : 0;
        c.l = v - diff;
        c.r = (v + diff) * kr;
        if (c.l < 0) c.l = 0;   // chay toi: khong banh nao quay lui
        if (c.r < 0) c.r = 0;
        if (stepChecks > maxChecksPerStep) maxChecksPerStep = stepChecks;
        return c;
    }

    int memCount() const { return memN; }

private:
    // ================= bo nho vat la (toa do odometry + Frenet luc ghi) =================
    // seenBy: bit i = kenh i da thay; minR: tam gan nhat da thay (tu cam bien); axis: nam tren TRUC tia (vi tri kha di nhat)
    struct Obs { float x, y, s, d, tx, ty, minR; uint32_t at; uint8_t hits, sensor, seenBy; bool axis; };
    static constexpr int MemMax = 40;
    Obs mem[MemMax];
    int memN = 0;
    uint8_t clearCnt[Count] = {};
    uint8_t unkRun[Count] = {};   // so mau HOP LE lien tiep cua kenh i bao vat la (xac nhan bang mau moi)
    // "nghi co vat" tu so do XA (> CONFIRM_RANGE_MM): diem tren truc tia, chi de giam toc / phanh, khong de danh lai
    struct Far { float s = 0, d = 0, x = 0, y = 0; uint32_t at = 0; bool on = false; } farSus[Count];
    bool lastKnown[Count] = {};
    const KnownRect *known = nullptr;
    int knownN = 0;
    bool hasMap = false;
    float ax0 = 0, ay0 = 0, ax1 = 0, ay1 = 0;
    const Route *rt = nullptr;
    uint32_t stepChecks = 0;
    float kapNow = 0;   // do cong cua lenh vua ra (1/mm): du doan lai bat dau tu do

    static float mmPerS(float cps) { return cps / CPM_L; }
    // quang duong xe chay trong 1 vong danh gia (do lai moi vong, >= EVAL_PERIOD_MS), toi thieu 30 mm
    float cycleMm() const { return fmaxf(30, 1.3f * mmPerS(speed) * fmaxf(float(EVAL_PERIOD_MS), float(evalCycleMs)) * 0.001f + 15); }
    // quang dung (mm) tu toc do v (CPS) voi 70 % RAMP + tre 0,1 s
    float brakeDist(float v) const { const float vm = mmPerS(fabsf(v)), a = mmPerS(0.7f * RAMP); return vm * vm / (2 * a) + vm * 0.1f; }
    float brakePoint() const { return fmaxf(P.commitMm, DECIDE_STOP_MM + brakeDist(speed) + 20); }
    // toc do (CPS) con dung kip trong d mm
    float brakeSpeed(float d) const { return d <= 0 ? 0 : sqrtf(2 * 0.7f * RAMP * CPM_L * d); }

    // goc cam bien + huong truc tia (cos / sin): chi 1 cap sin / cos moi buoc dieu khien (cache theo W.h)
    float cacheH = 1e9f, cacheC = 1, cacheS = 0;
    void sensorAt(unsigned i, const Pose &W, float &ox, float &oy, float &ca, float &sa) {
        if (W.h != cacheH) { cacheH = W.h; cacheC = cosf(W.h); cacheS = sinf(W.h); }
        const float c = cacheC, s = cacheS;
        ox = W.x + TOF_MOUNT_X[i] * c - TOF_MOUNT_Y[i] * s;
        oy = W.y + TOF_MOUNT_X[i] * s + TOF_MOUNT_Y[i] * c;
        static float mc[Count], ms[Count]; static bool init = false;
        if (!init) { init = true; for (unsigned k = 0; k < Count; ++k) { mc[k] = cosf(TOF_ANGLE_DEG[k] * Rad); ms[k] = sinf(TOF_ANGLE_DEG[k] * Rad); } }
        ca = c * mc[i] - s * ms[i]; sa = s * mc[i] + c * ms[i];
    }
    // xoay huong (c, s) them goc co dinh k x buoc (cos / sin hang so)
    static void rot(float c, float s, float kc, float ks, float &oc, float &os) { oc = c * kc - s * ks; os = s * kc + c * ks; }
    bool isKnown(float x, float y) const {
        if (!hasMap) return false;
        if (x < ax0 + MAP_MARGIN_MM || x > ax1 - MAP_MARGIN_MM || y < ay0 + MAP_MARGIN_MM || y > ay1 - MAP_MARGIN_MM) return true;
        for (int k = 0; k < knownN; ++k) if (rectDist2(x, y, known[k]) < MAP_MARGIN_MM * MAP_MARGIN_MM) return true;
        return false;
    }
    void toFrenet(float x, float y, float &s, float &d, float &tx, float &ty) const {
        if (!rt) { s = x; d = y; tx = 1; ty = 0; return; }
        rt->frenet(x, y, rt->idx - 5, rt->idx + 45, s, d, tx, ty);
    }
    void remove(int j) { mem[j] = mem[--memN]; }
    // so do HOP LE cua 1 kenh: xoa diem cu nam trong non kenh do (thu hep 20 %) ma gan hon so do
    // only != 0: chi xoa diem ma CHI cac kenh trong 'only' da thay (rut lai diem nghi cua chinh kenh do)
    void carve(float ox, float oy, float c, float s, float range, uint8_t only = 0) {
        static const float tn = tanf(0.8f * TOF_HALF_FOV_DEG * Rad);
        for (int j = memN - 1; j >= 0; --j) {
            if (only && (mem[j].seenBy & ~only)) continue;
            const float dx = mem[j].x - ox, dy = mem[j].y - oy;
            const float along = dx * c + dy * s, across = -dx * s + dy * c;
            if (along > 0 && along < range && fabsf(across) < along * tn) remove(j);
        }
    }
    // so do du kien (tinh tu cam bien) theo map: tia gan nhat trong 5 tia cua non cat hop / vung cam. 1e9 = khong co gi
    float predictedRange(float ox, float oy, float ca, float sa, float maxR) const {
        float best = 1e9f;
        static const float hc = cosf(0.5f * TOF_HALF_FOV_DEG * Rad), hs = sinf(0.5f * TOF_HALF_FOV_DEG * Rad);
        static const float fc[5] = {2 * hc * hc - 1, hc, 1, hc, 2 * hc * hc - 1}, fs[5] = {-2 * hs * hc, -hs, 0, hs, 2 * hs * hc};
        for (int k = 0; k < knownN; ++k) {
            const KnownRect &b = known[k];
            if (rectDist2(ox, oy, b) > maxR * maxR) continue;
            for (int f = 0; f < 5; ++f) {
                float dx, dy; rot(ca, sa, fc[f], fs[f], dx, dy);
                float t0 = 0, t1 = 1e9f; bool hit = true;
                const float lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1}, o[2] = {ox, oy}, d[2] = {dx, dy};
                for (int q = 0; q < 2 && hit; ++q) {
                    if (fabsf(d[q]) < 1e-6f) { if (o[q] < lo[q] || o[q] > hi[q]) hit = false; continue; }
                    float ta = (lo[q] - o[q]) / d[q], tb = (hi[q] - o[q]) / d[q];
                    if (ta > tb) { const float t = ta; ta = tb; tb = t; }
                    t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
                    if (t0 > t1) hit = false;
                }
                if (hit) best = fminf(best, t0);
            }
        }
        return best;
    }
    // lan do HOP LE moi cua kenh i thay cung cu CHUA kenh khac xac nhan cua chinh kenh i (cung gan hon = hep hon)
    void supersede(unsigned i) {
        for (int j = memN - 1; j >= 0; --j) if (mem[j].seenBy == uint8_t(1U << i)) remove(j);
    }
    void insert(float x, float y, unsigned i, uint32_t now, float range, bool axis) {
        for (int j = 0; j < memN; ++j)
            if (fabsf(mem[j].x - x) < MERGE_MM && fabsf(mem[j].y - y) < MERGE_MM) {
                mem[j].at = now; if (mem[j].hits < unkRun[i]) mem[j].hits = unkRun[i];   // giu vi tri cu (khong keo diem)
                mem[j].seenBy |= uint8_t(1U << i);
                mem[j].minR = fminf(mem[j].minR, range); mem[j].axis |= axis;
                return;
            }
        Obs o; o.x = x; o.y = y; o.at = now; o.hits = unkRun[i]; o.sensor = uint8_t(i); o.seenBy = uint8_t(1U << i); o.minR = range; o.axis = axis;
        toFrenet(x, y, o.s, o.d, o.tx, o.ty);
        if (P.goalAt > 0 && o.s > P.goalAt + CAR_FRONT_MM + 40) return;   // sau dich: khong lien quan
        if (memN < MemMax) { mem[memN++] = o; return; }
        int old = 0;
        for (int j = 1; j < memN; ++j) if (mem[j].at < mem[old].at) old = j;
        mem[old] = o;
    }
    void ingest(unsigned i, const Pose &p, const Pose &W, uint32_t now) {
        (void)p;
        const Tof &t = tof[i];
        float ox, oy, ca, sa; sensorAt(i, W, ox, oy, ca, sa);
        if (t.kind != TofKind::Valid) {   // FAR / ERR: chua biet - khong la "thoang", khong xoa diem cua kenh khac
            lastKnown[i] = false; unkRun[i] = 0;
            if (t.kind == TofKind::Far) {
                if (clearCnt[i] < 255) ++clearCnt[i];   // chi de biet da qua vat (doan OUT)
                // ma 4 lap lai: rut lai nghi van / diem nghi CHI do kenh nay tao, o gan (kenh khac khong duoc xoa bang -1)
                if (FAR_RETRACT_MM > 0 && t.farRun >= 2) {
                    farSus[i].on = false;
                    carve(ox, oy, ca, sa, FAR_RETRACT_MM + TOF_ZERO_MM[i], uint8_t(1U << i));
                }
            }
            return;
        }
        const float range = t.last + TOF_ZERO_MM[i];
        carve(ox, oy, ca, sa, range - CARVE_TOL_MM);
        // Micromouse detectBlocks: mau giai thich duoc bang map (khong ngan hon du kien) = vat da biet
        const float expect = hasMap ? predictedRange(ox, oy, ca, sa, range + 150) : 1e9f;
        lastKnown[i] = range >= expect - (SHORT_MARGIN_MM + SHORT_RANGE_TOL * expect) || isKnown(ox + range * ca, oy + range * sa);
        if (t.last >= AVOID_CLEAR_TOF[i] || lastKnown[i]) { if (clearCnt[i] < 255) ++clearCnt[i]; } else clearCnt[i] = 0;
        if (lastKnown[i] || t.last > EVIDENCE_MAX_MM) { unkRun[i] = 0; farSus[i].on = false; return; }
        if (unkRun[i] < 255) ++unkRun[i];
        if (range > CONFIRM_RANGE_MM) {   // xa: chi "nghi co vat" (diem tren truc), KHONG thanh diem vat de quyet dinh
            Far &f = farSus[i];
            f.x = ox + range * ca; f.y = oy + range * sa; f.at = now; f.on = !isKnown(f.x, f.y);
            float tx, ty; toFrenet(f.x, f.y, f.s, f.d, tx, ty);
            return;
        }
        farSus[i].on = false;
        supersede(i);
        // tam gan: vat co the nam bat ky dau tren cung non (truc + 2 mep, lech <= +-71 mm)
        static const float ec = cosf(TOF_HALF_FOV_DEG * Rad), es = sinf(TOF_HALF_FOV_DEG * Rad);
        for (int k = -1; k <= 1; ++k) {
            float dc, dsn; rot(ca, sa, k ? ec : 1, k * es, dc, dsn);
            const float x = ox + range * dc, y = oy + range * dsn;
            if (!isKnown(x, y)) insert(x, y, i, now, range, k == 0);
        }
    }
    void prune(const Pose &p, uint32_t now) {
        for (int j = memN - 1; j >= 0; --j)
            if (now - mem[j].at > MEM_AGE_MS || mem[j].s < p.x - CAR_REAR_MM - 250) remove(j);
        for (auto &f : farSus) if (f.on && now - f.at > 2 * EVIDENCE_FRESH_MS) f.on = false;   // nghi van khong lap lai: bo
    }
    void corridor(const Pose &p, float margin, float &lo, float &hi) const {
        const float y0 = mode == Mode::Back ? p.y : 0;
        lo = fminf(0, y0) - CAR_RIGHT_MM - margin;
        hi = fmaxf(0, y0) + CAR_LEFT_MM + margin;
    }
    // J9 / J10 thay vat la (diem gan da xac nhan, hoac nghi van tu xa) trong hanh lang than xe phia truoc: khoang cach tu
    // dau xe doc lo trinh, -1e9 neu khong. nearOnly: chi tinh diem gan (bang chung de danh lai), mau moi.
    float blockingAhead(const Pose &p, bool nearOnly = false) const {
        float lo, hi; corridor(p, reqU(), lo, hi);
        float best = 1e9f;
        for (int j = 0; j < memN; ++j) {
            const Obs &o = mem[j];
            if (!(o.seenBy & 6) || o.hits < TOF_CONFIRM_COUNT || o.d < lo || o.d > hi) continue;   // chi J9 / J10 mo danh gia
            if (nearOnly && lastNow - o.at > EVIDENCE_FRESH_MS) continue;
            const float d = o.s - (p.x + CAR_FRONT_MM);
            if (d >= -10 && d < best) best = d;
        }
        for (unsigned i = 1; !nearOnly && i <= 2; ++i) {
            const Far &f = farSus[i];
            if (!f.on || unkRun[i] < TOF_CONFIRM_COUNT || f.d < lo || f.d > hi) continue;
            const float d = f.s - (p.x + CAR_FRONT_MM);
            if (d >= -10 && d < best) best = d;
        }
        return best < 1e8f ? best : -1e9f;
    }
    static float reqU() { return P.avoidGap + GEOM_MARGIN_MM; }

    // ================= du doan 1 cung: chinh bo lai cua step(), he Frenet, buoc 20 mm, tre banh =================
    // Moi buoc: hinh chu nhat than xe (CAR_FRONT/REAR/LEFT/RIGHT_MM) xoay theo huong, dat vao toa do odometry; khe ho voi vat la
    // (moi diem keo dai OBSTACLE_DEPTH_MM doc lo trinh: cam bien chi thay mat truoc), vat da biet (map) va bien san.
    // Blue Pill khong co FPU: khong goi sin / cos / sqrt trong vong du doan (xoay dan, atan2 xap xi, so binh phuong khoang cach);
    // 1 du doan chia ra nhieu buoc dieu khien, moi buoc toi da ROLL_BUDGET don vi (1 = 1 phep kiem tra diem / hinh chu nhat).
    struct Roll { float gU = 1e9f, gK = 1e9f, sRejoin = 0; bool done = false; };
    // atan2 sai < 0,0002 rad (Micromouse planner.cpp, NAV_LOW_MEMORY)
    static float fastAtan2(float y, float x) {
        const float ax = fabsf(x), ay = fabsf(y), mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
        if (mx < 1e-9f) return 0.0f;
        const float a = mn / mx, s = a * a;
        float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
        if (ay > ax) r = 1.57079633f - r;
        if (x < 0.0f) r = 3.14159265f - r;
        return y < 0.0f ? -r : r;
    }
    static float fastCosPi(float u) {   // cos(pi u), u trong [0, 1], sai < 1e-4
        const float t = Pi * (u - 0.5f), t2 = t * t;
        return -t * (1 - t2 / 6 * (1 - t2 / 20 * (1 - t2 / 42)));
    }
    static float sgnSq(float d) { return d < 0 ? -d * d : d * d; }
    static float sgnSqrt(float q) { return q >= 1e17f ? 1e9f : q < 0 ? -sqrtf(-q) : sqrtf(q); }
    // khe ho (binh phuong, co dau: < 0 = lan vao) tu diem toi hinh chu nhat than xe
    float gap2Pt(const Pose &w, float c, float s, float px, float py) {
        ++stepChecks; ++rectChecks;
        const float dx = px - w.x, dy = py - w.y;
        const float u = dx * c + dy * s, v = -dx * s + dy * c;
        const float du = fmaxf(0, fmaxf(u - CAR_FRONT_MM, -CAR_REAR_MM - u)), dv = fmaxf(0, fmaxf(v - CAR_LEFT_MM, -CAR_RIGHT_MM - v));
        if (du > 0 || dv > 0) return du * du + dv * dv;
        const float pen = fminf(fminf(CAR_FRONT_MM - u, u + CAR_REAR_MM), fminf(CAR_LEFT_MM - v, v + CAR_RIGHT_MM));
        return -pen * pen;
    }
    static float rectDist2(float x, float y, const KnownRect &b) {
        const float dx = fmaxf(0, fmaxf(b.x0 - x, x - b.x1)), dy = fmaxf(0, fmaxf(b.y0 - y, y - b.y1));
        return dx * dx + dy * dy;
    }
    float gap2Rect(const Pose &w, float c, float s, const KnownRect &b) {
        static const float cu[4] = {CAR_FRONT_MM, CAR_FRONT_MM, -CAR_REAR_MM, -CAR_REAR_MM}, cv[4] = {CAR_LEFT_MM, -CAR_RIGHT_MM, -CAR_RIGHT_MM, CAR_LEFT_MM};
        float g = 1e18f; bool hit = false;
        for (int k = 0; k < 4; ++k) {   // goc xe + trung diem canh xe -> hop
            const int m = (k + 1) % 4;
            for (int h = 0; h < 2; ++h) {
                const float u = h ? 0.5f * (cu[k] + cu[m]) : cu[k], v = h ? 0.5f * (cv[k] + cv[m]) : cv[k];
                const float d = rectDist2(w.x + u * c - v * s, w.y + u * s + v * c, b);
                if (d <= 0) hit = true;
                g = fminf(g, d);
            }
        }
        const float bx[4] = {b.x0, b.x1, b.x1, b.x0}, by[4] = {b.y0, b.y0, b.y1, b.y1};
        for (int k = 0; k < 4; ++k) {   // goc hop -> xe
            const float d = gap2Pt(w, c, s, bx[k], by[k]);
            if (d <= 0) hit = true;
            g = fminf(g, d);
        }
        stepChecks += 2; rectChecks += 2;
        return hit ? fminf(g, 0) - 1 : g;
    }
    // Du doan dang chay (co the keo dai nhieu buoc dieu khien)
    struct Job {
        bool active = false, stay = false;
        Pose p0; float lane = 0, obsEndS = 0, delay = 0, sEnd = 0;
        float s = 0, y = 0, h = 0, ch = 1, sh = 0, kap = 0, bx = 0, by = 0, gU2 = 1e18f, gK2 = 1e18f;
        int phase = 0, k = 0;
        Roll r;
    } job;
    void startJob(const Pose &p, float laneY, float obsEndS, float delay) {
        Job &j = job;
        j = Job(); j.active = true; j.stay = laneY == 0; j.p0 = p; j.lane = laneY; j.obsEndS = obsEndS; j.delay = delay;
        j.s = p.x; j.y = p.y; j.h = p.h; j.ch = cosf(p.h); j.sh = sinf(p.h); j.phase = j.stay ? 0 : 1;
        j.sEnd = j.stay ? p.x + P.evalMm + CAR_FRONT_MM + OBSTACLE_DEPTH_MM : p.x + 2500;
    }
    // true: co vat la / hop map / bien san trong tam (con phai kiem tiep)
    bool gapsAt(Job &j) {
        bool near = false;
        Pose w; float c, s;
        if (rt) {   // Frenet (s, d, h) -> odometry: cos / sin tiep tuyen tinh san trong lo trinh
            int i = int(j.s / Route::Step); if (i < 0) i = 0; if (i > rt->n - 1) i = rt->n - 1;
            const float u = j.s - i * Route::Step, tc = rt->c[i], ts = rt->sn[i];
            w.x = rt->x[i] + u * tc - j.y * ts; w.y = rt->y[i] + u * ts + j.y * tc;
            c = tc * j.ch - ts * j.sh; s = ts * j.ch + tc * j.sh;
        } else { w.x = j.s; w.y = j.y; c = j.ch; s = j.sh; }
        for (int q = 0; q < memN; ++q) {
            const Obs &o = mem[q];
            const float ds = o.s - j.s;   // vat [o.s, o.s + DEPTH]; xe [-REAR, FRONT] + 150 mm du
            if (ds > CAR_FRONT_MM + 150 || ds < -CAR_REAR_MM - OBSTACLE_DEPTH_MM - 150 || fabsf(o.d - j.y) > 220) continue;
            near = true;
            for (float t : {0.0f, 0.5f * OBSTACLE_DEPTH_MM, float(OBSTACLE_DEPTH_MM)})
                j.gU2 = fminf(j.gU2, gap2Pt(w, c, s, o.x + t * o.tx, o.y + t * o.ty));
        }
        if (!hasMap) return near;
        for (int k = 0; k < knownN; ++k) {
            const KnownRect &b = known[k];
            if (w.x < b.x0 - 300 || w.x > b.x1 + 300 || w.y < b.y0 - 300 || w.y > b.y1 + 300) continue;
            near = true;
            if (w.x < b.x0 - 200 || w.x > b.x1 + 200 || w.y < b.y0 - 200 || w.y > b.y1 + 200) continue;
            j.gK2 = fminf(j.gK2, gap2Rect(w, c, s, b));
        }
        static const float cu[4] = {CAR_FRONT_MM, CAR_FRONT_MM, -CAR_REAR_MM, -CAR_REAR_MM}, cv[4] = {CAR_LEFT_MM, -CAR_RIGHT_MM, -CAR_RIGHT_MM, CAR_LEFT_MM};
        for (int k = 0; k < 4; ++k) {   // bien san
            const float x = w.x + cu[k] * c - cv[k] * s, y = w.y + cu[k] * s + cv[k] * c;
            const float e = fminf(fminf(x - ax0, ax1 - x), fminf(y - ay0, ay1 - y));
            if (e < 300) near = true;
            j.gK2 = fminf(j.gK2, sgnSq(e));
        }
        return near;
    }
    // chay tiep du doan toi da ROLL_BUDGET don vi; true = xong (ket qua o job.r)
    bool runJob() {
        Job &j = job;
        const uint32_t start = stepChecks;
        const float ds = 20, turnA = P.avoidTurnDeg * Rad, turnB = BACK_TURN_DEG * Rad;
        while (j.k < 160 && j.s < j.sEnd) {
            if (stepChecks - start >= ROLL_BUDGET) return false;   // het ngan sach buoc nay: lam tiep buoc sau
            stepChecks += 2;   // tich phan 1 buoc ~ 2 don vi
            ++j.k;
            float v, hWant, ratioLim;
            const bool hold = j.s < j.p0.x + j.delay;
            if (j.phase == 1 && !hold && j.s - CAR_REAR_MM * j.ch >= j.obsEndS + PASS_MARGIN_MM) { j.phase = 2; j.bx = j.s; j.by = j.y; }
            if (j.phase == 2 && fabsf(j.y) < REJOIN_XY_TOL_MM && fabsf(j.h) < REJOIN_YAW_TOL_DEG * Rad) { j.r.done = true; j.r.sRejoin = j.s; break; }
            if (j.phase == 0 || hold) {
                v = P.speed * P.avoidSpeed; hWant = clampf(fastAtan2(-j.y, REJOIN_LOOKAHEAD_MM), -turnA, turnA); ratioLim = HOLD_MAX;
            } else if (j.phase == 1) {
                v = P.speed * P.avoidSpeed; hWant = clampf(fastAtan2(j.lane - j.y, REJOIN_LOOKAHEAD_MM), -turnA, turnA);
                ratioLim = (1 - P.avoidInner) / (1 + P.avoidInner);
            } else {
                v = P.speed * P.backSpeed;
                const float u = clampf((j.s + BACK_LOOKAHEAD_MM - j.bx) / P.backLen, 0, 1), ya = j.by * 0.5f * (1 + fastCosPi(u));
                hWant = clampf(fastAtan2(ya - j.y, BACK_LOOKAHEAD_MM), -turnB, turnB);
                ratioLim = (1 - BACK_ARC_INNER) / (1 + BACK_ARC_INNER);
            }
            const float errDeg = wrap(hWant - j.h) / Rad;
            const float diff = clampf(HOLD_GAIN * errDeg * (v / 400.0f), -ratioLim * v, ratioLim * v);
            const float kCmd = 2 * diff / (v * TRACK_MM), lagLen = fmaxf(1, mmPerS(v) * ROLL_LAG_S);
            j.kap += (kCmd - j.kap) * fminf(1, ds / lagLen);
            const float dh = j.kap * ds;
            const float cm = j.ch - 0.5f * dh * j.sh, sm = j.sh + 0.5f * dh * j.ch;   // huong giua buoc
            j.s += cm * ds; j.y += sm * ds; j.h = wrap(j.h + dh);
            float c2 = j.ch - dh * sm, s2 = j.sh + dh * cm;
            const float nrm = 1.5f - 0.5f * (c2 * c2 + s2 * s2);   // chuan hoa (1 buoc Newton)
            j.ch = c2 * nrm; j.sh = s2 * nrm;
            const bool near = gapsAt(j);
            // doan quay ve, da qua vat ma khong con gi trong tam 300 mm: duong cong S chac chan ve toi tuyen -> dung du doan som
            if (j.phase == 2 && !near && j.s > j.obsEndS + CAR_REAR_MM + 150) {
                j.r.done = true; j.r.sRejoin = j.bx + P.backLen + BACK_LOOKAHEAD_MM; break;
            }
        }
        j.r.gU = sgnSqrt(j.gU2); j.r.gK = sgnSqrt(j.gK2);
        if (j.stay) j.r.done = true;
        j.active = false; ++rollouts;
        return true;
    }

    // ================= danh gia: may trang thai, moi buoc dieu khien chay tiep du doan dang do =================
    // 1 STAY -> 2 cung trai (thu nhieu lan) -> 3 cung phai -> 4 chon -> 5 kiem tra "doi them 1 chu ky" -> 6 ket luan
    struct Cand { float lane = 0, gU = 1e9f, gK = 1e9f, sRejoin = 0; const char *why = "-"; bool ok = false; };
    Cand res[3];               // 0 STAY, 1 trai, 2 phai
    uint8_t evalStage = 0, tries[3] = {}, nChecks = 0, iCheck = 0;
    float checkLane[2] = {}; bool checkOk = true;
    int pick = 0, checkKind = 0;   // 1: 2 cung ngang nhau (cho mau moi), 2: chua toi COMMIT_MM (cho them?)
    uint32_t evalAt = 0, lastSig = 0;
    int lastPick = 0;          // ket qua lan danh gia gan nhat: +1 trai, -1 phai, 0 chua co cung kha thi
    Pose p0;                   // tu the luc bat dau danh gia (moi du doan tinh tu day)
    float latencyMm = 15;      // xe chay them bao nhieu trong luc danh gia (do lai moi lan)
    uint32_t evalCycleMs = 100;   // 1 vong danh gia vua roi mat bao lau
    uint32_t evalSteps = 0;       // so buoc dieu khien cua vong danh gia (thong ke)
    int fastSide = 0;          // lan truoc da co cung: lan nay chi danh gia lai ben do (nhanh)
    float needL = 0, needR = 0, obsDist = 0, pushRoom = 0, lane = 0;
    float curveL = 1e9f, curveR = 1e9f;   // lan toi da phia trai / phai theo do cong doan tuyen sap chay
    bool obsLogged = false, stayLogged = false, stopLogged = false, closeLogged = false, committed = false, planOnly = false;
    const char *decideWhy = "";
    const char *earlyWhy = "";    // om cua som hon COMMIT_MM: ly do (ROOM = doi them se mat cung)
    bool closeEvidence = false;   // vat chan tuyen da duoc J9 / J10 thay o tam <= CONFIRM_RANGE_MM

    // 2 cung ngang nhau: luat cua ban cu (so do HOP LE moi: J9 / J10 chenh >= 10 mm, roi J8 / J11), roi phia trong khuc
    // cua, roi AVOID_DEFAULT_SIDE
    int tieBreak() const {
        auto v = [&](unsigned i) { return tof[i].fresh(lastNow) && tof[i].kind == TofKind::Valid ? tof[i].mm : 9999.0f; };
        if (v(1) + 10 <= v(2)) return -1;   // vat lech trai -> ne phai
        if (v(2) + 10 <= v(1)) return +1;
        if (v(0) + 10 <= v(3)) return -1;
        if (v(3) + 10 <= v(0)) return +1;
        return pathTurn > 0.09f ? +1 : pathTurn < -0.09f ? -1 : AVOID_DEFAULT_SIDE;
    }
    static bool isRoom(const char *w) {
        return !strcmp(w, "GAP") || !strcmp(w, "MAP") || !strcmp(w, "WIDE") || !strcmp(w, "NO_REJOIN") || !strcmp(w, "CURVE");
    }
    static char kindChar(const Tof &t, uint32_t now) {
        if (!t.ok) return 'X';
        if (!t.fresh(now)) return 'S';
        return t.kind == TofKind::Valid ? 'V' : t.kind == TofKind::Far ? 'F' : 'E';
    }
    void logObs(const Pose &p, float dist) {
        // vat gan nhat (J9 / J10) + trang thai 4 kenh: V<mm> hop le, F ngoai tam, E<ma> loi do, S mau cu, X kenh tat
        const Obs *best = nullptr; float lo, hi; corridor(p, reqU(), lo, hi);
        for (int j = 0; j < memN; ++j) {
            const Obs &o = mem[j];
            if (!(o.seenBy & 6) || o.hits < TOF_CONFIRM_COUNT || o.d < lo || o.d > hi) continue;
            if (!best || o.s < best->s) best = &o;
        }
        int farCh = 0;
        if (!best) {   // chi co nghi van tu xa
            for (unsigned i = 1; i <= 2; ++i)
                if (farSus[i].on && farSus[i].d >= lo && farSus[i].d <= hi && (!farCh || farSus[i].s < farSus[farCh].s)) farCh = int(i);
            if (!farCh) return;
        }
        char st[4][8];
        for (unsigned i = 0; i < Count; ++i) {
            const char k = kindChar(tof[i], lastNow);
            if (k == 'V') snprintf(st[i], sizeof(st[i]), "V%ld", lroundf(tof[i].last));
            else if (k == 'E') snprintf(st[i], sizeof(st[i]), "E%u", unsigned(tof[i].status));
            else { st[i][0] = k; st[i][1] = 0; }
        }
        Pose w; w.x = best ? best->x : farSus[farCh].x; w.y = best ? best->y : farSus[farCh].y;
        const float os = best ? best->s : farSus[farCh].s, od = best ? best->d : farSus[farCh].d;
        fmtPt("OBS", w, "J%d%s d=%ld s=%ld y=%ld v=%ld %s,%s,%s,%s", best ? ((best->seenBy & 2) ? 9 : 10) : 8 + farCh, best ? "" : " XA",
              lroundf(dist), lroundf(os), lroundf(od), lroundf(speed), st[0], st[1], st[2], st[3]);
    }
    bool sideData(int s, uint32_t now, const char *&why) const {
        if (!hasMap) { why = "NO_MAP"; return false; }   // vung ngoai tuyen chua biet
        const unsigned dg = s > 0 ? 0 : 3, st = s > 0 ? 1 : 2;
        for (unsigned i : {dg, st}) {
            if (!tof[i].ok) { why = i == dg ? "DIAG_DEAD" : "STR_DEAD"; return false; }
            if (!tof[i].fresh(now)) { why = i == dg ? "DIAG_STALE" : "STR_STALE"; return false; }
            if (tof[i].kind == TofKind::Err) { why = i == dg ? "DIAG_ERR" : "STR_ERR"; return false; }
        }
        return true;
    }
    void beginEval(const Pose &p, uint32_t now, float dist) {
        evalAt = now; evalStage = 1; obsDist = dist; lastNow = now; p0 = p; job.active = false; evalSteps = 0;
        float lo, hi; corridor(p, reqU(), lo, hi);
        // cum vat: diem trong hanh lang, mo rong sang diem ke ben (lech <= 60 mm), trong doan sap chay
        float minD = 1e9f, maxD = -1e9f, maxS = -1e9f;
        const float s0 = p.x - CAR_REAR_MM, s1 = p.x + CAR_FRONT_MM + P.evalMm + 80;
        for (int pass = 0; pass < 3; ++pass)
            for (int j = 0; j < memN; ++j) {
                const Obs &o = mem[j];
                if (o.s < s0 || o.s > s1) continue;
                const bool in = pass == 0 ? (o.d >= lo && o.d <= hi) : (o.d >= minD - 60 && o.d <= maxD + 60);
                if (!in) continue;
                minD = fminf(minD, o.d); maxD = fmaxf(maxD, o.d); maxS = fmaxf(maxS, o.s);
            }
        obsEnd = maxS + OBSTACLE_DEPTH_MM;
        closeEvidence = false;
        for (int j = 0; j < memN; ++j) {
            const Obs &o = mem[j];
            if ((o.seenBy & 6) && o.hits >= TOF_CONFIRM_COUNT && o.d >= lo && o.d <= hi && now - o.at <= EVIDENCE_FRESH_MS) closeEvidence = true;
        }
#ifdef NVC2_DEBUG
        printf("      dbgEval s=%.0f d=%.0f close=%d maxS=%.0f mem=%d lo=%.0f hi=%.0f:", p.x, dist, closeEvidence, maxS, memN, lo, hi);
        for (int j = 0; j < memN; ++j) printf(" (%.0f,%.0f J%d sb%u h%u age%u)", mem[j].s, mem[j].d, 8 + mem[j].sensor, mem[j].seenBy, mem[j].hits, unsigned(now - mem[j].at));
        for (unsigned i = 0; i < Count; ++i) printf(" [J%u last=%.0f k=%d known=%d unk=%u]", 8 + i, tof[i].last, int(tof[i].kind), lastKnown[i], unkRun[i]);
        printf("\n");
#endif
        if (!closeEvidence || maxS < -1e8f) {   // chi nghi van tu xa: chua du can cu de danh gia cung (cho mau gan, phanh neu can)
            evalStage = 0; lastPick = 0; fastSide = 0;
            if (!planOnly) decideWhy = "FAR_ONLY";
            return;
        }
        // vat la it nhat OBSTACLE_MAX_WIDTH_MM rong (cam bien chi thay 1 phan mat truoc)
        const float leftEdge = fmaxf(maxD, minD + OBSTACLE_MAX_WIDTH_MM), rightEdge = fminf(minD, maxD - OBSTACLE_MAX_WIDTH_MM);
        needL = leftEdge + CAR_RIGHT_MM + reqU();
        needR = -rightEdge + CAR_LEFT_MM + reqU();
        // lan phia TRONG khuc cua phai nho hon ban kinh cong (gan tam cong, he toa do doc tuyen mat nghia: s nhay coc)
        curveL = curveR = 1e9f;
        if (rt) {
            const int i0 = int(p.x / Route::Step), i1 = int((p.x + 1000) / Route::Step);
            for (int i = i0 > 1 ? i0 : 1; i < i1 && i + 1 < rt->n; ++i) {
                const float k = wrap(rt->th[i + 1] - rt->th[i - 1]) / (2 * Route::Step);   // + = re trai
                if (k > 1e-4f) curveL = fminf(curveL, CURVE_LANE_RATIO / k);
                if (k < -1e-4f) curveR = fminf(curveR, CURVE_LANE_RATIO / -k);
            }
        }
        fastSide = mode != Mode::Back && lastPick && res[lastPick > 0 ? 1 : 2].ok ? lastPick : 0;
        if (fastSide) res[fastSide > 0 ? 1 : 2] = Cand();   // ben kia giu ket qua vong truoc (de ghi log)
        else for (auto &r : res) r = Cand();
        tries[0] = tries[1] = tries[2] = 0; pick = 0; nChecks = iCheck = 0; checkOk = true;
        evalStage = fastSide > 0 ? 2 : fastSide < 0 ? 3 : 1;
        if (mode == Mode::Back && !fastSide) evalStage = 2;   // dang quay ve: khong co lua chon "bam tuyen"
    }
    // lan thu: 0 = max(can, HUG_WIDTH_MM). Thieu khe voi vat la (GAP) -> rong dan. Bi hop map chan (MAP) -> hep dan toi
    // muc can, roi rong dan.
    float laneFor(int k, float need) const {
        const float w0 = fmaxf(need, P.hugWidth);
        const int t = tries[k], narrow = res[k].why[0] == 'M' ? int((w0 - need) / LANE_STEP_MM) : 0;
        if (t == 0) return w0;
        if (t <= narrow) return w0 - t * LANE_STEP_MM;
        return w0 + (t - narrow) * LANE_STEP_MM;
    }
    bool feasible(const Roll &r) const { return r.gU >= reqU() && r.gK >= KNOWN_GAP_MM && r.done; }
    void runEval(const Pose &p, uint32_t now) {
        lastNow = now; ++evalSteps;
        if (job.active) { if (runJob()) jobDone(p, now); return; }
        switch (evalStage) {
        case 1: startJob(p0, 0, 0, 0); break;   // STAY: bam tuyen
        case 2: case 3: {
            const int s = evalStage == 2 ? +1 : -1, k = s > 0 ? 1 : 2;
            Cand &c = res[k];
            const char *dw = "";
            const uint8_t next = fastSide ? 4 : evalStage + 1;
            if (!sideData(s, now, dw)) { c.why = dw; c.ok = false; evalStage = next; break; }
            const float w = laneFor(k, s > 0 ? needL : needR);
            if (w > P.laneMax) { if (tries[k] == 0) { c.lane = w; c.why = "WIDE"; } evalStage = next; break; }
            if (w > (s > 0 ? curveL : curveR)) { if (tries[k] == 0 || !c.ok) { c.lane = w; c.why = "CURVE"; c.gU = c.gK = 999; } evalStage = next; break; }
            startJob(p0, s * w, obsEnd, latencyMm);
            break;
        }
        case 4: choose(p, now); break;
        case 5: startJob(p0, checkLane[iCheck], obsEnd, latencyMm + cycleMm()); break;
        case 6: evalStage = 0; conclude(p, now); break;
        default: evalStage = 0; break;
        }
    }
    void jobDone(const Pose &p, uint32_t now) {
        (void)p; (void)now;
        const Roll &r = job.r;
        if (evalStage == 1) {
            res[0].gU = r.gU; res[0].gK = r.gK; res[0].ok = r.gU >= P.passGap + GEOM_MARGIN_MM; res[0].why = res[0].ok ? "OK" : "GAP";
            if (res[0].ok) {   // hop ben canh tuyen, than xe qua du ho: bam tuyen tiep
                evalStage = 0;
                if (mode == Mode::Decide) { mode = Mode::Straight; noteText("OBS_GONE", "STAY"); }
                if (!stayLogged) { stayLogged = true; fmt("STAY", "g=%ld d=%ld", lroundf(fminf(r.gU, 999)), lroundf(obsDist)); }
            } else evalStage = 2;
            return;
        }
        if (evalStage == 2 || evalStage == 3) {
            const int k = evalStage == 2 ? 1 : 2;
            Cand &c = res[k];
            const float w = fabsf(job.lane);
            const bool okU = r.gU >= reqU(), okK = r.gK >= KNOWN_GAP_MM, ok = okU && okK && r.done;
            const float score = fminf(r.gU - reqU(), r.gK - KNOWN_GAP_MM), best = fminf(c.gU - reqU(), c.gK - KNOWN_GAP_MM);
            if (tries[k] == 0 || ok || (!c.ok && score > best)) {
                c.lane = w; c.gU = r.gU; c.gK = r.gK; c.sRejoin = r.sRejoin; c.ok = ok;
                c.why = ok ? "OK" : !okU ? "GAP" : !okK ? "MAP" : "NO_REJOIN";
            }
            // thu lan khac: bi hop map chan -> toi 8 lan (hep / rong dan); thieu khe voi vat la -> 3 lan
            if (!ok && tries[k] < (c.why[0] == 'M' ? 8 : 3)) ++tries[k];
            else evalStage = fastSide ? 4 : evalStage + 1;
            return;
        }
        if (evalStage == 5) {
            checkOk = checkOk && feasible(r);
            if (++iCheck >= nChecks) evalStage = 6;
        }
    }
    void enterDecide(const char *w) {
        if (mode == Mode::Decide) return;
        mode = Mode::Decide; decideWhy = w;
        fmt("DECIDE", "%s v=%ld", w, lroundf(speed));
    }
    // 4: chon cung; can kiem tra "doi them 1 chu ky" thi chay them du doan (5) roi ket luan (6)
    void choose(const Pose &p, uint32_t now) {
        const Cand &L = res[1], &R = res[2];
        pick = 0; checkKind = 0; nChecks = iCheck = 0; checkOk = true;
        const bool tie = L.ok && R.ok && fabsf(fminf(L.gU, 200) - fminf(R.gU, 200)) < 10;
        if (L.ok && R.ok) pick = tie ? tieBreak() : fminf(L.gU, 200) > fminf(R.gU, 200) ? +1 : -1;
        else if (L.ok) pick = +1;
        else if (R.ok) pick = -1;
        if (tie && obsDist <= P.commitMm && closeEvidence) {
            // 2 cung ngang nhau (J9 / J10 chua phan biet duoc vat lech ben nao): cho mau moi (J8 / J11 thay vat khi lai gan)
            // neu doi them 1 chu ky van con ca 2 cung
            checkKind = 1; nChecks = 2; checkLane[0] = L.lane; checkLane[1] = -R.lane;
        } else if (pick && obsDist > P.commitMm && closeEvidence) {
            // chua toi COMMIT_MM: om cua som chi khi doi them 1 chu ky se mat cung nay
            checkKind = 2; nChecks = 1; checkLane[0] = pick * (pick > 0 ? L.lane : R.lane);
        }
        evalStage = nChecks ? 5 : 6;
        if (!nChecks) { evalStage = 0; conclude(p, now); }
    }
    void conclude(const Pose &p, uint32_t now) {
        if (fastSide && !res[fastSide > 0 ? 1 : 2].ok) { lastPick = 0; fastSide = 0; evalAt = 0; return; }   // ben cu mat cung: danh gia day du
        const Cand &L = res[1], &R = res[2];
        // ke hoach tinh tu p0, gia dinh xe chay them latencyMm trong luc tinh: chay qua hon -> tinh lai (do lai do tre)
        const float moved = p.x - p0.x;
        evalCycleMs = now - evalAt;
#ifdef NVC2_DEBUG
        printf("      dbgConc s=%.0f d0=%.0f moved=%.0f cyc=%u steps=%u roll=%u pick=%d L=%s/%.0f/%.0f R=%s/%.0f/%.0f chk=%d ok=%d fast=%d\n", p.x, obsDist, moved, unsigned(evalCycleMs), unsigned(evalSteps), unsigned(rollouts),
                    pick, L.why, L.gU, L.lane, R.why, R.gU, R.lane, checkKind, checkOk, fastSide);
#endif
        latencyMm = clampf(1.3f * moved + 5, 10, 80);
        if (pick && moved > latencyMm / 1.3f + 15 && mode != Mode::Decide) { evalAt = 0; return; }
        if (checkKind == 1 && checkOk) { lastPick = pick; decideWhy = "WAIT"; return; }   // con ca 2: cho mau moi
        lastPick = pick;
        if (planOnly) return;   // LOG_ONLY / day tay: da ghi du dinh, giu ly do toi khi dung
        // 2 ben deu thieu CHO (khe / map / qua rong / khong nhap lai duoc) = NO_ROOM; co ben thieu DU LIEU = NO_SIDE_DATA
        decideWhy = pick ? "" : isRoom(L.why) && isRoom(R.why) ? "NO_ROOM" : "NO_SIDE_DATA";
        // SIDE_L / SIDE_R + ket qua: ghi 1 lan cho moi ket qua khac nhau (khong spam moi chu ky)
        const uint32_t sig = uint32_t(pick + 2) | uint32_t(L.why[0]) << 4 | uint32_t(L.why[1]) << 12 | uint32_t(R.why[0]) << 20 | uint32_t(R.why[1]) << 26;
        const bool changed = sig != lastSig;
        // om cua o COMMIT_MM (180 = ban cu), hoac som hon dung luc: doi them 1 chu ky danh gia se mat cung nay
        bool commitNow = pick && obsDist <= P.commitMm && closeEvidence;
        if (checkKind == 2 && !checkOk) { commitNow = true; earlyWhy = "ROOM"; }
        if (!pick) {
            if (changed) { lastSig = sig; logSides(); if (mode == Mode::Decide) fmt("DECIDE", "%s v=%ld", decideWhy, lroundf(speed)); }
            return;   // chua toi moc phanh: bam tuyen, danh gia lai; toi moc: step() vao DECIDE
        }
        if (!commitNow && !closeEvidence && obsDist <= P.commitMm) {   // chi thay tu xa: chua du de danh lai, phanh / cho mau gan
            decideWhy = "FAR_ONLY"; lastPick = 0; return;
        }
        if (!commitNow) {   // co cung, chua toi COMMIT_MM: bam tuyen tiep (dang phanh cho ket qua thi thoi phanh), danh gia lai
            if (mode == Mode::Decide && autoSteer && !observe) { mode = Mode::Straight; noteText("RESUME", "ARC_OK"); }
            decideWhy = "WAIT";
            return;
        }
        const Cand &c = pick > 0 ? L : R;
        const Pose rj = rt ? rt->world(c.sRejoin, 0, 0) : Pose{c.sRejoin, 0, 0};
        if (!autoSteer || observe) {   // chi ghi phia du dinh
            if (changed) {
                lastSig = sig; logSides();
                fmtPt("AVOID_PLAN", rj, "%c w=%ld s=%ld d=%ld end=%ld back=%ld g=%ld k=%ld v=%ld %s", pick > 0 ? 'L' : 'R', lroundf(c.lane), lroundf(p.x),
                      lroundf(obsDist), lroundf(obsEnd), lroundf(c.sRejoin), lroundf(fminf(c.gU, 999)), lroundf(fminf(c.gK, 999)), lroundf(speed),
                      observe ? "PUSH" : "LOG_ONLY");
            }
            decideWhy = observe ? "PUSH" : "LOG_ONLY";
            lastPick = 0;   // khong om cua: van phai phanh / dung truoc vat
            planOnly = true;
            if (!observe) enterDecide(decideWhy);
            return;
        }
        lastSig = sig; logSides();
        fmtPt("AVOID_PLAN", rj, "%c w=%ld s=%ld d=%ld end=%ld back=%ld g=%ld k=%ld v=%ld%s%s", pick > 0 ? 'L' : 'R', lroundf(c.lane), lroundf(p.x),
              lroundf(obsDist), lroundf(obsEnd), lroundf(c.sRejoin), lroundf(fminf(c.gU, 999)), lroundf(fminf(c.gK, 999)), lroundf(speed),
              earlyWhy[0] ? " early=" : "", earlyWhy);
        earlyWhy = "";
        beginAvoid(p, pick, c, now);
    }
    void logSides() {
#ifdef NVC2_DEBUG
        printf("      dbg needL=%.0f needR=%.0f obsEnd=%.0f mem=%d:", needL, needR, obsEnd, memN);
        for (int j = 0; j < memN; ++j) printf(" (%.0f,%.0f J%d%s r%.0f h%u)", mem[j].s, mem[j].d, 8 + mem[j].sensor, mem[j].axis ? "a" : "", mem[j].minR, mem[j].hits);
        printf("\n");
#endif
        for (int k = 1; k <= 2; ++k) {
            const Cand &c = res[k];
            fmt(k == 1 ? "SIDE_L" : "SIDE_R", "%s g=%ld k=%ld w=%ld", c.why, lroundf(fminf(c.gU, 999)), lroundf(fminf(c.gK, 999)), lroundf(c.lane));
        }
    }
    void beginAvoid(const Pose &p, int pick, const Cand &c, uint32_t now) {
        side = pick; lane = c.lane; committed = true; decideWhy = "";
        pushRoom = clampf(fminf(c.gK - KNOWN_GAP_MM, P.laneMax - lane), 0, 100);
        yTarget = side * lane; hStart = p.h;
        mode = Mode::Out; avoidAt = now; ++avoidCount;
        for (auto &t : tof) t.near = 0;
        for (auto &k : clearCnt) k = 0;
        note(side > 0 ? "AVOID_LEFT" : "AVOID_RIGHT", obsDist);
        if (obsDist < AVOID_MIN_MM) { late = true; note("LATE", obsDist); }
    }

    // ================= su kien (hang doi nho, firmware doc bang popEvent) =================
    struct Ev { const char *name; char detail[72]; bool hasPt; float x, y; };
    static constexpr int EvMax = 8;
    Ev ev[EvMax];
    uint8_t evQ = 0, evN = 0;
    uint32_t lastNow = 0;
    Ev &push(const char *name) {
        if (evN == EvMax) { evQ = uint8_t((evQ + 1) % EvMax); --evN; }   // day: bo su kien cu nhat
        Ev &e = ev[(evQ + evN) % EvMax]; ++evN;
        e.name = name; e.detail[0] = 0; e.hasPt = false;
        return e;
    }
    void note(const char *name, float v) { snprintf(push(name).detail, sizeof(Ev::detail), "%ld", lroundf(v)); }
    void noteText(const char *name, const char *t) { snprintf(push(name).detail, sizeof(Ev::detail), "%s", t); }
    template <typename... A> void fmt(const char *name, const char *f, A... a) { snprintf(push(name).detail, sizeof(Ev::detail), f, a...); }
    template <typename... A> void fmtPt(const char *name, const Pose &w, const char *f, A... a) {
        Ev &e = push(name); snprintf(e.detail, sizeof(Ev::detail), f, a...); e.hasPt = true; e.x = w.x; e.y = w.y;
    }

    static float minPos(float a, float b) { return a > 0 && b > 0 ? fminf(a, b) : a > 0 ? a : b; }
    float hStart = 0, bx0 = 0, by0 = 0, pathTurn = 0, fx = 0, fy = 0;
    uint8_t avoidCount = 0;
};
}  // namespace Ne
