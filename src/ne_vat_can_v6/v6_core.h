#pragma once
// NE_VAT_CAN_V4 (ban sao V3 a6ba9f5; V3 dong bang, phat trien tiep o day) - lo-gic ne vat (khong dung Arduino, chay duoc tren may tinh: test/ne_vat_can_v4_host.cpp).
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
//     GIU xe (30/11: KHONG dung han, thi that dua tay vao xe bi tru diem nang): STOP_BEFORE + ly do NO_ROOM (2 ben thieu cho) /
//     NO_SIDE_DATA (thieu du lieu) / TOO_CLOSE; danh gia lai moi chu ky, qua HOLD_RELAX_MS thi thu khe nho hon (RELAX), vat bien mat
//     thi tu chay lai (OBS_GONE / RESUME). Tia thang < BLOCK_MM cung chi GIU xe, chay lai khi > BLOCK_MM + CLOSE_RELEASE_MM.
//     autoSteer = false (GEOM_MEASURED = 0): chi ghi phia du dinh (AVOID_PLAN ... LOG_ONLY), dung truoc vat (LOG_ONLY).
//     observe = true (day tay, motor tat): khong dung, chi danh gia + ghi log (PUSH).
//  4. Chay toi: khong lui, khong xoay tai cho; 2 banh >= 0; do cong <= AVOID_INNER / BACK_ARC_INNER (nhu ban cu).
//     Dang om cua / quay ve ma tia thang < OUT_BLOCK_MM: dung han TOO_CLOSE (ban cu: lui roi ne phia kia).
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "v6_config.h"

namespace Ne {
constexpr float Pi = 3.14159265f, Rad = Pi / 180.0f;
constexpr unsigned Count = TOF_COUNT;
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
inline float wrap(float a) { while (a > Pi) a -= 2 * Pi; while (a < -Pi) a += 2 * Pi; return a; }
// V4: sin / cos / atan2 gon nhe. libm sinf / cosf / atan2f keo ~5 KB (rem_pio2, kernel_*, floorf, scalbnf, atanf) cho moi doi so, ma xe chi dung
// goc trong vai vong (huong da wrap): sin / cos sai < 1e-6, atan2 sai < 2e-4 rad (0,01 do). Doi so NaN / vo han / > 1000 rad: tra 0.
inline float fsin(float x) {
    if (!(x > -1000.0f && x < 1000.0f)) return 0.0f;
    while (x > Pi) x -= 2 * Pi;
    while (x < -Pi) x += 2 * Pi;
    if (x > Pi / 2) x = Pi - x; else if (x < -Pi / 2) x = -Pi - x;   // sin(pi - x) = sin x: ve [-pi/2, pi/2]
    const float x2 = x * x;
    return x * (1 + x2 * (-1.0f / 6 + x2 * (1.0f / 120 + x2 * (-1.0f / 5040 + x2 * (1.0f / 362880 + x2 * (-1.0f / 39916800))))));
}
inline float fcos(float x) { return fsin(x + Pi / 2); }
inline float fatan2(float y, float x) {
    const float ax = fabsf(x), ay = fabsf(y), mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx < 1e-9f) return 0.0f;
    const float a = mn / mx, s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079633f - r;
    if (x < 0.0f) r = 3.14159265f - r;
    return y < 0.0f ? -r : r;
}

struct Pose { float x = 0, y = 0, h = 0; };

// Thong so doi duoc LUC CHAY (web: $GET / $SET). Mac dinh = v6_config.h (phan dieu khien = ban chay tot).
struct Params {
    float speed = TARGET_L;
    float avoidSpeed = AVOID_SPEED_RATIO;
    float hugWidth = WALL_TARGET_MM;
    float avoidTurnDeg = AVOID_TURN_DEG;
    float avoidInner = AVOID_ARC_INNER;
    float backLen = BACK_LEN_MM;
    float backSpeed = BACK_SPEED_RATIO;
    float reverseSpeed = REVERSE_SPEED_RATIO;  // V3 khong lui: giu ten de web khong bao loi thong so
    float reverseMm = AVOID_REVERSE_MM;
    float reverseTurnDeg = REVERSE_TURN_DEG;
    float turnAt = TURN_AT_MM;
    float finalMm = FINAL_MM;
    float turnOnObstacle = TURN_ON_OBSTACLE;
    float goalAt = 0;
    float evalMm = EVAL_MM;          // V3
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
    bool build(const int16_t (*pts)[2], int m, float sx, float sy, float sh) {
        const float c = Ne::fcos(sh), s = Ne::fsin(sh);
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
            th[i] = Ne::fatan2(y[b] - y[a], x[b] - x[a]);
            this->c[i] = Ne::fcos(th[i]); sn[i] = Ne::fsin(th[i]);
        }
        return n >= 2;
    }
    // V3: tim CUC BO lien tuc tu cho cu (di toi / lui khi diem ke ben gan hon). Ban cu tim gan nhat trong [idx-10, idx+60]:
    // xe lech ~220 mm vao phia trong khuc cua gat (lech > ban kinh cua) thi nhay coc s toi ~200 mm (cat goc, nhap sai doan).
    Pose project(const Pose &w, float look, float &turnAhead) {
        auto d2 = [&](int i) { const float dx = w.x - x[i], dy = w.y - y[i]; return dx * dx + dy * dy; };
        int best = idx < n ? idx : n - 1;
        for (int k = 0; k < 60 && best + 1 < n && d2(best + 1) <= d2(best); ++k) ++best;
        for (int k = 0; k < 10 && best > 0 && d2(best - 1) < d2(best); ++k) --best;
        idx = best;
        const float tx = Ne::fcos(th[best]), ty = Ne::fsin(th[best]), dx = w.x - x[best], dy = w.y - y[best];
        Pose f;
        f.x = best * Step + dx * tx + dy * ty;
        f.y = -dx * ty + dy * tx;
        f.h = wrap(w.h - th[best]);
        int j = best + int(look / Step); if (j > n - 1) j = n - 1;
        turnAhead = wrap(th[j] - th[best]);
        return f;
    }
    // s (mm) cua diem dau tien co x sa ban >= mx (tuyen xuat phat huong 90 do: x sa ban = sx - y cuc bo). 1e9 = khong co
    float sAtMapX(float mx, float sx) const { for (int i = 0; i < n; ++i) if (sx - y[i] >= mx) return i * Step; return 1e9f; }
    void frenet(float wx, float wy, int lo, int hi, float &s, float &d, float &tx, float &ty) const {
        if (lo < 0) lo = 0;
        if (hi > n) hi = n;
        int best = lo; float bd = 1e18f;
        for (int i = lo; i < hi; ++i) {
            const float dx = wx - x[i], dy = wy - y[i], dd = dx * dx + dy * dy;
            if (dd < bd) { bd = dd; best = i; }
        }
        tx = Ne::fcos(th[best]); ty = Ne::fsin(th[best]);
        const float dx = wx - x[best], dy = wy - y[best];
        s = best * Step + dx * tx + dy * ty;
        d = -dx * ty + dy * tx;
    }
    Pose world(float s, float d, float h) const {
        int i = int(s / Step);
        if (i < 0) i = 0;
        if (i > n - 1) i = n - 1;
        const float u = s - i * Step, c = Ne::fcos(th[i]), sn = Ne::fsin(th[i]);
        Pose w;
        w.x = x[i] + u * c - d * sn; w.y = y[i] + u * sn + d * c; w.h = th[i] + h;
        return w;
    }
};

// Trang thai 1 mau VL53 (V3 tach rieng de chan doan; #RC van gui -1 cho ca FAR va ERR)
enum class TofKind : uint8_t { Valid, Far, Err };
constexpr uint8_t VL53_VALID = 11, VL53_NO_TARGET = 4;

// Loc 1 cam bien (giong ban cu) + last / kind / status / pending cho V3.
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

// Giu thu tu cu (web / log doc ten), V3 them DECIDE o cuoi.
enum class Mode : uint8_t { Straight, Out, Back, Reverse, Turn, Final, Stop, Done, Decide };
inline const char *modeName(Mode m) {
    static const char *const n[] = {"STRAIGHT", "AVOID_OUT", "AVOID_BACK", "REVERSE", "TURN_RIGHT", "FINAL", "STOP", "DONE", "DECIDE"};
    return n[uint8_t(m)];
}

struct Command { float l = 0, r = 0; };
// Vat da biet (he toa do odometry luc bam SW1): hop co dinh, vi tri hop ngau nhien, vung cam. Hinh chu nhat thang truc.
struct KnownRect { float x0, y0, x1, y1; };
// Tuyen du phong (V3, v6_detour.h): duong gap khuc trong toa do SA BAN (mm); dinh dau tien nam tren tuyen chinh (diem re nhanh)
struct DetourPath { const char *name; const int16_t (*pt)[2]; uint8_t n; };

class Brain {
public:
    Tof tof[Count];
    Mode mode = Mode::Done;
    int side = 0;
    float yTarget = 0, obsEnd = 0, speed = 0, slow = 1;
    float hPrev = 0, hRate = 0; bool hInit = false;
    float gEst = ADAPT_G0, compNow = DIFF_COMP, uLag = 0, uF = 0, wF = 0, whPrev = 0; bool whInit = false;   // V4 tich hop ne: uoc luong he so banh G (ADAPT_COMP)   // V4 tich hop ne: toc do quay huong (so voi tuyen) da loc, cho bo loc du bao YAW_LEAD
    uint32_t avoidAt = 0;
    const char *why = "";
    char evtDetail[72] = "";
    bool evtHasPt = false; float evtX = 0, evtY = 0;   // su kien kem 1 diem (odometry): firmware doi ra toa do sa ban
    bool obs2 = false, late = false;
    bool tofStale = false;  // firmware: 2 cam bien thang mat mau > TOF_STALE_SLOW_MS -> chay cham STALE_SPEED (khong dung han)
    // ---- V3: vung canh giac (tu T14) + tuyen du phong
    float vigS = 1e9f;      // s tren tuyen chinh bat dau vung canh giac (Route::sAtMapX); 1e9 = khong co
    // V3: dinh vi nhe theo map. (dx, dy) = dich vi tri (mm, toa do odometry) keo ve cho cam bien thay mat hop da biet. Firmware / mo phong:
    // tu the dung de bam tuyen + dua vao step() = tu the odometry + (dx, dy). Xe dat lech khoi START / hop dat lech van bam dung tuyen that.
    float dx = 0, dy = 0;
    float bias[Count] = {0, 0, 0, 0};   // V4: do lech so do tung tia (mm) do luc dung cho o START (calibrateStart): so do hieu chinh = so do - bias
    bool locDone = false;               // V4: da qua doan dau (LOC_UNTIL_S_MM): dong bang dich vi tri (dx, dy)
    bool vigil = false;
    uint8_t reroutes = 0; int8_t detCur = -1;
    // V4 tich hop ne: UU TIEN phia ne theo hop T gan vat (v6_route.h: SIDE_PREF_S / V = s tren tuyen chinh cua hop, +1 trai / -1 phai = phia XA hop do, de con quay lai tuyen).
    // Chi dung tren tuyen chinh (khong dung khi dang di tuyen du phong) va khi vat cach hop <= SIDE_PREF_REACH_MM doc tuyen.
    const int16_t *prefS = nullptr; const int8_t *prefV = nullptr; int prefN = 0;
    void setSidePref(const int16_t *s, const int8_t *v, int n) { prefS = s; prefV = v; prefN = n; }
    int sidePref(float s) const {
        if (!prefN || detCur >= 0) return 0;
        int best = 0; float bd = SIDE_PREF_REACH_MM;
        for (int i = 0; i < prefN; ++i) { const float d = fabsf(s - prefS[i]); if (d <= bd) { bd = d; best = prefV[i]; } }
        return best;
    }
    void setDetours(const DetourPath *d, int n, float sx, float sy, float sh) { dets = d; detN = n; dsx = sx; dsy = sy; dsh = sh; dCos = Ne::fcos(sh); dSin = Ne::fsin(sh); }
    bool observe = false;   // day tay (motor tat): khong dung, khong om cua, chi danh gia + ghi log
    bool autoSteer = V4_AUTO_STEER != 0;   // false: chi ghi phia du dinh, dung truoc vat (LOG_ONLY). Firmware: theo GEOM_MEASURED
    // thong ke cho test / log thoi gian tinh
    uint32_t rollouts = 0, rectChecks = 0, maxChecksPerStep = 0;

    // Map: hop / vung cam (rect), san [x0..x1] x [y0..y1]. Khong goi = khong co map -> cung ne thieu du lieu (NO_MAP).
    void setMap(const KnownRect *r, int n, float x0, float y0, float x1, float y1) {
        known = r; knownN = n; ax0 = x0; ay0 = y0; ax1 = x1; ay1 = y1; hasMap = true;
    }

    void start(uint32_t now) {
        mode = Mode::Straight; side = 0; yTarget = 0; speed = 0; slow = 1; why = ""; avoidAt = now;
        avoidCount = 0; obs2 = false; late = false; memN = 0; evalStage = 0; evalAt = 0; committed = false; closeLatch = false; clearHold(); tofStale = false;
        hInit = false; hRate = 0; hPrev = 0; gEst = ADAPT_G0; compNow = DIFF_COMP; uLag = uF = wF = 0; whInit = false;
        vigil = false; reroutes = 0; detCur = -1; rerouted = false; dx = dy = 0; locDone = false; for (auto &b : bias) b = 0; nudge = 0; roomIdx = -9; nudgeLogAt = 0; locLogAt = 0; locLogX = locLogY = 0;
        obsLogged = stayLogged = stopLogged = closeLogged = false; decideWhy = ""; pushRoom = 0; lane = 0; evQ = evN = 0;
        for (auto &f : farSus) f = Far();
        for (auto &r : res) r = Cand();
        job = Job(); latencyMm = 15; evalCycleMs = 100; fastSide = 0; pick = 0; checkKind = 0; nChecks = iCheck = 0; checkOk = true;
        tries[0] = tries[1] = tries[2] = 0; obsDist = 0; needL = needR = 0; closeEvidence = false; earlyWhy = ""; obsEnd = 0;
        cacheH = 1e9f; kapNow = 0; bx0 = by0 = 0; fx = fy = 0; hStart = 0;
        lastSig = 0; lastPick = 0; planOnly = false; rollouts = rectChecks = maxChecksPerStep = 0;
        for (unsigned i = 0; i < Count; ++i) { tof[i].near = 0; tof[i].clear = 0; tof[i].pending = false; clearCnt[i] = 0; lastKnown[i] = false; unkRun[i] = 0; }
    }
    // V4: "dat 0" cam bien luc xe DUNG CHO o START (goi ngay sau start() va truoc buoc dieu khien dau): so do tia nhin T1 / T3 so voi so do du kien tu map
    // (xe o dung START) -> bias tung tia. Log 2/12: ca 3 tia (J8, J9, J10) doc DAI HON map ~25 mm (hinh hoc cam bien / diem dat xe chua do) -> LOC keo vi tri lui
    // 30 mm + sang phai 26 mm chi trong 0,2 s dau. Sau khi tru bias, LOC chi thay DOI so voi luc xuat phat. Sai lech dat xe (+-15 mm) cung bi hap thu o day.
    void calibrateStart() {
#if START_CAL
        if (!hasMap) return;
        float b[Count], sum = 0; bool has[Count]; int n = 0;
        const Pose w0;
        for (unsigned i = 0; i < Count; ++i) {
            has[i] = false; b[i] = 0;
            if (tof[i].kind != TofKind::Valid || !(tof[i].mm > 0)) continue;
            float ox, oy, ca, sa; sensorAt(i, w0, ox, oy, ca, sa);
            const float expect = predictedRange(ox, oy, ca, sa, 700);
            const float d = tof[i].mm + TOF_ZERO_MM[i] - expect;
            if (expect < 600 && fabsf(d) < START_CAL_MAX_MM) { b[i] = d; has[i] = true; sum += d; ++n; }
        }
        if (n < 2) return;
        for (unsigned i = 0; i < Count; ++i) bias[i] = has[i] ? b[i] : sum / n;
        fmt("CAL", "%ld,%ld,%ld,%ld", lroundf(bias[0]), lroundf(bias[1]), lroundf(bias[2]), lroundf(bias[3]));
#endif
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
    Command step(const Pose &pIn, uint32_t now, float dt, float turnAhead = 0, const Pose *world = nullptr, Route *route = nullptr) {
        Pose p = pIn;
        pathTurn = turnAhead; rt = route; stepChecks = 0; lastNow = now;
        const Pose W = world ? *world : p;
        Wc = W;
        Command c;
        if (mode == Mode::Stop || mode == Mode::Done) { speed = 0; return c; }
        for (unsigned i = 0; i < Count; ++i) if (tof[i].pending) { tof[i].pending = false; ingest(i, p, W, now); }
        prune(p, now);
        if (!vigil && p.x >= vigS) { vigil = true; noteText("VIGIL", ""); }   // V3: vung canh giac (tu T14)
        // V3: vat la chan tuyen dang chay trong vung canh giac -> doi sang tuyen du phong NGAY (cho bo danh gia cung ne cuc bo ket luan
        // thi da qua diem re nhanh). Khong co tuyen du phong nao du khe: bo qua, bo danh gia cung ne cuc bo lo (hoac giu xe).
        if (vigil && dets && rt && !observe && reroutes < DETOUR_MAX && (mode == Mode::Straight || mode == Mode::Decide) && now - detEvalAt >= DET_EVAL_MS) {
            detEvalAt = now;
            if (trunkBlocked(p) && tryReroute()) { rerouted = false; p = rt->project(W, REJOIN_LOOKAHEAD_MM, turnAhead); pathTurn = turnAhead; }
        }
        // V3: xe bi GIU (sat vat / het cho) qua ESCAPE_MS trong vung canh giac -> TU THOAT: doi sang tuyen du phong, noi vao bat ky dinh nao
        // phia truoc (da kiem khe voi hop map / vung cam), tha cho xe di cham ESCAPE_GRACE_MS (khong khoa lai ngay)
        if (vigil && dets && rt && !observe && holdAt && now - holdAt > ESCAPE_MS && now - escAt > 1000) {
            escAt = now;
            if (tryReroute(true)) { rerouted = false; p = rt->project(W, REJOIN_LOOKAHEAD_MM, turnAhead); pathTurn = turnAhead; graceUntil = now + ESCAPE_GRACE_MS; }
        }
        const float hDeg = wrap(p.h) / Rad;
        const float s1 = tof[1].value(now), s2 = tof[2].value(now);
        const float ahead = minPos(s1, s2);

        if (mode == Mode::Turn && fabsf(wrap(-TURN_RIGHT_DEG * Rad - p.h)) < REJOIN_YAW_TOL_DEG * Rad) {
            mode = Mode::Final; fx = p.x; fy = p.y; note("FINAL", p.x);
        }
        if (mode == Mode::Final && hypotf(p.x - fx, p.y - fy) >= P.finalMm) {
            mode = Mode::Done; why = "FINISHED"; note("FINISHED", p.y); return c;
        }
        // vat thang qua gan: GIU xe tai cho (V3 khong lui). KHONG dung han: thi that dua tay vao xe bi tru diem nang, nen xe tu chay
        // lai khi tia thang > nguong + CLOSE_RELEASE_MM. Hop trong map: nguong KNOWN_BLOCK_MM (tuyen day tay di sat hop).
        const bool turning = mode == Mode::Out || mode == Mode::Back;
        // V4: vung cuoi (mui xe sap qua vach): vat phia truoc la vat SAU vach (tuong, vat cua nguoi dung), mui xe chi can qua vach -> giu xe khi cach <= END_STOP_MM thay vi 45 / 90
        const float s0 = P.goalAt - GOAL_EXTRA_MM;   // diem cuoi lo trinh: tam xe ~ y 0, mui xe qua vach 70 mm
        const bool endZone = P.goalAt > 0 && p.x > s0 - END_ZONE_MM;
        const float blockAt = turning ? OUT_BLOCK_MM : endZone ? END_STOP_MM : (lastKnown[1] || lastKnown[2]) && mode == Mode::Straight ? KNOWN_BLOCK_MM : BLOCK_MM;
        if (ahead > 0 && ahead < blockAt) {
            if (!closeLogged) {
                closeLogged = true;
                fmt("TOO_CLOSE", "%ld v=%ld K=%d%d%s", lroundf(ahead), lroundf(speed), int(lastKnown[1]), int(lastKnown[2]), observe ? " PUSH" : "");
            }
            closeLatch = !observe && now >= graceUntil;
            if (closeLatch) { why = "TOO_CLOSE"; if (!holdAt) holdAt = now + 1; }
        } else if (!(ahead > 0 && ahead < blockAt + CLOSE_RELEASE_MM)) { closeLogged = false; closeLatch = false; if (mode != Mode::Decide) clearHold(); }

        // ---- vat la chan doan sap chay (J9 / J10): danh gia 2 cung
        float block = -1e9f;
        if (mode == Mode::Straight || mode == Mode::Back || mode == Mode::Decide) {
            block = blockingAhead(p);
            if (block > -1e8f && block <= evalMmNow()) {
                if (!obsLogged) { obsLogged = true; logObs(p, block); }
                if (!evalStage && now - evalAt >= EVAL_PERIOD_MS) beginEval(p, now, block);
                if (evalStage) runEval(p, now);
                if (rerouted) {   // V3: da doi sang tuyen du phong: tu the tinh lai tren tuyen moi (bo nho vat da xoa)
                    rerouted = false; p = rt->project(W, REJOIN_LOOKAHEAD_MM, turnAhead); pathTurn = turnAhead; block = -1e9f;
                }
                // toi moc phai phanh ma lan danh gia gan nhat CHUA co cung kha thi: DECIDE (phanh theo quang dung, danh gia lai)
                if (mode == Mode::Straight && !lastPick && block > -1e8f && block <= brakePoint()) enterDecide(decideWhy[0] ? decideWhy : "WAIT");
                if (mode == Mode::Decide && block > -1e8f && block <= DECIDE_STOP_MM) {
                    // chua danh gia xong (vat hien ra qua sat) = TOO_CLOSE
                    // FAR_ONLY (vat chi thay tu xa, chua xac nhan o gan) = thieu du lieu
                    const char *w = !decideWhy[0] || !strcmp(decideWhy, "WAIT") ? "TOO_CLOSE" : !strcmp(decideWhy, "FAR_ONLY") ? "NO_SIDE_DATA" : decideWhy;
                    why = w;
                    if (!stopLogged) {
                        stopLogged = true;
                        fmt("STOP_BEFORE", "%s d=%ld v=%ld%s", w, lroundf(block), lroundf(speed), observe ? " PUSH" : "");
                    }
                    if (!observe && !holdAt) holdAt = now + 1;   // GIU xe (khong dung han), danh gia lai moi chu ky; sau HOLD_RELAX_MS thu khe nho hon
                }
            } else {
                evalStage = 0;
                if (mode == Mode::Decide) { mode = Mode::Straight; noteText("OBS_GONE", ""); }
                obsLogged = stayLogged = stopLogged = false; lastSig = 0; decideWhy = ""; lastPick = 0; planOnly = false;
                clearHold();
            }
        }
        if (holdAt && !relaxed && now - holdAt > HOLD_RELAX_MS) { relaxed = true; evalAt = 0; evalStage = 0; lastPick = 0; noteText("RELAX", "GAP"); }
        if (mode == Mode::Out && now - avoidAt > AVOID_TIMEOUT_MS) {   // ne qua lau: khong dung han, ve DECIDE (giu xe + danh gia lai)
            note("AVOID_TIMEOUT", p.x);
            mode = Mode::Decide; side = 0; yTarget = 0; committed = false; lane = 0; decideWhy = "TIMEOUT"; lastPick = 0; evalStage = 0; evalAt = 0; avoidAt = now; planOnly = false;
        }
        if (mode == Mode::Out) {
            const unsigned diag = side > 0 ? 3 : 0, straightSide = side > 0 ? 2 : 1;  // cam bien phia vat
            float push = 0;
            const float dv = tof[diag].value(now);
            if (dv > 0 && dv < P.hugWidth && !lastKnown[diag]) push = clampf(WALL_KP * (P.hugWidth - dv), 0, pushRoom);
            yTarget = side * (lane + push);
            const bool passed = p.x - CAR_REAR_MM * Ne::fcos(p.h) >= obsEnd + PASS_MARGIN_MM;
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
        if (P.goalAt > 0 && (mode == Mode::Straight || mode == Mode::Back || mode == Mode::Decide) && (p.x >= P.goalAt || (closeLatch && endZone && p.x >= s0 - END_PAST_MM))) {
            mode = Mode::Done; why = "GOAL"; note("GOAL", p.x); return c;
        }
        if ((mode == Mode::Straight || mode == Mode::Back) && p.x >= P.turnAt) { mode = Mode::Turn; side = 0; yTarget = 0; note("TURN_RIGHT", p.x); }

        // ---- toc do (ban cu) + DECIDE: cham + phanh theo quang dung toi DECIDE_STOP_MM
        slow = 1;
        // V3 (sua sau lan chay thuc 30/11): hop trong map CUNG phai ha toc (san KNOWN_SLOW: dung dung toc do bam tuyen), vat la ha toi AVOID_SPEED
        const float lo = ((s1 > 0 && s1 < TOF_SLOW_MM && !lastKnown[1]) || (s2 > 0 && s2 < TOF_SLOW_MM && !lastKnown[2])) ? P.avoidSpeed : KNOWN_SLOW;
        if ((mode == Mode::Straight || mode == Mode::Final) && ahead > 0 && ahead < TOF_SLOW_MM) {
            const float span = float(TOF_SLOW_MM) - AVOID_START_TOF[1];
            slow = clampf(lo + (1 - lo) * (ahead - AVOID_START_TOF[1]) / (span > 1 ? span : 1), lo, 1);
        }
        if (mode != Mode::Straight && mode != Mode::Final) slow = P.avoidSpeed;
#if OBS_SLOW
        if (mode == Mode::Straight && block > -1e8f && block <= evalMmNow() && !observe) slow = fminf(slow, P.avoidSpeed);   // nghi chan tuyen: cham ngay
#endif
        if (mode == Mode::Back) slow = P.backSpeed;
        if (tofStale) slow = fminf(slow, STALE_SPEED);   // 2 cam bien thang mat mau: chay cham, khong dung han
        if (vigil && (mode == Mode::Straight || mode == Mode::Final)) slow = fminf(slow, VIG_SPEED);   // V3: vung canh giac (tu T14): cham lai
        float want = P.speed * slow;
        if (mode == Mode::Decide && !observe) {
            want = P.speed * P.avoidSpeed * DECIDE_SPEED;
            if (block > -1e8f) want = fminf(want, brakeSpeed(block - DECIDE_STOP_MM));
#if NO_STOP
            want = fmaxf(want, CREEP_CPS);   // V5: khong phanh toi 0
#endif
        }
        const float stepMax = RAMP * dt;
        speed += clampf(want - speed, -stepMax, stepMax);
#if !NO_STOP
        if (closeLatch && !observe) speed = 0;   // vat sat truoc mui: dung tai cho (khong dung han), chay lai khi tia thang > nguong + CLOSE_RELEASE_MM
#endif

        // ---- V3.2: NE NHE bang 4 tia rieng: vat gan ben TRAI -> lech sang PHAI, ben PHAI -> lech TRAI (2 ben bang nhau = di giua khe)
#if NUDGE_ENABLE
        if (mode == Mode::Straight) {
            const float want = (!observe && rt && !closeLatch && (detCur < 0 || NUDGE_ON_DETOUR) && (!vigil || NUDGE_IN_VIGIL)) ? nudgeWant(now) : 0.0f;   // tuyen du phong va vung canh giac (T14..T17) co khe rieng: khong lech them
            nudge += clampf(want - nudge, -NUDGE_RATE_MMPS * dt, NUDGE_RATE_MMPS * dt);
            yTarget = nudge;
            if (fabsf(nudge) >= NUDGE_LOG_MM && now - nudgeLogAt > 700) {
                nudgeLogAt = now;
                fmtPt("NUDGE", Wc, "%ld J=%ld,%ld,%ld,%ld", lroundf(nudge), lroundf(tof[0].value(now)), lroundf(tof[1].value(now)), lroundf(tof[2].value(now)), lroundf(tof[3].value(now)));
            }
        } else {
            nudge = 0;
            if (mode == Mode::Decide) yTarget = 0;
        }
#endif

        // ---- lai (ban cu)
        const bool back = mode == Mode::Back;
        const float look = back ? BACK_LOOKAHEAD_MM : REJOIN_LOOKAHEAD_MM, turnMax = (back ? BACK_TURN_DEG : P.avoidTurnDeg) * Rad;
        float hWant = clampf(Ne::fatan2(yTarget - p.y, look), -turnMax, turnMax);
        if (back) {
            const float xa = p.x + look;
            const float u = clampf((xa - bx0) / P.backLen, 0, 1);
            const float ya = by0 * 0.5f * (1 + Ne::fcos(Pi * u));
            hWant = clampf(Ne::fatan2(ya - p.y, look), -turnMax, turnMax);
        }
        if (mode == Mode::Straight) hWant += FF_STRAIGHT * turnAhead;   // V4: tuyen chinh co he so rieng (xem FF_STRAIGHT)
        else if (mode == Mode::Out || mode == Mode::Back || mode == Mode::Decide) hWant += 0.5f * turnAhead;
        if (mode == Mode::Turn || mode == Mode::Final) hWant = -TURN_RIGHT_DEG * Rad;
        const float errDeg = wrap(hWant - p.h) / Rad;
        // V4: dang GIU xe vi HOP TRONG MAP (T11 ...) o goc truoc mui, ma tuyen dang re RA XA hop do (log 2/12: xe dung o (711, 904), J9 = 34 mm, K=11, khong re duoc vi dung):
        // bo qua cham + re GAT (banh trong dung, banh ngoai bo cham) cho toi khi tia thang tha ra. Chi khi MOI tia dang ngan deu la hop trong map va con >= ESC_MIN_MM.
        bool esc = false; int escDir = 0;
#if NO_STOP
        // V5 KHONG DUNG: bi chan (vat sat mui) -> bo cham CREEP / ESC_SPEED_CPS va QUAY RA ben thoang (banh trong gan dung, banh ngoai bo cham), KHONG giu xe dung yen.
        // 1 tia ngan: quay ra xa vat do; ca 2 ngan: ve phia tuyen (xe lech trai -> re phai), can bang -> ben cheo thoang hon.
        if (closeLatch && !observe && (mode == Mode::Straight || mode == Mode::Decide)) {
            const float lim2 = blockAt + CLOSE_RELEASE_MM;
            const bool sh1 = s1 > 0 && s1 < lim2, sh2 = s2 > 0 && s2 < lim2;
            int dir;
            if (sh1 && !sh2) dir = -1;
            else if (sh2 && !sh1) dir = +1;
            else {
                const float d0 = tof[0].value(now), d3 = tof[3].value(now);   // -1 = chua thay vat = thoang
                const float f0 = d0 > 0 ? d0 : 1200.0f, f3 = d3 > 0 ? d3 : 1200.0f;
                dir = p.y > 10 ? -1 : p.y < -10 ? +1 : (f3 > f0 ? -1 : +1);
            }
            esc = true; escDir = dir; speed = ESC_SPEED_CPS;
        }
#elif ESC_TURN
        if (closeLatch && !observe && mode == Mode::Straight && ahead >= ESC_MIN_MM) {
            const float lim2 = blockAt + CLOSE_RELEASE_MM;
            const bool sh1 = s1 > 0 && s1 < lim2, sh2 = s2 > 0 && s2 < lim2;
            const bool unk = (sh1 && !lastKnown[1]) || (sh2 && !lastKnown[2]);
            if (!unk && ((sh1 && !sh2 && errDeg < -ESC_ERR_DEG) || (sh2 && !sh1 && errDeg > ESC_ERR_DEG))) { esc = true; speed = ESC_SPEED_CPS; }
        }
#endif
        // V4 tich hop ne: bo loc DU BAO huong (xe thuc dap ung cham ~0,22 s): sai so huong dung cho bo lai = sai so - toc do quay (da loc) x YAW_LEAD_S (chi khi bam tuyen)
        float errCtl = errDeg;
#if YAW_LEAD_ON
        {
            const float rate = hInit && dt > 1e-4f ? wrap(p.h - hPrev) / dt : 0.0f;
            hPrev = p.h; hInit = true;
            hRate += dt / (YAW_LEAD_TAU_S + dt) * (rate - hRate);
            if (mode == Mode::Straight && !esc) errCtl = errDeg - YAW_LEAD_S * hRate / Rad;
        }
#endif
        const float v = speed, av = fabsf(v);
        float lim = esc ? av : holdMax() * av;
        if (mode == Mode::Out) lim = av * (1 - P.avoidInner) / (1 + P.avoidInner);
        if (back) lim = av * (1 - BACK_ARC_INNER) / (1 + BACK_ARC_INNER);
        if (mode == Mode::Turn) lim = av * (1 - TURN_ARC_INNER) / (1 + TURN_ARC_INNER);
        const float diff = esc ? (escDir ? escDir * lim : (errDeg > 0 ? lim : -lim)) : clampf(HOLD_GAIN * errCtl * (fminf(av, GAIN_SPEED_CAP) / 400.0f), -lim, lim);
        const float kr = float(TARGET_R) / float(TARGET_L);
        kapNow = av > 50 ? 2 * diff / (av * TRACK_MM) : 0;
        #if ADAPT_COMP
        const float compUse = compNow;
#else
        const float compUse = DIFF_COMP;
#endif
        const float dcmd = mode == Mode::Straight && !esc ? diff * compUse : diff;   // bu he so tinh cua xe thuc (~0,55): lenh chenh lon hon de thuc te dat dung thiet ke
        c.l = v - dcmd;
        c.r = (v + dcmd) * kr;
        {   // banh ngoai muon qua tran duoc (PWM_MAX, pin yeu): ha CA 2 banh giu ti le -> van re dung ban kinh (truoc: banh ngoai cham tran, re thieu, troi)
            const float mx = fmaxf(c.l, c.r / kr);
            if (mx > WHEEL_CAP_CPS) { const float k = WHEEL_CAP_CPS / mx; c.l *= k; c.r *= k; }
        }
        if (c.l < 0) c.l = 0;   // chay toi: khong banh nao quay lui
        if (c.r < 0) c.r = 0;
#if ADAPT_COMP
        {   // uoc luong he so tinh G cua banh: omega (gyro, huong the gioi) / lenh quay thuc gui (da tre + loc). Chi khi bam tuyen, khong ESC, quay du manh.
            const float om = whInit && dt > 1e-4f ? wrap(W.h - whPrev) / dt : 0.0f;
            whPrev = W.h; whInit = true;
            const float u = (c.r / CPM_R - c.l / CPM_L) / TRACK_MM;   // rad/s (+ = trai): lenh gui xuong banh
            uLag += dt / (TAU_P_S + dt) * (u - uLag);
            uF += dt / (TAU_A_S + dt) * (uLag - uF);
            wF += dt / (TAU_A_S + dt) * (om - wF);
            if (mode == Mode::Straight && !esc && fabsf(uF) > ADAPT_U_MIN && uF * wF > 0) {
                const float gi = clampf(wF / uF, ADAPT_G_MIN, ADAPT_G_MAX);
                gEst += dt / (TAU_G_S + dt) * (gi - gEst);
                compNow = clampf(ADAPT_TARGET / gEst, COMP_MIN, COMP_MAX);
            }
        }
#endif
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
    Route *rt = nullptr;
    uint32_t stepChecks = 0;
    float kapNow = 0;   // do cong cua lenh vua ra (1/mm): du doan lai bat dau tu do

    static float mmPerS(float cps) { return cps / CPM_L; }
    // quang duong xe chay trong 1 vong danh gia (do lai moi vong, >= EVAL_PERIOD_MS), toi thieu 30 mm
    float cycleMm() const { return fmaxf(30, 1.3f * mmPerS(speed) * fmaxf(float(EVAL_PERIOD_MS), float(evalCycleMs)) * 0.001f + 15); }
    // quang dung (mm) tu toc do v (CPS) voi 70 % RAMP + tre 0,1 s
    float brakeDist(float v) const { const float vm = mmPerS(fabsf(v)), a = mmPerS(0.7f * RAMP); return vm * vm / (2 * a) + vm * 0.1f; }
    float brakePoint() const { return fmaxf(commitMmNow(), DECIDE_STOP_MM + brakeDist(speed) + 20); }
    // toc do (CPS) con dung kip trong d mm
    float brakeSpeed(float d) const { return d <= 0 ? 0 : sqrtf(2 * 0.7f * RAMP * CPM_L * d); }

    // goc cam bien + huong truc tia (cos / sin): chi 1 cap sin / cos moi buoc dieu khien (cache theo W.h)
    float cacheH = 1e9f, cacheC = 1, cacheS = 0;
    void sensorAt(unsigned i, const Pose &W, float &ox, float &oy, float &ca, float &sa) {
        if (W.h != cacheH) { cacheH = W.h; cacheC = Ne::fcos(W.h); cacheS = Ne::fsin(W.h); }
        const float c = cacheC, s = cacheS;
        ox = W.x + TOF_MOUNT_X[i] * c - TOF_MOUNT_Y[i] * s;
        oy = W.y + TOF_MOUNT_X[i] * s + TOF_MOUNT_Y[i] * c;
        static float mc[Count], ms[Count]; static bool init = false;
        if (!init) { init = true; for (unsigned k = 0; k < Count; ++k) { mc[k] = Ne::fcos(TOF_ANGLE_DEG[k] * Rad); ms[k] = Ne::fsin(TOF_ANGLE_DEG[k] * Rad); } }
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
    // V5: diem do cach hop trong map / vung cam / bien san < margin (mm) (vung T1..T13: hop dat lech, xe lech vai chuc mm)
    bool isKnownNear(float x, float y, float margin) const {
        if (!hasMap) return false;
        if (x < ax0 + margin || x > ax1 - margin || y < ay0 + margin || y > ay1 - margin) return true;
        for (int k = 0; k < knownN; ++k) if (rectDist2(x, y, known[k]) < margin * margin) return true;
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
        static const float tn = fsin(0.8f * TOF_HALF_FOV_DEG * Rad) / fcos(0.8f * TOF_HALF_FOV_DEG * Rad);
        for (int j = memN - 1; j >= 0; --j) {
            if (only && (mem[j].seenBy & ~only)) continue;
            const float dx = mem[j].x - ox, dy = mem[j].y - oy;
            const float along = dx * c + dy * s, across = -dx * s + dy * c;
            if (along > 0 && along < range && fabsf(across) < along * tn) remove(j);
        }
    }
    // so do du kien (tinh tu cam bien) theo map: tia gan nhat trong 5 tia cua non cat hop / vung cam. 1e9 = khong co gi
    float predictedRange(float ox, float oy, float ca, float sa, float maxR, float *out = nullptr) const {
        float best = 1e9f;
        static const float hc = Ne::fcos(0.5f * TOF_HALF_FOV_DEG * Rad), hs = Ne::fsin(0.5f * TOF_HALF_FOV_DEG * Rad);
        static const float fc[5] = {2 * hc * hc - 1, hc, 1, hc, 2 * hc * hc - 1}, fs[5] = {-2 * hs * hc, -hs, 0, hs, 2 * hs * hc};
        for (int k = 0; k < knownN; ++k) {
            const KnownRect &b = known[k];
            if (rectDist2(ox, oy, b) > maxR * maxR) continue;
            for (int f = 0; f < 5; ++f) {
                float dx, dy; rot(ca, sa, fc[f], fs[f], dx, dy);
                float t0 = 0, t1 = 1e9f; bool hit = true; int nq = -1;
                const float lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1}, o[2] = {ox, oy}, d[2] = {dx, dy};
                for (int q = 0; q < 2 && hit; ++q) {
                    if (fabsf(d[q]) < 1e-6f) { if (o[q] < lo[q] || o[q] > hi[q]) hit = false; continue; }
                    float ta = (lo[q] - o[q]) / d[q], tb = (hi[q] - o[q]) / d[q];
                    if (ta > tb) { const float t = ta; ta = tb; tb = t; }
                    if (ta > t0) { t0 = ta; nq = q; }
                    t1 = fminf(t1, tb);
                    if (t0 > t1) hit = false;
                }
                if (hit && t0 < best) {
                    best = t0;
                    if (out && nq >= 0) { out[0] = nq == 0 ? (d[0] > 0 ? -1.0f : 1.0f) : 0.0f; out[1] = nq == 1 ? (d[1] > 0 ? -1.0f : 1.0f) : 0.0f; out[2] = dx; out[3] = dy; out[4] = float(k); }
                }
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
        if (P.goalAt > 0 && o.s > P.goalAt - GOAL_EXTRA_MM + END_OBJ_IGNORE_MM) return;   // sau vach >= END_OBJ_IGNORE_MM: khong lien quan (s0 = goalAt - GOAL_EXTRA ~ y 0)
        if (memN < MemMax) { mem[memN++] = o; return; }
        int old = 0;
        for (int j = 1; j < memN; ++j) if (mem[j].at < mem[old].at) old = j;
        mem[old] = o;
    }
    void ingest(unsigned i, const Pose &p, const Pose &W, uint32_t now) {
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
        const float range = t.last + TOF_ZERO_MM[i] - bias[i];
        carve(ox, oy, ca, sa, range - CARVE_TOL_MM);
        // Micromouse detectBlocks: mau giai thich duoc bang map (khong ngan hon du kien) = vat da biet
        float hit[5] = {0, 0, 0, 0, -1};   // phap tuyen mat (2), huong tia (2), chi so hop cua tia gan nhat
        const float expect = hasMap ? predictedRange(ox, oy, ca, sa, range + 150, hit) : 1e9f;
#if LOC_ENABLE
        if (LOC_UNTIL_S_MM > 0 && p.x >= LOC_UNTIL_S_MM) locDone = true;   // V4: chi dinh vi o doan dau (T1..T3), sau do dong bang (khong de so do keo xe ve phia hop)
        if (hasMap && !observe && !locDone && p.x >= LOC_FROM_S_MM) locUpdate(range, expect, hit);   // V4 tich hop ne: khong dinh vi trong LOC_FROM_S_MM dau (xe con khoi dong / lac, log that: vi tri tin nhay 25-45 mm trong 0,3 s dau)
#endif
        lastKnown[i] = range >= expect - (SHORT_MARGIN_MM + SHORT_RANGE_TOL * expect) || isKnown(ox + range * ca, oy + range * sa);
#if ZONE_A_REACTIVE
        // V3.2: T1..T13 (truoc vung canh giac) KHONG co vat la: so do ngan hon map (xe / hop dat lech vai chuc mm) van la hop trong map ->
        // chi NE NHE (nudge), khong danh gia cung ne / giu xe NO_ROOM. Vat la chi xuat hien tu vung canh giac (T14 tro di).
        // V5: chi coi la hop da biet khi so do ngan hon du kien KHONG QUA ZONE_A_TOL_MM (sai so vi tri xe / hop dat lech); vat la THAT giua duong (ngan hon nhieu, hoac khong co hop nao gan) van duoc danh gia + ne
        if (!vigil && (range >= expect - ZONE_A_TOL_MM || isKnownNear(ox + range * ca, oy + range * sa, ZONE_A_NEAR_MM))) lastKnown[i] = true;
#endif
        if (t.last >= AVOID_CLEAR_TOF[i] || lastKnown[i]) { if (clearCnt[i] < 255) ++clearCnt[i]; } else clearCnt[i] = 0;
        if (lastKnown[i] || t.last > evidenceMax()) { unkRun[i] = 0; farSus[i].on = false; return; }
        if (unkRun[i] < 255) ++unkRun[i];
        if (range > confirmRange()) {   // xa: chi "nghi co vat" (diem tren truc), KHONG thanh diem vat de quyet dinh
            Far &f = farSus[i];
            f.x = ox + range * ca; f.y = oy + range * sa; f.at = now; f.on = !isKnown(f.x, f.y);
            float tx, ty; toFrenet(f.x, f.y, f.s, f.d, tx, ty);
            return;
        }
        farSus[i].on = false;
        supersede(i);
        // tam gan: vat co the nam bat ky dau tren cung non (truc + 2 mep, lech <= +-71 mm)
        static const float ec = Ne::fcos(TOF_HALF_FOV_DEG * Rad), es = Ne::fsin(TOF_HALF_FOV_DEG * Rad);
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
    float reqU() const { return relaxed ? HOLD_GAP_MM : P.avoidGap + GEOM_MARGIN_MM; }
    float passReq() const { return relaxed ? 0.0f : P.passGap + GEOM_MARGIN_MM; }
    float knownReq() const { return relaxed ? 0.0f : KNOWN_GAP_MM; }
    bool closeLatch = false, relaxed = false;   // giu xe truoc vat (khong dung han); relaxed: giu qua HOLD_RELAX_MS -> khe yeu cau nho hon
    uint32_t holdAt = 0;
    void clearHold() { holdAt = 0; relaxed = false; }
    // V3: tham so theo vung (vung canh giac nhin xa hon, om cua som hon cho muot)
    float evalMmNow() const { return vigil ? float(VIG_EVAL_MM) : P.evalMm; }
    float commitMmNow() const { return vigil ? float(VIG_COMMIT_MM) : P.commitMm; }
    float confirmRange() const { return vigil ? VIG_CONFIRM_MM : CONFIRM_RANGE_MM; }
    float evidenceMax() const { return vigil ? VIG_EVIDENCE_MM : EVIDENCE_MAX_MM; }
    float holdMax() const { return detCur >= 0 ? HOLD_MAX_DETOUR : HOLD_MAX; }

    // ================= ne nhe (V3.2) =================
    // Ap luc 0..1 cua 1 tia: 0 = xa (>= START), 1 = rat gan (<= FULL). Tia cheo (J8 / J11) nhin sang ben nen nhay hon tia thang.
    float press(unsigned i, uint32_t now) const {
        const float v = tof[i].value(now);
        if (!(v > 0)) return 0;
        const bool dg = i == 0 || i == 3;
        const float r0 = dg ? NUDGE_DIAG_MM : NUDGE_STRAIGHT_MM, r1 = dg ? NUDGE_DIAG_FULL_MM : NUDGE_STRAIGHT_FULL_MM;
        return clampf((r0 - v) / (r0 - r1), 0, 1) * (dg ? 1.0f : NUDGE_STRAIGHT_W);
    }
    // khe ho co dau (mm) cua than xe dat tai diem tuyen i lech ngang u (+ = trai) voi hop map / vung cam
    float lateralGap(int i, float u, float c, float s) {
        Pose w; w.x = rt->x[i] - u * s; w.y = rt->y[i] + u * c; w.h = rt->th[i];
        float g2 = 1e18f;
        for (int k = 0; k < knownN; ++k) if (rectDist2(w.x, w.y, known[k]) < 160.0f * 160.0f) g2 = fminf(g2, gap2Rect(w, c, s, known[k]));
        return sgnSqrt(g2);
    }
    // cho lech ngang (mm) con lai moi ben: than xe khong lan toi hop map / vung cam (< NUDGE_MAP_GAP_MM) tai diem tuyen hien tai va diem phia truoc.
    // Dang qua hep (khe da < muc nay) thi chi cho lech theo huong khe TANG.
    void nudgeRoom() {
        const uint32_t sc = stepChecks, rc = rectChecks;
        roomIdx = rt->idx;
        float rl = NUDGE_MAX_MM, rr = NUDGE_MAX_MM;
        if (hasMap) for (int a = 0; a < 2; ++a) {
            int i = rt->idx + (a ? NUDGE_LOOK_PTS : 0); if (i > rt->n - 1) i = rt->n - 1;
            const float c = rt->c[i], s = rt->sn[i], g0 = lateralGap(i, 0, c, s);
            for (int sg = -1; sg <= 1; sg += 2) {
                float prev = g0, ok = 0;
                for (float u = NUDGE_ROOM_STEP_MM; u <= NUDGE_MAX_MM + 0.1f; u += NUDGE_ROOM_STEP_MM) {
                    const float g = lateralGap(i, sg * u, c, s);
                    if (!(g >= NUDGE_MAP_GAP_MM || g >= prev)) break;
                    prev = g; ok = u;
                }
                if (sg > 0) rl = fminf(rl, ok); else rr = fminf(rr, ok);
            }
        }
        roomL = rl; roomR = rr;
        stepChecks = sc; rectChecks = rc;
    }
    float nudgeWant(uint32_t now) {
        const float pl = fmaxf(press(0, now), press(1, now)), pr = fmaxf(press(2, now), press(3, now));
        if (pl <= 0 && pr <= 0) return 0;
        if (rt->idx != roomIdx) nudgeRoom();
        return clampf(NUDGE_MAX_MM * (pr - pl), -roomR, roomL);
    }
    float nudge = 0, roomL = 0, roomR = 0; int roomIdx = -9; uint32_t nudgeLogAt = 0;

    // ================= tuyen du phong (V3) =================
    // Vat la chan tuyen trong vung canh giac va 2 cung ne cuc bo deu thieu cho (NO_ROOM) -> doi sang 1 trong cac tuyen du phong
    // (v6_detour.h): re nhanh tu tuyen chinh, thoat sang hanh lang phai (x ~ 1600), qua vach. Chon tuyen NGAN NHAT con cach moi diem
    // bang chung vat la >= detClear() (vat keo dai OBSTACLE_DEPTH_MM doc huong tia). Khe voi hop trong map: da kiem luc thiet ke.
    Pose Wc;                    // tu the odometry cua buoc dieu khien hien tai
    bool rerouted = false;
    const DetourPath *dets = nullptr; int detN = 0;
    float dsx = 0, dsy = 0, dsh = 0, dCos = 1, dSin = 0;
    static float dist2Seg(float px, float py, float ax, float ay, float bx, float by) {
        const float dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
        float t = l2 > 1e-6f ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0f;
        t = t < 0 ? 0 : t > 1 ? 1 : t;
        const float ex = ax + t * dx - px, ey = ay + t * dy - py;
        return ex * ex + ey * ey;
    }
    float detClear() const { return fmaxf(CAR_LEFT_MM, CAR_RIGHT_MM) + reqU() + DETOUR_EXTRA_MM; }
    // Dinh vi nhe: so do giai thich duoc bang mat 1 hop trong map (tia GAN NHAT trong non 5 tia, lech <= LOC_GATE_MM, mat khong qua xien)
    // -> keo (dx, dy) doc phap tuyen mat hop: that su cach mat them Delta = e x cos(goc toi) so voi uoc luong. h = ket qua predictedRange.
    void locUpdate(float range, float best, const float *h) {
        const float e = range - best, c = -(h[2] * h[0] + h[3] * h[1]);
        if (best > LOC_RANGE_MM || h[4] < 0 || h[4] >= knownN - 1 || fabsf(e) > LOC_GATE_MM || c < 0.5f) return;   // hop cuoi = vung cam
        dx = clampf(dx + LOC_GAIN * e * c * h[0], -LOC_MAX_MM, LOC_MAX_MM);
        dy = clampf(dy + LOC_GAIN * e * c * h[1], -LOC_MAX_MM, LOC_MAX_MM);
        if (lastNow - locLogAt >= 1000 && (fabsf(dx - locLogX) >= 5 || fabsf(dy - locLogY) >= 5)) {   // chan doan: dich vi tri (odometry) theo thoi gian
            locLogAt = lastNow; locLogX = dx; locLogY = dy;
            fmtPt("LOC", Wc, "%ld,%ld", lroundf(dx), lroundf(dy));
        }
    }
    uint32_t locLogAt = 0; float locLogX = 0, locLogY = 0;
    uint32_t detEvalAt = 0, escAt = 0, graceUntil = 0;
    // bang chung vat la (da xac nhan, bat ky cam bien) nam trong hanh lang than xe cua tuyen DANG CHAY, phia truoc <= DETOUR_LOOK_MM
    bool trunkBlocked(const Pose &p) const {
        const float cl = detClear();
        for (int j = 0; j < memN; ++j) {
            const Obs &o = mem[j];
            if (o.hits >= TOF_CONFIRM_COUNT && fabsf(o.d) < cl && o.s >= p.x - CAR_REAR_MM && o.s <= p.x + CAR_FRONT_MM + DETOUR_LOOK_MM) return true;
        }
        return false;
    }
    // doan noi xe -> dinh re nhanh (xs/ys[0..1]) cach hop map / vung cam >= DETOUR_KNOWN_GAP_MM (than xe coi nhu hinh tron nua be rong)
    bool joinKnownOk(const float *xs, const float *ys) {
        if (!hasMap) return true;
        const float dx = xs[1] - xs[0], dy = ys[1] - ys[0], r = fmaxf(CAR_LEFT_MM, CAR_RIGHT_MM) + DETOUR_KNOWN_GAP_MM;
        const int steps = int((fabsf(dx) + fabsf(dy)) / 20) + 1;
        for (int i = 0; i <= steps; ++i)
            for (int k = 0; k < knownN; ++k)
                if (rectDist2(xs[0] + dx * i / steps, ys[0] + dy * i / steps, known[k]) < r * r) return false;
        return true;
    }
    // true: co diem bang chung vat la (da xac nhan) cach duong gap khuc xs/ys[0..m) < detClear()
    bool polyBlocked(const float *xs, const float *ys, int m) {
        const float c2 = detClear() * detClear();
        for (int j = 0; j < memN; ++j) {
            const Obs &o = mem[j];
            if (o.hits < TOF_CONFIRM_COUNT) continue;
            for (int q = 0; q < 3; ++q) {   // vat: mat truoc, giua, sau (OBSTACLE_DEPTH_MM doc huong tia)
                const float t = q * 0.5f * OBSTACLE_DEPTH_MM, px = o.x + t * o.tx, py = o.y + t * o.ty;
                for (int i = 1; i < m; ++i) { ++stepChecks; if (dist2Seg(px, py, xs[i - 1], ys[i - 1], xs[i], ys[i]) < c2) return true; }
            }
        }
        return false;
    }
    // tuyen k tu vi tri xe: dinh DAU (diem re nhanh tren tuyen chinh) phai nam TRUOC xe >= DETOUR_JOIN_MM, lech huong <= 60 do. false: da qua cho re nhanh
    bool detBuild(int k, const Pose &w, float c, float s, float *xs, float *ys, int &m, int &first, bool any) const {
        const DetourPath &d = dets[k];
        m = 0; xs[m] = w.x; ys[m] = w.y; ++m;
        first = -1;
        for (int i = 0; i < d.n && m < DETOUR_MAXP + 1; ++i) {
            const float ax = d.pt[i][0] - dsx, ay = d.pt[i][1] - dsy;
            const float lx = dCos * ax + dSin * ay, ly = -dSin * ax + dCos * ay;
            if (first < 0) {   // CHI re nhanh o dinh dau (nam tren tuyen chinh): noi vao dinh xa hon se cat qua hop (T15 ...)
                const float dx = lx - w.x, dy = ly - w.y, u = dx * c + dy * s, v = -dx * s + dy * c;
                if (u < DETOUR_JOIN_MM || fabsf(v) > 1.7f * u) { if (!any) return false; continue; }   // any (tu thoat): noi vao dinh nao phia truoc cung duoc
                first = i;
            }
            xs[m] = lx; ys[m] = ly; ++m;
        }
        return first >= 0 && m >= 3;
    }
    bool tryReroute(bool any = false) {
        if (!dets || !rt || observe || (!any && reroutes >= DETOUR_MAX)) return false;
        static float xs[DETOUR_MAXP + 2], ys[DETOUR_MAXP + 2];
        int bestK = -1, bestFirst = 0, m = 0, first = 0; float bestLen = 1e9f;
        const float hc = Ne::fcos(Wc.h), hs = Ne::fsin(Wc.h);
        char why[6] = "";   // ly do moi tuyen: c = dang di, j = khong co dinh de noi phia truoc, k = doan noi cat hop map / vung cam, p = vat la chan, o = duoc
        for (int k = 0; k < detN; ++k) {
            const char r = k == detCur ? 'c' : !detBuild(k, Wc, hc, hs, xs, ys, m, first, any) ? 'j' : !joinKnownOk(xs, ys) ? 'k' : polyBlocked(xs, ys, m) ? 'p' : 'o';
            if (k < 5) { why[k] = r; why[k + 1] = 0; }
            if (r != 'o') continue;
            float len = 0;
            for (int i = 1; i < m; ++i) len += hypotf(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
            if (len < bestLen) { bestLen = len; bestK = k; bestFirst = first; }
        }
        if (bestK < 0) { if (any) noteText("NOPATH", why); return false; }
        const DetourPath &d = dets[bestK];
        static int16_t dp[DETOUR_MAXP + 2][2];
        int n = 0;
        dp[n][0] = int16_t(lroundf(dsx + Wc.x * dCos - Wc.y * dSin)); dp[n][1] = int16_t(lroundf(dsy + Wc.x * dSin + Wc.y * dCos)); ++n;   // vi tri xe (sa ban)
        for (int i = bestFirst; i < d.n && n < DETOUR_MAXP + 2; ++i) { dp[n][0] = d.pt[i][0]; dp[n][1] = d.pt[i][1]; ++n; }
        if (!rt->build(dp, n, dsx, dsy, dsh)) return false;
        P.goalAt = rt->length() - 10 + GOAL_EXTRA_MM;
        memN = 0; for (auto &f : farSus) f.on = false;
        for (unsigned i = 0; i < Count; ++i) { unkRun[i] = 0; clearCnt[i] = 0; }
        evalStage = 0; lastPick = 0; fastSide = 0; planOnly = false; decideWhy = ""; lastSig = 0; evalAt = 0; job.active = false; closeEvidence = false;
        obsLogged = stayLogged = stopLogged = closeLogged = closeLatch = false; committed = false; side = 0; yTarget = 0; lane = 0;
        mode = Mode::Straight; clearHold(); nudge = 0; roomIdx = -9;
        ++reroutes; detCur = int8_t(bestK); rerouted = true;
        fmtPt("REROUTE", Wc, "%s len=%ld n=%d%s", d.name, lroundf(bestLen), int(reroutes), any ? " ESC" : "");
        return true;
    }

    // ================= du doan 1 cung: chinh bo lai cua step(), he Frenet, buoc 20 mm, tre banh =================
    // Moi buoc: hinh chu nhat than xe (CAR_FRONT/REAR/LEFT/RIGHT_MM) xoay theo huong, dat vao toa do odometry; khe ho voi vat la
    // (moi diem keo dai OBSTACLE_DEPTH_MM doc lo trinh: cam bien chi thay mat truoc), vat da biet (map) va bien san.
    // Blue Pill khong co FPU: khong goi sin / cos / sqrt trong vong du doan (xoay dan, atan2 xap xi, so binh phuong khoang cach);
    // 1 du doan chia ra nhieu buoc dieu khien, moi buoc toi da ROLL_BUDGET don vi (1 = 1 phep kiem tra diem / hinh chu nhat).
    struct Roll { float gU = 1e9f, gK = 1e9f, sRejoin = 0; bool done = false; };
    // atan2 sai < 0,0002 rad (Micromouse planner.cpp, NAV_LOW_MEMORY)
    static float fastAtan2(float y, float x) { return fatan2(y, x); }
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
        j.s = p.x; j.y = p.y; j.h = p.h; j.ch = Ne::fcos(p.h); j.sh = Ne::fsin(p.h); j.phase = j.stay ? 0 : 1;
        j.sEnd = j.stay ? p.x + evalMmNow() + CAR_FRONT_MM + OBSTACLE_DEPTH_MM : p.x + 2500;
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
            const float diff = clampf(HOLD_GAIN * errDeg * (fminf(v, GAIN_SPEED_CAP) / 400.0f), -ratioLim * v, ratioLim * v);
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
        const float s0 = p.x - CAR_REAR_MM, s1 = p.x + CAR_FRONT_MM + evalMmNow() + 80;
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
#if LANE_FIT
        const float w0 = fmaxf(need + LANE_EXTRA_MM, LANE_MIN_MM);   // V4 tich hop ne: lech VUA DU (nhu nguoi day tay), khong ep >= hugWidth
#else
        const float w0 = fmaxf(need, P.hugWidth);
#endif
        const int t = tries[k], narrow = res[k].why[0] == 'M' ? int((w0 - need) / LANE_STEP_MM) : 0;
        if (t == 0) return w0;
        if (t <= narrow) return w0 - t * LANE_STEP_MM;
        return w0 + (t - narrow) * LANE_STEP_MM;
    }
    bool feasible(const Roll &r) const { return r.gU >= reqU() && r.gK >= knownReq() && r.done; }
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
            res[0].gU = r.gU; res[0].gK = r.gK; res[0].ok = r.gU >= passReq(); res[0].why = res[0].ok ? "OK" : "GAP";
            if (res[0].ok) {   // hop ben canh tuyen, than xe qua du ho: bam tuyen tiep
                evalStage = 0;
                if (mode == Mode::Decide) { mode = Mode::Straight; noteText("OBS_GONE", "STAY"); }
                clearHold();
                if (!stayLogged) { stayLogged = true; fmt("STAY", "g=%ld d=%ld", lroundf(fminf(r.gU, 999)), lroundf(obsDist)); }
            } else evalStage = 2;
            return;
        }
        if (evalStage == 2 || evalStage == 3) {
            const int k = evalStage == 2 ? 1 : 2;
            Cand &c = res[k];
            const float w = fabsf(job.lane);
            const bool okU = r.gU >= reqU(), okK = r.gK >= knownReq(), ok = okU && okK && r.done;
            const float score = fminf(r.gU - reqU(), r.gK - knownReq()), best = fminf(c.gU - reqU(), c.gK - knownReq());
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
        const bool both = L.ok && R.ok;
        int pf = 0;   // V4 tich hop ne: uu tien phia ne theo hop T gan vat (xem SIDE_PREF); chi khi ca 2 cung deu kha thi
#if SIDE_PREF
        if (both) pf = sidePref(p.x + CAR_FRONT_MM + obsDist);
#endif
        const bool tie = both && !pf && fabsf(fminf(L.gU, 200) - fminf(R.gU, 200)) < 10;
        if (both) {
            pick = tie ? tieBreak() : fminf(L.gU, 200) > fminf(R.gU, 200) ? +1 : -1;
#if TIE_NEED
            // thu nghiem (tat): ne phia MEP GAN hon; chi khi 2 phia chenh nhau >= TIE_NEED_MM
            if (fabsf(needL - needR) >= TIE_NEED_MM) pick = needL < needR ? +1 : -1;
#endif
            if (pf) pick = pf;
        } else if (L.ok) pick = +1;
        else if (R.ok) pick = -1;
        if (tie && obsDist <= commitMmNow() && closeEvidence) {
            // 2 cung ngang nhau (J9 / J10 chua phan biet duoc vat lech ben nao): cho mau moi (J8 / J11 thay vat khi lai gan)
            // neu doi them 1 chu ky van con ca 2 cung
            checkKind = 1; nChecks = 2; checkLane[0] = L.lane; checkLane[1] = -R.lane;
        } else if (pick && obsDist > commitMmNow() && closeEvidence) {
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
        bool commitNow = pick && obsDist <= commitMmNow() && closeEvidence;
        if (checkKind == 2 && !checkOk) { commitNow = true; earlyWhy = "ROOM"; }
        if (!pick) {
            if (vigil && !planOnly && closeEvidence && !strcmp(decideWhy, "NO_ROOM") && tryReroute()) return;   // V3: ne cuc bo het cho -> tuyen du phong
            if (changed) { lastSig = sig; logSides(); if (mode == Mode::Decide) fmt("DECIDE", "%s v=%ld", decideWhy, lroundf(speed)); }
#if NO_STOP
            if (!planOnly && autoSteer && !observe && closeEvidence && obsDist <= FORCE_DIST_MM && mode != Mode::Out && mode != Mode::Back) {
                // V5: het cung kha thi, vat da sat mui: ne CUONG BUC CHI KHI co it nhat 1 ben DA DANH GIA va gan kha thi (khe >= -FORCE_MIN_SCORE_MM so voi yeu cau). Ca 2 ben khong co du lieu / cua
                // (hanh lang hep, tuyen du phong) -> KHONG ne cuong buc (lan rong ~190 mm trong hanh lang 200 mm = cham hop): xe bo cham + ESC quay ra ben thoang va di tiep theo tuyen.
                auto evald = [](const Cand &x) { return x.gU < 900 && x.gK < 900; };
                auto score = [&](const Cand &x) { return fminf(x.gU - reqU(), x.gK - knownReq()); };
                const float sL = evald(L) ? score(L) : -1e9f, sR = evald(R) ? score(R) : -1e9f;
                const int fs = fmaxf(sL, sR) >= -FORCE_MIN_SCORE_MM ? (sL >= sR ? +1 : -1) : 0;
                if (fs) {
                    Cand cf = fs > 0 ? L : R;
                    const float need = fs > 0 ? needL : needR;
                    cf.lane = fminf(fmaxf(cf.lane, need + 15), need + 60);
                    fmt("FORCED", "%c w=%ld d=%ld sL=%ld sR=%ld", fs > 0 ? 'L' : 'R', lroundf(cf.lane), lroundf(obsDist), lroundf(fmaxf(sL, -99)), lroundf(fmaxf(sR, -99)));
                    earlyWhy = ""; decideWhy = "";
                    beginAvoid(p, fs, cf, now);
                    return;
                }
            }
#endif
            return;   // chua toi moc phanh: bam tuyen, danh gia lai; toi moc: step() vao DECIDE
        }
        if (!commitNow && !closeEvidence && obsDist <= commitMmNow()) {   // chi thay tu xa: chua du de danh lai, phanh / cho mau gan
            decideWhy = "FAR_ONLY"; lastPick = 0; return;
        }
        if (!commitNow) {   // co cung, chua toi COMMIT_MM: bam tuyen tiep (dang phanh cho ket qua thi thoi phanh), danh gia lai
            if (mode == Mode::Decide && autoSteer && !observe) { mode = Mode::Straight; noteText("RESUME", "ARC_OK"); clearHold(); }
            decideWhy = "WAIT";
            return;
        }
        const Cand &c = pick > 0 ? L : R;
        const Pose rj = rt ? rt->world(c.sRejoin, 0, 0) : Pose{c.sRejoin, 0, 0};
        const bool planNow = !autoSteer || observe;   // chi ghi phia du dinh (LOG_ONLY / day tay), khong om cua
        if (!planNow || changed) {
            lastSig = sig; logSides();
            fmtPt("AVOID_PLAN", rj, "%c w=%ld s=%ld d=%ld end=%ld back=%ld g=%ld k=%ld v=%ld%s", pick > 0 ? 'L' : 'R', lroundf(c.lane), lroundf(p.x),
                  lroundf(obsDist), lroundf(obsEnd), lroundf(c.sRejoin), lroundf(fminf(c.gU, 999)), lroundf(fminf(c.gK, 999)), lroundf(speed),
                  observe ? " PUSH" : !autoSteer ? " LOG_ONLY" : earlyWhy[0] ? " early=ROOM" : "");
        }
        if (planNow) {
            decideWhy = observe ? "PUSH" : "LOG_ONLY";
            lastPick = 0;   // khong om cua: van phai phanh / giu xe truoc vat
            planOnly = true;
            if (!observe) enterDecide(decideWhy);
            return;
        }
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
        side = pick; lane = c.lane; committed = true; decideWhy = ""; clearHold();
        pushRoom = clampf(fminf(c.gK - knownReq(), P.laneMax - lane), 0, 100);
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
