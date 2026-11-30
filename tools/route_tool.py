#!/usr/bin/env python3
"""Tao lo trinh cho ne_vat_can V5 tu log DAY TAY tren san (do_map hoac #RC), kiem tra va ghi v5_route.h (bien moi truong ROUTE_DIR=<thu muc trong src/> de doi phien ban).

Dung:
    python tools/route_tool.py <log.txt>                 # doc, lam muot, cat duoi, kiem khe, tinh uu tien ne, IN BAO CAO (khong ghi file)
    python tools/route_tool.py <log.txt> --write         # ghi src/ne_vat_can_v5/v5_route.h (backup: v5_route.h.bak)
    python tools/route_tool.py <log.txt> --gap 30 --maxd 45 --write
Log: dong "#MAPPT,i,x,y,huong" (do_map: tot nhat) hoac dong "#RC,ms,mode,X,Y,..." (day tay khi dang READY / PUSH; chi lay dong co chuyen dong).
Cac buoc:
  1. doc diem (x, y sa ban mm), bo diem dung yen / lap, doi huong di den dich;
  2. lam muot nhe (1-2-1) + lay mau lai 20 mm;
  3. cat duoi: diem cuoi o y = END_Y (mac dinh -10): xe chay them GOAL_EXTRA_MM roi dung (xem v5_config.h);
  4. (--gap) day cac doan co khe than xe < GAP mm toi hop / vung cam bang "bump" muot (toi da MAXD mm), theo hinh chu nhat xe CAR_* trong v5_config.h;
  5. tinh PHIA NE UU TIEN moi hop T (xa hop do), SIDE_PREF_S / V;
  6. bao cao: khe nho nhat moi hop, cua gat hon kha nang xe (ban kinh), do dai, so diem.
"""
import argparse, math, re, sys, shutil, datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
import os
VER_DIR = os.environ.get("ROUTE_DIR", "ne_vat_can_v5")
PFX = "v5" if VER_DIR.endswith("v5") else "v4"
CFG = ROOT / "src" / VER_DIR / (PFX + "_config.h")
ROUTE = ROOT / "src" / VER_DIR / (PFX + "_route.h")
MAPCFG = ROOT / "include" / "map_config.h"
START = (300.0, -65.0)


def cfg_value(name, default):
    try:
        t = CFG.read_text(encoding="utf-8")
        m = re.search(r"#define\s+" + name + r"\s+([-0-9.]+)f?", t)
        return float(m.group(1)) if m else default
    except OSError:
        return default


CAR_FRONT, CAR_REAR = cfg_value("CAR_FRONT_MM", 70.0), cfg_value("CAR_REAR_MM", 50.0)
CAR_LEFT, CAR_RIGHT = cfg_value("CAR_LEFT_MM", 55.0), cfg_value("CAR_RIGHT_MM", 55.0)
TRACK = cfg_value("TRACK_MM", 90.0)


def load_boxes():
    t = MAPCFG.read_text(encoding="utf-8")
    boxes = {}
    for m in re.finditer(r"\{\s*(\d+),\s*(-?\d+),\s*(-?\d+),\s*BOX_SIZE", t):
        i, x, y = int(m.group(1)), int(m.group(2)), int(m.group(3))
        boxes[i] = (x - 50, y - 50, x + 50, y + 50)
    zone = (600, 0, 1200, 600)
    m = re.search(r"FORBIDDEN[^{]*\{([^}]*)\}", t)
    return boxes, zone


def parse_log(path):
    pts = []
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        f = line.strip().split(",")
        if not f:
            continue
        if f[0] == "#MAPPT" and len(f) >= 4:
            try:
                pts.append((float(f[2]), float(f[3])))
            except ValueError:
                pass
        elif f[0] == "#RC" and len(f) >= 6:
            try:
                x, y = float(f[3]), float(f[4])
            except ValueError:
                continue
            # chi lay mau xe DANG CHUYEN DONG (khong lay cac mau dung yen cung toa do)
            if not pts or (x, y) != pts[-1]:
                pts.append((x, y))
    # bo lap lien tiep
    out = []
    for p in pts:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= 1.0:
            out.append(p)
    return out


def smooth(P, times=2):
    for _ in range(times):
        S = [P[0]]
        for i in range(1, len(P) - 1):
            S.append((0.25 * P[i - 1][0] + 0.5 * P[i][0] + 0.25 * P[i + 1][0], 0.25 * P[i - 1][1] + 0.5 * P[i][1] + 0.25 * P[i + 1][1]))
        S.append(P[-1])
        P = S
    return P


def resample(P, step=20.0):
    L = [0.0]
    for i in range(1, len(P)):
        L.append(L[-1] + math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]))
    tot = L[-1]
    n = max(2, int(round(tot / step)))
    out, j = [], 0
    for k in range(n + 1):
        d = tot * k / n
        while j + 2 < len(L) and L[j + 1] < d:
            j += 1
        t = (d - L[j]) / max(1e-6, L[j + 1] - L[j])
        out.append((P[j][0] + t * (P[j + 1][0] - P[j][0]), P[j][1] + t * (P[j + 1][1] - P[j][1])))
    return out


def trim_end(P, end_y):
    """Cat sau diem dau tien co y <= end_y va dat diem cuoi dung y = end_y."""
    for i in range(1, len(P)):
        if P[i][1] <= end_y < P[i - 1][1]:
            t = (P[i - 1][1] - end_y) / (P[i - 1][1] - P[i][1])
            x = P[i - 1][0] + t * (P[i][0] - P[i - 1][0])
            return P[:i] + [(x, end_y)]
    return P


def box_dist(px, py, b):
    return math.hypot(max(b[0] - px, 0, px - b[2]), max(b[1] - py, 0, py - b[3]))


def car_gap(x, y, hdeg, allb):
    h = math.radians(hdeg)
    c, s = math.cos(h), math.sin(h)
    best = (1e9, 0)
    N = 24
    per = []
    for k in range(N + 1):
        t = k / N
        per += [(-CAR_REAR + (CAR_FRONT + CAR_REAR) * t, CAR_LEFT), (-CAR_REAR + (CAR_FRONT + CAR_REAR) * t, -CAR_RIGHT),
                (CAR_FRONT, -CAR_RIGHT + (CAR_LEFT + CAR_RIGHT) * t), (-CAR_REAR, -CAR_RIGHT + (CAR_LEFT + CAR_RIGHT) * t)]
    for lx, ly in per:
        px, py = x + lx * c - ly * s, y + lx * s + ly * c
        for k, b in allb.items():
            d = box_dist(px, py, b)
            if d < best[0]:
                best = (d, k)
    return best


def gaps(P, allb):
    out = []
    n = len(P)
    for i in range(n):
        a, b = max(0, i - 1), min(n - 1, i + 1)
        h = math.degrees(math.atan2(P[b][1] - P[a][1], P[b][0] - P[a][0]))
        out.append(car_gap(P[i][0], P[i][1], h, allb))
    return out


def bump_fix(P, allb, target, maxamp):
    """Day cac doan khe < target bang bump cos^2 (toi da maxamp mm). Tra ve (P, danh sach thay doi)."""
    log = []
    for _ in range(6):
        G = gaps(P, allb)
        low = [i for i, g in enumerate(G) if g[0] < target]
        if not low:
            break
        groups, cur = [], [low[0]]
        for i in low[1:]:
            if i - cur[-1] <= 4:
                cur.append(i)
            else:
                groups.append(cur)
                cur = [i]
        groups.append(cur)
        changed = False
        for grp in groups:
            i0, i1 = max(1, grp[0] - 7), min(len(P) - 2, grp[-1] + 7)
            before = min(g[0] for g in G[i0:i1 + 1])
            best = None
            for amp in [a * 2.0 for a in range(1, int(maxamp / 2) + 1)]:
                for sgn in (1, -1):
                    Q = list(P)
                    for i in range(i0, i1 + 1):
                        w = math.sin(math.pi * (i - i0 + 1) / (i1 - i0 + 2)) ** 2
                        a, b = max(0, i - 1), min(len(P) - 1, i + 1)
                        tx, ty = P[b][0] - P[a][0], P[b][1] - P[a][1]
                        l = math.hypot(tx, ty) or 1.0
                        Q[i] = (P[i][0] + sgn * amp * w * (-ty / l), P[i][1] + sgn * amp * w * (tx / l))
                    m = min(g[0] for g in gaps(Q, allb)[i0:i1 + 1])
                    if best is None or m > best[0] + 0.01:
                        best = (m, Q, amp, sgn)
                    if m >= target:
                        break
                else:
                    continue
                break
            if best and best[0] > before + 0.5:
                P = best[1]
                changed = True
                log.append("doan %d..%d: khe %.0f -> %.0f mm (dich %.0f mm)" % (i0, i1, before, best[0], best[2]))
        if not changed:
            break
    return P, log


def side_pref(P, boxes):
    S = [0.0]
    for i in range(1, len(P)):
        S.append(S[-1] + math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]))
    out = []
    for k in sorted(boxes):
        bx, by = (boxes[k][0] + boxes[k][2]) / 2, (boxes[k][1] + boxes[k][3]) / 2
        best = None
        for i in range(len(P) - 1):
            ax, ay = P[i]
            cx, cy = P[i + 1]
            dx, dy = cx - ax, cy - ay
            L2 = dx * dx + dy * dy
            if L2 < 1e-9:
                continue
            u = max(0, min(1, ((bx - ax) * dx + (by - ay) * dy) / L2))
            d = math.hypot(bx - (ax + u * dx), by - (ay + u * dy))
            if best is None or d < best[0]:
                cross = dx * (by - ay) - dy * (bx - ax)
                best = (d, S[i] + u * math.sqrt(L2), 1 if cross > 0 else -1)
        out.append((k, best[1], best[0], -best[2]))   # uu tien = phia XA hop (+1 trai, -1 phai)
    return out, S[-1]


def min_radius(P):
    """Ban kinh cong nho nhat (mm) tren cung ~80 mm."""
    best = (1e9, 0)
    for i in range(4, len(P) - 4):
        a, b, c = P[i - 4], P[i], P[i + 4]
        ab, bc, ca = math.hypot(b[0] - a[0], b[1] - a[1]), math.hypot(c[0] - b[0], c[1] - b[1]), math.hypot(c[0] - a[0], c[1] - a[1])
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if area2 < 1e-6:
            continue
        r = ab * bc * ca / (2 * area2)
        if r < best[0]:
            best = (r, i)
    return best


def render(P, pref, srcname, notes):
    lines = []
    lines.append("#pragma once")
    lines.append("#include <stdint.h>")
    lines.append("// Lo trinh cho ne_vat_can V5 (ROUTE_ENABLE = 1): diem (x, y) mm tren he toa do sa ban cua xe (START 300, -65, huong 90 do = len). Diem dau = START.")
    lines.append("// SINH TU DONG boi tools/route_tool.py (%s) tu log day tay '%s'. Khong sua tay: sua log / tham so roi chay lai cong cu." % (datetime.date.today().isoformat(), srcname))
    for n in notes:
        lines.append("// " + n)
    lines.append("static const int16_t ROUTE_POINTS[][2] = {   // int16: tiet kiem flash")
    pts = ["{%d, %d}" % (round(x), round(y)) for x, y in P]
    for i in range(0, len(pts), 5):
        lines.append("    " + ", ".join(pts[i:i + 5]) + ("," if i + 5 < len(pts) else ""))
    lines.append("};")
    lines.append("static const int ROUTE_POINT_COUNT = int(sizeof(ROUTE_POINTS) / sizeof(ROUTE_POINTS[0]));")
    lines.append("")
    lines.append("// UU TIEN PHIA NE theo hop T (T1..T17 theo thu tu): s = quang duong tren tuyen chinh toi diem gan hop nhat (mm); V = +1 ne TRAI / -1 ne PHAI = phia XA hop (de con quay lai tuyen).")
    lines.append("static const int16_t SIDE_PREF_S[] = {%s};" % ", ".join(str(int(round(s))) for k, s, d, v in pref))
    lines.append("static const int8_t  SIDE_PREF_V[] = {%s};" % ", ".join("%+d" % v for k, s, d, v in pref))
    lines.append("static const int SIDE_PREF_N = int(sizeof(SIDE_PREF_S) / sizeof(SIDE_PREF_S[0]));")
    lines.append("")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", help="log day tay (#MAPPT hoac #RC)")
    ap.add_argument("--end-y", type=float, default=-10.0, help="y diem cuoi lo trinh (mac dinh -10)")
    ap.add_argument("--gap", type=float, default=0.0, help="khe than xe toi thieu (mm) can day ra; 0 = khong toi uu, chi bao cao")
    ap.add_argument("--maxd", type=float, default=45.0, help="lech toi da so voi duong day tay khi day khe (mm)")
    ap.add_argument("--smooth", type=int, default=2, help="so lan lam muot 1-2-1")
    ap.add_argument("--write", action="store_true", help="ghi v5_route.h (backup .bak)")
    a = ap.parse_args()

    raw = parse_log(a.log)
    if len(raw) < 20:
        sys.exit("Qua it diem (%d): can log day tay co #MAPPT hoac nhieu dong #RC chuyen dong." % len(raw))
    notes = []
    if math.hypot(raw[0][0] - START[0], raw[0][1] - START[1]) > 40:
        print("CANH BAO: diem dau (%.0f, %.0f) cach START (300, -65) %.0f mm. Dat xe dung START khi day." % (raw[0][0], raw[0][1], math.hypot(raw[0][0] - START[0], raw[0][1] - START[1])))
    if raw[-1][1] > 100:
        print("CANH BAO: diem cuoi y = %.0f: xe chua toi vach (y = 0). Day tiep toi vach roi gui log." % raw[-1][1])
    P = resample(smooth(raw, a.smooth), 20.0)
    P[0] = START
    P = trim_end(P, a.end_y)
    boxes, zone = load_boxes()
    allb = dict(boxes)
    allb[99] = zone
    G0 = gaps(P, allb)
    if a.gap > 0:
        P, log = bump_fix(P, allb, a.gap, a.maxd)
        notes.append("khe than xe (CAR %g/%g/%g/%g mm) day ra >= %g mm, lech toi da %g mm so voi duong day tay" % (CAR_FRONT, CAR_REAR, CAR_LEFT, CAR_RIGHT, a.gap, a.maxd))
        for l in log:
            print("  " + l)
    G1 = gaps(P, allb)
    pref, length = side_pref(P, boxes)
    r, ri = min_radius(P)
    print("Tuyen: %d diem, dai %.0f mm, ban kinh cong nho nhat %.0f mm tai (%.0f, %.0f)" % (len(P), length, r, P[ri][0], P[ri][1]))
    print("Khe nho nhat toi tung vat (mm; truoc -> sau):")
    per0, per1 = {}, {}
    for G, per in ((G0, per0), (G1, per1)):
        for i, (g, b) in enumerate(G):
            if b not in per or g < per[b][0]:
                per[b] = (g, P[i])
    for k in sorted(per1):
        if per1[k][0] < 80:
            print("  %-5s %5.0f -> %5.0f   tai (%.0f, %.0f)" % ("T%d" % k if k != 99 else "cam", per0.get(k, (999,))[0], per1[k][0], per1[k][1][0], per1[k][1][1]))
    worst = min(per1.values(), key=lambda v: v[0])
    if worst[0] < 10:
        print("CANH BAO: khe nho nhat %.0f mm (< 10): tuyen sat vat; dung --gap 28 de day ra." % worst[0])
    if r < 100:
        print("CANH BAO: co khuc cua ban kinh %.0f mm (< 100): xe khong bam kip (nho nhat thuc ~110-240 mm). Day lai doan do cho rong hon." % r)
    print("Uu tien ne: " + ", ".join("T%d %s" % (k, "trai" if v > 0 else "phai") for k, s, d, v in pref))
    if a.write:
        if ROUTE.exists():
            shutil.copyfile(ROUTE, str(ROUTE) + ".bak")
        ROUTE.write_text(render(P, pref, Path(a.log).name, notes), encoding="utf-8")
        print("Da ghi %s (%d diem). Buoc tiep: pio run -e ne_vat_can_v5 ; python tools/run_host_tests.py --no-web" % (ROUTE.relative_to(ROOT), len(P)))
    else:
        print("(chua ghi file; them --write de ghi)")


if __name__ == "__main__":
    main()
