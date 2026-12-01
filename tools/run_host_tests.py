#!/usr/bin/env python3
"""Build and run the static-route host simulation checks."""

import argparse
import glob
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


SCENARIOS = """commands obstacle-map clearance route wrap random14 random15 random16
random17 block block-center late range-stale manual stall-left stall-right wrong-dir
mpu-read mpu-stale mpu-invalid timeout mpu-frozen encoder-jump miss goal coast
init-bias init-systick uart place drift drift-nofix motor motor-nosync
map range-ofs range-ofs-raw floor floor-late floor-off auto-start early-press stall-ignored stuck-257
stiction goal-first-phantom goal-first-stale goal-first-miss floor-load
goal-first-hit-bump goal-first-hit-push goal-first-hit-near""".split()


# Build with -DSTATIC_ROUTE_NO_STOP -DSTATIC_ROUTE_GOAL_FIRST=1 (platformio.ini test_static_route): nothing locks the wheels.
NOLOCK_SCENARIOS = "no-lock-gyro no-lock-wheel no-lock-encoder recover-side recover-heading recover-uturn".split()


def find_gpp():
    found = shutil.which("g++")
    if found:
        return Path(found)
    if os.name == "nt":
        base = os.environ.get("LOCALAPPDATA", "")
        pattern = os.path.join(base, "Microsoft", "WinGet", "Packages",
                               "BrechtSanders.WinLibs.POSIX.UCRT_*", "mingw64",
                               "bin", "g++.exe")
        matches = glob.glob(pattern)
        if matches:
            return Path(sorted(matches)[-1])
    return None


def run(command, cwd, env, timeout=120):
    try:
        result = subprocess.run(command, cwd=str(cwd), env=env, timeout=timeout,
                                capture_output=True, text=True, encoding="utf-8",
                                errors="replace")
        output = "\n".join(part.rstrip() for part in
                           (result.stdout, result.stderr) if part.strip())
        return result.returncode, output
    except subprocess.TimeoutExpired as exc:
        parts = [p for p in (exc.stdout, exc.stderr) if p]
        output = "\n".join(p.decode("utf-8", "replace") if isinstance(p, bytes)
                           else p for p in parts)
        return -1, output + "\nHET THOI GIAN (120 giay)"


def show_failure(name, output):
    print("  FAIL {}:".format(name))
    for line in output.splitlines()[-8:]:
        print("    " + line)


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description="Chay bo kiem thu mo phong tren PC")
    parser.add_argument("--cps", type=int, choices=(400, 700))
    parser.add_argument("--log", type=Path, metavar="DIR")
    parser.add_argument("--no-web", action="store_true")
    args = parser.parse_args()

    root = Path(__file__).resolve().parent.parent
    gpp = find_gpp()
    if not gpp:
        print("Khong tim thay g++. Hay chay: winget install --id BrechtSanders.WinLibs.POSIX.UCRT -e")
        return 2

    env = os.environ.copy()
    if os.name == "nt":
        env["PATH"] = str(gpp.parent) + os.pathsep + env.get("PATH", "")
    if args.log:
        args.log.mkdir(parents=True, exist_ok=True)

    cps_values = (args.cps,) if args.cps else (400, 700)
    failures = 0
    with tempfile.TemporaryDirectory(prefix="static_route_tests_") as tmp:
        for cps in cps_values:
            exe = Path(tmp) / ("static_route_{}{}".format(cps, ".exe" if os.name == "nt" else ""))
            command = [str(gpp), "-std=c++17", "-O2", "-Wall", "-Iinclude", "-Isrc",
                       "-DSTATIC_ROUTE_CRUISE_CPS={}.0f".format(cps),
                       "test/static_route_host.cpp", "-o", str(exe)]
            code, output = run(command, root, env)
            if code or "warning:" in output.lower():
                failures += len(SCENARIOS)
                show_failure("bien dich {} CPS".format(cps), output)
                print("{} CPS: 0/{} PASS".format(cps, len(SCENARIOS)))
                continue

            passed = 0
            for scenario in SCENARIOS:
                scenario_cmd = [str(exe), scenario]
                if args.log and scenario in ("route", "block", "random15"):
                    scenario_cmd.append(str(args.log / "sim_{}_{}.csv".format(cps, scenario)))
                code, output = run(scenario_cmd, root, env)
                ok = code == 0 and any(line.startswith("PASS") for line in output.splitlines())
                if ok:
                    passed += 1
                else:
                    failures += 1
                    show_failure(scenario, output)
                if scenario in ("route", "block"):
                    for line in output.splitlines():
                        if line and not line.startswith("PASS"):
                            print("  {}: {}".format(scenario, line))
            print("{} CPS: {}/{} PASS".format(cps, passed, len(SCENARIOS)))
            exe2 = Path(tmp) / ("static_route_nolock_{}{}".format(cps, ".exe" if os.name == "nt" else ""))
            code, output = run(command[:-3] + ["-DSTATIC_ROUTE_NO_STOP", "-DSTATIC_ROUTE_GOAL_FIRST=1"] + command[-3:-1] + [str(exe2)], root, env)
            if code or "warning:" in output.lower():
                failures += len(NOLOCK_SCENARIOS)
                show_failure("bien dich khong-khoa-banh {} CPS".format(cps), output)
            else:
                ok2 = 0
                for scenario in NOLOCK_SCENARIOS:
                    code, output = run([str(exe2), scenario], root, env)
                    if code == 0 and any(l.startswith("PASS") for l in output.splitlines()): ok2 += 1
                    else:
                        failures += 1
                        show_failure(scenario, output)
                print("{} CPS khong khoa banh: {}/{} PASS".format(cps, ok2, len(NOLOCK_SCENARIOS)))

    # Bo loc ToF cua dieu_khien_web (src/navigation/tof_filter.h): median 3 mau, xac nhan 2 mau, hysteresis, -1/-2
    with tempfile.TemporaryDirectory(prefix="tof_tests_") as tmp:
        exe = Path(tmp) / ("tof_filter_host" + (".exe" if os.name == "nt" else ""))
        code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-Isrc", "test/tof_filter_host.cpp", "-o", str(exe)], root, env)
        if not code and "warning:" not in output.lower():
            code, output = run([str(exe)], root, env)
        if code or not any(l.startswith("PASS") for l in output.splitlines()):
            failures += 1
            show_failure("tof_filter", output)
        else:
            print("Bo loc ToF: PASS")

    # ne_vat_can (src/ne_vat_can_core.h): mo phong xe di thang, ne hop 100 x 100 mm, ve lai duong
    with tempfile.TemporaryDirectory(prefix="ne_vat_can_") as tmp:
        exe = Path(tmp) / ("ne_vat_can_host" + (".exe" if os.name == "nt" else ""))
        code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-Isrc", "test/ne_vat_can_host.cpp", "-o", str(exe)], root, env)
        if not code and "warning:" not in output.lower():
            code, output = run([str(exe)], root, env)
        if code or "ALL PASS" not in output:
            failures += 1
            show_failure("ne_vat_can", output)
        else:
            print("Ne vat can (mo phong 8 kich ban + 4 lo trinh): PASS")

    # ne_vat_can_v2 (src/ne_vat_can_v2/v2_core.h): danh gia 2 cung, map that, du lieu ToF thieu / cu / loi, 2 luot lien tiep.
    # GEOM_MEASURED=1: mo phong dung dung hinh hoc trong v2_config.h (tren xe that: 0 = LOG_ONLY cho toi khi do xong).
    with tempfile.TemporaryDirectory(prefix="ne_vat_can_v2_") as tmp:
        exe = Path(tmp) / ("ne_vat_can_v2_host" + (".exe" if os.name == "nt" else ""))
        code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-DGEOM_MEASURED=1", "-Isrc/ne_vat_can_v2", "-Iinclude", "-Itest",
                            "test/ne_vat_can_v2_host.cpp", "-o", str(exe)], root, env)
        if not code and "warning:" not in output.lower():
            code, output = run([str(exe)], root, env)
        if code or "ALL PASS" not in output:
            failures += 1
            show_failure("ne_vat_can_v2", output)
        else:
            print("Ne vat can V2 (duong thang, map that, lo trinh 73 diem, ToF thieu/cu/loi, 2 luot): PASS")

    # ne_vat_can_v3 (src/ne_vat_can_v3/v3_core.h): V2 + khong dung han (giu xe), canh giac tu T14, doi tuyen, dinh vi nhe theo map.
    for name, label, extra in (("ne_vat_can_v3_host", "Ne vat can V3 (V2 + giu xe khong dung han, thieu du lieu ToF, 2 luot)", []),
                               ("ne_vat_can_v3_detour", "Ne vat can V3 (vung canh giac, doi tuyen, 4 truong hop + luoi o cuoi san), LOC tat", ["-DLOC_ENABLE=0"]),
                               ("ne_vat_can_v3_detour", "Ne vat can V3 (nhu tren + dinh vi nhe theo map), LOC bat", ["-DLOC_ENABLE=1"])):
        with tempfile.TemporaryDirectory(prefix="ne_vat_can_v3_") as tmp:
            exe = Path(tmp) / (name + (".exe" if os.name == "nt" else ""))
            code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-DGEOM_MEASURED=1", *extra, "-Isrc/ne_vat_can_v3", "-Iinclude", "-Itest",
                                "test/" + name + ".cpp", "-o", str(exe)], root, env)
            if not code and "warning:" not in output.lower():
                code, output = run([str(exe)], root, env)
            if code or "ALL PASS" not in output:
                failures += 1
                show_failure(name, output)
            else:
                print(label + ": PASS")

    # ne_vat_can_v4 (V4 = ban sao V3 dong bang; src/ne_vat_can_v4/v4_core.h): V2 + khong dung han (giu xe), canh giac tu T14, doi tuyen, dinh vi nhe theo map.
    for name, label, extra in (("ne_vat_can_v4_host", "Ne vat can V4 (V2 + giu xe khong dung han, thieu du lieu ToF, 2 luot)", []),
                               ("ne_vat_can_v4_detour", "Ne vat can V4 (vung canh giac, doi tuyen, 4 truong hop + luoi o cuoi san), LOC tat", ["-DLOC_ENABLE=0"]),
                               ("ne_vat_can_v4_detour", "Ne vat can V4 (nhu tren + dinh vi nhe theo map), LOC bat", ["-DLOC_ENABLE=1"])):
        with tempfile.TemporaryDirectory(prefix="ne_vat_can_v4_") as tmp:
            exe = Path(tmp) / (name + (".exe" if os.name == "nt" else ""))
            code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-DGEOM_MEASURED=1", *extra, "-Isrc/ne_vat_can_v4", "-Iinclude", "-Itest",
                                "test/" + name + ".cpp", "-o", str(exe)], root, env)
            if not code and "warning:" not in output.lower():
                code, output = run([str(exe)], root, env)
            if code or "ALL PASS" not in output:
                failures += 1
                show_failure(name, output)
            else:
                print(label + ": PASS")

    # ne_vat_can_v4_tich_hop_ne (ban sao V4 c43d9c0; src/ne_vat_can_v4_tich_hop_ne/v4_core.h; dung lai test V4): V2 + khong dung han (giu xe), canh giac tu T14, doi tuyen, dinh vi nhe theo map.
    for name, label, extra in (("ne_vat_can_v4_host", "Ne vat can V4 tich hop ne (V2 + giu xe khong dung han, thieu du lieu ToF, 2 luot)", []),
                               ("ne_vat_can_v4_detour", "Ne vat can V4 tich hop ne (vung canh giac, doi tuyen, 4 truong hop + luoi o cuoi san), LOC tat", ["-DLOC_ENABLE=0"]),
                               ("ne_vat_can_v4_detour", "Ne vat can V4 tich hop ne (nhu tren + dinh vi nhe theo map), LOC bat", ["-DLOC_ENABLE=1"])):
        with tempfile.TemporaryDirectory(prefix="ne_vat_can_v4_ne_") as tmp:
            exe = Path(tmp) / (name + (".exe" if os.name == "nt" else ""))
            code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-DGEOM_MEASURED=1", *extra, "-Isrc/ne_vat_can_v4_tich_hop_ne", "-Iinclude", "-Itest",
                                "test/" + name + ".cpp", "-o", str(exe)], root, env)
            if not code and "warning:" not in output.lower():
                code, output = run([str(exe)], root, env)
            if code or "ALL PASS" not in output:
                failures += 1
                show_failure(name, output)
            else:
                print(label + ": PASS")

    # ne_vat_can_v5 (V4 ne + bo lai bu he so banh / loc du bao / tu thich nghi / KHONG DUNG / ne nhe; src/ne_vat_can_v5/v5_core.h).
    # Moi chuong trinh bien dich 1 lan, chay tren 3 mo hinh banh: ly tuong (tre 0,12 s, he so 1,0), xe THAT do tu log 2/12 (tre 0,22 s, he so chenh toc do 0,55;
    # xem v5_config.h DIFF_COMP) va pin day (tre 0,22 s, he so 0,85). V4 ne cu KHONG qua tren mo hinh xe that.
    # ne_vat_can_v5_host kiem CHE DO GIU XE (-DNO_STOP=0: nhanh du phong con trong ma nguon, giu xe khi het cho ne); ne_vat_can_v5_nostop kiem che do MAC DINH
    # (NO_STOP 1: xe khong dung vi vat can, chi dung khi toi dich hoac xe loi).
    plants = (("ly tuong", {}), ("xe that (tre 0,22 s, he so 0,55)", {"SIM_LAG": "0.22", "SIM_DIFF_GAIN": "0.55"}), ("pin day (tre 0,22 s, he so 0,85)", {"SIM_LAG": "0.22", "SIM_DIFF_GAIN": "0.85"}))
    v5_hold = ["-DNO_STOP=0", "-DZONE_A_REACTIVE=0", "-DNUDGE_ENABLE=0"]
    v5_programs = (("ne_vat_can_v5_host", "Ne vat can V5 (che do giu xe NO_STOP=0: thieu du lieu ToF, 2 luot)", v5_hold),
                   ("ne_vat_can_v5_detour", "Ne vat can V5 (vung canh giac, doi tuyen, 4 truong hop + luoi o cuoi san), LOC tat", ["-DLOC_ENABLE=0"]),
                   ("ne_vat_can_v5_detour", "Ne vat can V5 (nhu tren + dinh vi nhe theo map), LOC bat", ["-DLOC_ENABLE=1"]),
                   ("ne_vat_can_v5_nostop", "Ne vat can V5 KHONG DUNG (dat lech, odometry troi, vat la tren lo trinh, luoi cuoi san), LOC tat", ["-DLOC_ENABLE=0"]),
                   ("ne_vat_can_v5_nostop", "Ne vat can V5 KHONG DUNG (nhu tren), LOC bat", ["-DLOC_ENABLE=1"]))
    # V5_SPEED (src/ne_vat_can_v5_speed/, ban rieng, 1700 CPS): cung bo test V5, cung 3 mo hinh banh
    v5_programs = tuple((n, l, e, "src/ne_vat_can_v5") for n, l, e in v5_programs) + \
        tuple((n, "V5_SPEED: " + l, e, "src/ne_vat_can_v5_speed") for n, l, e in v5_programs if n != "ne_vat_can_v5_host")
    # (V5_SPEED khong co env giu xe NO_STOP=0: test che do giu xe chi chay cho V5; muon giu xe dung ne_vat_can_v5_giu)
    for name, label, extra, inc in v5_programs:
        with tempfile.TemporaryDirectory(prefix="ne_vat_can_v5_") as tmp:
            exe = Path(tmp) / (name + (".exe" if os.name == "nt" else ""))
            code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-DGEOM_MEASURED=1", *extra, "-I" + inc, "-Iinclude", "-Itest",
                                "test/" + name + ".cpp", "-o", str(exe)], root, env, timeout=300)
            if code or "warning:" in output.lower():
                failures += 1
                show_failure(name + " (bien dich)", output)
                continue
            for plant_name, plant_env in plants:
                env_p = dict(env or os.environ); env_p.update(plant_env)
                code, output = run([str(exe)], root, env_p, timeout=300)
                if code or "ALL PASS" not in output:
                    failures += 1
                    show_failure(name + " [" + plant_name + "]", output)
                else:
                    print(label + " [" + plant_name + "]: PASS")

    if not args.no_web:
        node = shutil.which("node")
        fallback = Path("C:/Program Files/nodejs/node.exe")
        if not node and fallback.is_file():
            node = str(fallback)
        if node:
            code, output = run([node, "tools/web/check_sim.js"], root, env)
            print(output or "Web check: khong co dau ra")
            if code:
                failures += 1
            # Universal Telemetry: thu vien C++ that -> parser Web (checksum, gia tri, tach dong)
            with tempfile.TemporaryDirectory(prefix="ut_tests_") as tmp:
                exe = Path(tmp) / ("ut_host" + (".exe" if os.name == "nt" else ""))
                out = Path(tmp) / "ut_host.txt"
                code, output = run([str(gpp), "-std=c++17", "-O2", "-Wall", "-Itest/stub", "-Isrc",
                                    '-DUT_ENV="host"', "test/ut_host.cpp", "-o", str(exe)], root, env)
                if not code:
                    code, output = run([str(exe)], root, env)
                    out.write_text(output + "\n", encoding="utf-8")
                if code:
                    failures += 1
                    show_failure("ut_host", output)
                else:
                    code, output = run([node, "tools/web/test_ut_protocol.js", str(out)], root, env)
                    passed = sum(1 for line in output.splitlines() if line.startswith("PASS"))
                    for line in output.splitlines():
                        if line.startswith("FAIL"):
                            print("  " + line)
                    print("Universal Telemetry: {} PASS{}".format(passed, ", CO LOI" if code else ""))
                    if code:
                        failures += 1
        else:
            print("Bo qua web check vi chua co Node.js. Cai bang: winget install --id OpenJS.NodeJS.LTS -e")

    print("TONG KET: {} loi".format(failures) if failures else "TONG KET: tat ca dat")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
