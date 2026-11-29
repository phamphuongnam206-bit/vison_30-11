# PlatformIO pre-script: moi firmware PHAI dung Universal Telemetry de web (web_code / xe_live.html,
# universal_monitor.html) nhan dien va doc duoc. Thieu -> build that bai, khong nap duoc.
# Quy tac: docs/UNIVERSAL_TELEMETRY.md, CLAUDE.md. Bo qua tam thoi: build_flags = -DUT_SKIP_CHECK
import os
import re

Import("env")  # noqa: F821  (PlatformIO SCons)

RULES = [
    (r'#include\s+"(\.\./)*telemetry/universal_telemetry\.h"', 'thieu #include "telemetry/universal_telemetry.h"'),
    (r'\bUT::begin\s*\(', "thieu UT::begin(\"TEN_FW\", \"VER\", \"CAPS\") trong setup() (thay cho Serial.begin)"),
    (r'\bUT::service\s*\(', "thieu UT::service() trong loop() (phat #ID moi 2 s de web nhan dien)"),
]


def sources(env):
    flt = os.environ.get("PLATFORMIO_BUILD_SRC_FILTER") or env.GetProjectOption("build_src_filter", "")
    if isinstance(flt, (list, tuple)):
        flt = " ".join(flt)
    src = env.subst("$PROJECT_SRC_DIR")
    return [os.path.join(src, f) for f in re.findall(r"\+<([^>]+\.cpp)>", flt)]


def check(env):
    if "UT_SKIP_CHECK" in env.subst("$BUILD_FLAGS"):
        print("[UT] Bo qua kiem tra Universal Telemetry (UT_SKIP_CHECK).")
        return
    files = [f for f in sources(env) if os.path.isfile(f)]
    text = "\n".join(open(f, encoding="utf-8", errors="ignore").read() for f in files)
    missing = [msg for pattern, msg in RULES if not re.search(pattern, text)]
    names = ", ".join(os.path.relpath(f, env.subst("$PROJECT_DIR")) for f in files) or "(khong co file)"
    if missing:
        print("\n" + "=" * 70)
        print(f"[UT] LOI: {names} chua tuan thu Universal Telemetry -> web se KHONG nhan dien duoc:")
        for msg in missing:
            print("     - " + msg)
        print("     Mau: src/firmware_mau.cpp  |  Huong dan: docs/UNIVERSAL_TELEMETRY.md muc 3")
        print("=" * 70 + "\n")
        env.Exit(1)
    print(f"[UT] OK: {names} dung Universal Telemetry (web doc duoc).")


check(env)  # noqa: F821
