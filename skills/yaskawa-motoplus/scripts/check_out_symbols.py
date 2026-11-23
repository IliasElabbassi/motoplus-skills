#!/usr/bin/env python3
"""Check the unresolved symbols of a MotoPlus .out before loading it.

A MotoPlus app is a relocatable VxWorks module: every unresolved symbol must be
exported by the controller firmware, otherwise the whole app fails to load
(alarm 1020). This script lists the unresolved symbols and flags:

  ERROR  symbols that are known not to be exported (libgcc 64-bit helpers ...)
  WARN   symbols seen to fail on at least one firmware, or Sim-only/Real-only
  NEW    (with --baseline) symbols the last known-good build did not need

Usage:
  python check_out_symbols.py App.out
  python check_out_symbols.py App.out --baseline LastLoaded.out
  python check_out_symbols.py App.out --nm "C:/.../nmpentium.exe"
  python check_out_symbols.py --from-file nm_output.txt     (output of `nm -u`)

Exit code: 0 = no ERROR (and no NEW with --strict), 1 = problems, 2 = usage.
Standard library only.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys

# libgcc helpers: not linked into MotoPlus apps and not exported by the
# controller. Pulled in by 64-bit division/modulo or float<->64-bit casts.
KNOWN_BAD = {
    "__divdi3": "64-bit signed division (long long /). Split the math or use 32 bits.",
    "__moddi3": "64-bit signed modulo (long long %).",
    "__udivdi3": "64-bit unsigned division.",
    "__umoddi3": "64-bit unsigned modulo.",
    "__fixdfdi": "double -> long long cast.",
    "__fixunsdfdi": "double -> unsigned long long cast.",
    "__floatdidf": "long long -> double cast.",
    "__fixsfdi": "float -> long long cast.",
    "__floatdisf": "long long -> float cast.",
}

# Exist in some headers but failed to load on at least one controller, or are
# only present on some controller families.
RISKY = {
    "mpClkGetPeriod": "declared in Real headers but not exported by every firmware; measure the cycle instead.",
    "mpStopWatchCreate": "failed to load on at least one YRC1000micro firmware.",
    "mpStopWatchStart": "failed to load on at least one YRC1000micro firmware.",
    "mpStopWatchStop": "failed to load on at least one YRC1000micro firmware.",
    "mpStopWatchGetTime": "failed to load on at least one YRC1000micro firmware.",
    "mpStopWatchDelete": "failed to load on at least one YRC1000micro firmware.",
}
RISKY_PREFIXES = {
    "mpRs": "RS-232C API: absent on YRC1000micro (no serial hardware).",
    "printf": "fine for debugging in NORMAL tasks, but remove from release builds.",
}

# Commonly used APIs that load on YRC1000 / YRC1000micro / DX200 firmware.
# Anything else is reported as INFO "not in the common list" - not an error,
# just something to verify on the first load.
COMMON_OK = set("""
_mpExitUsrRoot mpCreateTask mpDeleteTask mpTaskDelay mpTaskSuspend mpTaskResume
mpGetRtc mpClkAnnounce mpSemBCreate mpSemCCreate mpSemTake mpSemGive mpSemDelete mpSemFlush
mpMsgQCreate mpMsgQSend mpMsgQReceive mpMsgQDelete
mpGetVarData mpPutVarData mpGetUserVars mpPutUserVars mpGetPosVarData mpPutPosVarData
mpGetSVarInfo mpPutSVarInfo mpReadIO mpWriteIO mpMonitor
mpReceiveSkillCommand mpEndSkillCommandProcess mpMeiPutCorrPath mpMeiIncrementMove
mpMeiPutSpdOverride mpMeiPutForcePathEnd mpExRcsIncrementMove
mpMotStart mpMotStop mpMotTargetSend mpMotTargetReceive mpMotTargetClear
mpMotTargetGetVacantBufNum mpMotSetCoord mpMotSetSpeed mpMotSetTool mpMotSetOrigin
mpMotSetConfig mpMotSetAccuracy mpMotSetAccel mpMotSetDecel
mpMOVL mpMOVJ mpIMOV mpPulseMOVL mpPulseMOVJ
mpGetCartPos mpGetCartPosEx mpGetPulsePos mpGetFBPulsePos mpGetServoPower mpSetServoPower
mpGetMode mpGetPlayStatus mpGetAlarmStatus mpGetAlarmCode mpGetCurJob mpGetToolNo
mpGetSysVersionNo mpHold mpStartJob mpSetCurJob mpResetAlarm mpCancelError mpSetAlarm
mpUsrWdogCreate mpUsrWdogStart mpUsrWdogClear mpUsrWdogDelete
mpApplicationInfoNotify mpGetCounterPulse mpCtrlGrpId2GrpNo
mpConvAxesToCartPos mpConvCartPosToAxes mpConvPulseToAngle mpConvAngleToPulse
mpConvFBPulseToPulse mpMakeFrame mpMulFrame mpInvFrame mpRotFrame
mpZYXeulerToFrame mpFrameToZYXeuler
mpSocket mpBind mpListen mpAccept mpConnect mpSend mpSendTo mpRecv mpRecvFrom mpClose
mpSelect mpSetsockopt mpGetsockopt mpIoctl mpHtons mpHtonl mpNtohs mpNtohl mpInetAddr
mpInetNtoaB mpShutdown
memcpy memset memcmp memmove strcpy strncpy strcmp strncmp strlen strcat strncat strchr
strrchr strstr strtok sprintf snprintf sscanf atoi atol atof strtol strtoul abs labs
puts printf sqrt sin cos tan atan atan2 asin acos fabs floor ceil fmod pow exp log
""".split())


def find_nm_candidates():
    """All nmpentium.exe found on PATH / MP_SDK_ROOT, best first.

    The SDK ships one per controller family; an old one (e.g. DX100) can
    silently print nothing for a newer ELF, so newer toolchains come first.
    """
    found = []
    exe = shutil.which("nmpentium") or shutil.which("nmpentium.exe")
    if exe:
        found.append(exe)
    roots = []
    if os.environ.get("MP_SDK_ROOT"):
        roots.append(os.environ["MP_SDK_ROOT"])
    roots.append(r"C:\Program Files (x86)\YASKAWA\MotoPlus SDK 2.0")
    for base in roots:
        if not os.path.isdir(base):
            continue
        for dirpath, _dirs, files in os.walk(base):
            for name in files:
                if name.lower() == "nmpentium.exe":
                    p = os.path.join(dirpath, name)
                    if p not in found:
                        found.append(p)

    def rank(p):
        low = p.lower()
        return (0 if "yrc1000micro" in low else 1 if "yrc1000" in low else 2 if "dx200" in low else 3,
                0 if "utilities" in low else 1)
    return sorted(found, key=rank)


def undefined_symbols_from_text(text):
    syms = set()
    for line in text.splitlines():
        m = re.match(r"^\s*U\s+(\S+)\s*$", line)
        if m:
            syms.add(m.group(1))
    return syms


def undefined_symbols(out_path, nms):
    """Run the first nm in `nms` that returns at least one undefined symbol.

    A MotoPlus .out always has undefined symbols (_mpExitUsrRoot, mp* ...),
    so empty output means the wrong nm, not a clean file.
    """
    tried = []
    for nm in nms:
        try:
            res = subprocess.run([nm, "-u", out_path], capture_output=True, text=True, check=False)
        except OSError as exc:
            tried.append("%s: %s" % (nm, exc))
            continue
        syms = undefined_symbols_from_text(res.stdout)
        if res.returncode == 0 and syms:
            return syms, nm
        tried.append("%s: exit %d, %d symbols %s" % (nm, res.returncode, len(syms), res.stderr.strip()[:200]))
    sys.exit("error: no nmpentium could read %s:\n  %s" % (out_path, "\n  ".join(tried) or "none found"))


def classify(sym):
    if sym in KNOWN_BAD:
        return "ERROR", KNOWN_BAD[sym]
    if sym in RISKY:
        return "WARN", RISKY[sym]
    for prefix, why in RISKY_PREFIXES.items():
        if sym.startswith(prefix):
            return "WARN", why
    if sym in COMMON_OK:
        return "OK", ""
    return "INFO", "not in the common list: confirm it loads on the target firmware."


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", nargs="?", help="MotoPlus .out file")
    ap.add_argument("--nm", help="path to nmpentium.exe (default: search MP_SDK_ROOT / PATH)")
    ap.add_argument("--baseline", help=".out/.o (or nm -u text file) of the last build that loaded OK")
    ap.add_argument("--from-file", help="read `nm -u` output from a text file instead of running nm")
    ap.add_argument("--strict", action="store_true", help="also fail on NEW symbols vs the baseline")
    args = ap.parse_args()

    nms = [args.nm] if args.nm else find_nm_candidates()

    def load(path):
        if path.lower().endswith((".out", ".o")):
            if not nms:
                sys.exit("error: nmpentium.exe not found; pass --nm or set MP_SDK_ROOT, "
                         "or use --from-file with `nm -u` output")
            syms, used = undefined_symbols(path, nms)
            print("nm: %s  (%s)" % (used, os.path.basename(path)))
            return syms
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            return undefined_symbols_from_text(fh.read())

    if args.from_file:
        syms = load(args.from_file)
    elif args.out:
        syms = load(args.out)
    else:
        ap.print_usage()
        return 2

    base = load(args.baseline) if args.baseline else None

    errors = new = 0
    print("%-28s %-6s %s" % ("symbol", "level", "note"))
    print("-" * 78)
    for sym in sorted(syms):
        level, note = classify(sym)
        if base is not None and sym not in base and level != "ERROR":
            level, note = "NEW", ("not needed by the baseline build. " + note).strip()
            new += 1
        if level == "ERROR":
            errors += 1
        print("%-28s %-6s %s" % (sym, level, note))

    print("-" * 78)
    print("%d unresolved symbols, %d ERROR, %d NEW" % (len(syms), errors, new))
    if errors:
        print("-> fix the ERROR symbols: the app will not load (alarm 1020).")
    if new:
        print("-> NEW symbols are a load risk until one build containing them has loaded on the target.")
    return 1 if errors or (args.strict and new) else 0


if __name__ == "__main__":
    sys.exit(main())
