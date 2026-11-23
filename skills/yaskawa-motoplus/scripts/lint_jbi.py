#!/usr/bin/env python3
"""Lint Yaskawa INFORM job files (.JBI) before loading them on a controller.

Checks (ERROR = the controller is likely to reject the file):
  ERROR  line endings are not CRLF
  ERROR  non-ASCII bytes
  ERROR  ///NPOS counts do not match the C/BC/EC/P/BP/EX position lines
  ERROR  a Cnnnnn taught position is used by more than one instruction
         (seen as "3190 Error in job data record [4]")
  ERROR  a Cnnnnn used in //INST is not defined in //POS
  WARN   a Cnnnnn defined in //POS is never used
  WARN   //NAME differs from the file name
  WARN   comment longer than 32 chars or with unusual characters
  WARN   missing NOP / END, or missing ///GROUP1
Usage:
  python lint_jbi.py JOB1.JBI [JOB2.JBI ...]
Exit code: 0 = no ERROR, 1 = at least one ERROR, 2 = usage / unreadable file.
Standard library only.
"""
import os
import re
import sys

POS_KINDS = ["C", "BC", "EC", "P", "BP", "EX"]          # order of ///NPOS fields
POS_LINE = re.compile(r"^(C|BC|EC|P|BP|EX)(\d{5})=")
C_REF = re.compile(r"\bC(\d{5})\b")
COMMENT_OK = re.compile(r"^[A-Za-z0-9 :,.\-=_]*$")


def lint(path):
    issues = []

    def err(line, msg):
        issues.append(("ERROR", line, msg))

    def warn(line, msg):
        issues.append(("WARN", line, msg))

    try:
        with open(path, "rb") as fh:
            raw = fh.read()
    except OSError as exc:
        return [("ERROR", 0, "cannot read file: %s" % exc)]

    lf = raw.count(b"\n")
    crlf = raw.count(b"\r\n")
    if lf and crlf != lf:
        err(0, "line endings must be CRLF (%d of %d lines are LF only)" % (lf - crlf, lf))
    bad = [i for i, b in enumerate(raw) if b > 0x7E or (b < 0x20 and b not in (0x09, 0x0A, 0x0D))]
    if bad:
        err(0, "%d non-ASCII/control bytes (first at byte offset %d)" % (len(bad), bad[0]))

    text = raw.decode("ascii", errors="replace")
    lines = text.replace("\r\n", "\n").split("\n")

    section = None
    npos = None
    npos_line = 0
    defined = {k: set() for k in POS_KINDS}
    c_def_line = {}
    c_uses = {}
    name = None
    has_group = False
    inst = []

    for no, line in enumerate(lines, 1):
        s = line.strip()
        if s == "//POS":
            section = "POS"
            continue
        if s == "//INST":
            section = "INST"
            continue
        if s.startswith("//NAME "):
            name = s[7:].strip()
            continue
        if s.startswith("///NPOS"):
            npos_line = no
            try:
                npos = [int(x) for x in s.split(None, 1)[1].split(",")]
            except (IndexError, ValueError):
                err(no, "cannot parse ///NPOS")
            continue
        if s.startswith("///GROUP1"):
            has_group = True
            continue
        if section == "POS":
            m = POS_LINE.match(s)
            if m:
                kind, idx = m.group(1), m.group(2)
                if idx in defined[kind]:
                    err(no, "%s%s defined twice" % (kind, idx))
                defined[kind].add(idx)
                if kind == "C":
                    c_def_line[idx] = no
        elif section == "INST":
            if s.startswith("///") or not s:
                continue
            inst.append((no, s))
            if s.startswith("'"):
                body = s[1:]
                if len(body) > 32:
                    warn(no, "comment longer than 32 chars (%d)" % len(body))
                if not COMMENT_OK.match(body):
                    warn(no, "comment has characters outside letters/digits/space and : , . - = _")
                continue
            for m in C_REF.finditer(s):
                c_uses.setdefault(m.group(1), []).append(no)

    # NPOS consistency
    if npos is None:
        warn(0, "no ///NPOS line")
    else:
        if len(npos) != 6:
            err(npos_line, "///NPOS should have 6 fields (C,BC,EC,P,BP,EX), found %d" % len(npos))
        for i, kind in enumerate(POS_KINDS[:len(npos)]):
            if npos[i] != len(defined[kind]):
                err(npos_line, "///NPOS says %d %s positions, file defines %d"
                    % (npos[i], kind, len(defined[kind])))

    # one taught position per step
    for idx, uses in sorted(c_uses.items()):
        if len(uses) > 1:
            err(uses[1], "C%s used by %d instructions (lines %s): give each step its own Cnnnnn "
                "(error 3190 [4])" % (idx, len(uses), ", ".join(map(str, uses))))
        if idx not in defined["C"]:
            err(uses[0], "C%s used but not defined in //POS" % idx)
    for idx in sorted(defined["C"]):
        if idx not in c_uses:
            warn(c_def_line.get(idx, 0), "C%s defined but never used" % idx)

    stem = os.path.splitext(os.path.basename(path))[0]
    if name is None:
        err(0, "missing //NAME")
    elif name.upper() != stem.upper():
        warn(0, "//NAME %s differs from file name %s" % (name, stem))
    if not has_group:
        warn(0, "no ///GROUP1 line (robot JOBs normally have ///GROUP1 RB1)")
    body = [s for _n, s in inst if not s.startswith("'")]
    if not body or body[0] != "NOP":
        warn(inst[0][0] if inst else 0, "first instruction should be NOP")
    if not body or body[-1] != "END":
        warn(inst[-1][0] if inst else 0, "last instruction should be END")
    return issues


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    worst = 0
    for path in argv[1:]:
        issues = lint(path)
        n_err = sum(1 for lvl, _l, _m in issues if lvl == "ERROR")
        print("%s: %d error(s), %d warning(s)" % (path, n_err, len(issues) - n_err))
        for lvl, line, msg in issues:
            where = ("line %d" % line) if line else "file"
            print("  %-5s %-9s %s" % (lvl, where, msg))
        if n_err:
            worst = 1
    return worst


if __name__ == "__main__":
    sys.exit(main(sys.argv))
