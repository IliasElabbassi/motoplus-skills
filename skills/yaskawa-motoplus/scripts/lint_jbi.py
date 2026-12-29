#!/usr/bin/env python3
"""Lint Yaskawa INFORM job files (.JBI) before loading them on a controller.

Checks (ERROR = the controller is likely to reject the file or raise an alarm):
  ERROR  non-ASCII bytes
  ERROR  ///NPOS counts do not match the C/BC/EC/P/BP/EX position lines
  ERROR  a Cnnnnn taught position is used by more than one instruction
         (seen as "3190 Error in job data record [4]")
  ERROR  a Cnnnnn used in //INST is not defined in //POS
  ERROR  a Cnnnnn defined in //POS is never used (a JOB with unused declared
         positions was refused, the error being reported at its END line)
  ERROR  SKILLSND or a move instruction in a JOB without a control group
         (SKILLSND: alarm 4475, or 4524 in a concurrent JOB)
  ERROR  a JOB without a control group CALLs / JUMPs to / PSTARTs a JOB that has
         one (alarm 4474); checked across the files given on the command line
  WARN   line endings are not CRLF (the controller's own files use CRLF; an
         LF-only file is not proven to fail, but don't find out on site)
  WARN   SKILLSND with an SLn tag in a robot JOB (SL5/SL6 are only for JOBs that
         control an external axis alone; other tags are not MotoPlus areas)
  WARN   a P/BP/EX position defined in //POS is never referenced
  WARN   //NAME differs from the file name
  WARN   comment longer than 32 chars or with unusual characters
  WARN   missing NOP / END
  NOTE   no ///GROUP1 line (fine for a sub-task JOB), a CALL target that was not
         given on the command line, a WAIT in a JOB without a control group
Usage:
  python lint_jbi.py JOB1.JBI [JOB2.JBI ...]
Pass the JOBs that call each other together so the control-group rules can be
checked across them.
Exit code: 0 = no ERROR, 1 = at least one ERROR, 2 = usage / unreadable file.
Standard library only.
"""
import os
import re
import sys

POS_KINDS = ["C", "BC", "EC", "P", "BP", "EX"]          # order of ///NPOS fields
POS_LINE = re.compile(r"^(C|BC|EC|P|BP|EX)(\d{5})=")
C_REF = re.compile(r"\bC(\d{5})\b")
VAR_REF = {                                             # references in //INST
    "P": re.compile(r"\bP(\d{3,5})\b"),
    "BP": re.compile(r"\bBP(\d{3,5})\b"),
    "EX": re.compile(r"\bEX(\d{3,5})\b"),
}
COMMENT_OK = re.compile(r"^[A-Za-z0-9 :,.\-=_]*$")
JOB_REF = re.compile(r"\b(CALL|JUMP|PSTART)\s+JOB:([A-Za-z0-9_\-]+)")
SKILLSND = re.compile(r"^SKILLSND\s+(?:(SL\d+)\s+)?\"")
MOVE = re.compile(r"^(MOVJ|MOVL|MOVC|MOVS|IMOV)\b")
STRING = re.compile(r"\"[^\"]*\"")


def lint(path):
    """Return (issues, info) for one file. info feeds the cross-file checks."""
    issues = []
    info = {"path": path, "name": None, "group": None, "job_refs": []}

    def err(line, msg):
        issues.append(("ERROR", line, msg))

    def warn(line, msg):
        issues.append(("WARN", line, msg))

    def note(line, msg):
        issues.append(("NOTE", line, msg))

    try:
        with open(path, "rb") as fh:
            raw = fh.read()
    except OSError as exc:
        return [("ERROR", 0, "cannot read file: %s" % exc)], info

    lf = raw.count(b"\n")
    crlf = raw.count(b"\r\n")
    if lf and crlf != lf:
        warn(0, "line endings should be CRLF, the controller's own format "
             "(%d of %d lines are LF only)" % (lf - crlf, lf))
    bad = [i for i, b in enumerate(raw) if b > 0x7E or (b < 0x20 and b not in (0x09, 0x0A, 0x0D))]
    if bad:
        err(0, "%d non-ASCII/control bytes (first at byte offset %d)" % (len(bad), bad[0]))

    text = raw.decode("ascii", errors="replace")
    lines = text.replace("\r\n", "\n").split("\n")

    section = None
    npos = None
    npos_line = 0
    defined = {k: set() for k in POS_KINDS}
    def_line = {k: {} for k in POS_KINDS}
    c_uses = {}
    var_used = {k: set() for k in VAR_REF}              # as integers
    name = None
    group = None
    inst = []
    skillsnd = []                                       # (line, tag or None)
    moves = []
    waits = []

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
            group = s[9:].strip()
            continue
        if section == "POS":
            m = POS_LINE.match(s)
            if m:
                kind, idx = m.group(1), m.group(2)
                if idx in defined[kind]:
                    err(no, "%s%s defined twice" % (kind, idx))
                defined[kind].add(idx)
                def_line[kind][idx] = no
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
            m = SKILLSND.match(s)
            if m:
                skillsnd.append((no, m.group(1)))
            if MOVE.match(s):
                moves.append(no)
            if s.startswith("WAIT "):
                waits.append(no)
            for m in JOB_REF.finditer(s):
                info["job_refs"].append((no, m.group(1), m.group(2).upper()))
            code = STRING.sub('""', s)                  # ignore text inside strings
            for m in C_REF.finditer(code):
                c_uses.setdefault(m.group(1), []).append(no)
            for kind, rx in VAR_REF.items():
                for m in rx.finditer(code):
                    var_used[kind].add(int(m.group(1)))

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

    # one taught position per step, and no unused declarations
    for idx, uses in sorted(c_uses.items()):
        if len(uses) > 1:
            err(uses[1], "C%s used by %d instructions (lines %s): give each step its own Cnnnnn "
                "(error 3190 [4])" % (idx, len(uses), ", ".join(map(str, uses))))
        if idx not in defined["C"]:
            err(uses[0], "C%s used but not defined in //POS" % idx)
    for idx in sorted(defined["C"]):
        if idx not in c_uses:
            err(def_line["C"].get(idx, 0), "C%s defined but never used: declare only the positions the "
                "JOB uses and update ///NPOS (such a JOB was refused at its END line)" % idx)
    for kind in VAR_REF:
        for idx in sorted(defined[kind]):
            if int(idx) not in var_used[kind]:
                warn(def_line[kind].get(idx, 0), "%s%s defined but never referenced as %s%03d: remove it "
                     "and update ///NPOS, unless it is only passed by number to a called JOB"
                     % (kind, idx, kind, int(idx)))

    # control-group rules
    has_robot = bool(group) and "RB" in group.upper()
    if group is None:
        note(0, "no ///GROUP1 line: a JOB without a control group (sub task). It cannot move the robot, "
             "execute SKILLSND, or call a JOB that has a control group")
        for no in moves:
            err(no, "move instruction in a JOB without a control group")
        for no, _tag in skillsnd:
            err(no, "SKILLSND in a JOB without a control group: alarm 4475 "
                "(4524 in a concurrent JOB). Run it in the robot's master JOB")
        if waits:
            note(waits[0], "WAIT in a JOB without a control group is not a WAIT of the robot's JOB: "
                 "it opens no increment-move window")
    else:
        for no, tag in skillsnd:
            if tag and has_robot:
                if tag.upper() in ("SL5", "SL6"):
                    warn(no, "SKILLSND %s in a robot JOB: the tag is only for JOBs that control an "
                         "external axis alone (alarm 4475 was seen); write SKILLSND without a tag" % tag)
                else:
                    warn(no, "SKILLSND %s: not a MotoPlus communication area (no alarm, but the "
                         "command never reaches the application); write SKILLSND without a tag" % tag)

    stem = os.path.splitext(os.path.basename(path))[0]
    if name is None:
        err(0, "missing //NAME")
    elif name.upper() != stem.upper():
        warn(0, "//NAME %s differs from file name %s" % (name, stem))
    body = [s for _n, s in inst if not s.startswith("'")]
    if not body or body[0] != "NOP":
        warn(inst[0][0] if inst else 0, "first instruction should be NOP")
    if not body or body[-1] != "END":
        warn(inst[-1][0] if inst else 0, "last instruction should be END")

    info["name"] = (name or stem).upper()
    info["group"] = group
    return issues, info


def cross_check(results):
    """A JOB without a control group must not CALL/JUMP/PSTART one that has a group."""
    by_name = {info["name"]: info for _issues, info in results if info["name"]}
    for issues, info in results:
        if info["group"] is not None:
            continue
        for no, kind, target in info["job_refs"]:
            dest = by_name.get(target)
            if dest is None:
                issues.append(("NOTE", no, "%s JOB:%s from a JOB without a control group: not checked "
                               "(file not given). If %s has a control group this raises alarm 4474"
                               % (kind, target, target)))
            elif dest["group"] is not None:
                issues.append(("ERROR", no, "%s JOB:%s: this JOB has no control group but %s has "
                               "///GROUP1 %s (alarm 4474). Do it from the robot's master JOB"
                               % (kind, target, target, dest["group"])))


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    results = [lint(path) for path in argv[1:]]
    cross_check(results)
    worst = 0
    for issues, info in results:
        n_err = sum(1 for lvl, _l, _m in issues if lvl == "ERROR")
        n_warn = sum(1 for lvl, _l, _m in issues if lvl == "WARN")
        print("%s: %d error(s), %d warning(s)" % (info["path"], n_err, n_warn))
        order = {"ERROR": 0, "WARN": 1, "NOTE": 2}
        for lvl, line, msg in sorted(issues, key=lambda it: (order[it[0]], it[1])):
            where = ("line %d" % line) if line else "file"
            print("  %-5s %-9s %s" % (lvl, where, msg))
        if n_err:
            worst = 1
    return worst


if __name__ == "__main__":
    sys.exit(main(sys.argv))
