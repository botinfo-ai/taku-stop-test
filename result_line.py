#!/usr/bin/env python3
"""Print one line you can paste back after running taku_stop.py.

Usage: python3 result_line.py <your out/taku_stop.md> <results/2026-11-28-taku_stop.md>

From YOUR printout it reads the head height at the end of the standing power cut, and how far the base travelled
after each stop while driving at 1.0 m/s. It then compares your printout with the published one line for line:
'rows' is a short hash of yours, 'published' of ours; MATCH means your machine printed every line of the published
result. This script sends nothing anywhere: you decide whether to paste the line.
"""
import hashlib
import platform
import sys


def lines(path):
    with open(path, encoding="utf-8", errors="replace") as fh:
        out = [ln.rstrip("\n").rstrip() for ln in fh]
    while out and not out[-1]:
        out.pop()
    return out


def cells(ln):
    return [c.strip() for c in ln.strip().strip("|").split("|")]


def version(mod):
    try:
        return __import__(mod).__version__
    except Exception:
        return "?"


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    mine, published = lines(sys.argv[1]), lines(sys.argv[2])
    standing, driving = {}, {}
    for ln in mine:
        if not ln.startswith("| ") or ln.startswith("|---"):
            continue
        c = cells(ln)
        if len(c) == 10 and c[0] in ("hold", "damp_only", "torque_off", "waist_held"):
            standing[c[0]] = c[1].split("->")[-1].strip()
        elif len(c) == 11 and c[0] == "1.0":
            driving[c[1]] = c[2]
    if "torque_off" not in standing or len(driving) != 5:
        raise SystemExit("could not read the standing and 1.0 m/s rows from " + sys.argv[1] + ": did taku_stop.py finish?")
    a = hashlib.sha256("\n".join(mine).encode()).hexdigest()[:8]
    b = hashlib.sha256("\n".join(published).encode()).hexdigest()[:8]
    diff = sum(1 for x, y in zip(mine, published) if x != y) + abs(len(mine) - len(published))
    verdict = "MATCH" if a == b else "DIFFERENT ({} lines)".format(diff)
    drive = ", ".join("{} {} m".format(k, driving[k]) for k in sorted(driving))
    print("BOTINFO-RESULT taku-stop-test | standing, head height at the end: torque_off {} m, waist_held {} m | "
          "driving 1.0 m/s, base travel after the stop: {} | rows {} | published {} {} | mujoco {} numpy {} | {} {} py{}"
          .format(standing["torque_off"], standing.get("waist_held", "?"), drive, a, b, verdict,
                  version("mujoco"), version("numpy"), platform.system(), platform.machine(), platform.python_version()))


if __name__ == "__main__":
    main()
