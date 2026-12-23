#!/usr/bin/env python3
"""Show that both inverse kinematics models are correct, by simulation.

    python3 ik_demo.py            both models
    python3 ik_demo.py 3dof       only the basic 3-DoF model
    python3 ik_demo.py full       only the complete 5-DoF model

For every target it runs the model (IK), feeds the joint angles it got into
the forward kinematics (FK), which is the simulated arm, and prints how far
the simulated gripper tip is from the target. A correct model gives 0.

Then it follows a straight line with each model and prints the largest miss.

This works on math angles only, so it does not depend on the servo
calibration. The app (server.py) adds the calibration and the safety checks.
"""

import math
import sys

import kin

D = kin.DEFAULT_DIMS
TARGETS = [(18, 0, 12), (15, 0, 10), (12, 12, 14), (10, -8, 18), (20, 5, 6), (6, 0, 22), (14, -14, 9)]
PITCH = 0.0            # the complete model also gets a pitch and a roll to hold
ROLL = 20.0


def miss(theta, target):
    p = kin.fk(theta, D)
    return math.dist((p["x"], p["y"], p["z"]), target), p


def run_3dof():
    print("BASIC MODEL, 3-DoF: base, shoulder, elbow. Wrist pitch and roll are constants (0, 0).")
    print("  target (cm)          t1       t2       t3    |  FK gives (cm)            miss (cm)")
    worst = 0.0
    for t in TARGETS:
        th = kin.ik3(*t, dims=D) + [0.0, 0.0]
        e, p = miss(th, t)
        worst = max(worst, e)
        print("  %-16s %7.2f  %7.2f  %7.2f   |  (%6.2f, %6.2f, %6.2f)   %.1e"
              % (t, th[0], th[1], th[2], p["x"], p["y"], p["z"], e))
    return worst


def run_full():
    print("COMPLETE MODEL, 5-DoF: base, shoulder, elbow, wrist pitch, wrist roll. Holding pitch %g, roll %g." % (PITCH, ROLL))
    print("  target (cm)          t1       t2       t3       t4      t5   |  FK gives (cm)           pitch   miss (cm)")
    worst = 0.0
    for t in TARGETS:
        try:
            th = kin.ik(*t, PITCH, ROLL, D)
        except kin.Unreachable as err:
            print("  %-16s cannot hold pitch %g there: %s" % (t, PITCH, err))
            continue
        e, p = miss(th, t)
        worst = max(worst, e, abs(p["pitch"] - PITCH))
        print("  %-16s %7.2f  %7.2f  %7.2f  %7.2f  %6.2f   |  (%6.2f, %6.2f, %6.2f)  %6.2f   %.1e"
              % (t, th[0], th[1], th[2], th[3], th[4], p["x"], p["y"], p["z"], p["pitch"], e))
    return worst


def line(model):
    """Follow a straight line from (10, -10, 8) to (16, 10, 16) in 50 steps."""
    a, b, worst, n = (10, -10, 8), (16, 10, 16), 0.0, 50
    for i in range(n + 1):
        t = tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3))
        th = kin.ik3(*t, dims=D) + [0.0, 0.0] if model == "3dof" else kin.ik(*t, PITCH, ROLL, D)
        worst = max(worst, miss(th, t)[0])
    return worst


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "both"
    if which not in ("both", "3dof", "full"):
        raise SystemExit(__doc__)
    print("Link lengths (cm): d1 = %(d1)g, a2 = %(a2)g, a3 = %(a3)g, d5 = %(d5)g\n" % D)
    ok = True
    for name, run in (("3dof", run_3dof), ("full", run_full)):
        if which in ("both", name):
            worst = max(run(), line(name))
            print("  straight line, 51 points: largest miss %.1e cm" % line(name))
            print("  WORST MISS: %.1e cm  ->  %s\n" % (worst, "correct" if worst < 1e-9 else "WRONG"))
            ok = ok and worst < 1e-9
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
