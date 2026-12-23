"""Kinematics for the arm: forward, inverse, and the calibration in between.

Equations are the ones in ../KINEMATICS.md (the IK comes from the Azzaz v21
firmware). Lengths in cm, angles in degrees.

Two kinds of angle, never to be mixed up:

  math angle (theta)   what the equations use. theta2 = 0 means the upper arm
                       is horizontal, theta3 = 0 means the forearm continues
                       the upper arm in a straight line, and so on.
  servo angle          what the servo is told, 0 to 180.

The calibration links them, one line per joint:

      servo = offset + direction * theta          direction is +1 or -1

Getting offset and direction right for the real arm is the whole difference
between "the maths is correct" and "the gripper lands where I asked".
"""

from math import atan2, cos, degrees, hypot, radians, sin, sqrt

# There are two separate models in this file:
#
#   ik3 / solve3   the basic 3-DoF model. Base, shoulder and elbow do the work;
#                  the wrist joints are constants. It controls position only.
#   ik  / solve    the complete model: base, shoulder, elbow, wrist pitch and
#                  wrist roll (5-DoF). It controls position, pitch and roll.
#
# The sixth servo is the gripper. It opens and closes and does not move the
# tip, so it is not part of either model.

DEFAULT_DIMS = {"d1": 4.0, "a2": 12.0, "a3": 9.0, "d5": 2.7}

# Base, shoulder, elbow, wrist pitch, wrist roll. These defaults are the map in
# the Azzaz firmware. They are a starting guess, not a measurement.
DEFAULT_CAL = [
    {"offset": 90.0, "direction": 1},
    {"offset": 180.0, "direction": -1},
    {"offset": 90.0, "direction": 1},
    {"offset": 90.0, "direction": 1},
    {"offset": 90.0, "direction": 1},
]

# The reference pose used to calibrate: the arm standing straight up like a
# pole, facing forward, gripper not rolled. These are its math angles.
REFERENCE = [0.0, 90.0, 0.0, 0.0, 0.0]
REFERENCE_TEXT = [
    "arm faces straight ahead",
    "upper arm points straight up",
    "forearm continues the upper arm in a straight line",
    "gripper continues the forearm in a straight line",
    "gripper is level, not rolled",
]


class Unreachable(Exception):
    """The arm cannot put the gripper there. The message says why."""


def to_servo(theta, cal):
    return [c["offset"] + c["direction"] * t for t, c in zip(theta, cal)]


def to_math(servo, cal):
    """Servo angles -> math angles. None stays None (joint never commanded)."""
    return [None if s is None else (s - c["offset"]) / c["direction"] for s, c in zip(servo, cal)]


def fk(theta, dims=DEFAULT_DIMS):
    """Math angles -> where the gripper tip is, plus the joints on the way."""
    d1, a2, a3, d5 = dims["d1"], dims["a2"], dims["a3"], dims["d5"]
    t1, t2, t3, t4 = (radians(t) for t in theta[:4])
    elbow = (a2 * cos(t2), d1 + a2 * sin(t2))                     # (distance from base axis, height)
    wrist = (elbow[0] + a3 * cos(t2 + t3), elbow[1] + a3 * sin(t2 + t3))
    tip = (wrist[0] + d5 * cos(t2 + t3 + t4), wrist[1] + d5 * sin(t2 + t3 + t4))
    return {
        "x": tip[0] * cos(t1), "y": tip[0] * sin(t1), "z": tip[1],
        "pitch": theta[1] + theta[2] + theta[3],
        "roll": theta[4] if len(theta) > 4 else 0.0,
        "elbow": elbow, "wrist": wrist, "tip": tip,
    }


def ik(x, y, z, pitch=0.0, roll=0.0, dims=DEFAULT_DIMS, elbow="up"):
    """Gripper tip position and pitch -> math angles [t1, t2, t3, t4, t5]."""
    d1, a2, a3, d5 = dims["d1"], dims["a2"], dims["a3"], dims["d5"]
    p = radians(pitch)
    r = hypot(x, y)
    rw, h = r - d5 * cos(p), z - d5 * sin(p) - d1                 # wrist centre, seen from the shoulder
    reach = hypot(rw, h)
    c3 = (rw * rw + h * h - a2 * a2 - a3 * a3) / (2 * a2 * a3)
    if 1.0 < c3 < 1.0 + 1e-9:
        c3 = 1.0
    if c3 > 1:
        raise Unreachable("too far: the wrist would be %.1f cm from the shoulder, the arm reaches %.1f"
                          % (reach, a2 + a3))
    if c3 < -1:
        raise Unreachable("too close: the wrist would be %.1f cm from the shoulder, the arm cannot fold under %.1f"
                          % (reach, abs(a2 - a3)))
    s3 = sqrt(1 - c3 * c3) * (-1 if elbow == "up" else 1)
    t3 = atan2(s3, c3)
    t2 = atan2(h, rw) - atan2(a3 * s3, a2 + a3 * c3)
    t1 = degrees(atan2(y, x)) if r > 1e-9 else 0.0
    t2, t3 = degrees(t2), degrees(t3)
    return [t1, t2, t3, pitch - t2 - t3, roll]


def ik3(x, y, z, dims=DEFAULT_DIMS, wrist=0.0, elbow="up"):
    """Basic 3-DoF model: gripper tip position -> [t1, t2, t3].

    The wrist pitch is frozen at `wrist` degrees, so the forearm and the
    gripper are one rigid link from the elbow to the tip. That turns the arm
    into a plain two-link arm on a turntable:

        length of that link   L = sqrt(a3^2 + d5^2 + 2 a3 d5 cos(wrist))
        its tilt from the     delta = atan2(d5 sin(wrist), a3 + d5 cos(wrist))
        forearm

    Solve the two-link triangle for the angle q of that link against the upper
    arm, then the real elbow angle is t3 = q - delta. The pitch of the gripper
    is not chosen here: it comes out as t2 + t3 + wrist.
    """
    d1, a2, a3, d5 = dims["d1"], dims["a2"], dims["a3"], dims["d5"]
    w = radians(wrist)
    length = sqrt(a3 * a3 + d5 * d5 + 2 * a3 * d5 * cos(w))
    delta = atan2(d5 * sin(w), a3 + d5 * cos(w))
    r, h = hypot(x, y), z - d1                                    # tip, seen from the shoulder
    reach = hypot(r, h)
    cq = (r * r + h * h - a2 * a2 - length * length) / (2 * a2 * length)
    if 1.0 < cq < 1.0 + 1e-9:
        cq = 1.0
    if cq > 1:
        raise Unreachable("too far: the tip would be %.1f cm from the shoulder, the arm reaches %.1f"
                          % (reach, a2 + length))
    if cq < -1:
        raise Unreachable("too close: the tip would be %.1f cm from the shoulder, the arm cannot fold under %.1f"
                          % (reach, abs(a2 - length)))
    sq = sqrt(1 - cq * cq) * (-1 if elbow == "up" else 1)
    q = atan2(sq, cq)
    t2 = atan2(h, r) - atan2(length * sq, a2 + length * cq)
    t1 = degrees(atan2(y, x)) if r > 1e-9 else 0.0
    return [t1, degrees(t2), degrees(q - delta)]


def solve3(x, y, z, cal, dims=DEFAULT_DIMS, prefer="up", fixed=(0.0, 0.0)):
    """The 3-DoF model plus the same checks as solve().

    fixed = (wrist pitch, wrist roll) in math degrees: the constants the other
    joints are held at. The result still lists five servo angles so the wrist
    can be put at those constants, but only the first three are computed.
    """
    return _checked(lambda side: ik3(x, y, z, dims, fixed[0], side) + [fixed[0], fixed[1]], cal, dims, prefer, "3dof")


def solve(x, y, z, pitch, roll, cal, dims=DEFAULT_DIMS, prefer="up"):
    """The complete model, then the checks IK does not make: servo range and the table."""
    return _checked(lambda side: ik(x, y, z, pitch, roll, dims, side), cal, dims, prefer, "full")


def _checked(model, cal, dims, prefer, name):
    """Run a model for each elbow side and keep the first pose that is safe.

    Tries the preferred elbow side first, then the other one. Never clamps an
    angle to make it fit: a clamped angle is a wrong position (that was the bug
    in the original firmware), so a pose that does not fit is refused.
    """
    names = ["base", "shoulder", "elbow", "wrist pitch", "wrist roll"]
    first_error = None
    for side in (prefer, "down" if prefer == "up" else "up"):
        try:
            theta = model(side)
            pose = fk(theta, dims)
            low = min(("elbow", pose["elbow"][1]), ("wrist", pose["wrist"][1]), ("gripper", pose["tip"][1]),
                      key=lambda kv: kv[1])
            if low[1] < -1e-6:
                raise Unreachable("the %s would be %.1f cm below the table" % (low[0], -low[1]))
            servo = to_servo(theta, cal)
            bad = [(n, s) for n, s in zip(names, servo) if not -0.05 <= s <= 180.05]
            if bad:
                raise Unreachable("the %s servo would need %.0f degrees, outside 0 to 180 "
                                  "(with the elbow %s). Calibration may be off, or the point is out of range"
                                  % (bad[0][0], bad[0][1], side))
        except Unreachable as e:
            first_error = first_error or e
            continue
        return {
            "model": name,
            "theta": [round(t, 2) for t in theta],
            "servo": [round(min(180.0, max(0.0, s)), 1) for s in servo],
            "elbow": side,
            "tip": {k: round(pose[k], 2) for k in ("x", "y", "z", "pitch", "roll")},
        }
    raise first_error


def tip_of(servo, cal, dims=DEFAULT_DIMS):
    """Where the gripper is for these servo angles, or None if a joint is unknown."""
    theta = to_math(servo[:5], cal)
    if any(t is None for t in theta[:4]):
        return None
    if theta[4] is None:
        theta[4] = 0.0
    pose = fk(theta, dims)
    return {k: round(pose[k], 1) for k in ("x", "y", "z", "pitch", "roll")}


def set_reference(cal, joint, servo_now):
    """The joint is in its reference pose right now: make the map agree."""
    c = cal[joint]
    c["offset"] = round(servo_now - c["direction"] * REFERENCE[joint], 1)


def flip(cal, joint):
    """Reverse the joint's direction, keeping its reference pose where it is."""
    c = cal[joint]
    at_reference = c["offset"] + c["direction"] * REFERENCE[joint]
    c["direction"] = -c["direction"]
    c["offset"] = round(at_reference - c["direction"] * REFERENCE[joint], 1)
