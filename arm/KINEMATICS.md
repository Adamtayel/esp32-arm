# 6-DOF arm kinematics

Equations taken from the Azzaz v21 firmware (IK) plus the forward kinematics it
was missing. Checked numerically in `ik_check.py`: IK followed by FK returns the
target with an error around 1e-15 cm.

## Dimensions (cm)

| Symbol | Meaning | Value |
|---|---|---|
| d1 | base height, table to shoulder axis | 4.0 |
| a2 | upper arm, shoulder axis to elbow axis | 12.0 |
| a3 | forearm, elbow axis to wrist axis | 9.0 |
| d5 | wrist axis to gripper tip | 2.7 |

Measure these on the real arm before trusting any position.

## Joint angles (math convention)

| Joint | Angle | Zero means | Positive means |
|---|---|---|---|
| Base | θ1 | arm points along +x | turn toward +y |
| Shoulder | θ2 | upper arm horizontal | upper arm rises |
| Elbow | θ3 | forearm in line with upper arm | bends up (elbow-up solution uses θ3 < 0) |
| Wrist pitch | θ4 | gripper in line with forearm | tilts up |
| Wrist roll | θ5 | gripper not rolled | rolls |
| Gripper | g | not part of the kinematics | |

Pitch of the gripper relative to the horizon: φ = θ2 + θ3 + θ4 (negative points down).

## Forward kinematics (angles to position)

```
r = a2·cos(θ2) + a3·cos(θ2+θ3) + d5·cos(θ2+θ3+θ4)
z = d1 + a2·sin(θ2) + a3·sin(θ2+θ3) + d5·sin(θ2+θ3+θ4)
x = r·cos(θ1)
y = r·sin(θ1)
φ = θ2 + θ3 + θ4
roll = θ5
```

## Inverse kinematics (position to angles)

Input: x, y, z, pitch φ, roll.

```
θ1  = atan2(y, x)
r   = sqrt(x² + y²)

# wrist centre: step back d5 along the gripper direction
r_w = r − d5·cos(φ)
z_w = z − d5·sin(φ)
h   = z_w − d1

# elbow, law of cosines
c3  = (r_w² + h² − a2² − a3²) / (2·a2·a3)      # must be in [−1, 1], else out of reach
θ3  = atan2(−sqrt(1 − c3²), c3)                 # elbow-up; use +sqrt for elbow-down

# shoulder
θ2  = atan2(h, r_w) − atan2(a3·sin(θ3), a2 + a3·cos(θ3))

# wrist
θ4  = φ − θ2 − θ3
θ5  = roll
```

Reach: the wrist centre must sit between |a2 − a3| = 3 cm and a2 + a3 = 21 cm
from the shoulder axis.

## Worked example

Target x = 18, y = 0, z = 12, φ = 30°:

- r_w = 15.66, z_w = 10.65, h = 6.65
- θ1 = 0°, θ2 = 53.32°, θ3 = −72.62°, θ4 = 49.30°
- FK of those angles gives back (18.000, 0.000, 12.000), φ = 30.0°

## The basic 3-DoF model

Same arm, but only θ1, θ2, θ3 are solved. The wrist pitch is held at a
constant θ4 = c (default 0) and the roll at a constant too. It controls the
position of the tip only.

With the wrist frozen, the forearm (a3) and the gripper (d5) are one rigid
link from the elbow to the tip:

```
L = sqrt(a3² + d5² + 2·a3·d5·cos c)          length of that link
δ = atan2(d5·sin c, a3 + d5·cos c)           its tilt away from the forearm
```

With c = 0 this is simply L = a3 + d5 = 11.7 and δ = 0. The arm is now a
two-link arm (a2, L) on a turntable, and the target is the tip itself, so
there is no wrist centre to find:

```
θ1 = atan2(y, x)
r  = sqrt(x² + y²)
h  = z − d1
cos q = (r² + h² − a2² − L²) / (2·a2·L)      outside −1..1: unreachable
sin q = −sqrt(1 − cos² q)                    minus = elbow up
q  = atan2(sin q, cos q)                     angle of the link L against the upper arm
θ2 = atan2(h, r) − atan2(L·sin q, a2 + L·cos q)
θ3 = q − δ
```

The pitch is not chosen, it comes out as θ2 + θ3 + c.

Example, target (18, 0, 12), c = 0: h = 8, cos q = (324 + 64 − 144 − 136.89)
/ 280.8 = 0.3814, q = −67.58°, θ2 = 23.96° + 33.30° = 57.27°, θ3 = −67.58°,
pitch = −10.31°. FK with θ = (0, 57.27, −67.58, 0, 0) gives back (18, 0, 12).
Giving the complete model the same point with pitch −10.31° returns the same
angles, which is a check that the two models agree.

## Math angle to servo angle

```
servo = offset + direction·θ          direction is +1 or −1
```

`offset` and `direction` are the calibration, one pair per joint. The map
below is the one in the Azzaz firmware and is where the app starts. It is a
guess until it is measured on the real arm.

| Joint | offset | direction | θ range it can reach |
|---|---|---|---|
| Base | 90 | +1 | −90 .. 90 |
| Shoulder | 180 | −1 | 0 .. 180 |
| Elbow | 90 | +1 | −90 .. 90 |
| Wrist pitch | 90 | +1 | −90 .. 90 |
| Wrist roll | 90 | +1 | −90 .. 90 |

**The problem in the original firmware:** the elbow-up solution needs θ3
between −180 and 0, but this elbow map only reaches −90 .. 90. The firmware
clamped any bend past 90° to servo 0 and the arm landed in the wrong place
(6 of 8 test points were off, worst 9.5 cm, see `ik_check.py`). It also cast
with `(int)`, which drops up to 1° per joint.

**What the app does instead** (`app/kin.py`):

- No clamping. If a servo would have to go outside 0..180 the pose is
  refused and the reason is shown.
- No truncation. Angles are sent with one decimal.
- The calibration is measured, not assumed. Reference pose: the arm standing
  straight up, facing forward, which is θ = (0, 90, 0, 0, 0). Put a joint in
  that pose, read its servo angle `s`, and

  ```
  offset = s − direction·θ_reference
  ```

  If the joint turns the wrong way, flip `direction` and recompute `offset`
  so the reference pose stays where it is. The app's Calibration panel does
  both with a Set and a Flip button per joint.

Example: if the forearm is in line with the upper arm when the elbow servo
reads 180, then offset = 180 and the elbow reaches θ3 from −180 to 0, which
is exactly the elbow-up range. The point (15, 0, 10), out of range with the
default map, then needs servo angles 90, 113.6, 79.9, 123.7.
