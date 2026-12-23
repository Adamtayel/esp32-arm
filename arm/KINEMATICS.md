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

## Math angle to servo angle

```
servo = offset + direction·θ        then clamp to 0..180
```

| Joint | offset | direction | θ range it can reach |
|---|---|---|---|
| Base | 90 | +1 | −90 .. 90 |
| Shoulder | 180 | −1 | 0 .. 180 |
| Elbow | 90 | +1 | −90 .. 90 (**wrong**, see below) |
| Wrist pitch | 90 | +1 | −90 .. 90 |
| Wrist roll | 90 | +1 | −90 .. 90 |

**Known problem:** the elbow-up solution needs θ3 between −180 and 0, but the
elbow map only reaches −90 .. 90. Any bend past 90° is clamped to servo 0 and
the arm lands in the wrong place (6 of 8 test points were off, worst 9.5 cm).
The likely fix is offset 180 (servo = 180 + θ3), but it must be confirmed on the
real arm: put the elbow servo at 90 and measure the actual angle between upper
arm and forearm.

The firmware also casts with `(int)`, which drops up to 1° per joint; round instead.
