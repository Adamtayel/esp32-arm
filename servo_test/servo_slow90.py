# Six-servo 0 -> 90 -> 0 move with a slow, eased return (MicroPython, ESP32).
# Small servos (SG90): D13, D12, D14, D27. Big black servos: D15, D2.
# Wiring per header row: brown -> G, red -> V, orange -> S.
#
# Motion: up to 90 in UP_MS, hold, then back to 0 in DOWN_MS (slower, to
# fight the inertia of the arm). Both moves use smoothstep easing, so speed
# starts at zero, peaks in the middle and ends at zero: no jerk at either end.
#
# Boot pin warnings (ESP32):
#   D12 (GPIO12): if a servo pulls it HIGH at power-up, the chip picks 1.8 V
#                 flash and will not boot. Unplug it or move it if that happens.
#   D2  (GPIO2):  must be LOW to flash firmware. Unplug before flashing.

from machine import Pin, PWM
import time

SMALL = [13, 12, 14, 27]
BIG = [15, 2]
PINS = SMALL + BIG

MIN_US, MAX_US = 500, 2400    # pulse width for 0 and 180 degrees
TOP = 90                      # highest angle
UP_MS = 1500                  # time to go 0 -> 90
HOLD_MS = 800                 # wait at 90
DOWN_MS = 3000                # time to come back 90 -> 0 (slow)
REST_MS = 1000                # wait at 0
CYCLES = 3
STEP_MS = 20                  # one servo frame

servos = [PWM(Pin(p), freq=50) for p in PINS]


def write_all(deg):
    ns = (MIN_US + (MAX_US - MIN_US) * deg / 180) * 1000
    for s in servos:
        s.duty_ns(int(ns))


def smooth(t):               # 0..1 -> 0..1, zero speed at both ends
    return t * t * (3 - 2 * t)


def move(a, b, ms):
    steps = max(1, ms // STEP_MS)
    for i in range(steps + 1):
        write_all(a + (b - a) * smooth(i / steps))
        time.sleep_ms(STEP_MS)


write_all(0)                 # start position (servos snap here once at power-up)
time.sleep_ms(1000)

for c in range(CYCLES):
    print("cycle", c + 1, ": 0 -> 90")
    move(0, TOP, UP_MS)
    time.sleep_ms(HOLD_MS)
    print("cycle", c + 1, ": 90 -> 0 slowly")
    move(TOP, 0, DOWN_MS)
    time.sleep_ms(REST_MS)

print("DONE, all servos resting at 0")
