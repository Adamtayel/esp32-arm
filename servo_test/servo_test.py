# Multi-servo sweep test for ESP32, MicroPython version.
# Wiring on the expansion board, each servo plug on its own header row:
#   brown -> G, red -> V (yellow jumper on 5V), orange -> S
#   servos on D13, D2 and D4
# Note: GPIO2 is a boot pin. Unplug the D2 servo while flashing firmware.
# Each servo moves alone (0 -> 180 -> 0), then all together, ROUNDS times.

from machine import Pin, PWM
import time

PINS = [13, 2, 4]
MIN_US, MAX_US = 500, 2400   # SG90 pulse range
ROUNDS = 3

servos = [PWM(Pin(p), freq=50) for p in PINS]


def write(s, deg):
    us = MIN_US + (MAX_US - MIN_US) * deg // 180
    s.duty_ns(us * 1000)


def sweep(group):
    for a in list(range(0, 181, 2)) + list(range(180, -1, -2)):
        for s in group:
            write(s, a)
        time.sleep_ms(15)
        if a == 180:
            time.sleep_ms(300)
    time.sleep_ms(300)


for s in servos:
    write(s, 90)
time.sleep_ms(500)

for r in range(ROUNDS):
    for p, s in zip(PINS, servos):
        print("round", r + 1, "servo on D%d: 0 -> 180 -> 0" % p)
        sweep([s])
    print("round", r + 1, "all servos together")
    sweep(servos)

for s in servos:
    write(s, 90)
print("DONE, servos parked at 90")
