# Move each arm joint alone, in order, so you can see which one is alive.
# Each joint: 0 -> 90 (eased), short hold, 90 -> 0 slowly (eased), then the next.
# Pins are the BASE BOARD edge labels (not the labels printed on the ESP32 module).

from machine import Pin, PWM
import time

JOINTS = [("1 Base", 25), ("2 Shoulder", 26), ("3 Elbow", 27),
          ("4 Wrist pitch", 17), ("5 Wrist roll", 5), ("6 Gripper", 13)]
MIN_US, MAX_US = 500, 2400


def smooth(t):
    return t * t * (3 - 2 * t)


def duty(s, deg):
    s.duty_ns(int((MIN_US + (MAX_US - MIN_US) * deg / 180) * 1000))


def move(s, a, b, ms):
    n = ms // 20
    for i in range(n + 1):
        duty(s, a + (b - a) * smooth(i / n))
        time.sleep_ms(20)


for name, pin in JOINTS:
    s = PWM(Pin(pin), freq=50)
    print("%s on D%d: 0 -> 90 -> 0" % (name, pin))
    duty(s, 0)
    time.sleep_ms(600)
    move(s, 0, 90, 1500)
    time.sleep_ms(500)
    move(s, 90, 0, 3000)
    time.sleep_ms(800)

print("DONE")
