from math import *
d1, a2, a3, d5 = 4.0, 12.0, 9.0, 2.7
MAP = [(90,1),(180,-1),(90,1),(90,1),(90,1)]   # offset, direction (base, shoulder, elbow, wristP, wristR)

def ik(x, y, z, p, r):                          # exact copy of calculateIK
    pr = radians(p); rt = hypot(x, y)
    rw = rt - d5*cos(pr); zw = z - d5*sin(pr); h = zw - d1
    t1 = degrees(atan2(y, x))
    c3 = (rw*rw + h*h - a2*a2 - a3*a3) / (2*a2*a3)
    if 1.0 < c3 < 1.01: c3 = 1.0
    if c3 < -1 or c3 > 1: return None
    s3 = -sqrt(1 - c3*c3); t3 = atan2(s3, c3)
    t2 = atan2(h, rw) - atan2(a3*s3, a2 + a3*c3)
    return [t1, degrees(t2), degrees(t3), p - degrees(t2) - degrees(t3), r]

def fk(t):                                      # missing in the firmware
    t1, t2, t3, t4 = map(radians, t[:4])
    rr = a2*cos(t2) + a3*cos(t2+t3) + d5*cos(t2+t3+t4)
    zz = d1 + a2*sin(t2) + a3*sin(t2+t3) + d5*sin(t2+t3+t4)
    return rr*cos(t1), rr*sin(t1), zz, degrees(t2+t3+t4)

def to_servo(t):                                # exact copy of mathToServo, (int) truncation + clamp
    out, clamped = [], False
    for a, (off, d) in zip(t, MAP):
        v = off + d*int(a)
        if v < 0 or v > 180: clamped = True
        out.append(min(180, max(0, v)))
    return out, clamped

def from_servo(s):
    return [(v - off)/d for v, (off, d) in zip(s, MAP)]

pts = [(23.7,0,4,0,0), (15,0,10,0,0), (12,6,8,-30,0), (10,-10,5,-45,0),
       (8,0,2,-90,0), (14,0,4,0,0), (5,5,15,0,0), (18,0,12,30,0)]
print("%-26s %-34s %-8s %s" % ("target x,y,z,p", "servo angles", "clamped", "FK of servo angles -> error cm"))
for x,y,z,p,r in pts:
    t = ik(x,y,z,p,r)
    if t is None: print((x,y,z,p), "unreachable"); continue
    ex = fk(t); exact_err = dist(ex[:3], (x,y,z))
    s, cl = to_servo(t); g = fk(from_servo(s)); err = dist(g[:3], (x,y,z))
    print("%-26s %-34s %-8s (%.2f,%.2f,%.2f) p=%.0f  err=%.2f  [exact IK err %.0e]" %
          ((x,y,z,p), s, cl, *g[:3], g[3], err, exact_err))
