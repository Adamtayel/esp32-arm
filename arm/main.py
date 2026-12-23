# 6-DOF arm, WiFi control (MicroPython, ESP32). Runs at boot as main.py.
# Network (see wifi_config.py):
#   1. If STA_SSID is set, join that network (a phone hotspot works well) and
#      answer at http://arm.local or the IP printed on Serial.
#   2. Otherwise, or if joining fails, create its own network AP_SSID and
#      answer at http://192.168.4.1.
#
# HTTP API (all GET, all return the JSON state):
#   /state                      current angles
#   /move?j=<0-5>&a=<deg>       one joint
#   /pose?b=&s=&e=&wp=&wr=&g=   several joints, any subset (together, or one by one in LOW_POWER)
#   /all90  /release  /speed?v=<deg per s>
#
# Pins follow the Azzaz firmware: base 25, shoulder 26, elbow 27,
# wrist pitch 17, wrist roll 5, gripper 13. None of them are boot pins.
#
# Motion: every move is synchronized (all joints arrive together) and eased
# with smoothstep, so it starts and stops softly. Nothing is driven at boot:
# a joint is powered only when it gets its first command.
#
# WebREPL (port 8266, password in webrepl_cfg.py) allows code updates over
# WiFi, so the USB cable is only needed for the very first upload.

import network, socket, time
from machine import Pin, PWM
import wifi_config as cfg

AP_SSID = cfg.AP_SSID
AP_PASSWORD = cfg.AP_PASSWORD
STA_SSID = getattr(cfg, "STA_SSID", "")
STA_PASSWORD = getattr(cfg, "STA_PASSWORD", "")
HOSTNAME = "arm"
POSE_KEYS = ["b", "s", "e", "wp", "wr", "g"]   # same order as JOINTS

JOINTS = [("Base", 25), ("Shoulder", 26), ("Elbow", 27),
          ("Wrist pitch", 17), ("Wrist roll", 5), ("Gripper", 13)]
MIN_US, MAX_US = 500, 2400     # pulse width for 0 and 180 degrees
STEP_MS = 20
speed = 20                     # degrees per second for the joint that moves furthest

# Low-power mode, for a weak supply (12 V through the base board's small
# regulator). Remove once the servos get their own 5 V buck converter.
LOW_POWER = True
ONE_AT_A_TIME = LOW_POWER      # multi-joint moves run joint by joint, never together
AUTO_RELEASE = {0, 3, 4, 5} if LOW_POWER else set()
# ^ base, wrist pitch, wrist roll, gripper go limp after each move to stop
#   drawing holding current. Shoulder and elbow keep holding so the arm
#   does not fall under its own weight.

pwms = [None] * 6
angle = [None] * 6             # None = never commanded, real position unknown


def raw(i, deg):
    if pwms[i] is None:
        pwms[i] = PWM(Pin(JOINTS[i][1]), freq=50)
    pwms[i].duty_ns(int((MIN_US + (MAX_US - MIN_US) * deg / 180) * 1000))


def smooth(t):
    return t * t * (3 - 2 * t)


def move(targets):
    """targets: {joint index: degrees}. In low-power mode the joints move one
    after another; otherwise they all arrive together."""
    if ONE_AT_A_TIME and len(targets) > 1:
        for i in sorted(targets):
            move({i: targets[i]})
        return
    _move_together(targets)
    for i in targets:
        if i in AUTO_RELEASE:
            release([i])


def _move_together(targets):
    start = {}
    for i in targets:
        targets[i] = max(0, min(180, targets[i]))
        if angle[i] is None:          # first command: position unknown, go directly
            raw(i, targets[i])
            angle[i] = targets[i]
        start[i] = angle[i]
    span = max([abs(targets[i] - start[i]) for i in targets] + [0])
    steps = max(1, int(span / speed * 1000) // STEP_MS)
    for k in range(1, steps + 1):
        f = smooth(k / steps)
        for i in targets:
            raw(i, start[i] + (targets[i] - start[i]) * f)
        time.sleep_ms(STEP_MS)
    for i in targets:
        angle[i] = targets[i]


def release(which=range(6)):
    for i in which:
        if pwms[i] is not None:
            pwms[i].deinit()
            pwms[i] = None


def state_json():
    a = ",".join("null" if x is None else str(round(x)) for x in angle)
    on = ",".join("true" if p else "false" for p in pwms)
    return '{"angle":[%s],"powered":[%s],"speed":%d}' % (a, on, speed)


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Arm control</title><style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:520px}
h1{font-size:20px;margin:0 0 12px}.j{background:#1c1c1c;border-radius:10px;padding:10px 12px;margin:8px 0}
.r{display:flex;justify-content:space-between;font-size:15px}input[type=range]{width:100%;margin-top:8px}
button{background:#2b6cff;color:#fff;border:0;border-radius:8px;padding:12px 14px;font-size:15px;margin:4px 4px 4px 0}
button.g{background:#333}#st{font-size:13px;color:#999;margin-top:10px}
</style></head><body><h1>Arm control</h1><div id="js"></div>
<div class="j"><div class="r"><span>Speed (deg/s)</span><b id="sv"></b></div>
<input id="sp" type="range" min="10" max="120" step="5"></div>
<button onclick="go('/all90')">All to 90</button>
<button class="g" onclick="go('/release')">Release (limp)</button>
<div id="st">connecting...</div>
<script>
const N=%s;let busy=false;
const js=document.getElementById('js');
N.forEach((n,i)=>{js.insertAdjacentHTML('beforeend',
`<div class="j"><div class="r"><span>${i+1}. ${n}</span><b id="v${i}">-</b></div>
<input id="s${i}" type="range" min="0" max="180" value="90"></div>`);
const s=document.getElementById('s'+i);
s.oninput=()=>document.getElementById('v'+i).textContent=s.value;
s.onchange=()=>go(`/move?j=${i}&a=${s.value}`);});
const sp=document.getElementById('sp');
sp.oninput=()=>document.getElementById('sv').textContent=sp.value;
sp.onchange=()=>go('/speed?v='+sp.value);
async function go(u){document.getElementById('st').textContent='moving...';
try{const r=await fetch(u);show(await r.json());}catch(e){document.getElementById('st').textContent='error: '+e;}}
function show(d){d.angle.forEach((a,i)=>{document.getElementById('v'+i).textContent=a===null?'-':a+(d.powered[i]?'':' (limp)');
if(a!==null)document.getElementById('s'+i).value=a;});
sp.value=d.speed;document.getElementById('sv').textContent=d.speed;
document.getElementById('st').textContent='ready';}
go('/state');
</script></body></html>"""


def query(path):
    q = {}
    if "?" in path:
        for kv in path.split("?", 1)[1].split("&"):
            if "=" in kv:
                k, v = kv.split("=", 1)
                q[k] = v
    return q


def handle(path):
    global speed
    route = path.split("?", 1)[0]
    q = query(path)
    if route == "/":
        names = "[" + ",".join('"%s"' % n for n, _ in JOINTS) + "]"
        return "text/html", PAGE.replace("%s", names, 1)
    if route == "/move":
        move({int(q["j"]): float(q["a"])})
    elif route == "/pose":
        t = {i: float(q[k]) for i, k in enumerate(POSE_KEYS) if k in q}
        if t:
            move(t)
    elif route == "/all90":
        move({i: 90 for i in range(6)})
    elif route == "/release":
        release()
    elif route == "/speed":
        speed = max(5, min(180, int(q["v"])))
    elif route != "/state":
        return None, None
    return "application/json", state_json()


def join_network():
    """Try the configured network first, fall back to our own access point."""
    try:
        network.hostname(HOSTNAME)      # answers as arm.local (mDNS)
    except Exception:
        pass
    if STA_SSID:
        sta = network.WLAN(network.STA_IF)
        sta.active(True)
        sta.connect(STA_SSID, STA_PASSWORD)
        for _ in range(150):            # up to 15 s
            if sta.isconnected():
                break
            time.sleep_ms(100)
        if sta.isconnected():
            print("WIFI STA joined", STA_SSID, "ip http://%s" % sta.ifconfig()[0],
                  "also http://%s.local" % HOSTNAME)
            return
        sta.active(False)
        print("WIFI STA could not join", STA_SSID, "-> own network")
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    try:
        ap.config(ssid=AP_SSID, key=AP_PASSWORD, security=3)
    except Exception:
        ap.config(essid=AP_SSID, password=AP_PASSWORD, authmode=3)
    while not ap.active():
        time.sleep_ms(100)
    print("WIFI AP", AP_SSID, "up at http://%s" % ap.ifconfig()[0])


def serve():
    join_network()

    try:                               # code updates over WiFi, port 8266
        import webrepl                 # password lives in webrepl_cfg.py
        webrepl.start()
        print("WEBREPL on port 8266")
    except Exception as e:
        print("webrepl not started:", e)

    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", 80))
    s.listen(2)
    print("SERVER listening on port 80")
    while True:
        c, addr = s.accept()
        try:
            req = c.recv(1024).decode()
            path = req.split(" ")[1] if req.count(" ") >= 2 else "/"
            ctype, body = handle(path)
            if body is None:
                c.send("HTTP/1.0 404 Not Found\r\nConnection: close\r\n\r\nnot found")
            else:
                c.send("HTTP/1.0 200 OK\r\nContent-Type: %s\r\nCache-Control: no-store\r\n"
                       "Connection: close\r\n\r\n" % ctype)
                c.sendall(body)
        except Exception as e:
            print("request error:", e)
        finally:
            c.close()


serve()
