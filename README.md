# ESP32 6-DOF arm

A 3D printed six-axis arm driven by an ESP32 running MicroPython, controlled
over WiFi, with a local app that can also answer yes/no questions by nodding
or shaking.

```
 browser  <-- HTTP -->  Arm Studio (laptop)  <-- HTTP over WiFi -->  ESP32 (arm)
                             |
                             +-- HTTP -->  Ollama (a model on the same laptop)
                             +-- Whisper (speech to text, in the same process)
```

Nothing here needs the internet once it is set up. That matters, because the
laptop is usually joined to the arm's own WiFi network, which has none.

## What is in here

| Path | What it is |
|---|---|
| `arm/main.py` | Firmware. WiFi, a small HTTP API, eased servo motion. Runs at boot. |
| `arm/app/server.py` | Arm Studio, the app. Python 3 standard library only (the microphone is an optional extra). |
| `arm/app/static/index.html` | The app's page (one file, no CDN, works offline). |
| `arm/app/armlink.py` | The link to the arm, real (`HttpArm`) and simulated (`SimArm`). |
| `arm/app/fake_arm.py`, `test_app.py` | A fake arm on HTTP and an end-to-end test. |
| `arm/KINEMATICS.md`, `arm/ik_check.py` | FK and IK equations, with a round-trip check. |
| `arm/joint_test.py` | Moves each joint alone, in order. First thing to run on a new build. |
| `servo_test/` | The early single-servo tests. |
| `NOTES.md` | Beginner notes in Arabic, including every bug hit on the way. |

## Hardware

- ESP32-WROOM-32 on an expansion board with G / V / S header rows.
- Six servos: two large ones (shoulder, elbow) and four small ones.

| Joint | Index | Pin | Pose key |
|---|---|---|---|
| Base | 0 | D25 | `b` |
| Shoulder | 1 | D26 | `s` |
| Elbow | 2 | D27 | `e` |
| Wrist pitch | 3 | D17 | `wp` |
| Wrist roll | 4 | D5 | `wr` |
| Gripper | 5 | D13 | `g` |

Three things that cost real time on this build:

1. **Read the pin labels on the outer edge of the expansion board**, not the
   ones printed on the ESP32 module. The two are offset from each other.
2. **Never connect the 12 V supply and the USB cable at the same time.** The
   expansion board feeds 5 V back into USB and the computer shuts the port
   off. To upload code: unplug 12 V, plug USB, upload, swap back.
3. **The servos need their own supply.** 12 V through the expansion board's
   small regulator sags as soon as the big servos hold a load. Use a buck
   converter (12 V to about 5.5 V, 3 A or more) wired straight to the servo
   power wires, with ground shared with the board. Until then the firmware
   runs in `LOW_POWER` mode (see below).

## Firmware (`arm/main.py`)

MicroPython v1.29 (ESP32_GENERIC). On boot it joins the network in
`wifi_config.py` (`STA_SSID`), or, if that is empty or fails, creates its own
network `ARM-ESP32` and answers at `http://192.168.4.1`.

`wifi_config.py` and `webrepl_cfg.py` hold passwords and are git-ignored, so
create them yourself next to `main.py`:

```python
# wifi_config.py
AP_SSID = "ARM-ESP32"
AP_PASSWORD = "at least 8 characters"
STA_SSID = ""          # optional: a network to join instead (a phone hotspot)
STA_PASSWORD = ""
```

```python
# webrepl_cfg.py
PASS = "4 to 9 chars"
```

HTTP API, all GET, all return the state as JSON
(`{"angle": [...], "powered": [...], "speed": n}`):

| Route | Does |
|---|---|
| `/state` | current angles |
| `/move?j=<0-5>&a=<deg>` | one joint |
| `/pose?b=&s=&e=&wp=&wr=&g=` | several joints, any subset |
| `/all90` | every joint to 90 |
| `/release` | cut power to every servo |
| `/speed?v=<deg per s>` | 5 to 180 |

Every move is eased (smoothstep), and the request answers only when the move
has finished. Nothing is powered at boot: a joint is driven only after its
first command, and that first command jumps straight to the target because
the real position is not known yet.

`LOW_POWER = True` (the current setting) starts at 20 deg/s, runs multi-joint
moves one joint at a time, and lets the four small joints go limp after each
move. Shoulder and elbow keep holding so the arm does not fall. Set it to
`False` once the servos have their own supply.

## Arm Studio (`arm/app`)

```bash
cd arm/app
python3 server.py            # real arm; open http://localhost:8000
python3 server.py --sim      # no arm needed
python3 server.py --lan      # also reachable from a phone on the same network
```

Join the arm's WiFi network on the laptop first. The app looks for the arm at
`http://192.168.4.1`, then `http://arm.local`, and reconnects by itself.

The page has:

- **Ask the arm.** Type a yes/no question. A model running on the laptop
  decides, the page shows YES or NO with a short reply, and the arm nods or
  shakes.
- **Microphone** (the button next to Ask, or key `M`). Say the question in
  Arabic or English and it is written in the box. See below.
- **Nod / Shake** buttons (keys `Y` and `N`) for the gestures on their own.
- **Home** (key `H`), **Set as Home** (the pose the arm is in right now
  becomes Home, saved in `app_config.json`), and **Release**.
- A slider per joint, with its pin, its angle, and whether it is holding or
  limp, plus a speed slider.
- A live side view. It uses the servo map from `KINEMATICS.md`, which is not
  calibrated on the real arm yet, so treat it as a sketch.

### Gestures

Both are built from ordinary `/move` requests, so they need no special
firmware:

- **yes**: wrist pitch swings 25 degrees either side of where it is, twice,
  and returns.
- **no**: base swings 30 degrees either side, twice, and returns.

They run at 70 deg/s and put the previous speed back afterwards. Near the end
of a joint's range the swing shifts so it stays inside 0 to 180. To change
the joint, size, count or speed, add this to `app_config.json`:

```json
{ "gestures": { "yes": { "joint": 2, "amplitude": 15 } } }
```

### The local model

The app talks to [Ollama](https://ollama.com) at `http://localhost:11434` and
picks the smallest text model it finds (`llama3` here). It asks for a JSON
reply constrained to `{"answer": "yes" | "no", "say": "..."}`, so the answer
is always one of the two. To force a model: `{"ai": {"model": "llama3:latest"}}`
in `app_config.json`. If Ollama is not running the page says so and the
gesture buttons still work.

### The microphone

Click the microphone, speak, and stop talking: the recording ends by itself
after 1.3 seconds of quiet (or click again), and the text appears in the
question box. Tick "Ask as soon as I stop talking" to send it straight away,
so one click and one sentence make the arm answer.

The speech is turned into text on the laptop by
[Whisper](https://github.com/openai/whisper), so it also works with no
internet. It is optional and needs three things, all checked at startup:

- `pip install openai-whisper` in the Python that runs `server.py`
- `ffmpeg` (`brew install ffmpeg`)
- a Whisper model already in `~/.cache/whisper`. The app never downloads one
  by itself. To fetch one, with internet, once:
  `python3 -c "import whisper; whisper.load_model('medium')"`

If any is missing, the Voice pill says "off", its tooltip says why, and the
rest of the app works as before.

Which model: measured on this laptop (Apple M4, CPU) with a 1.5 second
Arabic clip, `base` took 0.4 s and got it wrong, `small` took 1.1 s and got
it nearly right, `medium` took about 2 to 3.5 s and got it right. English
was right with all three. The default is `medium`; change it with
`{"speech": {"model": "small"}}` in `app_config.json`. The **Auto / عربي /
English** switch picks the language; naming it is faster and safer than
Auto on short sentences.

Two limits. Browsers only allow the microphone on `http://localhost`, so it
does not work from a phone that opened the page with `--lan`. And the test
clips were synthetic voices: **it has not been tried with a real voice in a
noisy room yet.**

### App API

JSON in, JSON out. Every reply also carries the full status.

| Call | Body |
|---|---|
| `GET /api/status` | |
| `POST /api/move` | `{"j": 0-5, "a": 0-180}` |
| `POST /api/pose` | `{"angles": [6 values, null = leave alone]}` |
| `POST /api/home` | `{}` |
| `POST /api/home/save` | `{}` |
| `POST /api/release` | `{}` |
| `POST /api/speed` | `{"v": 5-180}` |
| `POST /api/gesture` | `{"name": "yes" or "no"}` |
| `POST /api/ask` | `{"question": "...", "act": true}` (`act` also runs the gesture) |
| `POST /api/transcribe?lang=auto\|ar\|en` | the recording itself, `Content-Type: audio/webm` or `audio/mp4`; replies `{"text": "...", "language": "ar"}` |

```bash
curl -s -H 'Content-Type: application/json' -d '{"question":"Are you a nice robot?","act":true}' http://localhost:8000/api/ask
```

The arm does one thing at a time. A command sent while it is moving gets
`409`, not a queue. `503` means the arm is not reachable.

### Tests

```bash
cd arm/app
python3 test_app.py            # 25 checks against a fake arm
python3 test_app.py --ai       # plus 4 that ask the local model
python3 test_app.py --speech   # plus 5 that transcribe speech (macOS: uses `say`)
```

The test starts a fake arm and the app on free ports and checks the exact
requests the arm receives for each gesture, the Home logic, input limits,
the busy rule and what happens when the arm disappears.

Result on 2026-12-23: 34 of 34 passed with both flags, with `llama3:latest`
answering in about 1 second once loaded (about 6 seconds for the first
question). The microphone button was also exercised in a browser with a
synthetic Arabic clip fed in place of the microphone.
**Not tested yet: the app against the real arm.** The firmware routes it uses
were exercised on the real arm from a phone.

## Kinematics

`arm/KINEMATICS.md` has the forward and inverse kinematics (link lengths
d1 = 4, a2 = 12, a3 = 9, d5 = 2.7 cm). The IK comes from the "Azzaz v21"
Arduino firmware written by a friend of the author; `arm/ik_check.py` is a
Python port with FK added and a round-trip test. One known problem: the elbow
servo map in that firmware clamps the elbow-up solution, so 6 of 8 test
points land in the wrong place. It needs a calibration on the real arm before
the app can move by X, Y, Z.

## Known limits

- The app and the arm must be on the same network, and the arm's own network
  has no internet. That is why the model is local.
- The firmware cannot stop a move halfway.
- The preview and the IK are not calibrated to the real arm.
