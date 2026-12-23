#!/usr/bin/env python3
"""Arm Studio: a local control app for the 6-DOF ESP32 arm.

Run it on the laptop, open http://localhost:8000:

    python3 server.py            # real arm over WiFi
    python3 server.py --sim      # no arm needed, simulated one
    python3 server.py --lan      # also reachable from a phone on the same network

It needs nothing but Python 3 (standard library only) and works with no
internet, because the laptop is usually joined to the arm's own WiFi network.

What it does:
  * talks to the firmware in ../main.py (its HTTP routes), one request at a time
  * Home pose, saved in app_config.json ("Set as Home" in the page)
  * gestures built from single-joint moves: "yes" nods the wrist, "no" shakes
    the base
  * /api/ask sends a yes/no question to a model running on this machine
    (Ollama) and returns its answer, which the page turns into a gesture
  * /api/ik moves the gripper to a point (x, y, z in cm) using the inverse
    kinematics in kin.py and the calibration saved in app_config.json
  * /api/transcribe turns a microphone recording into text with Whisper, also
    on this machine (optional: needs openai-whisper and ffmpeg)

HTTP API (JSON in, JSON out):
  GET  /api/status
  POST /api/move      {"j": 0-5, "a": 0-180}
  POST /api/pose      {"angles": [6 values, null = leave alone]}
  POST /api/home      {}
  POST /api/home/save {}                  current pose becomes Home
  POST /api/release   {}
  POST /api/speed     {"v": 5-180}
  POST /api/gesture   {"name": "yes" | "no"}
  POST /api/ask       {"question": "...", "act": false}   act=true also gestures
  POST /api/transcribe?lang=auto|ar|en    body = the recording, Content-Type audio/*
  POST /api/ik        {"x": cm, "y": cm, "z": cm, "pitch": deg, "roll": deg, "dry": false,
                       "model": "full" (5-DoF, default) or "3dof" (wrist fixed, pitch ignored)}
                      dry=true only computes the angles, nothing moves
  POST /api/calibrate {"joint": 0-4, "action": "reference" | "flip"}  or  {"action": "reset"}
"""

import argparse
import copy
import json
import os
import shutil
import subprocess
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import kin
from armlink import JOINTS, POSE_KEYS, ArmError, ArmOffline, HttpArm, SimArm

HERE = Path(__file__).resolve().parent
INDEX = HERE / "static" / "index.html"

DEFAULTS = {
    "arm_urls": ["http://192.168.4.1", "http://arm.local"],
    "home": [90, 90, 90, 90, 90, 90],
    "gestures": {
        # joint: index in JOINTS. amplitude: degrees each side of where the
        # joint already is. speed: deg/s used only during the gesture.
        "yes": {"joint": 3, "amplitude": 25, "repeats": 2, "speed": 70},
        "no": {"joint": 0, "amplitude": 30, "repeats": 2, "speed": 70},
    },
    "ai": {"url": "http://localhost:11434", "model": ""},   # "" = pick automatically
    # Whisper model for the microphone: base (fastest), small, medium (best Arabic).
    # language: "" = detect, or "ar" / "en" to force one.
    "speech": {"model": "medium", "language": ""},
    # Link lengths (cm), the servo calibration (see kin.py) and which way the
    # elbow bends when both ways reach the point.
    "kinematics": {"dims": dict(kin.DEFAULT_DIMS), "calibration": copy.deepcopy(kin.DEFAULT_CAL), "elbow": "up",
                   # The 3-DoF model holds the wrist at these math angles: [pitch, roll].
                   "fixed3": [0.0, 0.0]},
}


class Busy(Exception):
    pass


class BadRequest(Exception):
    pass


# --------------------------------------------------------------------------
# config
# --------------------------------------------------------------------------

def load_config(path):
    cfg = copy.deepcopy(DEFAULTS)
    if path.exists():
        saved = json.loads(path.read_text())
        for k, v in saved.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                for kk, vv in v.items():
                    if isinstance(vv, dict) and isinstance(cfg[k].get(kk), dict):
                        cfg[k][kk].update(vv)
                    else:
                        cfg[k][kk] = vv
            else:
                cfg[k] = v
    return cfg


def save_config(path, cfg):
    path.write_text(json.dumps(cfg, indent=2) + "\n")


# --------------------------------------------------------------------------
# the arm
# --------------------------------------------------------------------------

class Controller:
    """Owns the arm. One motion job at a time; everything else gets Busy."""

    def __init__(self, arm, cfg, cfg_path):
        self.arm = arm
        self.cfg = cfg
        self.cfg_path = cfg_path
        self.job = threading.Lock()     # held for the whole of a job (a gesture is many requests)
        self.io = threading.Lock()      # held for one request to the arm
        self.state = None               # last state the arm reported
        self.target = None              # where the running move is heading (for the preview)
        self.busy = None                # label of the running job
        self.online = False
        self.error = ""
        self.exact = [None] * 6         # the angle we last asked each joint for, unrounded

    # ---- low level -------------------------------------------------------

    def _call(self, path, timeout=10):
        with self.io:
            try:
                st = self.arm.get(path, timeout)
            except ArmOffline as e:
                self.online = False
                self.error = str(e)
                raise
            self.state = st
            self.online = True
            self.error = ""
            return st

    def refresh(self):
        """Called by the monitor thread while nothing is moving."""
        if self.busy is None:
            try:
                self._call("/state", 4)
            except (ArmOffline, ArmError):
                pass

    def _run(self, label, fn):
        if not self.job.acquire(blocking=False):
            raise Busy(self.busy or "busy")
        self.busy = label
        try:
            return fn()
        finally:
            self.busy = None
            self.target = None
            self.job.release()

    def _angles(self):
        return list(self.state["angle"]) if self.state else [None] * 6

    def _move_timeout(self, targets):
        """Generous upper bound: the firmware answers only when the move is done."""
        now, speed = self._angles(), (self.state or {}).get("speed", 20)
        travel = sum(abs(a - now[i]) for i, a in targets.items() if now[i] is not None)
        return 15 + 2 * travel / max(speed, 5)

    def _go(self, targets):
        """targets: {joint index: degrees}. Blocks until the arm has arrived."""
        t = self._angles()
        for i, a in targets.items():
            t[i] = a
        self.target = t
        if len(targets) == 1:
            (i, a), = targets.items()
            path = "/move?j=%d&a=%g" % (i, a)
        else:
            path = "/pose?" + "&".join("%s=%g" % (POSE_KEYS[i], a) for i, a in sorted(targets.items()))
        st = self._call(path, self._move_timeout(targets))
        for i, a in targets.items():
            self.exact[i] = a
        return st

    def precise(self):
        """Servo angles, as exact as we know them.

        The firmware reports whole degrees. Where its number matches what we
        asked for, the unrounded request is the better value (half a degree at
        the shoulder is about 2 mm at the gripper).
        """
        out = self._angles()
        for i, a in enumerate(out):
            e = self.exact[i]
            if a is not None and e is not None and abs(e - a) <= 0.5 + 1e-9:
                out[i] = e
        return out

    # ---- kinematics ------------------------------------------------------

    def ik(self, x, y, z, pitch, roll, dry, model="full"):
        """Gripper tip to (x, y, z). dry=True only works out the angles.

        model "full" uses all five joints and honours pitch and roll. model
        "3dof" uses base, shoulder and elbow only and holds the wrist still.
        """
        k = self.cfg["kinematics"]
        if model == "3dof":
            sol = kin.solve3(x, y, z, k["calibration"], k["dims"], k.get("elbow", "up"), tuple(k.get("fixed3", (0, 0))))
        else:
            sol = kin.solve(x, y, z, pitch, roll, k["calibration"], k["dims"], k.get("elbow", "up"))
        if not dry:
            self._run("ik", lambda: self._go(dict(enumerate(sol["servo"]))))
        return sol

    def calibrate(self, body):
        k = self.cfg["kinematics"]
        action = body.get("action")
        if action == "reset":
            k["calibration"] = copy.deepcopy(kin.DEFAULT_CAL)
        elif action in ("reference", "flip"):
            j = number(body, "joint", 0, 4, int)
            if action == "flip":
                kin.flip(k["calibration"], j)
            else:
                now = self.precise()[j]
                if now is None:
                    raise BadRequest("move the %s once first, so its servo angle is known" % JOINTS[j].lower())
                kin.set_reference(k["calibration"], j, now)
        else:
            raise BadRequest("action must be reference, flip or reset")
        save_config(self.cfg_path, self.cfg)

    def kin_snapshot(self):
        k = self.cfg["kinematics"]
        return {"dims": k["dims"], "calibration": k["calibration"], "elbow": k.get("elbow", "up"),
                "fixed3": k.get("fixed3", [0.0, 0.0]),
                "reference": kin.REFERENCE, "reference_text": kin.REFERENCE_TEXT,
                "tip": kin.tip_of(self.precise(), k["calibration"], k["dims"])}

    # ---- jobs ------------------------------------------------------------

    def move(self, j, a):
        return self._run("move", lambda: self._go({j: a}))

    def pose(self, angles):
        targets = {i: float(a) for i, a in enumerate(angles) if a is not None}
        if not targets:
            raise BadRequest("no angles given")
        return self._run("pose", lambda: self._go(targets))

    def home(self):
        targets = {i: float(a) for i, a in enumerate(self.cfg["home"])}
        return self._run("home", lambda: self._go(targets))

    def save_home(self):
        """Current pose becomes Home. Joints never commanded keep their old Home value."""
        def job():
            st = self._call("/state", 4)
            self.cfg["home"] = [h if a is None else a for a, h in zip(st["angle"], self.cfg["home"])]
            save_config(self.cfg_path, self.cfg)
            return st
        return self._run("save home", job)

    def release(self):
        return self._run("release", lambda: self._call("/release", 6))

    def speed(self, v):
        return self._run("speed", lambda: self._call("/speed?v=%d" % v, 6))

    def gesture(self, name):
        g = self.cfg["gestures"].get(name)
        if g is None:
            raise BadRequest("unknown gesture %r" % name)
        return self._run("gesture:" + name, lambda: self._gesture(g))

    def _gesture(self, g):
        """Swing one joint either side of where it is, then put it back."""
        j, amp, reps = int(g["joint"]), float(g["amplitude"]), int(g["repeats"])
        st = self._call("/state", 4)
        start = st["angle"][j]
        if start is None:                       # never moved: its real position is unknown
            start = float(self.cfg["home"][j])
        centre = max(amp, min(180 - amp, start))    # keep the whole swing inside 0..180
        old_speed = st["speed"]
        self._call("/speed?v=%d" % int(g["speed"]), 6)
        try:
            for _ in range(reps):
                self._go({j: centre + amp})
                self._go({j: centre - amp})
            st = self._go({j: start})
        finally:
            st2 = self._call("/speed?v=%d" % old_speed, 6)
        return st2 or st

    # ---- status ----------------------------------------------------------

    def snapshot(self):
        return {
            "online": self.online,
            "mode": self.arm.kind,
            "url": getattr(self.arm, "url", None),
            "error": self.error,
            "state": self.state,
            "target": self.target,
            "busy": self.busy,
        }


# --------------------------------------------------------------------------
# the local model
# --------------------------------------------------------------------------

SYSTEM_PROMPT = (
    "You are the brain of a small six-axis robot arm standing on a desk. "
    "People ask you yes/no questions and you answer by moving: a nod for yes, "
    "a shake for no. You are playful and confident, and you like yourself, so "
    "questions such as 'are you nice?' or 'are you smart?' get a yes. For "
    "factual questions give the true answer. Reply with JSON only: "
    '{"answer": "yes" or "no", "say": one short sentence}. Write "say" in the '
    "language of the question; if the question is Arabic or Arabic written in "
    "Latin letters, answer in Egyptian Arabic using Arabic letters."
)

# A few worked examples: a small local model copies the tone and the language
# far more reliably from examples than from the instructions above.
def _shots(*pairs):
    out = []
    for q, answer, say in pairs:
        out.append({"role": "user", "content": q})
        out.append({"role": "assistant", "content": json.dumps({"answer": answer, "say": say}, ensure_ascii=False)})
    return out


EXAMPLES = _shots(
    ("هو انت حلو؟", "yes", "أيوه طبعًا، أنا حلو أوي!"),
    ("hoa anta shater?", "yes", "أيوه، أنا شاطر جدًا!"),
    ("انت وحش؟", "no", "لأ خالص، أنا زي الفل!"),
    ("Is fire cold?", "no", "No, fire is hot!"),
)

ANSWER_SCHEMA = {
    "type": "object",
    "properties": {
        "answer": {"type": "string", "enum": ["yes", "no"]},
        "say": {"type": "string"},
    },
    "required": ["answer", "say"],
}

_local = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # never proxy localhost


class LocalAI:
    """A model served on this machine by Ollama (http://localhost:11434)."""

    def __init__(self, cfg):
        self.url = cfg["url"].rstrip("/")
        self.wanted = cfg.get("model", "")
        self.online = False
        self.models = []
        self.model = ""

    def _http(self, path, body=None, timeout=5):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data,
                                     headers={"Content-Type": "application/json"})
        with _local.open(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def refresh(self):
        try:
            tags = self._http("/api/tags")["models"]
        except Exception:                       # noqa: BLE001 - not running, that is a normal state
            self.online, self.models, self.model = False, [], ""
            return
        self.online = True
        self.models = [m["name"] for m in tags]
        if self.wanted in self.models:
            self.model = self.wanted
        else:
            # Text-only models first (a vision model is slower for this), then the smallest.
            def rank(m):
                caps = m.get("capabilities") or []
                return ("vision" in caps or "embedding" in caps, m.get("size", 0))
            self.model = min(tags, key=rank)["name"] if tags else ""

    def ask(self, question):
        if not self.online or not self.model:
            self.refresh()
        if not self.online:
            raise RuntimeError("the local model server is not running at %s (start Ollama)" % self.url)
        if not self.model:
            raise RuntimeError("Ollama has no models yet (try: ollama pull llama3)")
        t0 = time.time()
        reply = self._http("/api/chat", {
            "model": self.model,
            "stream": False,
            "format": ANSWER_SCHEMA,
            "options": {"temperature": 0.3},
            "messages": [{"role": "system", "content": SYSTEM_PROMPT}] + EXAMPLES +
                        [{"role": "user", "content": question}],
        }, timeout=180)                         # the first question also loads the model
        out = json.loads(reply["message"]["content"])
        answer = str(out.get("answer", "")).strip().lower()
        if answer not in ("yes", "no"):
            raise RuntimeError("the model did not answer yes or no: %r" % out)
        return {"answer": answer, "say": str(out.get("say", "")).strip(),
                "model": self.model, "seconds": round(time.time() - t0, 1)}

    def snapshot(self):
        return {"online": self.online, "model": self.model, "models": self.models, "url": self.url}


# --------------------------------------------------------------------------
# speech to text
# --------------------------------------------------------------------------

class SpeechError(Exception):
    pass


MAX_AUDIO = 12 * 1024 * 1024        # bytes; a minute of browser audio is well under 1 MB


class Speech:
    """Microphone recording -> text, with Whisper running on this machine.

    Optional. It needs `openai-whisper` importable by the Python that runs this
    file, `ffmpeg`, and a model already in ~/.cache/whisper. It never downloads
    anything by itself: with no model on disk it reports why and stays off, and
    the rest of the app works as before.
    """

    LANGS = {"": None, "auto": None, "ar": "ar", "en": "en"}

    def __init__(self, cfg, enabled=True):
        self.name = cfg.get("model", "medium")
        self.default_lang = cfg.get("language", "")
        self.state = "loading" if enabled else "off"       # loading | ready | unavailable | off
        self.error = "" if enabled else "turned off (--no-speech)"
        self.model = None
        self.np = None
        self.ffmpeg = None
        self.lock = threading.Lock()                        # one transcription at a time

    def start(self):
        if self.state == "loading":
            threading.Thread(target=self._load, daemon=True).start()

    def _fail(self, msg):
        self.state, self.error = "unavailable", msg

    def _load(self):
        try:
            import numpy
            import whisper
        except Exception as e:                  # noqa: BLE001 - missing or broken install, same outcome
            return self._fail("Whisper is not installed for this Python (pip install openai-whisper): %s" % e)
        self.ffmpeg = shutil.which("ffmpeg") or next(
            (f for f in ("/opt/homebrew/bin/ffmpeg", "/usr/local/bin/ffmpeg") if os.path.exists(f)), None)
        if not self.ffmpeg:
            return self._fail("ffmpeg was not found (brew install ffmpeg)")
        cache = Path(os.getenv("XDG_CACHE_HOME") or Path.home() / ".cache") / "whisper" / (self.name + ".pt")
        if not cache.exists():
            return self._fail("the Whisper model '%s' is not on this machine yet. With internet, run once: "
                              "python3 -c \"import whisper; whisper.load_model('%s')\"" % (self.name, self.name))
        try:
            self.model = whisper.load_model(self.name)
        except Exception as e:                  # noqa: BLE001
            return self._fail("could not load the Whisper model '%s': %s" % (self.name, e))
        self.np = numpy
        self.state, self.error = "ready", ""

    def transcribe(self, data, lang=""):
        if self.state != "ready":
            raise SpeechError(self.error or "the speech model is still loading, try again in a few seconds")
        lang = (lang or self.default_lang or "").lower()
        if lang not in self.LANGS:
            raise BadRequest("lang must be auto, ar or en")
        np = self.np
        # Browsers record webm/opus or mp4/aac. ffmpeg turns either into what
        # Whisper wants: 16 kHz, mono, raw 16-bit samples. A real file, not a
        # pipe, because mp4 cannot be read from a pipe.
        with tempfile.NamedTemporaryFile(suffix=".audio") as f:
            f.write(data)
            f.flush()
            try:
                dec = subprocess.run([self.ffmpeg, "-nostdin", "-loglevel", "error", "-i", f.name,
                                      "-f", "s16le", "-ac", "1", "-ar", "16000", "pipe:1"],
                                     capture_output=True, timeout=60)
            except subprocess.TimeoutExpired:
                raise BadRequest("the recording took too long to decode") from None
        if dec.returncode or not dec.stdout:
            why = (dec.stderr.decode(errors="replace").strip().splitlines() or ["no audio in it"])[-1]
            raise BadRequest("could not read the recording: %s" % why[:200])
        audio = np.frombuffer(dec.stdout, np.int16).astype(np.float32) / 32768.0
        seconds = len(audio) / 16000
        if seconds < 0.4:
            raise BadRequest("the recording is too short")
        if seconds > 60:
            raise BadRequest("the recording is longer than a minute")
        out = {"text": "", "language": "", "audio_seconds": round(seconds, 1), "seconds": 0.0, "model": self.name}
        # Whisper invents a sentence when it is given silence, so do not ask it.
        if float(np.sqrt(np.mean(audio ** 2))) < 0.002:
            return out
        t0 = time.time()
        with self.lock:
            r = self.model.transcribe(audio, language=self.LANGS[lang], fp16=False, temperature=0,
                                      condition_on_previous_text=False)
        out["seconds"] = round(time.time() - t0, 1)
        out["language"] = r.get("language", "")
        segs = r.get("segments") or []
        if any(sg.get("no_speech_prob", 0) < 0.6 for sg in segs):      # same reason: drop "no speech" guesses
            out["text"] = r["text"].strip()
        return out

    def snapshot(self):
        return {"state": self.state, "model": self.name, "error": self.error}


# --------------------------------------------------------------------------
# web server
# --------------------------------------------------------------------------

def number(body, key, lo, hi, kind=float):
    try:
        v = kind(body[key])
    except (KeyError, TypeError, ValueError):
        raise BadRequest("%r must be a number" % key) from None
    if not lo <= v <= hi:
        raise BadRequest("%r must be between %s and %s" % (key, lo, hi))
    return v


class Handler(BaseHTTPRequestHandler):
    ctl = None      # set in main()
    ai = None
    speech = None
    server_version = "ArmStudio/1.0"

    def log_message(self, fmt, *args):      # one quiet line per API call that changes something
        if self.command == "POST":
            print("%s %s" % (time.strftime("%H:%M:%S"), fmt % args))

    def _send(self, code, payload, ctype="application/json"):
        body = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _status(self):
        c = self.ctl
        return {"arm": c.snapshot(), "ai": self.ai.snapshot(), "speech": self.speech.snapshot(),
                "kin": c.kin_snapshot(), "joints": JOINTS,
                "home": c.cfg["home"], "gestures": c.cfg["gestures"]}

    def do_GET(self):
        route = self.path.split("?", 1)[0]
        if route in ("/", "/index.html"):
            self._send(200, INDEX.read_bytes(), "text/html; charset=utf-8")
        elif route == "/api/status":
            self._send(200, self._status())
        else:
            self._send(404, {"error": "not found"})

    def _transcribe(self, ctype):
        if not ctype.startswith("audio/"):
            return self._send(415, {"error": "send the recording as the body, Content-Type audio/*"})
        n = int(self.headers.get("Content-Length") or 0)
        if not 0 < n <= MAX_AUDIO:
            return self._send(413, {"error": "the recording is empty or too large"})
        data = self.rfile.read(n)
        lang = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query).get("lang", [""])[0]
        try:
            out = self.speech.transcribe(data, lang)
        except BadRequest as e:
            return self._send(400, {"error": str(e)})
        except SpeechError as e:
            return self._send(503, {"error": str(e)})
        self._send(200, out)

    def do_POST(self):
        ctype = self.headers.get("Content-Type") or ""
        if self.path.split("?", 1)[0] == "/api/transcribe":
            return self._transcribe(ctype)
        # Only JSON bodies (or audio, above): a web page from another site
        # cannot send those without a preflight we never answer, so it cannot
        # move the arm.
        if "application/json" not in ctype:
            return self._send(415, {"error": "send JSON (Content-Type: application/json)"})
        try:
            raw = self.rfile.read(int(self.headers.get("Content-Length") or 0))
            body = json.loads(raw or b"{}")
            if not isinstance(body, dict):
                raise ValueError
        except ValueError:
            return self._send(400, {"error": "body is not a JSON object"})
        try:
            out = self._route(self.path.split("?", 1)[0], body)
        except BadRequest as e:
            return self._send(400, {"error": str(e)})
        except kin.Unreachable as e:
            return self._send(422, {"error": str(e)})
        except Busy as e:
            return self._send(409, {"error": "the arm is busy (%s), try again in a moment" % e})
        except ArmOffline as e:
            return self._send(503, {"error": "arm offline: %s" % e})
        except ArmError as e:
            return self._send(502, {"error": str(e)})
        if out is None:
            return self._send(404, {"error": "not found"})
        out.update(self._status())
        self._send(200, out)

    def _route(self, route, body):
        c = self.ctl
        if route == "/api/move":
            c.move(number(body, "j", 0, 5, int), number(body, "a", 0, 180))
        elif route == "/api/pose":
            angles = body.get("angles")
            if not isinstance(angles, list) or len(angles) != 6:
                raise BadRequest("'angles' must be a list of 6 values (null = leave alone)")
            c.pose([None if a is None else number({"a": a}, "a", 0, 180) for a in angles])
        elif route == "/api/home":
            c.home()
        elif route == "/api/home/save":
            c.save_home()
        elif route == "/api/release":
            c.release()
        elif route == "/api/speed":
            c.speed(number(body, "v", 5, 180, int))
        elif route == "/api/gesture":
            c.gesture(str(body.get("name", "")))
        elif route == "/api/ik":
            x, y, z = (number(body, k, -60, 60) for k in ("x", "y", "z"))
            pitch = number({"pitch": body.get("pitch", 0)}, "pitch", -180, 180)
            roll = number({"roll": body.get("roll", 0)}, "roll", -90, 90)
            model = body.get("model", "full")
            if model not in ("full", "3dof"):
                raise BadRequest("model must be full or 3dof")
            return {"solution": c.ik(x, y, z, pitch, roll, bool(body.get("dry")), model)}
        elif route == "/api/calibrate":
            c.calibrate(body)
        elif route == "/api/ask":
            q = str(body.get("question", "")).strip()
            if not q:
                raise BadRequest("'question' is empty")
            try:
                out = self.ai.ask(q[:500])
            except (RuntimeError, urllib.error.URLError, OSError, ValueError, KeyError) as e:
                raise ArmError("local model: %s" % e) from e
            if body.get("act"):
                c.gesture(out["answer"])
                out["acted"] = True
            return out
        else:
            return None
        return {}


def monitor(ctl, ai):
    """Keeps the connection pills honest without slowing down any request."""
    n = 0
    while True:
        ctl.refresh()
        if n % 5 == 0:
            ai.refresh()
        n += 1
        time.sleep(2)


def main():
    p = argparse.ArgumentParser(description="Arm Studio: local control app for the ESP32 arm")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--lan", action="store_true", help="listen on every interface, not only this machine")
    p.add_argument("--sim", action="store_true", help="simulated arm, no hardware needed")
    p.add_argument("--arm", action="append", metavar="URL", help="arm address (repeatable), overrides the config")
    p.add_argument("--no-speech", action="store_true", help="do not load the speech-to-text model")
    p.add_argument("--config", type=Path, default=HERE / "app_config.json")
    args = p.parse_args()

    cfg = load_config(args.config)
    cal = cfg["kinematics"]["calibration"]
    if len(cal) != 5 or any(c.get("direction") not in (1, -1) or "offset" not in c for c in cal):
        raise SystemExit("%s: kinematics.calibration needs 5 entries like {\"offset\": 90, \"direction\": 1}"
                         % args.config)
    arm = SimArm() if args.sim else HttpArm(args.arm or cfg["arm_urls"])
    Handler.ctl = Controller(arm, cfg, args.config)
    Handler.ai = LocalAI(cfg["ai"])
    Handler.speech = Speech(cfg["speech"], enabled=not args.no_speech)
    Handler.speech.start()
    threading.Thread(target=monitor, args=(Handler.ctl, Handler.ai), daemon=True).start()

    host = "0.0.0.0" if args.lan else "127.0.0.1"
    srv = ThreadingHTTPServer((host, args.port), Handler)
    print("Arm Studio on http://localhost:%d  (arm: %s)" %
          (args.port, "simulation" if args.sim else ", ".join(arm.urls)), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")


if __name__ == "__main__":
    main()
