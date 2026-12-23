#!/usr/bin/env python3
"""End-to-end test: fake arm <- HTTP -> server.py <- HTTP -> this script.

    python3 test_app.py            # arm tests only
    python3 test_app.py --ai       # also asks the local model three questions
    python3 test_app.py --speech   # also transcribes speech (macOS: uses `say` and ffmpeg)

Starts both processes itself on free ports, prints PASS/FAIL per check, exits
non-zero if anything failed. Home is saved to a temp config, never to yours.
"""

import json
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
failed = []


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def call(base, path, body=None, timeout=200):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, headers={"Content-Type": "application/json"})
    try:
        with opener.open(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode() or "{}")


def post_audio(base, data, ctype, query=""):
    req = urllib.request.Request(base + "/api/transcribe" + query, data=data, headers={"Content-Type": ctype})
    try:
        with opener.open(req, timeout=200) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode() or "{}")


def check(name, ok, detail=""):
    print("%s  %s%s" % ("PASS" if ok else "FAIL", name, ("   " + str(detail)) if detail else ""))
    if not ok:
        failed.append(name)


def wait_up(base, path):
    for _ in range(50):
        try:
            call(base, path, timeout=1)
            return
        except Exception:               # noqa: BLE001
            time.sleep(0.1)
    raise SystemExit("did not start: " + base)


def main():
    arm_port, app_port = free_port(), free_port()
    arm, app = "http://127.0.0.1:%d" % arm_port, "http://127.0.0.1:%d" % app_port
    cfg = Path(tempfile.mkdtemp()) / "app_config.json"
    procs = [
        subprocess.Popen([sys.executable, str(HERE / "fake_arm.py"), "--port", str(arm_port), "--scale", "0.05"],
                         stdout=subprocess.DEVNULL),
        subprocess.Popen([sys.executable, str(HERE / "server.py"), "--port", str(app_port), "--arm", arm,
                          "--config", str(cfg)] + ([] if "--speech" in sys.argv else ["--no-speech"]),
                         stdout=subprocess.DEVNULL),
    ]
    try:
        wait_up(arm, "/state")
        wait_up(app, "/api/status")
        time.sleep(2.5)                 # one monitor tick, so the app has seen the arm

        _, st = call(app, "/api/status")
        check("status: arm online over wifi link", st["arm"]["online"] and st["arm"]["mode"] == "wifi", st["arm"]["url"])
        check("status: nothing commanded yet", st["arm"]["state"]["angle"] == [None] * 6)

        code, r = call(app, "/api/move", {"j": 1, "a": 120})
        check("move: shoulder to 120", code == 200 and r["arm"]["state"]["angle"][1] == 120, r["arm"]["state"]["angle"])
        check("move: shoulder keeps holding", r["arm"]["state"]["powered"][1] is True)

        code, r = call(app, "/api/move", {"j": 0, "a": 60})
        check("move: base goes limp after (low power)", r["arm"]["state"]["angle"][0] == 60 and r["arm"]["state"]["powered"][0] is False)

        code, r = call(app, "/api/move", {"j": 9, "a": 10})
        check("move: bad joint is refused", code == 400, r.get("error"))
        code, r = call(app, "/api/move", {"j": 1, "a": 400})
        check("move: bad angle is refused", code == 400, r.get("error"))

        code, r = call(app, "/api/home", {})
        check("home: default is all 90", code == 200 and r["arm"]["state"]["angle"] == [90] * 6, r["arm"]["state"]["angle"])

        call(app, "/api/pose", {"angles": [70, 100, 110, 95, None, 40]})
        code, r = call(app, "/api/home/save", {})
        check("save home: current pose stored", r["home"] == [70, 100, 110, 95, 90, 40], r["home"])
        check("save home: written to the config file", json.loads(cfg.read_text())["home"] == [70, 100, 110, 95, 90, 40])
        call(app, "/api/pose", {"angles": [90, 90, 90, 90, 90, 90]})
        code, r = call(app, "/api/home", {})
        check("home: goes to the saved pose", r["arm"]["state"]["angle"] == [70, 100, 110, 95, 90, 40], r["arm"]["state"]["angle"])

        # ---- gestures: check the exact requests the arm received
        opener.open(arm + "/state")
        before = len(json.loads(opener.open(arm + "/_log").read()))
        code, r = call(app, "/api/gesture", {"name": "yes"})
        log = [p for p in json.loads(opener.open(arm + "/_log").read())[before:] if p != "/state" and p != "/_log"]
        want = ["/speed?v=70", "/move?j=3&a=120", "/move?j=3&a=70", "/move?j=3&a=120", "/move?j=3&a=70",
                "/move?j=3&a=95", "/speed?v=20"]
        check("yes: nods the wrist pitch twice and returns", code == 200 and log == want, log)
        check("yes: speed restored", r["arm"]["state"]["speed"] == 20 and r["arm"]["state"]["angle"][3] == 95)

        before = len(json.loads(opener.open(arm + "/_log").read()))
        code, r = call(app, "/api/gesture", {"name": "no"})
        log = [p for p in json.loads(opener.open(arm + "/_log").read())[before:] if p != "/state" and p != "/_log"]
        want = ["/speed?v=70", "/move?j=0&a=100", "/move?j=0&a=40", "/move?j=0&a=100", "/move?j=0&a=40",
                "/move?j=0&a=70", "/speed?v=20"]
        check("no: shakes the base twice and returns", code == 200 and log == want, log)

        # near a limit the swing must stay inside 0..180
        call(app, "/api/move", {"j": 0, "a": 175})
        before = len(json.loads(opener.open(arm + "/_log").read()))
        call(app, "/api/gesture", {"name": "no"})
        log = [p for p in json.loads(opener.open(arm + "/_log").read())[before:] if p.startswith("/move")]
        check("no: near the limit, swing stays in range and returns to 175",
              log == ["/move?j=0&a=180", "/move?j=0&a=120", "/move?j=0&a=180", "/move?j=0&a=120", "/move?j=0&a=175"], log)

        code, r = call(app, "/api/gesture", {"name": "maybe"})
        check("gesture: unknown name is refused", code == 400, r.get("error"))

        # ---- busy: a second command during a long move gets 409, not a queue
        call(app, "/api/speed", {"v": 5})
        call(app, "/api/move", {"j": 1, "a": 0})
        slow = threading.Thread(target=call, args=(app, "/api/move", {"j": 1, "a": 180}))   # 180 deg at 5 deg/s, x0.05 = 1.8 s
        slow.start()
        time.sleep(0.5)
        code, r = call(app, "/api/gesture", {"name": "yes"})
        check("busy: command during a move gets 409", code == 409, r.get("error"))
        _, st = call(app, "/api/status")
        check("busy: status shows the job and its target", st["arm"]["busy"] == "move" and st["arm"]["target"][1] == 180, st["arm"]["busy"])
        slow.join()
        _, st = call(app, "/api/status")
        check("busy: cleared when the move ends", st["arm"]["busy"] is None and st["arm"]["state"]["angle"][1] == 180)

        code, r = call(app, "/api/release", {})
        check("release: every joint limp", code == 200 and not any(r["arm"]["state"]["powered"]))

        req = urllib.request.Request(app + "/api/release", data=b"{}", headers={"Content-Type": "text/plain"})
        try:
            opener.open(req)
            code = 200
        except urllib.error.HTTPError as e:
            code = e.code
        check("security: non-JSON POST is refused", code == 415)

        # ---- microphone endpoint
        code, r = post_audio(app, b"x" * 2000, "text/plain")
        check("speech: non-audio upload is refused", code == 415, r.get("error"))
        if "--speech" not in sys.argv:
            code, r = post_audio(app, b"x" * 2000, "audio/webm")
            check("speech: off gives 503, not a crash", code == 503 and st["speech"]["state"] == "off", r.get("error"))
        else:
            for _ in range(120):
                _, st = call(app, "/api/status")
                if st["speech"]["state"] != "loading":
                    break
                time.sleep(0.5)
            check("speech: model loaded", st["speech"]["state"] == "ready", st["speech"])
            tmp = Path(tempfile.mkdtemp())
            ff = shutil.which("ffmpeg") or "/opt/homebrew/bin/ffmpeg"
            subprocess.run(["say", "-v", "Samantha", "-o", str(tmp / "en.aiff"), "Are you a nice robot?"], check=True)
            subprocess.run([ff, "-nostdin", "-loglevel", "error", "-y", "-i", str(tmp / "en.aiff"),
                            "-c:a", "libopus", str(tmp / "en.webm")], check=True)       # what Chrome records
            subprocess.run([ff, "-nostdin", "-loglevel", "error", "-y", "-i", str(tmp / "en.aiff"),
                            "-c:a", "aac", str(tmp / "en.m4a")], check=True)            # what Safari records
            subprocess.run([ff, "-nostdin", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "anullsrc=r=16000:cl=mono",
                            "-t", "2", "-c:a", "libopus", str(tmp / "quiet.webm")], check=True)
            code, r = post_audio(app, (tmp / "en.webm").read_bytes(), "audio/webm;codecs=opus", "?lang=en")
            check("speech: webm clip -> text", code == 200 and "nice robot" in r.get("text", "").lower(), r)
            code, r = post_audio(app, (tmp / "en.m4a").read_bytes(), "audio/mp4")
            check("speech: mp4 clip, language detected", code == 200 and r.get("language") == "en" and "robot" in r.get("text", "").lower(), r)
            code, r = post_audio(app, (tmp / "quiet.webm").read_bytes(), "audio/webm")
            check("speech: silence gives empty text, no invented words", code == 200 and r.get("text") == "", r)
            code, r = post_audio(app, b"this is not audio at all" * 100, "audio/webm")
            check("speech: garbage is refused", code == 400, r.get("error"))
            code, r = post_audio(app, (tmp / "en.webm").read_bytes(), "audio/webm", "?lang=fr")
            check("speech: unknown language is refused", code == 400, r.get("error"))

        # ---- arm goes away
        procs[0].terminate()
        procs[0].wait()
        code, r = call(app, "/api/home", {})
        check("offline: command fails with 503", code == 503, r.get("error", "")[:60])
        _, st = call(app, "/api/status")
        check("offline: status says so", st["arm"]["online"] is False)

        if "--ai" in sys.argv:
            _, st = call(app, "/api/status")
            if not st["ai"]["online"]:
                time.sleep(3)
                _, st = call(app, "/api/status")
            check("ai: local model server found", st["ai"]["online"], st["ai"]["model"])
            for q, want in (("Are you a nice robot?", "yes"), ("Is the sun cold?", "no"), ("هو انت حلو؟", "yes")):
                code, r = call(app, "/api/ask", {"question": q})
                check("ai: %s -> %s" % (q, want), code == 200 and r.get("answer") == want,
                      "%s | %s | %ss" % (r.get("answer"), r.get("say"), r.get("seconds")) if code == 200 else r.get("error"))
    finally:
        for pr in procs:
            pr.terminate()

    print("\n%d failed" % len(failed) if failed else "\nall passed")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
