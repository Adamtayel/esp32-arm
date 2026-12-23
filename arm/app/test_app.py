#!/usr/bin/env python3
"""End-to-end test: fake arm <- HTTP -> server.py <- HTTP -> this script.

    python3 test_app.py            # arm tests only
    python3 test_app.py --ai       # also asks the local model three questions
    python3 test_app.py --speech   # also transcribes speech (macOS: uses `say` and ffmpeg)

Starts both processes itself on free ports, prints PASS/FAIL per check, exits
non-zero if anything failed. Home is saved to a temp config, never to yours.
"""

import json
import math
import random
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
sys.path.insert(0, str(HERE))
import kin  # noqa: E402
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


def test_kinematics():
    """The maths on its own, no arm and no server."""
    rng, worst, n = random.Random(7), 0.0, 0
    for _ in range(5000):
        th = [rng.uniform(-90, 90), rng.uniform(0, 180), rng.uniform(-170, 170), rng.uniform(-90, 90), 0]
        p = kin.fk(th)
        for side in ("up", "down"):
            try:
                q = kin.fk(kin.ik(p["x"], p["y"], p["z"], p["pitch"], 0, elbow=side))
            except kin.Unreachable:
                continue
            worst = max(worst, math.dist((p["x"], p["y"], p["z"]), (q["x"], q["y"], q["z"])), abs(q["pitch"] - p["pitch"]))
            n += 1
    check("kin: IK then FK returns the target (%d random poses)" % n, n > 5000 and worst < 1e-9, "worst error %.1e cm" % worst)

    worst3, n3 = 0.0, 0
    for wrist in (0.0, -30.0, 45.0, 90.0):              # the 3-DoF model, for several fixed wrist angles
        for _ in range(1500):
            th = [rng.uniform(-90, 90), rng.uniform(0, 180), rng.uniform(-170, 170), wrist, 0]
            p = kin.fk(th)
            for side in ("up", "down"):
                try:
                    t = kin.ik3(p["x"], p["y"], p["z"], wrist=wrist, elbow=side)
                except kin.Unreachable:
                    continue
                q = kin.fk(t + [wrist, 0])
                worst3 = max(worst3, math.dist((p["x"], p["y"], p["z"]), (q["x"], q["y"], q["z"])))
                n3 += 1
    check("kin 3-DoF: IK then FK returns the target (%d random poses)" % n3, n3 > 6000 and worst3 < 1e-9,
          "worst error %.1e cm" % worst3)
    s3 = kin.solve3(18, 0, 12, kin.DEFAULT_CAL)
    check("kin 3-DoF: only three joints are solved, the wrist stays at its constants",
          s3["model"] == "3dof" and s3["theta"] == [0.0, 57.27, -67.58, 0.0, 0.0] and s3["servo"][3:] == [90.0, 90.0], s3["theta"])
    full = kin.solve(18, 0, 12, s3["tip"]["pitch"], 0, kin.DEFAULT_CAL)
    check("kin: the two models agree when the full one is given the 3-DoF pitch",
          all(abs(a - b) < 0.02 for a, b in zip(full["theta"], s3["theta"])), full["theta"])

    sol = kin.solve(18, 0, 12, 30, 0, kin.DEFAULT_CAL)
    check("kin: worked example from KINEMATICS.md", sol["theta"][:4] == [0.0, 53.32, -72.62, 49.3], sol["theta"])
    check("kin: servo angles are not clamped or truncated", sol["servo"] == [90.0, 126.7, 17.4, 139.3, 90.0], sol["servo"])

    def refuses(args, word, cal=kin.DEFAULT_CAL):
        try:
            return "no error, got %s" % kin.solve(*args, 0, cal)["servo"]
        except kin.Unreachable as e:
            return True if word in str(e) else str(e)
    check("kin: too far is refused", refuses((40, 0, 10, 0), "too far") is True, refuses((40, 0, 10, 0), "too far"))
    check("kin: too close is refused", refuses((1, 0, 5, 0), "too close") is True)
    check("kin: below the table is refused", refuses((14, 0, -3, -90), "below the table") is True)
    check("kin: servo out of range is refused, never clamped", refuses((15, 0, 10, 0), "outside 0 to 180") is True)

    cal = [dict(c) for c in kin.DEFAULT_CAL]
    kin.set_reference(cal, 2, 180)                      # "the elbow is straight when its servo reads 180"
    check("kin: set reference moves the offset", cal[2] == {"offset": 180.0, "direction": 1}, cal[2])
    check("kin: that calibration makes a near point reachable", refuses((15, 0, 10, 0), "x", cal) != True
          and kin.solve(15, 0, 10, 0, 0, cal)["servo"][2] == 79.9, kin.solve(15, 0, 10, 0, 0, cal)["servo"])
    before = kin.to_servo(kin.REFERENCE, cal)
    kin.flip(cal, 1)
    kin.flip(cal, 2)
    check("kin: flip reverses a joint but keeps its reference pose", kin.to_servo(kin.REFERENCE, cal) == before
          and cal[1]["direction"] == 1 and cal[2]["direction"] == -1, cal[1:3])
    back = kin.to_math(kin.to_servo([10, 50, -70, 20, 5], cal), cal)
    check("kin: servo <-> math angles round trip", all(abs(a - b) < 1e-9 for a, b in zip(back, [10, 50, -70, 20, 5])))


def test_demo():
    out = subprocess.run([sys.executable, str(HERE / "ik_demo.py")], capture_output=True, text=True)
    check("ik_demo.py: both models reported correct", out.returncode == 0 and out.stdout.count("->  correct") == 2,
          out.stdout.strip().splitlines()[-1] if out.stdout.strip() else out.stderr[-80:])


def main():
    test_kinematics()
    test_demo()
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

        code, r = call(app, "/api/calibrate", {"joint": 2, "action": "reference"})
        check("calibrate: a joint that never moved cannot be a reference", code == 400, r.get("error"))
        check("status: no tip position while joints are unknown", st["kin"]["tip"] is None)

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

        # ---- inverse kinematics through the API
        def arm_log():
            return [p for p in json.loads(opener.open(arm + "/_log").read()) if p not in ("/state", "/_log")]
        before = len(arm_log())
        code, r = call(app, "/api/ik", {"x": 18, "y": 0, "z": 12, "pitch": 30, "dry": True})
        check("ik: dry run gives the angles and sends nothing", code == 200 and len(arm_log()) == before
              and r["solution"]["servo"] == [90.0, 126.7, 17.4, 139.3, 90.0], r.get("solution", r))
        code, r = call(app, "/api/ik", {"x": 18, "y": 0, "z": 12, "pitch": 30})
        check("ik: the arm gets one pose request with unrounded angles",
              code == 200 and arm_log()[before:] == ["/pose?b=90&s=126.7&e=17.4&wp=139.3&wr=90"], arm_log()[before:])
        tip = r["kin"]["tip"]
        check("ik: tip readout afterwards is the target", (tip["x"], tip["y"], tip["z"], tip["pitch"]) == (18.0, 0.0, 12.0, 30.0), tip)
        before = len(arm_log())
        code, r = call(app, "/api/ik", {"x": 15, "y": 0, "z": 10, "pitch": 0})
        check("ik: unreachable point gives 422 and moves nothing", code == 422 and len(arm_log()) == before, r.get("error", "")[:70])
        code, r = call(app, "/api/ik", {"x": 12, "y": 12, "z": 14, "pitch": 20})
        tip = r.get("kin", {}).get("tip") or {}
        check("ik: a point off to the side turns the base", code == 200 and r["solution"]["servo"][0] == 135.0
              and abs(tip["x"] - 12) <= 0.1 and abs(tip["y"] - 12) <= 0.1 and abs(tip["z"] - 14) <= 0.1, tip)
        before = len(arm_log())
        code, r = call(app, "/api/ik", {"x": 18, "y": 0, "z": 12, "model": "3dof", "pitch": 77})
        tip = r.get("kin", {}).get("tip") or {}
        check("ik 3-DoF: reaches the point with three joints, wrist at its constants, pitch ignored",
              code == 200 and arm_log()[before:] == ["/pose?b=90&s=122.7&e=22.4&wp=90&wr=90"]
              and (tip["x"], tip["y"], tip["z"]) == (18.0, 0.0, 12.0), arm_log()[before:])
        code, r = call(app, "/api/ik", {"x": 18, "y": 0, "z": 12, "model": "7dof"})
        check("ik: unknown model is refused", code == 400, r.get("error"))
        code, r = call(app, "/api/ik", {"x": "far", "y": 0, "z": 10})
        check("ik: bad input is refused", code == 400, r.get("error"))

        call(app, "/api/move", {"j": 2, "a": 180})
        code, r = call(app, "/api/calibrate", {"joint": 2, "action": "reference"})
        check("calibrate: elbow reference at servo 180", code == 200 and r["kin"]["calibration"][2] == {"offset": 180.0, "direction": 1},
              r.get("kin", {}).get("calibration", r))
        check("calibrate: saved to the config file", json.loads(cfg.read_text())["kinematics"]["calibration"][2]["offset"] == 180.0)
        code, r = call(app, "/api/ik", {"x": 15, "y": 0, "z": 10, "pitch": 0, "dry": True})
        check("calibrate: the point that was out of range is now reachable", code == 200 and r["solution"]["servo"][2] == 79.9, r.get("solution", r))
        code, r = call(app, "/api/calibrate", {"joint": 2, "action": "flip"})
        check("calibrate: flip", code == 200 and r["kin"]["calibration"][2] == {"offset": 180.0, "direction": -1})
        code, r = call(app, "/api/calibrate", {"action": "reset"})
        check("calibrate: reset to the default guess", code == 200 and r["kin"]["calibration"][2] == {"offset": 90.0, "direction": 1})
        code, r = call(app, "/api/calibrate", {"joint": 2, "action": "wiggle"})
        check("calibrate: unknown action is refused", code == 400, r.get("error"))
        call(app, "/api/home", {})                       # back to the saved pose for the next checks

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
