"""Links to the arm: the real one over WiFi (HttpArm) and a simulated one (SimArm).

Both expose the same call, get(path, timeout) -> state dict, where path is one
of the firmware routes in ../main.py:

    /state  /move?j=&a=  /pose?b=&s=&e=&wp=&wr=&g=  /all90  /release  /speed?v=

and the state dict is {"angle": [6], "powered": [6], "speed": n}.
An angle of None means the joint was never commanded, so its real position is
unknown.
"""

import http.client
import json
import time
import urllib.error
import urllib.request

JOINTS = ["Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper"]
POSE_KEYS = ["b", "s", "e", "wp", "wr", "g"]      # same order as JOINTS
AUTO_RELEASE = {0, 3, 4, 5}                       # firmware LOW_POWER: these go limp after a move


class ArmOffline(Exception):
    """The arm did not answer at all (not on the same network, or powered off)."""


class ArmError(Exception):
    """The arm answered, but not with a usable reply."""


# The arm sits on a private network, so never send its traffic through a proxy.
_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _fetch_json(url, timeout):
    req = urllib.request.Request(url, headers={"User-Agent": "arm-studio"})
    with _opener.open(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


class HttpArm:
    """The real arm. Tries each base URL until one answers, then sticks to it."""

    kind = "wifi"

    def __init__(self, urls, probe_timeout=2.5):
        self.urls = [u.rstrip("/") for u in urls]
        self.url = None
        self.probe_timeout = probe_timeout

    def _probe(self):
        last = None
        for u in self.urls:
            try:
                _fetch_json(u + "/state", self.probe_timeout)
                self.url = u
                return
            except Exception as e:          # noqa: BLE001 - any failure means "try the next one"
                last = e
        raise ArmOffline("no answer from %s (%s)" % (" or ".join(self.urls), last))

    def get(self, path, timeout=10):
        if self.url is None:
            self._probe()
        try:
            return _fetch_json(self.url + path, timeout)
        except (http.client.HTTPException, ValueError) as e:
            # Connection was made but the reply was empty or not JSON: the
            # firmware closes the socket like this when a request is malformed.
            raise ArmError("the arm rejected %s (%s)" % (path, e)) from e
        except urllib.error.HTTPError as e:
            raise ArmError("the arm answered %s to %s" % (e.code, path)) from e
        except (urllib.error.URLError, OSError) as e:
            self.url = None
            raise ArmOffline("lost the arm (%s)" % e) from e


class SimArm:
    """A stand-in that behaves like the firmware, timing included.

    Used by `server.py --sim` (try the app with no arm) and by fake_arm.py
    (the tests). time_scale < 1 makes the moves faster than real life.
    """

    kind = "sim"
    url = "simulation"

    def __init__(self, time_scale=1.0, low_power=True):
        self.angle = [None] * 6
        self.powered = [False] * 6
        self.speed = 20
        self.low_power = low_power
        self.time_scale = time_scale
        self.log = []                       # every path received, for the tests

    def state(self):
        return {
            "angle": [None if a is None else round(a) for a in self.angle],
            "powered": list(self.powered),
            "speed": self.speed,
        }

    def get(self, path, timeout=None):
        self.log.append(path)
        route, _, qs = path.partition("?")
        q = dict(kv.split("=", 1) for kv in qs.split("&") if "=" in kv)
        try:
            if route == "/move":
                self._move({int(q["j"]): float(q["a"])})
            elif route == "/pose":
                t = {i: float(q[k]) for i, k in enumerate(POSE_KEYS) if k in q}
                if t:
                    self._move(t)
            elif route == "/all90":
                self._move({i: 90.0 for i in range(6)})
            elif route == "/release":
                self.powered = [False] * 6
            elif route == "/speed":
                self.speed = max(5, min(180, int(q["v"])))
            elif route != "/state":
                raise ArmError("unknown route %s" % route)
        except (KeyError, ValueError, IndexError) as e:
            raise ArmError("bad request %s (%s)" % (path, e)) from e
        return self.state()

    def _move(self, targets):
        if self.low_power and len(targets) > 1:     # one joint after another
            for i in sorted(targets):
                self._move({i: targets[i]})
            return
        span = 0.0
        for i in list(targets):
            if not 0 <= i <= 5:
                raise IndexError(i)
            targets[i] = max(0.0, min(180.0, targets[i]))
            if self.angle[i] is None:               # first command: jumps straight there
                self.angle[i] = targets[i]
            span = max(span, abs(targets[i] - self.angle[i]))
            self.powered[i] = True
        time.sleep(span / self.speed * self.time_scale)
        for i, a in targets.items():
            self.angle[i] = a
            if self.low_power and i in AUTO_RELEASE:
                self.powered[i] = False
