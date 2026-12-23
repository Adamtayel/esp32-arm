#!/usr/bin/env python3
"""A fake arm on HTTP, for testing the app with no hardware.

It answers the same routes as the firmware in ../main.py, one request at a
time like the real board, and waits as long as the real move would take
(times --scale). GET /_log returns every path it received.

    python3 fake_arm.py --port 8081 --scale 0.05
    python3 server.py --arm http://127.0.0.1:8081
"""

import argparse
import json
from http.server import BaseHTTPRequestHandler, HTTPServer

from armlink import ArmError, SimArm


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8081)
    p.add_argument("--scale", type=float, default=1.0, help="1 = real-life timing, 0.05 = 20x faster")
    args = p.parse_args()
    sim = SimArm(time_scale=args.scale)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/_log":
                data = sim.log
            else:
                try:
                    data = sim.get(self.path)
                except ArmError:
                    self.send_error(404)
                    return
            body = json.dumps(data).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

    print("fake arm on http://127.0.0.1:%d" % args.port, flush=True)
    HTTPServer(("127.0.0.1", args.port), H).serve_forever()     # single-threaded, like the board


if __name__ == "__main__":
    main()
