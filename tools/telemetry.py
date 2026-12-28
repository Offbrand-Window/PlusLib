#!/usr/bin/env python3
"""Serve a growing PlusLib CSV locally, or fit the host simulator's wheel gains and response time."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import math
from pathlib import Path
import re

def fit(path, width):
    # Forward distance and unwrapped clockwise turn exclude absolute pose corrections.
    rows = []
    for line in path.read_text(errors="replace").splitlines():
        fields = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", line).strip().split(",")
        if len(fields) != 18:
            continue
        try:
            r = [float(x) for x in fields]
        except ValueError:
            continue
        if all(map(math.isfinite, r[:9])) and abs(r[7]) <= 127 and abs(r[8]) <= 127:
            rows.append(r)
    trials = []
    for a, b in zip(rows, rows[1:]):
        dt = ((b[0] - a[0]) % 2**32) / 1000
        if a[1] != b[1] or not .005 <= dt <= .06:
            trials.append(None)
            continue
        v = (b[5] - a[5]) / dt
        w = math.radians(b[6] - a[6]) / dt
        trials.append((dt, math.trunc(a[7]), math.trunc(a[8]), v + w*width/2, v - w*width/2))
    if sum(t is not None for t in trials) < 30:
        raise ValueError("Need at least 30 complete command intervals")

    def evaluate(lag):
        x = [0., 0.]
        xx, xy, yy = [0., 0.], [0., 0.], [0., 0.]
        for row in trials:
            if not row:
                x = [0., 0.]
                continue
            alpha = 1. - math.exp(-row[0]/lag) if lag else 1.
            for j in (0, 1):
                x[j] += alpha*(row[j+1]*52/127 - x[j])
                y = row[j+3]
                xx[j] += x[j]*x[j]
                xy[j] += x[j]*y
                yy[j] += y*y
        if min(xx) < 1:
            raise ValueError("Both wheels must be driven")
        gains = [xy[j]/xx[j] for j in (0, 1)]
        sse = sum(yy[j]-xy[j]*gains[j] for j in (0, 1))
        return sse, lag, *gains
    error, lag, left, right = min(evaluate(ms/1000) for ms in range(251))
    if not all(.1 < g < 5 for g in (left,right)):
        raise ValueError("Implausible gains. Check wheel signs, track width and log timing")
    intervals = sum(t is not None for t in trials)
    return lag, left, right, math.sqrt(max(0, error)/(2*intervals))

def serve(path, port):
    page = Path(__file__).with_name("replay.html").read_bytes()
    class Viewer(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                data, mime = page, "text/html"
            elif self.path == "/run.csv":
                if path.exists():
                    with path.open("rb") as f:
                        # Bound live polling even on a season-long log.
                        f.seek(max(0, path.stat().st_size-1000000))
                        if f.tell():
                            f.readline()
                        data = f.read(1000000)
                        data = data[:data.rfind(b"\n")+1]
                else:
                    data = b""
                mime = "text/plain"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime+"; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control","no-store")
            self.end_headers()
            self.wfile.write(data)
        def log_message(self, *args):
            pass
    with ThreadingHTTPServer(("127.0.0.1",port),Viewer) as http:
        print(f"Open http://127.0.0.1:{port}/ and choose Live. Ctrl+C stops the viewer.",flush=True)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            pass

if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--fit", type=Path, help="write a simulator profile instead of serving")
    parser.add_argument("--width", type=float, help="measured track width in inches for fitting")
    args = parser.parse_args()
    if args.fit:
        if not args.width or not 0 < args.width < 100 or args.csv.resolve()==args.fit.resolve():
            parser.error("Provide --width in inches and a separate output path")
        try:
            delay, gl, gr, rms = fit(args.csv,args.width)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        args.fit.write_text(f"{delay:.6f} {gl:.6f} {gr:.6f} {args.width:.6f}\n")
        print(f"Lag {delay*1000:.0f} ms, L/R gains {gl:.4f}, {gr:.4f}, wheel RMS error {rms:.3f} in/s")
    else:
        serve(args.csv,args.port)
