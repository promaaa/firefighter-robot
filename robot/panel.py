"""Test panel in a web browser: the robot camera with its fire boxes, and the pump on or off.

    python robot/panel.py                                  robot board: camera and pump of config.toml
    python robot/panel.py --mock --source video:FILE       laptop: mock pump pin, a video instead of the camera

Then open http://<board address>:8080 (the MacBook launcher robot/panel_mac/ does all of this).
Only one program can use the camera and the pump pin: stop robot/launch.py first.

The pump is only on or off. It switches off:
- with the OFF button, or any key in the page,
- when the page has asked nothing for LINK_S (closed tab, lost Wi-Fi),
- after config.toml [pump] max_spray_s, and through the other watchdogs of robot/pump.py,
- when the panel stops (Ctrl+C, closed terminal, lost ssh).
"Fire confirmed" uses the rule of aim/: confirm_frames boxes of at least min_conf within confirm_window.
Every frame and every event goes to robot/logs/panel-<time>.jsonl.

Detection tests: the page sets the model (every *_416x320 model in vision/models), a centre zoom (the detector
sees the centre of the image, enlarged) and the exposure. "Record" keeps TRIAL_S seconds: the raw camera images
(without zoom or boxes, for later tests of other models) go to robot/logs/trials-<time>/<n>_<label>_<distance>/,
and one result row to robot/logs/trials-<time>/trials.csv (also at /trials.csv).
"""
import argparse
import csv
import importlib.util
import io
import json
import signal
import subprocess
import sys
import threading
import re
import statistics
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import camera_node as cn
from pump import open_pump
from robot_config import CONF, ROOT, path

sys.path.insert(0, str(ROOT / "aim"))
from controller import ControllerConfig  # noqa: E402
from geometry import CONCEPTS  # noqa: E402

LINK_S = 1.0  # s without a request from the page: pump off
FONT = ImageFont.load_default(16)  # confidence labels on the boxes
CC = ControllerConfig()
MIN_CONF = CONCEPTS[CONF["robot"]["concept"]]["controller"]["min_conf"]
EXPOSURE = {  # v4l2 controls of the Linux 6.1 UVC driver (as robot/bench.py camera). Each also sets 60 Hz flicker (Korea), the camera default is 50 Hz
    "auto": ["-c", "auto_exposure=3"],
    "0.3ms": ["-c", "auto_exposure=1", "-c", "exposure_time_absolute=3"],  # real flames: checks whether the core still saturates at 1 ms
    "1ms": ["-c", "auto_exposure=1", "-c", "exposure_time_absolute=10"],  # 10 x 100 us
    "3ms": ["-c", "auto_exposure=1", "-c", "exposure_time_absolute=30"],
}
ZOOMS = (1, 2, 4, "spots")  # spots: the full image plus a 4x zoom on each of the 3 brightest small spots (vision/detector.py)
TRIAL_S = 10.0
TRIAL_FIELDS = ["n", "time", "label", "distance_m", "model", "zoom", "exposure", "frames", "fps", "found_pct",
                "confirmed_pct", "weak_pct", "conf_median", "width_px_median", "folder"]


def detector_module():
    spec = importlib.util.spec_from_file_location("fire_detector", ROOT / "vision" / "detector.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def models(npu):
    """{name: file} of the 416 x 320 models in vision/models: "robot" (the robot model), else the file prefix (p2bench, cam416)."""
    pat = "*fire_yolo11n_416x320_int8.rknn" if npu else "*fire_yolo11n_416x320.onnx"
    found = {(f.name.split("fire_yolo11n")[0].rstrip("_") or "robot"): f for f in sorted((ROOT / "vision" / "models").glob(pat))}
    return dict(sorted(found.items(), key=lambda kv: kv[0] != "robot"))  # the robot model first


def zoom(rgb, z):
    """Centre 1/z of the image, enlarged to the full size: a far flame gets z times more detector pixels."""
    if z in (1, "spots"):  # spots: the detector zooms itself
        return rgb
    h, w = rgb.shape[:2]
    y, x = (h - h // z) // 2, (w - w // z) // 2
    return np.asarray(Image.fromarray(rgb[y:y + h // z, x:x + w // z]).resize((w, h), Image.BILINEAR))


def summary(rows):
    """One result row from the frames of a trial: per frame (found, confirmed, weak box, best score, flame width in camera px)."""
    n = len(rows)
    found = [r for r in rows if r[0]]
    pct = lambda k: round(100 * sum(r[k] for r in rows) / max(n, 1))
    return dict(frames=n, found_pct=pct(0), confirmed_pct=pct(1), weak_pct=pct(2),
                conf_median=round(statistics.median(r[3] for r in found), 2) if found else "",
                width_px_median=round(statistics.median(r[4] for r in found), 1) if found else "")


def camera_device():
    """config.toml [camera] device, else the video node with the B0201 USB id (no udev symlink yet), else /dev/video0."""
    if Path(CONF["camera"]["device"]).exists():
        return CONF["camera"]["device"]
    for d in sorted(Path("/sys/class/video4linux").glob("video*")):
        usb = Path(f"{d}/device/..").resolve()
        if (usb / "idVendor").exists() and (d / "index").read_text().strip() == "0" \
                and ":".join((usb / k).read_text().strip() for k in ("idVendor", "idProduct")) == CONF["camera"]["usb"]:
            return f"/dev/{d.name}"
    return "/dev/video0"


class Panel:
    def __init__(self, a):
        self.a, self.lock, self.cond = a, threading.Lock(), threading.Condition()
        self.want, self.ping, self.t_on, self.running = False, time.monotonic(), 0.0, True
        self.jpeg, self.frames, self.seen, self.events = None, 0, deque(), deque(maxlen=8)
        self.det_info = dict(fps=0.0, boxes=0, best=None, width_px=None, confirmed=False, recent_pct=0)
        log_dir = path(CONF["launch"]["log_dir"])
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = f"{datetime.now():%Y%m%d-%H%M%S}"
        self.log = open(log_dir / f"panel-{stamp}.jsonl", "a", buffering=1)
        self.trial_dir = log_dir / f"trials-{stamp}"
        self.detector = detector_module()
        self.models = models(self.detector.NPU)
        self.model = "robot" if "robot" in self.models else next(iter(self.models), "robot")
        self.zoom, self.trial, self.trials = 1, None, []
        self.t0 = time.monotonic()
        self.device = None if a.source != "real" else camera_device()
        self.exposure = "camera default"
        self.pump_where = "mock pin" if a.mock else f"{CONF['pump']['chip']} line {CONF['pump']['line']}"
        try:
            self.pump = open_pump(a.mock, log=self.event)
        except Exception as e:  # noqa: BLE001  no pin (busy, no access, wrong chip): the camera test still runs
            self.pump = open_pump(True, log=self.event)
            self.pump_where = f"NOT CONNECTED: {self.pump_where}: {e!r}"
            self.event(f"pump {self.pump_where}")

    def write(self, **row):
        self.log.write(json.dumps(dict(rt=round(time.monotonic() - self.t0, 3), **row)) + "\n")

    def event(self, text):
        self.events.appendleft(f"{datetime.now():%H:%M:%S} {text}")
        self.write(event=text)
        print(text, flush=True)

    def set_pump(self, on):
        with self.lock:
            self.ping = time.monotonic()
            if on != self.want:
                self.want = on
                self.event(f"pump {'ON' if on else 'off'} (page)")

    def set_exposure(self, mode):
        if not self.device:
            return self.event(f"exposure {mode}: no camera (source {self.a.source})")
        try:
            r = subprocess.run(["v4l2-ctl", "-d", self.device, *EXPOSURE[mode], "-c", "power_line_frequency=2"], capture_output=True, text=True)
            err = "" if r.returncode == 0 else r.stderr.strip() or f"exit code {r.returncode}"
        except OSError as e:  # no v4l2-ctl (apt package v4l-utils)
            err = repr(e)
        if not err:
            self.exposure = mode
        self.event(f"exposure {mode}" + (f" failed: {err}" if err else ""))

    def set_model(self, name):
        if name in self.models and name != self.model and not self.trial:  # one setting per record
            self.model = name  # the camera loop loads it before its next frame
            self.event(f"model {name}")

    def set_zoom(self, z):
        if z in ZOOMS and z != self.zoom and not self.trial:
            self.zoom = z
            self.event("zoom on bright spots" if z == "spots" else f"zoom {z}x")

    def start_trial(self, label, distance):
        """Record the next TRIAL_S seconds. label: what is in front of the camera. distance: metres, or "" if not measured."""
        with self.lock:
            if self.trial:
                return
            n = len(self.trials) + 1
            safe = re.sub(r"[^A-Za-z0-9.-]+", "-", f"{label}_{distance}m").strip("-")[:60]
            folder = self.trial_dir / f"{n:02d}_{safe}"
            folder.mkdir(parents=True, exist_ok=True)
            self.trial = dict(n=n, time=f"{datetime.now():%H:%M:%S}", label=label, distance_m=distance, model=self.model,
                              zoom=self.zoom, exposure=self.exposure, folder=str(folder.relative_to(self.trial_dir.parent)),
                              dir=folder, t0=time.monotonic(), rows=[])
        self.event(f"record {n}: {label}, {distance or '?'} m, {self.model}, {'spots 4x' if self.zoom == 'spots' else f'zoom {self.zoom}x'}, exposure {self.exposure}")

    def trial_frame(self, rgb, row):
        """Camera loop: keep the raw image and the result of one frame, and end the trial after TRIAL_S."""
        t = self.trial
        if not t:
            return
        Image.fromarray(rgb).save(t["dir"] / f"{len(t['rows']):04d}.jpg", quality=92)
        t["rows"].append(row)
        if time.monotonic() - t["t0"] < TRIAL_S:
            return
        res = {k: t[k] for k in TRIAL_FIELDS if k in t}
        res.update(summary(t["rows"]), fps=round(len(t["rows"]) / (time.monotonic() - t["t0"]), 1))
        new = not (self.trial_dir / "trials.csv").exists()
        with open(self.trial_dir / "trials.csv", "a", newline="") as f:
            w = csv.DictWriter(f, TRIAL_FIELDS)
            if new:
                w.writeheader()
            w.writerow(res)
        with self.lock:
            self.trials.append(res)
            self.trial = None
        self.write(trial=res)
        self.event(f"record {res['n']}: found in {res['found_pct']} % of {res['frames']} images")

    def trials_csv(self):
        f = self.trial_dir / "trials.csv"
        return f.read_bytes() if f.exists() else (",".join(TRIAL_FIELDS) + "\n").encode()

    def pump_loop(self):
        """50 Hz: the pump gets the wanted state, which the link watchdog and the pump watchdogs can end."""
        while True:
            with self.lock:
                if not self.running:  # close() has released the pump pin
                    return
                now = time.monotonic()
                if self.want and now - self.ping > LINK_S:
                    self.want = False
                    self.event(f"pump off: no request from the page for {LINK_S:g} s")
                was = self.pump.on
                self.pump.set(self.want)
                if self.want and not self.pump.on:  # max_spray_s or the e-stop (pump.py logs the reason)
                    self.want = False
                    if self.pump.estop:
                        self.event("pump off: e-stop pressed")
                if self.pump.on and not was:
                    self.t_on = now
            time.sleep(0.02)

    def camera_loop(self):
        loaded, det = None, None
        source = f"real:{self.device}" if self.device else self.a.source
        frames, closer = None, None
        times, recent = deque(maxlen=15), deque(maxlen=30)
        try:
            frames, closer, _ = cn.open_source(source)
            self.event(f"camera {source}")
            for _, raw in frames:
                if loaded != self.model:
                    loaded = self.model
                    if det is not None and det.rknn:
                        det.rknn.release()  # one model on the NPU at a time
                    det = self.detector.FireDetector(self.models.get(loaded, self.detector.MODEL))
                    self.event(f"model {loaded} loaded: {Path(self.models.get(loaded, self.detector.MODEL)).name}")
                    self.seen.clear()
                z = self.zoom
                rgb = zoom(raw, z)
                boxes, scores = det.boxes(rgb, spots=self.detector.SPOTS if z == "spots" else 0)  # image pixels of the shown frame (no lens correction)
                now = time.monotonic()
                times.append(now)
                if len(scores) and scores[0] >= MIN_CONF:
                    self.seen.append(now)
                while self.seen and now - self.seen[0] > CC.confirm_window:
                    self.seen.popleft()
                img = Image.fromarray(rgb)
                draw = ImageDraw.Draw(img)
                for w in det.windows:  # the spot zooms
                    draw.rectangle(w, outline=(150, 150, 150), width=1)
                for b, s in zip(boxes, scores):
                    colour = (0, 255, 0) if s >= MIN_CONF else (255, 170, 0)
                    draw.rectangle([float(v) for v in b], outline=colour, width=2)
                    draw.text((float(b[0]), max(0.0, float(b[1]) - 18)), f"{s:.2f}", fill=colour, font=FONT)
                buf = io.BytesIO()
                img.save(buf, "JPEG", quality=80)
                best = int(scores.argmax()) if len(scores) else None
                found = bool(len(scores)) and float(scores[best]) >= MIN_CONF
                recent.append(found)
                width = None if best is None else round(float(boxes[best][2] - boxes[best][0]) / (1 if z == "spots" else z), 1)  # camera pixels
                info = dict(fps=round((len(times) - 1) / max(times[-1] - times[0], 1e-9), 1), boxes=len(scores),
                            best=None if best is None else round(float(scores[best]), 2), width_px=width,
                            confirmed=len(self.seen) >= CC.confirm_frames, recent_pct=round(100 * sum(recent) / len(recent)))
                self.trial_frame(raw, (found, info["confirmed"], bool(len(scores)) and not found,
                                       0.0 if best is None else float(scores[best]), width or 0.0))
                with self.cond:
                    self.jpeg, self.det_info = buf.getvalue(), info
                    self.frames += 1
                    self.cond.notify_all()
                self.write(boxes=[[round(float(v), 1) for v in b] for b in boxes], scores=[round(float(s), 3) for s in scores],
                           confirmed=info["confirmed"], pump=self.pump.on, exposure=self.exposure, model=loaded, zoom=z)
        except Exception as e:  # noqa: BLE001  a lost camera: say it in the page, the pump keeps working
            self.event(f"camera stopped: {e}")
        finally:
            if closer:
                closer.close()

    def state(self):
        with self.lock:
            self.ping = time.monotonic()
            on = self.pump.on
            return dict(pump_on=on, on_s=round(time.monotonic() - self.t_on, 1) if on else 0.0,
                        max_spray_s=self.pump.max_spray_s, link_s=LINK_S, pump_pin=self.pump_where,
                        exposure=self.exposure, source=self.device or self.a.source, min_conf=MIN_CONF,
                        confirm=f"{CC.confirm_frames} boxes in {CC.confirm_window:g} s", events=list(self.events),
                        model=self.model, models=list(self.models), zoom=self.zoom, zooms=ZOOMS, exposures=list(EXPOSURE),
                        trial_s=TRIAL_S, trials=self.trials[::-1],
                        recording=None if not self.trial else dict(n=self.trial["n"], left=round(max(0.0, TRIAL_S - (time.monotonic() - self.trial["t0"])), 1)),
                        **self.det_info)

    def close(self):
        with self.lock:
            self.running, self.want = False, False
            self.pump.close()
        self.event("panel stopped, pump off")


PAGE = (Path(__file__).with_name("panel.html")).read_bytes()


def handler(panel):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, body, ctype, extra=()):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self.send(PAGE, "text/html; charset=utf-8")
            elif self.path == "/state":
                self.send(json.dumps(panel.state()).encode(), "application/json")
            elif self.path == "/trials.csv":
                self.send(panel.trials_csv(), "text/csv", [("Content-Disposition", f'attachment; filename="{panel.trial_dir.name}.csv"')])
            elif self.path == "/snapshot.jpg" and panel.jpeg:
                self.send(panel.jpeg, "image/jpeg", [("Content-Disposition", f'attachment; filename="robot_{datetime.now():%Y%m%d-%H%M%S}.jpg"')])
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                n = -1
                try:
                    while panel.running:
                        with panel.cond:
                            panel.cond.wait_for(lambda: panel.frames != n or not panel.running, timeout=2.0)
                            n, jpg = panel.frames, panel.jpeg
                        if jpg:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path in ("/pump/on", "/pump/off"):
                panel.set_pump(self.path.endswith("on"))
            elif self.path.removeprefix("/exposure/") in EXPOSURE:
                panel.set_exposure(self.path.removeprefix("/exposure/"))
            elif self.path.startswith("/model/"):
                panel.set_model(self.path.removeprefix("/model/"))
            elif self.path.startswith("/zoom/"):
                z = self.path[6:]
                panel.set_zoom(int(z) if z.isdigit() else z)
            elif self.path == "/trial":
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                d = str(body.get("distance", "")).strip().replace(",", ".")
                try:
                    d = f"{float(d):g}" if d else ""
                except ValueError:
                    return self.send_error(400, "distance: a number in metres")
                panel.start_trial(str(body.get("label", "")).strip()[:40] or "test", d)
            else:
                return self.send_error(404)
            self.send(json.dumps(panel.state()).encode(), "application/json")

    return H


def _stop(*_):
    raise KeyboardInterrupt


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--source", default="real", help="real (config.toml camera), video:PATH or folder:PATH")
    ap.add_argument("--mock", action="store_true", help="mock pump pin (no GPIO)")
    ap.add_argument("--exposure", default="auto", choices=[*EXPOSURE, "keep"], help="camera exposure at start (auto: paper sheets and LED candles, 1ms: real flames)")
    ap.add_argument("--port", type=int, default=8080)
    a = ap.parse_args(argv)
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _stop)
    panel = Panel(a)
    if a.exposure != "keep":
        panel.set_exposure(a.exposure)
    threading.Thread(target=panel.pump_loop, daemon=True).start()
    threading.Thread(target=panel.camera_loop, daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", a.port), handler(panel))
    server.daemon_threads = True
    print(f"panel: http://<this computer>:{a.port}  (pump: {panel.pump_where}). Ctrl+C stops it.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        panel.close()
        server.server_close()


if __name__ == "__main__":
    main()
