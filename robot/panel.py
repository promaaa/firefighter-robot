"""SOBANG Robot Panel: unified web interface for vision, autonomous mission, walking policy & pump control.

    python robot/panel.py                                  robot board: camera, pump GPIO & UDP link to legs/run_policy.py --udp
    python robot/panel.py --mock --source video:FILE       laptop: mock pump pin, a video instead of the camera

Then open http://<board address>:8080 (the MacBook launcher Start robot panel.command does all of this).
Only one program can use the camera and the pump pin: stop robot/launch.py first.

Modes:
- MANUAL (default at start): manual pump ON/OFF and manual Walk / Turn / Stop buttons (UDP 5602 -> legs/run_policy.py --udp).
- AUTO: runs aim/controller.py (fixed straight nozzle, turn-in-place via real_clamp12_stopturn, walk straight via
  real_clamp12_viblift, short 3 s spray bursts, verify -> done).

Safety:
- E-STOP button or any key outside text fields switches to MANUAL, zeroes walk commands, and turns the pump OFF.
- Lost browser link (> LINK_S): pump OFF, walk (0, 0), drops to MANUAL.
- Pump hardware watchdog: config.toml [pump] max_spray_s (4 s) + keepalive_s (0.3 s) + e-stop input.
- Every frame and every event goes to robot/logs/panel-<time>.jsonl.
"""
import argparse
import csv
import importlib.util
import io
import json
import math
import re
import signal
import socket
import statistics
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import camera_node as cn
from pump import open_pump
from robot_config import CONF, HOST, ROOT, path

sys.path.insert(0, str(ROOT / "aim"))
from controller import Controller, ControllerConfig  # noqa: E402
from detection import FireDetection  # noqa: E402
from geometry import CONCEPTS, Intrinsics, intrinsics_from_fov, world_to_robot  # noqa: E402

LINK_S = 1.0  # s without a request from the page: pump off, walk stop
POSE_TIMEOUT_S = 1.0  # s without a pose message from legs/run_policy.py: legs shown as offline
FONT = ImageFont.load_default(16)  # confidence labels on the boxes
SMALL_FONT = ImageFont.load_default(13)
EXPOSURE = {  # v4l2 controls of the Linux 6.1 UVC driver. Each also sets 60 Hz flicker (Korea), camera default is 50 Hz
    "auto": ["-c", "auto_exposure=3"],
    "0.3ms": ["-c", "auto_exposure=1", "-c", "exposure_time_absolute=3"],
    "1ms": ["-c", "auto_exposure=1", "-c", "exposure_time_absolute=10"],
    "3ms": ["-c", "auto_exposure=1", "-c", "exposure_time_absolute=30"],
}
ZOOMS = (1, 2, 4, "spots")
TRIAL_S = 10.0
TRIAL_FIELDS = ["n", "time", "label", "distance_m", "model", "zoom", "exposure", "frames", "fps", "found_pct",
                "confirmed_pct", "weak_pct", "conf_median", "width_px_median", "folder"]


def build_robot_config():
    """Build F3 geometry + ControllerConfig from robot/config.toml (self-contained, no aim/run.py import needed)."""
    concept = CONF["robot"]["concept"]
    cam = CONF["camera"]
    cfg = dict(CONCEPTS[concept], cameras={k: dict(v) for k, v in CONCEPTS[concept]["cameras"].items()})
    if "rgb" in cfg["cameras"]:
        cal_rel = cam.get("calib", "vision/camera_b0201.json")
        cal_path = ROOT / cal_rel if cal_rel else None
        c = json.loads(cal_path.read_text()) if cal_path and cal_path.exists() else {}
        if (c.get("width"), c.get("height")) == (cam["width"], cam["height"]):
            cfg["cameras"]["rgb"]["K"] = Intrinsics(c["fx"], c["fy"], c["cx"], c["cy"], c["width"], c["height"])
        else:
            cfg["cameras"]["rgb"]["K"] = intrinsics_from_fov(cam["width"], cam["height"], cam["hfov_deg"])
        if "pitch_deg" in cam:
            cfg["cameras"]["rgb"]["pitch"] = math.radians(float(cam["pitch_deg"]))
    overrides = dict(CONF.get("aim", {}).get("controller", {}))
    act = CONF.get("actuator", {})
    if "fixed_tilt" not in overrides and "fixed_tilt_deg" in act and not act.get("servos", False):
        overrides["fixed_tilt"] = math.radians(float(act["fixed_tilt_deg"]))
    cc = ControllerConfig(**{**cfg.get("controller", {}), **overrides})
    return cfg, cc


_, _BASE_CC = build_robot_config()
CC = _BASE_CC
MIN_CONF = _BASE_CC.min_conf


def policy_mode_label(vx, yaw_rate):
    """Mirror legs/policy_runtime.py SwitchingWalkPolicy.select() for live UI display."""
    if abs(vx) >= 0.01:
        return "WALK (viblift)"
    if abs(yaw_rate) >= 0.05:
        return "TURN (stopturn)"
    return "STAND (stopturn)"


def detector_module():
    spec = importlib.util.spec_from_file_location("fire_detector", ROOT / "vision" / "detector.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def models(npu):
    """{name: file} of the 416 x 320 models in vision/models: "robot" (the robot model), else the file prefix."""
    pat = "*fire_yolo11n_416x320_int8.rknn" if npu else "*fire_yolo11n_416x320.onnx"
    found = {(f.name.split("fire_yolo11n")[0].rstrip("_") or "robot"): f for f in sorted((ROOT / "vision" / "models").glob(pat))}
    return dict(sorted(found.items(), key=lambda kv: kv[0] != "robot"))


def zoom(rgb, z):
    """Centre 1/z of the image, enlarged to the full size: a far flame gets z times more detector pixels."""
    if z in (1, "spots"):
        return rgb
    h, w = rgb.shape[:2]
    y, x = (h - h // z) // 2, (w - w // z) // 2
    return np.asarray(Image.fromarray(rgb[y:y + h // z, x:x + w // z]).resize((w, h), Image.BILINEAR))


def unzoom_boxes(boxes, z, w, h):
    """Map boxes detected on a centre-zoomed image back to full-frame camera pixels for aim localisation."""
    if z in (1, "spots") or not len(boxes):
        return boxes
    x0, y0 = (w - w // z) / 2.0, (h - h // z) / 2.0
    out = boxes.astype(float).copy()
    out[:, [0, 2]] = x0 + out[:, [0, 2]] / z
    out[:, [1, 3]] = y0 + out[:, [1, 3]] / z
    return out


def summary(rows):
    """One result row from the frames of a trial."""
    n = len(rows)
    found = [r for r in rows if r[0]]
    pct = lambda k: round(100 * sum(r[k] for r in rows) / max(n, 1))
    return dict(frames=n, found_pct=pct(0), confirmed_pct=pct(1), weak_pct=pct(2),
                conf_median=round(statistics.median(r[3] for r in found), 2) if found else "",
                width_px_median=round(statistics.median(r[4] for r in found), 1) if found else "")


def camera_device():
    """config.toml [camera] device, else the video node with the B0201 USB id, else /dev/video0."""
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
        self.jpeg, self.frames, self.seen, self.events = None, 0, deque(), deque(maxlen=16)
        self.det_info = dict(fps=0.0, boxes=0, best=None, width_px=None, confirmed=False, recent_pct=0)

        # Integrated mission controller & walking policy UDP bridge
        self.cfg, self.cc = build_robot_config()
        self.ctl = Controller(self.cfg, self.cc)
        self.mode = "manual"  # "manual" | "auto"
        self.walk_enabled = True
        self.manual_vel = (0.0, 0.0)  # (vx, yaw_rate)
        self.cmd_vel = (0.0, 0.0)  # last sent (vx, yaw_rate)
        self.pose = (0.0, 0.0, 0.0, 0.0, 0.0)  # x, y, yaw, roll, pitch
        self.pose_t = -math.inf
        self.target_info = dict(dist_m=None, heading_deg=None, in_range=False, aligned=False, steady=False)
        self.walk_port = CONF["ports"]["walk_cmd"]
        self.pose_port = CONF["ports"]["pose"]
        self.walk_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.pose_rx = None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind((HOST, self.pose_port))
            s.setblocking(False)
            self.pose_rx = s
        except OSError:
            self.pose_rx = None  # another process (e.g. test or aim/run.py) holds the pose port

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
        except Exception as e:  # noqa: BLE001
            self.pump = open_pump(True, log=self.event)
            self.pump_where = f"NOT CONNECTED: {self.pump_where}: {e!r}"
            self.event(f"pump {self.pump_where}")

    def write(self, **row):
        self.log.write(json.dumps(dict(rt=round(time.monotonic() - self.t0, 3), **row)) + "\n")

    def event(self, text):
        self.events.appendleft(f"{datetime.now():%H:%M:%S} {text}")
        self.write(event=text)
        print(text, flush=True)

    def _send_walk(self, vx, yaw_rate, state):
        self.cmd_vel = (float(vx), float(yaw_rate))
        msg = json.dumps(dict(vx=round(float(vx), 4), yaw_rate=round(float(yaw_rate), 4), state=state)).encode()
        try:
            self.walk_tx.sendto(msg, (HOST, self.walk_port))
        except OSError:
            pass

    def _poll_pose(self):
        if not self.pose_rx:
            return
        while True:
            try:
                m = json.loads(self.pose_rx.recv(65536))
                p = tuple(float(m.get(k, 0.0) if k in ("roll", "pitch") else m[k]) for k in ("x", "y", "yaw", "roll", "pitch"))
                if all(math.isfinite(v) for v in p):
                    self.pose, self.pose_t = p, time.monotonic()
            except BlockingIOError:
                break
            except (ValueError, KeyError, TypeError):
                pass

    def set_pump(self, on):
        with self.lock:
            self.ping = time.monotonic()
            if not on and self.mode == "auto":
                self.mode = "manual"
                self.manual_vel = (0.0, 0.0)
                self.event("mode MANUAL (pump off pressed)")
            if on != self.want:
                self.want = on
                self.event(f"pump {'ON' if on else 'off'} (page)")

    def emergency_stop(self, why="E-STOP"):
        with self.lock:
            self.ping = time.monotonic()
            self.mode = "manual"
            self.want = False
            self.manual_vel = (0.0, 0.0)
            self._send_walk(0.0, 0.0, "STOP")
            self.pump.set(False)
        self.event(f"{why}: pump OFF, walk STOP, mode MANUAL")

    def set_mode(self, mode):
        if mode not in ("manual", "auto"):
            return
        with self.lock:
            self.ping = time.monotonic()
            if mode == "manual":
                self.mode = "manual"
                self.want = False
                self.manual_vel = (0.0, 0.0)
                self._send_walk(0.0, 0.0, "MANUAL")
                self.event("mode MANUAL")
            else:
                self.ctl = Controller(self.cfg, self.cc)
                self.mode = "auto"
                self.manual_vel = (0.0, 0.0)
                self.want = False
                self.event(f"mode AUTO started (walk={'ON' if self.walk_enabled else 'BENCH'}, max_spray={self.cc.max_spray:g} s)")

    def restart_mission(self):
        with self.lock:
            self.ping = time.monotonic()
            self.ctl = Controller(self.cfg, self.cc)
            self.mode = "auto"
            self.want = False
            self.manual_vel = (0.0, 0.0)
        self.event("mission restarted -> SEARCH")

    def set_walk_enabled(self, enabled):
        with self.lock:
            self.ping = time.monotonic()
            self.walk_enabled = bool(enabled)
            if not self.walk_enabled:
                self.manual_vel = (0.0, 0.0)
                self._send_walk(0.0, 0.0, "STOP")
        self.event(f"walking {'ENABLED' if self.walk_enabled else 'DISABLED (bench)'}")

    def set_drive(self, vx, yaw_rate):
        vx_lim, yaw_lim = float(CONF["walk"]["vx_max"]), float(CONF["walk"]["yaw_max"])
        vx = max(0.0, min(vx_lim, float(vx)))  # forward only: no backward walking policy
        yaw_rate = max(-yaw_lim, min(yaw_lim, float(yaw_rate)))
        # Enforce divided policy cleanly: pure turn-in-place or pure straight walk
        if abs(vx) > 0.01 and abs(yaw_rate) > 0.05:
            yaw_rate = 0.0
        with self.lock:
            self.ping = time.monotonic()
            if self.mode != "manual":
                self.mode = "manual"
                self.want = False
                self.event("mode MANUAL (manual drive)")
            if not self.walk_enabled and (vx != 0.0 or yaw_rate != 0.0):
                self.event("drive ignored: walking is disabled (bench mode)")
                return
            self.manual_vel = (vx, yaw_rate)
            self._send_walk(vx, yaw_rate, "MANUAL")
        if vx == 0.0 and yaw_rate == 0.0:
            self.event("drive STOP")
        else:
            self.event(f"drive vx={vx:+.2f} m/s, yaw={yaw_rate:+.2f} rad/s ({policy_mode_label(vx, yaw_rate)})")

    def set_tuning(self, pitch_deg=None, standoff=None, max_spray=None):
        changes = []
        with self.lock:
            self.ping = time.monotonic()
            if pitch_deg is not None:
                p = max(-45.0, min(15.0, float(pitch_deg)))
                self.cfg["cameras"]["rgb"]["pitch"] = math.radians(p)
                changes.append(f"cam_pitch={p:+.1f} deg")
            if standoff is not None:
                s = max(0.8, min(3.8, float(standoff)))
                self.cc.standoff = s
                changes.append(f"standoff={s:.2f} m")
            if max_spray is not None:
                ms = max(0.5, min(float(self.pump.max_spray_s) - 0.5, float(max_spray)))
                self.cc.max_spray = ms
                changes.append(f"max_spray={ms:.1f} s")
        if changes:
            self.event("tuning: " + ", ".join(changes))

    def set_exposure(self, mode):
        if not self.device:
            return self.event(f"exposure {mode}: no camera (source {self.a.source})")
        try:
            r = subprocess.run(["v4l2-ctl", "-d", self.device, *EXPOSURE[mode], "-c", "power_line_frequency=2"], capture_output=True, text=True)
            err = "" if r.returncode == 0 else r.stderr.strip() or f"exit code {r.returncode}"
        except OSError as e:
            err = repr(e)
        if not err:
            self.exposure = mode
        self.event(f"exposure {mode}" + (f" failed: {err}" if err else ""))

    def set_model(self, name):
        if name in self.models and name != self.model and not self.trial:
            self.model = name
            self.event(f"model {name}")

    def set_zoom(self, z):
        if z in ZOOMS and z != self.zoom and not self.trial:
            self.zoom = z
            self.event("zoom on bright spots" if z == "spots" else f"zoom {z}x")

    def start_trial(self, label, distance):
        """Record the next TRIAL_S seconds."""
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
        """50 Hz: updates pump watchdogs, polls IMU pose from legs, and keeps walk UDP commands alive."""
        while True:
            with self.lock:
                if not self.running:
                    return
                now = time.monotonic()
                self._poll_pose()
                if now - self.ping > LINK_S:
                    if self.want or self.mode == "auto" or self.manual_vel != (0.0, 0.0):
                        self.want = False
                        self.mode = "manual"
                        self.manual_vel = (0.0, 0.0)
                        self._send_walk(0.0, 0.0, "LINK_LOST")
                        self.event(f"link lost ({LINK_S:g} s): pump off, walk stop")
                if self.mode == "manual":
                    vx, yaw = self.manual_vel if self.walk_enabled else (0.0, 0.0)
                    self._send_walk(vx, yaw, "MANUAL")
                elif self.mode == "auto":
                    vx, yaw = self.cmd_vel if self.walk_enabled else (0.0, 0.0)
                    self._send_walk(vx, yaw, self.ctl.state)
                was = self.pump.on
                self.pump.set(self.want)
                if self.want and not self.pump.on:
                    self.want = False
                    if self.pump.estop:
                        self.event("pump off: e-stop pressed")
                if self.pump.on and not was:
                    self.t_on = now
            time.sleep(0.02)

    def _to_detections(self, det, boxes, scores, z, w, h, t_img):
        """Convert raw detector boxes to undistorted FireDetection objects for aim/controller.py."""
        if not len(boxes):
            return []
        full = unzoom_boxes(boxes, z, w, h)
        uv = np.stack([(full[:, 0] + full[:, 2]) / 2.0, full[:, 3]], axis=1)
        c = det.calib
        if c and (c["width"], c["height"]) == (w, h):
            uv = self.detector.undistort(uv, c)
            corners = self.detector.undistort(full.reshape(-1, 2), c).reshape(-1, 4)
            full = np.concatenate([np.minimum(corners[:, :2], corners[:, 2:]), np.maximum(corners[:, :2], corners[:, 2:])], 1)
        return [FireDetection(t_img, "rgb", float(u), float(v), tuple(float(x) for x in box), float(s))
                for (u, v), box, s in zip(uv, full, scores)]

    def camera_loop(self):
        loaded, det = None, None
        source = f"real:{self.device}" if self.device else self.a.source
        frames, closer = None, None
        times, recent = deque(maxlen=15), deque(maxlen=30)
        try:
            frames, closer, _ = cn.open_source(source)
            self.event(f"camera {source}")
            for t_img, raw in frames:
                if loaded != self.model:
                    loaded = self.model
                    if det is not None and det.rknn:
                        det.rknn.release()
                    det = self.detector.FireDetector(self.models.get(loaded, self.detector.MODEL))
                    self.event(f"model {loaded} loaded: {Path(self.models.get(loaded, self.detector.MODEL)).name}")
                    self.seen.clear()
                z = self.zoom
                rgb = zoom(raw, z)
                boxes, scores = det.boxes(rgb, spots=self.detector.SPOTS if z == "spots" else 0)
                now = time.monotonic()
                times.append(now)
                if len(scores) and scores[0] >= self.cc.min_conf:
                    self.seen.append(now)
                while self.seen and now - self.seen[0] > self.cc.confirm_window:
                    self.seen.popleft()

                # Run autonomous controller when in AUTO mode
                h0, w0 = raw.shape[:2]
                fire_dets = self._to_detections(det, boxes, scores, z, w0, h0, min(t_img, now))
                with self.lock:
                    if self.mode == "auto":
                        prev_state = self.ctl.state
                        pose_now = self.pose if (now - self.pose_t < POSE_TIMEOUT_S and self.walk_enabled) else (0.0, 0.0, 0.0, *self.pose[3:])
                        cmd = self.ctl.step(now, fire_dets, pose_now, 0.0, self.cc.fixed_tilt, t_angles=now, frames=1)
                        self.want = bool(cmd.pump_on)
                        vx, yaw = (cmd.vx, cmd.yaw_rate) if self.walk_enabled else (0.0, 0.0)
                        self._send_walk(vx, yaw, cmd.state)
                        if cmd.state != prev_state:
                            extra = f" ({self.ctl.reason})" if self.ctl.reason and cmd.state in ("DONE", "ABORT") else ""
                            self.event(f"auto: {prev_state} -> {cmd.state}{extra}")
                        if self.ctl.filter.x is not None:
                            tgt = world_to_robot(pose_now, self.ctl.filter.x)
                            dist = math.hypot(tgt[0], tgt[1])
                            hdg = math.degrees(math.atan2(tgt[1], tgt[0]))
                            self.target_info = dict(
                                dist_m=round(dist, 2),
                                heading_deg=round(hdg, 1),
                                in_range=self.cc.min_range <= dist <= self.cc.standoff,
                                aligned=abs(hdg) <= math.degrees(self.cc.aim_heading_tol),
                                steady=now - self.ctl.t_start >= self.cc.settle_time and now - self.ctl.t_unsteady >= self.cc.settle_time,
                            )
                        else:
                            self.target_info = dict(dist_m=None, heading_deg=None, in_range=False, aligned=False, steady=True)
                    else:
                        # Passive target preview in MANUAL mode (estimate distance/heading of best box)
                        if fire_dets and fire_dets[0].confidence >= self.cc.min_conf:
                            from geometry import localise
                            p = localise(self.cfg, fire_dets[0], 0.0, self.cc.fixed_tilt, self.cc.fire_height, self.pose[3:5])
                            if p is not None:
                                dist = math.hypot(p[0], p[1])
                                hdg = math.degrees(math.atan2(p[1], p[0]))
                                self.target_info = dict(
                                    dist_m=round(dist, 2),
                                    heading_deg=round(hdg, 1),
                                    in_range=self.cc.min_range <= dist <= self.cc.standoff,
                                    aligned=abs(hdg) <= math.degrees(self.cc.aim_heading_tol),
                                    steady=True,
                                )
                            else:
                                self.target_info = dict(dist_m=None, heading_deg=None, in_range=False, aligned=False, steady=True)
                        else:
                            self.target_info = dict(dist_m=None, heading_deg=None, in_range=False, aligned=False, steady=True)

                # Draw boxes & aiming alignment band on the stream image
                img = Image.fromarray(rgb)
                draw = ImageDraw.Draw(img)
                if z in (1, "spots"):
                    k = self.cfg["cameras"]["rgb"]["K"]
                    band = int(round(k.fx * math.tan(self.cc.aim_heading_tol)))
                    cx = rgb.shape[1] // 2
                    draw.line([(cx - band, 0), (cx - band, rgb.shape[0])], fill=(90, 190, 255), width=1)
                    draw.line([(cx + band, 0), (cx + band, rgb.shape[0])], fill=(90, 190, 255), width=1)
                for w_box in det.windows:
                    draw.rectangle(w_box, outline=(150, 150, 150), width=1)
                for b, s in zip(boxes, scores):
                    colour = (0, 255, 0) if s >= self.cc.min_conf else (255, 170, 0)
                    draw.rectangle([float(v) for v in b], outline=colour, width=2)
                    draw.text((float(b[0]), max(0.0, float(b[1]) - 18)), f"{s:.2f}", fill=colour, font=FONT)
                if self.target_info["dist_m"] is not None:
                    hud = f"TGT {self.target_info['dist_m']:.2f}m  HDG {self.target_info['heading_deg']:+.1f}deg"
                    draw.rectangle([8, rgb.shape[0] - 26, 235, rgb.shape[0] - 6], fill=(0, 0, 0))
                    draw.text((12, rgb.shape[0] - 24), hud, fill=(143, 191, 122) if self.target_info["aligned"] else (232, 163, 61), font=SMALL_FONT)

                buf = io.BytesIO()
                img.save(buf, "JPEG", quality=80)
                best = int(scores.argmax()) if len(scores) else None
                found = bool(len(scores)) and float(scores[best]) >= self.cc.min_conf
                recent.append(found)
                width = None if best is None else round(float(boxes[best][2] - boxes[best][0]) / (1 if z == "spots" else z), 1)
                info = dict(fps=round((len(times) - 1) / max(times[-1] - times[0], 1e-9), 1), boxes=len(scores),
                            best=None if best is None else round(float(scores[best]), 2), width_px=width,
                            confirmed=len(self.seen) >= self.cc.confirm_frames, recent_pct=round(100 * sum(recent) / len(recent)))
                self.trial_frame(raw, (found, info["confirmed"], bool(len(scores)) and not found,
                                       0.0 if best is None else float(scores[best]), width or 0.0))
                with self.cond:
                    self.jpeg, self.det_info = buf.getvalue(), info
                    self.frames += 1
                    self.cond.notify_all()
                self.write(boxes=[[round(float(v), 1) for v in b] for b in boxes], scores=[round(float(s), 3) for s in scores],
                           confirmed=info["confirmed"], pump=self.pump.on, mode=self.mode, state=self.ctl.state,
                           vx=round(self.cmd_vel[0], 3), yaw_rate=round(self.cmd_vel[1], 3),
                           exposure=self.exposure, model=loaded, zoom=z)
        except Exception as e:  # noqa: BLE001
            self.event(f"camera stopped: {e}")
        finally:
            if closer:
                closer.close()

    def state(self):
        with self.lock:
            now = time.monotonic()
            self.ping = now
            on = self.pump.on
            vx, yaw = self.cmd_vel
            legs_linked = (now - self.pose_t) < POSE_TIMEOUT_S
            x, y, yaw_rad, roll, pitch = self.pose
            return dict(
                pump_on=on, on_s=round(now - self.t_on, 1) if on else 0.0,
                max_spray_s=self.pump.max_spray_s, link_s=LINK_S, pump_pin=self.pump_where,
                exposure=self.exposure, source=self.device or self.a.source, min_conf=self.cc.min_conf,
                confirm=f"{self.cc.confirm_frames} boxes in {self.cc.confirm_window:g} s", events=list(self.events),
                model=self.model, models=list(self.models), zoom=self.zoom, zooms=ZOOMS, exposures=list(EXPOSURE),
                trial_s=TRIAL_S, trials=self.trials[::-1],
                recording=None if not self.trial else dict(n=self.trial["n"], left=round(max(0.0, TRIAL_S - (now - self.trial["t0"])), 1)),
                # Connected robot mission & walking monitor
                mode=self.mode,
                walk_enabled=self.walk_enabled,
                mission=dict(
                    state=self.ctl.state if self.mode == "auto" else "MANUAL",
                    sprays=self.ctl.sprays,
                    fires_out=self.ctl.out,
                    reason=self.ctl.reason,
                    pump_time=round(self.ctl.pump_time, 1),
                ),
                target=dict(self.target_info),
                walk=dict(
                    vx=round(vx, 2),
                    yaw_rate=round(yaw, 2),
                    policy_mode=policy_mode_label(vx, yaw),
                    walk_policy=CONF["legs"].get("policy", ""),
                    turn_policy=CONF["legs"].get("turn_policy", ""),
                    walk_port=self.walk_port,
                ),
                legs=dict(
                    linked=legs_linked,
                    x=round(x, 2), y=round(y, 2),
                    yaw_deg=round(math.degrees(yaw_rad), 1),
                    roll_deg=round(math.degrees(roll), 1),
                    pitch_deg=round(math.degrees(pitch), 1),
                ),
                tuning=dict(
                    pitch_deg=round(math.degrees(self.cfg["cameras"]["rgb"]["pitch"]), 1),
                    standoff=round(self.cc.standoff, 2),
                    max_spray=round(self.cc.max_spray, 1),
                    walk_speed=round(self.cc.walk_speed, 2),
                    turn_rate=round(self.cc.search_yaw_rate, 2),
                ),
                **self.det_info,
            )

    def close(self):
        with self.lock:
            self.running, self.want, self.mode = False, False, "manual"
            self.manual_vel = (0.0, 0.0)
            self._send_walk(0.0, 0.0, "STOP")
            self.pump.close()
            if self.pose_rx:
                self.pose_rx.close()
            self.walk_tx.close()
        self.event("panel stopped, pump off, walk stop")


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

        def _json(self):
            n = int(self.headers.get("Content-Length", 0))
            return json.loads(self.rfile.read(n) or b"{}")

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
            elif self.path == "/stop":
                panel.emergency_stop()
            elif self.path in ("/mode/auto", "/mode/manual"):
                panel.set_mode(self.path.rsplit("/", 1)[1])
            elif self.path == "/mission/restart":
                panel.restart_mission()
            elif self.path in ("/walk/enable", "/walk/disable"):
                panel.set_walk_enabled(self.path.endswith("enable"))
            elif self.path == "/drive":
                body = self._json()
                panel.set_drive(body.get("vx", 0.0), body.get("yaw_rate", 0.0))
            elif self.path == "/tuning":
                body = self._json()
                panel.set_tuning(body.get("pitch_deg"), body.get("standoff"), body.get("max_spray"))
            elif self.path.removeprefix("/exposure/") in EXPOSURE:
                panel.set_exposure(self.path.removeprefix("/exposure/"))
            elif self.path.startswith("/model/"):
                panel.set_model(self.path.removeprefix("/model/"))
            elif self.path.startswith("/zoom/"):
                z = self.path[6:]
                panel.set_zoom(int(z) if z.isdigit() else z)
            elif self.path == "/trial":
                body = self._json()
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
    ap.add_argument("--exposure", default="auto", choices=[*EXPOSURE, "keep"], help="camera exposure at start")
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
    print(f"panel: http://<this computer>:{a.port}  (pump: {panel.pump_where}, walk UDP: {panel.walk_port}). Ctrl+C stops it.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        panel.close()
        server.server_close()


if __name__ == "__main__":
    main()
