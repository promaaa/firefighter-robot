"""스토퍼 접근으로 영점 기준(legs/calibration.json의 enc_ref)을 재는 단독 스크립트 (노트북 + CANable, 한 관절씩).

관절을 정해진 스토퍼 쪽으로 천천히 밀어서 멈추는 곳의 엔코더 값을 읽는다. 그 자리의 관절 각도는 모델(MJCF)의 한계각이라고
보고, 영점 자세(관절 0°)의 엔코더 각도 enc_ref를 계산한다 (legs/bringup.py calibrate와 같은 식, 같은 파일 형식).
거친 접근 → 3° 후퇴 → 천천히 다시 접근, 여러 번 반복하고, 위치 재현성·거친/정밀 접촉 차이·접촉 때 Iq·눌림량을 기록한다.

대상: 무릎, 발목 pitch, 발목 roll (모델 한계와 메쉬 기구 끝이 같은 관절)과 hip 세 관절. hip은 MJCF 한계와 메쉬 기구 끝이 달라서
(hip pitch는 19~24°) 실제 스토퍼가 어느 쪽인지 모른다: --span으로 실제 폭을 재서 어느 모델과 같은지 보고, 저장은 --stop_deg로
쓸 스토퍼 각을 사람이 정해야 한다. 실물에서는 왼쪽 무릎의 영점 측정만 해 봤다: 처음에는 --dry_run, 그다음 한 관절씩 낮은 토크로.

시작 자세: 로봇을 매달고, 영점 자세(다리가 곧게, 발바닥이 평평하게)에 손으로 ±12° 이내로 맞춘 뒤 드라이버 전원을 켠다.
이 관절 앞쪽(몸통 쪽) 관절은 현재 위치로 고정(CLOSED_LOOP)하고 시험한다. Ctrl+C, 통신 끊김, 에러, 토크 초과면 모두 IDLE로 만든다.

    python auto_zero.py --joint left_knee_pitch --channel COM16 --dry_run          # 읽기만 (움직이지 않음)
    python auto_zero.py --joint left_knee_pitch --channel COM16 --repeat 3         # 측정만 (파일은 안 바꿈)
    python auto_zero.py --joint left_knee_pitch --channel COM16 --repeat 3 --save  # legs/calibration.json에 저장
    python auto_zero.py --joint left_ankle_pitch --channel COM16 --span            # 반대쪽 스토퍼까지의 실제 폭도 잼
    python auto_zero.py --joint left_knee_pitch --channel COM16 --check [--go]     # 저장된 영점으로 읽은 각도 (--go: 0°로 이동)
    python auto_zero.py --joint left_knee_pitch --interface virtual --sim_stop_deg 10 --repeat 2   # 장치 없이 리허설

왼쪽 다리와 오른쪽 다리는 다른 버스(CANable)이므로 --channel로 그 다리의 CANable을 고른다.
"""
import argparse
import collections
import contextlib
import csv
import datetime
import json
import math
import struct
import sys
import threading
import time
from pathlib import Path

import can

from bench import can_simple as cs
from bench import joints as bench_joints
from bench import params

REPO = Path(__file__).resolve().parents[2]
CALIB = REPO / "legs" / "calibration.json"
LOG_DIR = Path(__file__).resolve().parent / "data" / "auto_zero"
TURN_DEG = params.TURN_TO_OUT_DEG                 # 모터 1 turn = 관절 24°
TPR = params.GEAR_RATIO / (2.0 * math.pi)        # 관절 1 rad = 모터 2.387 turn

# legs/robot.py의 관절 표 (드라이브 좌표): 엔코더 부호, 한계 [deg] lo/hi, 보정에 쓰는 스토퍼 쪽.
# 앞쪽(몸통 쪽)부터 뒤쪽 순서. 각도가 커지는 방향은 legs/README.md의 관절 표를 본다.
CHAIN = ["hip_roll", "hip_yaw", "hip_pitch", "knee_pitch", "ankle_pitch", "ankle_roll"]
DRIVE = {
    "left_hip_roll": (+1, -10.0, 90.0, "lo"), "left_hip_yaw": (-1, -56.25, 33.75, "hi"),
    "left_hip_pitch": (+1, -108.75, 56.25, "hi"), "left_knee_pitch": (+1, 0.0, 140.0, "lo"),
    "left_ankle_pitch": (+1, -30.0, 60.0, "lo"), "left_ankle_roll": (-1, -15.0, 15.0, "lo"),
    "right_hip_roll": (+1, -90.0, 10.0, "hi"), "right_hip_yaw": (-1, -33.75, 56.25, "lo"),
    "right_hip_pitch": (-1, -108.75, 56.25, "hi"), "right_knee_pitch": (-1, 0.0, 140.0, "lo"),
    "right_ankle_pitch": (-1, -30.0, 60.0, "lo"), "right_ankle_roll": (-1, -15.0, 15.0, "hi"),
}
HIPS = ("hip_roll", "hip_yaw", "hip_pitch")
SPAN_TOL_DEG = 3.0                                # 실제 폭과 모델 폭이 이만큼 안이면 같다고 본다
# 수업 모델 v1 메쉬 충돌 검사의 한계 [deg] (실측이 아님). MotorTestGUI/motorgui/config.py의 MECH_STOPS_DEG를
# 이 표의 드라이브 좌표(MJCF와 부호가 반대인 관절이 있음)로 바꾼 값. None = 자료 없음 (hip roll은 양쪽 모두 없음).
# 무릎과 발목은 메쉬 한계가 MJCF 한계와 같다고 적혀 있다.
MESH = {k: (v[1], v[2]) for k, v in DRIVE.items() if k.split("_", 1)[1] not in HIPS}
MESH.update({
    "left_hip_yaw": (-53.38, None), "left_hip_pitch": (-133.09, 75.55),
    "right_hip_yaw": (None, 54.85), "right_hip_pitch": (-133.11, 75.55),
})
START_TOL_DEG = 12.0                              # 시작 자세 허용 오차 (24° 칸 판단과 같은 값)
CONTROL_POSITION, INPUT_PASSTHROUGH = 3, 1       # ODrive 0.5.1 control_mode, input_mode
HOLD_ERR_DEG = 2.0                                # 고정한 앞쪽 관절이 이만큼 밀리면 중단

class Abort(RuntimeError):
    pass


def joint_key(full):
    return full[4:-6]            # leg_left_knee_pitch_joint -> left_knee_pitch


def part_of(key):
    return key.split("_", 1)[1]


def wrap_turn(x):
    return (x + 0.5) % 1.0 - 0.5


class Link:
    """버스를 계속 읽어서 node별 최근 엔코더, Iq, heartbeat를 보관한다 (읽기 스레드 하나)."""

    def __init__(self, bus, nodes):
        self.bus = bus
        self.state = {n: {"enc": None, "enc_t": 0.0, "iq": None, "iq_t": 0.0, "hb": None, "hb_t": 0.0} for n in nodes}
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.error = None
        self.last_send = 0.0
        self.thread = threading.Thread(target=self._rx, daemon=True)
        self.thread.start()

    def _rx(self):
        while not self.done.is_set():
            try:
                msg = self.bus.recv(0.05)
            except Exception as e:  # noqa: BLE001
                self.error = e
                return
            if msg is None or msg.is_remote_frame or msg.is_extended_id:
                continue
            node, cmd = cs.split_id(msg.arbitration_id)
            st = self.state.get(node)
            data = bytes(msg.data)
            if st is None or len(data) < 8:
                continue
            now = time.monotonic()
            with self.lock:
                if cmd == cs.HEARTBEAT:
                    st["hb"] = (struct.unpack("<I", data[:4])[0], data[4])      # (axis_error, axis_state)
                    st["hb_t"] = now
                elif cmd == cs.GET_ENCODER_ESTIMATES:
                    st["enc"] = struct.unpack("<ff", data[:8])
                    st["enc_t"] = now
                elif cmd == cs.GET_IQ:
                    st["iq"] = struct.unpack("<ff", data[:8])
                    st["iq_t"] = now

    def send(self, node, cmd, data=b"", rtr=False):
        wait = 0.003 - (time.monotonic() - self.last_send)    # 프레임 사이 최소 간격
        if wait > 0:
            time.sleep(wait)
        if rtr:
            msg = can.Message(arbitration_id=cs.arb_id(node, cmd), is_remote_frame=True, dlc=8, is_extended_id=False)
        else:
            msg = can.Message(arbitration_id=cs.arb_id(node, cmd), data=data.ljust(8, b"\x00"), is_extended_id=False)
        self.bus.send(msg)
        self.last_send = time.monotonic()

    def get(self, node):
        with self.lock:
            return dict(self.state[node])

    def close(self):
        self.done.set()
        self.thread.join(timeout=1.0)


class Session:
    def __init__(self, link, key, args, log):
        self.link, self.key, self.args, self.log = link, key, args, log
        _, self.node, self.motor = bench_joints.find(key)
        self.sign, self.lo, self.hi, self.side = DRIVE[key]
        side_name, part = key.split("_", 1)
        chain_before = CHAIN[:CHAIN.index(part)]
        self.holds = [bench_joints.find(f"{side_name}_{p}")[1] for p in chain_before]
        self.hold_target = {}
        self.last_hold_send = 0.0
        self.target = None
        self.active = False
        self.started = False
        self.t0 = time.monotonic()
        kt = params.MOTORS[self.motor]["kt"]
        self.iq_guard = args.torque_guard / (kt * params.GEAR_RATIO)       # 관절 토크 [Nm] -> 모터 전류 [A]
        self.stop_deg = self.lo if self.side == "lo" else self.hi
        if args.stop_deg is not None:
            self.stop_deg = args.stop_deg                  # 사람이 정한 스토퍼 각 (hip)
        self.other_deg = self.hi if self.side == "lo" else self.lo
        self.mesh_lo, self.mesh_hi = MESH.get(key, (None, None))
        self.is_hip = part in HIPS
        self.dir_turn = self.sign * (-1 if self.side == "lo" else +1)        # 스토퍼 쪽으로 가는 모터 위치 방향

    # ---- 읽기와 감시 ----
    def tick(self, phase, period=0.05):
        """한 주기: 요청 보내고 기다린 뒤 최신 값을 돌려준다. 이상이면 Abort."""
        nodes = [self.node, *self.holds]
        for n in nodes:
            self.link.send(n, cs.GET_ENCODER_ESTIMATES, rtr=True)
        self.link.send(self.node, cs.GET_IQ, rtr=True)
        time.sleep(period)
        now = time.monotonic()
        if self.link.error is not None:
            raise Abort(f"CAN 수신 오류: {self.link.error}")
        s = self.link.get(self.node)
        if s["enc"] is None or now - s["enc_t"] > 0.3:
            raise Abort("엔코더 응답이 끊겼습니다")
        if s["hb"] is None or now - s["hb_t"] > 1.5:
            raise Abort("heartbeat가 끊겼습니다")
        if s["hb"][0]:
            raise Abort(f"드라이버 에러 0x{s['hb'][0]:X}")
        if self.active and s["hb"][1] != 8:
            raise Abort(f"CLOSED_LOOP가 풀렸습니다 (상태 {s['hb'][1]})")
        for n in self.holds:
            h = self.link.get(n)
            if h["enc"] is None or now - h["enc_t"] > 0.3 or h["hb"] is None or now - h["hb_t"] > 1.5:
                raise Abort(f"고정 관절 node {n} 응답이 끊겼습니다")
            if h["hb"][0] or h["hb"][1] != 8:
                raise Abort(f"고정 관절 node {n} 상태 이상 (에러 0x{h['hb'][0]:X}, 상태 {h['hb'][1]})")
            if abs(h["enc"][0] - self.hold_target[n]) * TURN_DEG > HOLD_ERR_DEG:
                raise Abort(f"고정 관절 node {n}이 {HOLD_ERR_DEG:g}° 넘게 밀렸습니다")
        if now - self.last_hold_send > 0.2:
            for n in self.holds:
                self.link.send(n, cs.SET_INPUT_POS, struct.pack("<fhh", self.hold_target[n], 0, 0))
            self.last_hold_send = now
        iq = abs(s["iq"][1]) if s["iq"] is not None and now - s["iq_t"] < 0.3 else None
        out = {"t": now - self.t0, "pos": s["enc"][0], "vel": s["enc"][1], "iq": iq}
        self.log.writerow([f"{out['t']:.3f}", phase, f"{out['pos']:.5f}", f"{out['vel']:.4f}",
                           "" if iq is None else f"{iq:.3f}",
                           "" if self.target is None else f"{self.target:.5f}"])
        return out

    def set_target(self, pos):
        self.target = pos
        self.link.send(self.node, cs.SET_INPUT_POS, struct.pack("<fhh", pos, 0, 0))

    # ---- 시작과 끝 ----
    def preflight(self):
        """읽기만: 모든 관련 node가 에러 없는 IDLE이고 엔코더가 읽히는지."""
        nodes = [self.node, *self.holds]
        for n in nodes:
            self.link.send(n, cs.GET_ENCODER_ESTIMATES, rtr=True)
        self.link.send(self.node, cs.GET_VBUS, rtr=True)
        time.sleep(0.6)
        report = []
        for n in nodes:
            s = self.link.get(n)
            if s["hb"] is None or s["enc"] is None:
                raise Abort(f"node {n}에서 heartbeat 또는 엔코더 응답이 없습니다 (CAN 연결·버스 선택 확인)")
            if s["hb"][0] or s["hb"][1] != 1:
                raise Abort(f"node {n}이 에러 없는 IDLE이 아닙니다 (에러 0x{s['hb'][0]:X}, 상태 {s['hb'][1]})")
            report.append((n, s["enc"][0]))
        return report

    def enable(self, node, pos):
        self.link.send(node, cs.SET_CONTROLLER_MODES, struct.pack("<ii", CONTROL_POSITION, INPUT_PASSTHROUGH))
        self.link.send(node, cs.SET_INPUT_POS, struct.pack("<fhh", pos, 0, 0))
        self.link.send(node, cs.SET_AXIS_STATE, struct.pack("<I", 8))

    def wait_closed_loop(self, node, timeout=1.5):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            time.sleep(0.05)
            s = self.link.get(node)
            if s["hb"] and s["hb"][1] == 8 and s["hb_t"] > t0 and not s["hb"][0]:
                return
        raise Abort(f"node {node}이 CLOSED_LOOP로 들어가지 못했습니다")

    def start(self):
        self.started = True
        for n in self.holds:
            h = self.link.get(n)
            self.hold_target[n] = h["enc"][0]
            self.enable(n, self.hold_target[n])
            self.wait_closed_loop(n)
        s = self.link.get(self.node)
        self.target = s["enc"][0]
        self.enable(self.node, self.target)
        self.active = True
        self.wait_closed_loop(self.node)
        self.last_hold_send = time.monotonic()

    def idle_all(self):
        for _ in range(3):
            for n in [self.node, *self.holds]:
                with contextlib.suppress(Exception):
                    self.link.send(n, cs.SET_AXIS_STATE, struct.pack("<I", 1))
            time.sleep(0.02)
        self.active = False

    # ---- 움직임 ----
    def move_to(self, end, speed_deg_s, phase, tol_deg=0.3, timeout=120.0):
        """목표를 속도 제한으로 end까지 옮기고 도착(실제 위치가 tol 안)할 때까지 기다린다."""
        timeout = max(timeout, abs(end - self.target) * TURN_DEG / speed_deg_s * 1.5 + 15.0)
        t_start = time.monotonic()
        last = t_start
        while True:
            s = self.tick(phase)
            now = time.monotonic()
            dt = min(now - last, 0.1)
            last = now
            gap = end - self.target
            step = math.copysign(min(abs(gap), speed_deg_s * dt / TURN_DEG), gap) if gap else 0.0
            self.set_target(self.target + step)
            if abs(end - self.target) < 1e-9 and abs(end - s["pos"]) * TURN_DEG <= tol_deg:
                return s
            if now - t_start > timeout:
                raise Abort(f"{phase}: 시간 초과")

    def approach(self, direction, max_travel_deg, speed_deg_s, phase):
        """목표를 direction(모터 위치의 +1/-1) 쪽으로 speed [deg/s]로 밀며 스토퍼를 찾는다. 접촉 정보를 돌려준다."""
        a = self.args
        time_limit = max(a.timeout, max_travel_deg / speed_deg_s * 1.5 + 15.0)
        s0 = self.tick(phase)
        start = s0["pos"]
        limit = self.target + direction * max_travel_deg / TURN_DEG
        t_start = last = time.monotonic()
        hist = collections.deque()
        iq_hits = 0
        while True:
            s = self.tick(phase)
            now = time.monotonic()
            dt = min(now - last, 0.1)
            last = now
            gap = limit - self.target
            step = math.copysign(min(abs(gap), speed_deg_s * dt / TURN_DEG), gap) if gap else 0.0
            self.set_target(self.target + step)
            err = direction * (self.target - s["pos"]) * TURN_DEG        # 목표가 실제보다 앞선 양 [deg]
            moved = direction * (s["pos"] - start) * TURN_DEG
            hist.append((now, s["pos"]))
            while hist and now - hist[0][0] > a.stall_s:
                hist.popleft()
            span = (max(p for _, p in hist) - min(p for _, p in hist)) * TURN_DEG if len(hist) > 2 else 99.0
            stalled = now - t_start > a.stall_s and now - hist[0][0] >= 0.8 * a.stall_s and span <= a.stall_span_deg
            iq_hits = iq_hits + 1 if (s["iq"] is not None and s["iq"] >= self.iq_guard) else 0
            if moved < -2.0:
                raise Abort(f"{phase}: 반대 방향으로 {-moved:.1f}° 움직였습니다 (방향 부호 확인)")
            if err > a.max_track_deg:
                raise Abort(f"{phase}: 목표와 실제 차이가 {err:.1f}°입니다")
            if err >= 0.5 and iq_hits >= 3:
                return self._contact(s, "Iq", err, moved, now - t_start)
            if err >= 0.5 and stalled and moved >= a.min_move_deg:
                return self._contact(s, "정지", err, moved, now - t_start)
            if abs(limit - self.target) < 1e-9 and abs(limit - s["pos"]) * TURN_DEG < 0.3:
                raise Abort(f"{phase}: 최대 이동 거리 {max_travel_deg:.0f}° 안에서 스토퍼를 못 찾았습니다")
            if now - t_start > time_limit:
                raise Abort(f"{phase}: 시간 초과")

    def _contact(self, s, how, err, moved, dur):
        self.set_target(s["pos"])         # 더 밀지 않는다
        return {"pos": s["pos"], "iq": s["iq"], "err_deg": err, "moved_deg": moved, "how": how, "dur": dur}

    def settle(self, seconds=0.6):
        """목표를 접촉 위치에 두고(밀지 않고) 잠시 기다린 뒤 평균 위치를 돌려준다."""
        t0 = time.monotonic()
        ps = []
        while time.monotonic() - t0 < seconds:
            s = self.tick("settle")
            if time.monotonic() - t0 > 0.3:
                ps.append(s["pos"])
        return sum(ps) / len(ps)


def mean(x):
    return sum(x) / len(x)


def std(x):
    if len(x) < 2:
        return 0.0
    m = mean(x)
    return math.sqrt(sum((v - m) ** 2 for v in x) / (len(x) - 1))


def enc_ref_from(p_turn, sign, q_known_deg):
    """영점 자세의 엔코더 각도 (turn, 0~1). legs/robot.py enc_at_zero_pose와 같은 식 (ZERO_POSE = 0)."""
    return (p_turn + sign * (0.0 - math.radians(q_known_deg)) * TPR) % 1.0


def reach_deg(sess, near=True):
    """그쪽 스토퍼를 찾을 때 가야 할 거리의 기준 [deg]: 모델 두 가지(MJCF, 메쉬) 중 먼 쪽."""
    cands = [abs(sess.stop_deg if near else sess.other_deg)]
    mesh = sess.mesh_lo if (sess.side == "lo") == near else sess.mesh_hi
    if mesh is not None:
        cands.append(abs(mesh))
    return max(cands)


def run_measure(sess, args):
    a = args
    travel = reach_deg(sess, True) + START_TOL_DEG + 8.0 if a.max_travel is None else a.max_travel
    trials = []
    start_pos = sess.link.get(sess.node)["enc"][0]
    for i in range(a.repeat):
        print(f"--- 시험 {i + 1}/{a.repeat}: 거친 접근 {a.coarse_speed:g}°/s (최대 {travel:.0f}°)")
        c = sess.approach(sess.dir_turn, travel, a.coarse_speed, f"coarse{i + 1}")
        print(f"    접촉({c['how']}): {c['moved_deg']:+.2f}° 이동, 목표 차이 {c['err_deg']:.2f}°, Iq {c['iq'] if c['iq'] is None else round(c['iq'], 2)} A")
        sess.move_to(c["pos"] - sess.dir_turn * a.backoff_deg / TURN_DEG, a.backoff_speed, f"backoff{i + 1}")
        print(f"--- 시험 {i + 1}/{a.repeat}: 정밀 접근 {a.fine_speed:g}°/s")
        f = sess.approach(sess.dir_turn, a.backoff_deg + 6.0, a.fine_speed, f"fine{i + 1}")
        free = sess.settle()
        print(f"    접촉({f['how']}): 위치 {f['pos']:.5f} turn, 놓은 뒤 {free:.5f} turn, Iq {f['iq'] if f['iq'] is None else round(f['iq'], 2)} A")
        trial = {"coarse_turn": c["pos"], "fine_turn": f["pos"], "free_turn": free,
                 "coarse_iq": c["iq"], "fine_iq": f["iq"], "coarse_err_deg": c["err_deg"], "fine_err_deg": f["err_deg"]}
        if a.span:
            other_dir = -sess.dir_turn
            print("--- 반대쪽 스토퍼 (폭 측정)")
            sess.move_to(start_pos, a.return_speed, f"return_mid{i + 1}")
            span_travel = reach_deg(sess, False) + START_TOL_DEG + 8.0
            o = sess.approach(other_dir, span_travel, a.coarse_speed, f"span_coarse{i + 1}")
            sess.move_to(o["pos"] - other_dir * a.backoff_deg / TURN_DEG, a.backoff_speed, f"span_backoff{i + 1}")
            o = sess.approach(other_dir, a.backoff_deg + 6.0, a.fine_speed, f"span_fine{i + 1}")
            trial["other_turn"] = o["pos"]
            trial["other_iq"] = o["iq"]
        sess.move_to(start_pos, a.return_speed, f"return{i + 1}", tol_deg=1.5)
        trials.append(trial)
    return trials


def summarize(sess, trials, args):
    """시험 결과 표와 enc_ref 후보. 돌려주는 값은 JSON으로 저장된다."""
    use = "fine_turn" if args.use == "contact" else "free_turn"
    # 접촉 위치가 스토퍼보다 press_deg만큼 더 눌린 곳이면, 스토퍼 위치는 그만큼 되돌린 곳이다
    ref = [enc_ref_from(t[use] - sess.dir_turn * args.press_deg / TURN_DEG, sess.sign, sess.stop_deg) for t in trials]
    base = ref[0]
    rel = [wrap_turn(r - base) * TURN_DEG for r in ref]
    fine = [wrap_turn(t["fine_turn"] - trials[0]["fine_turn"]) * TURN_DEG for t in trials]
    coarse_fine = [wrap_turn(t["coarse_turn"] - t["fine_turn"]) * TURN_DEG * sess.dir_turn for t in trials]
    press = [wrap_turn(t["fine_turn"] - t["free_turn"]) * TURN_DEG * sess.dir_turn for t in trials]
    enc_ref = (base + wrap_turn(mean([wrap_turn(r - base) for r in ref]))) % 1.0
    out = {"joint": sess.key, "node": sess.node, "stop_side": sess.side, "stop_deg_model": sess.stop_deg,
           "use": use, "press_deg_correction": args.press_deg, "enc_ref": enc_ref, "trials": trials,
           "std_deg": std(rel), "fine_std_deg": std(fine),
           "mean_coarse_minus_fine_deg": mean(coarse_fine), "mean_press_deg": mean(press)}
    print()
    label = "지정" if args.stop_deg is not None else "모델"
    print(f"=== {sess.key} (node {sess.node}, 스토퍼 {sess.side} = {label} {sess.stop_deg:+.2f}°, 접근 방향 {sess.dir_turn:+d}) ===")
    print(f"{'시험':>4} {'정밀 접촉 상대[deg]':>20} {'거친-정밀[deg]':>15} {'눌림(접촉-놓음)[deg]':>22} {'정밀 Iq[A]':>11} {'enc_ref[turn]':>14}")
    for i, t in enumerate(trials):
        iq = "-" if t["fine_iq"] is None else f"{t['fine_iq']:.2f}"
        print(f"{i + 1:>4} {fine[i]:>20.3f} {coarse_fine[i]:>15.3f} {press[i]:>22.3f} {iq:>11} {ref[i]:>14.6f}")
    print(f"재현성(표준편차): enc_ref {out['std_deg']:.3f}° | 정밀 접촉 위치 {out['fine_std_deg']:.3f}° | 평균 눌림 {out['mean_press_deg']:.3f}° | 평균 거친-정밀 {out['mean_coarse_minus_fine_deg']:.3f}°")
    print(f"enc_ref 후보 = {enc_ref:.6f} turn  (사용한 위치: {'접촉 순간' if args.use == 'contact' else '밀지 않고 놓은 뒤'}, 눌림 보정 {args.press_deg:+g}°)")
    out["stop_deg_used"] = sess.stop_deg
    if all("other_turn" in t for t in trials):
        spans = [abs(t["other_turn"] - t["fine_turn"]) * TURN_DEG for t in trials]
        real = mean(spans)
        model_span = abs(sess.hi - sess.lo)
        both = sess.mesh_lo is not None and sess.mesh_hi is not None
        mesh_span = abs(sess.mesh_hi - sess.mesh_lo) if both else None
        out["span_deg"] = real
        out["model_span_deg"] = model_span
        out["mesh_span_deg"] = mesh_span
        print(f"실제 가동 폭 {real:.2f}° (시험 {', '.join(f'{x:.2f}' for x in spans)}) | 모델(MJCF) 폭 {model_span:.2f}° | 차이 {real - model_span:+.2f}°")
        mjcf_ok = abs(real - model_span) <= SPAN_TOL_DEG
        mesh_ok = mesh_span is not None and abs(real - mesh_span) <= SPAN_TOL_DEG
        if mesh_span is not None:
            print(f"  메쉬 기구 폭 {mesh_span:.2f}° | 차이 {real - mesh_span:+.2f}°")
        elif sess.is_hip:
            print("  메쉬 폭: 한쪽 한계만 알려져 있어 폭을 비교할 수 없습니다 (MJCF 폭만 비교)")
        out["span_ok"] = mjcf_ok or mesh_ok
        if mesh_ok and (not mjcf_ok or abs(real - mesh_span) < abs(real - model_span)):
            out["closest"] = "mesh"
            near = sess.mesh_lo if sess.side == "lo" else sess.mesh_hi
        elif mjcf_ok:
            out["closest"] = "mjcf"
            near = (sess.lo if sess.side == "lo" else sess.hi)
        else:
            out["closest"] = None
            near = None
        if not out["span_ok"]:
            print(f"  ※ 폭이 두 모델 모두와 {SPAN_TOL_DEG:g}° 넘게 다릅니다: 스토퍼가 모델과 같다는 가정이 틀렸을 수 있습니다. 확인 전에는 저장하지 마세요.")
        elif near is not None and sess.is_hip:
            names = {"mesh": "메쉬 기구", "mjcf": "MJCF"}
            print(f"  → 실제 폭은 {names[out['closest']]}와 같습니다. 이 모델로 영점을 잡으려면 저장할 때 --stop_deg {near:+.2f}")
    old = json.loads(Path(args.calib).read_text()).get(sess.key, {}).get("enc_ref") if Path(args.calib).exists() else None
    if old is not None:
        diff = wrap_turn(enc_ref - old) * TURN_DEG
        out["old_enc_ref"], out["diff_to_saved_deg"] = old, diff
        print(f"저장되어 있던 값 {old:.6f} 과의 차이: 관절 {diff:+.2f}° (이 크기만큼 지금 영점이 다르게 잡혀 있었다는 뜻)")
    else:
        print(f"{args.calib}에 {sess.key} 값이 없습니다")
    return out


def save_calib(path, key, enc_ref):
    path = Path(path)
    data = json.loads(path.read_text()) if path.exists() else {}
    data[key] = {"enc_ref": round(float(enc_ref), 6), "ref_pose": 0.0}
    path.write_text(json.dumps(data, indent=1) + "\n")


def run_check(sess, args):
    """저장된 enc_ref로 영점에서 얼마나 떨어져 있는지 보여 준다 (--go면 0°로 이동)."""
    data = json.loads(Path(args.calib).read_text()) if Path(args.calib).exists() else {}
    if sess.key not in data:
        raise Abort(f"{args.calib}에 {sess.key}의 enc_ref가 없습니다. 먼저 --save로 측정하세요.")
    ref = data[sess.key]["enc_ref"]
    p = sess.link.get(sess.node)["enc"][0]
    d = wrap_turn(p - ref)
    q = sess.sign * d * TURN_DEG
    print(f"{sess.key}: 저장된 영점 기준으로 지금 각도 {q:+.2f}°  (엔코더 {p:.5f} turn, enc_ref {ref:.6f})")
    if abs(q) > START_TOL_DEG:
        print(f"  ※ {START_TOL_DEG:g}°를 넘습니다: 24° 칸이 틀렸거나 영점 자세에서 멀리 있습니다. 다리를 영점 자세로 두고 다시 전원을 켜세요.")
        return
    if not args.go:
        print("스토퍼에 기댄 자세에서는 0° 근처여야 합니다. 0° 자세로 보내려면 --go를 붙이세요 (눈으로 곧게 서는지 봅니다).")
        return
    sess.start()
    print("0° 자세로 이동합니다 (고정 관절: 앞쪽 관절들)")
    sess.move_to(p - d, args.return_speed, "check_go")
    input("0° 자세입니다. 확인하고 Enter를 누르면 힘을 풉니다 (다리를 받치세요). ")


def open_virtual(args, key, sess_nodes):
    """장치 없이 리허설: 가상 CAN에 가짜 드라이버를 띄우고 스토퍼 용수철을 단다."""
    from bench.sim import start_virtual_can
    node = bench_joints.find(key)[1]
    odrvs = {}
    for n, m in sess_nodes:
        odrvs[n] = start_virtual_can("auto_zero", n, m)
    odrv = odrvs[node]
    side = DRIVE[key]
    sign, side_name = side[0], side[3]
    dir_turn = sign * (-1 if side_name == "lo" else +1)
    start = odrv._act.pos_turn
    stops = [(dir_turn, start + dir_turn * args.sim_stop_deg / TURN_DEG)]
    if args.sim_other_deg is not None:
        stops.append((-dir_turn, start - dir_turn * args.sim_other_deg / TURN_DEG))

    def spring():
        while True:
            pos = odrv._act.pos_turn
            torque = 0.0
            for d, stop_turn in stops:
                over = d * (pos - stop_turn)
                if over > 0:
                    torque -= d * 3000.0 * over * 2 * math.pi / params.GEAR_RATIO
            odrv.ext_torque = torque
            time.sleep(0.001)

    threading.Thread(target=spring, daemon=True).start()
    print(f"[SIM] 가상 스토퍼: 시작 위치에서 {args.sim_stop_deg:g}° 앞" +
          (f", 반대쪽 {args.sim_other_deg:g}°" if args.sim_other_deg is not None else ""))
    return can.Bus(interface="virtual", channel="auto_zero", receive_own_messages=False)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--joint", required=True, help="예: left_knee_pitch, right_ankle_roll")
    ap.add_argument("--interface", default="slcan", choices=["slcan", "gs_usb", "pcan", "virtual"])
    ap.add_argument("--channel", default=None, help="slcan은 COM 포트 (비우면 자동 탐색)")
    ap.add_argument("--bitrate", type=int, default=params.CAN_BITRATE)
    ap.add_argument("--repeat", type=int, default=3, help="같은 스토퍼를 접근하는 횟수 (재현성)")
    ap.add_argument("--dry_run", action="store_true", help="읽기만 하고 움직이지 않는다")
    ap.add_argument("--save", action="store_true", help="결과 enc_ref를 --calib 파일에 쓴다")
    ap.add_argument("--force", action="store_true", help="재현성 검사를 통과하지 못해도 저장")
    ap.add_argument("--calib", default=str(CALIB), help="calibration.json 경로 (기본 legs/calibration.json)")
    ap.add_argument("--span", action="store_true", help="반대쪽 스토퍼까지 실제 폭도 잰다 (hip은 항상 켜짐)")
    ap.add_argument("--stop_deg", type=float, default=None,
                    help="접근하는 스토퍼의 관절 각 [deg, 이 표의 드라이브 좌표]. hip은 이걸 줘야 저장한다 (--span 결과의 '→' 줄 참고)")
    ap.add_argument("--check", action="store_true", help="저장된 영점으로 읽은 각도를 보여 준다")
    ap.add_argument("--go", action="store_true", help="--check와 함께: 0°로 이동하고 Enter까지 유지")
    ap.add_argument("--use", choices=["free", "contact"], default="free", help="enc_ref에 쓸 위치: 밀지 않고 놓은 뒤 / 접촉 순간")
    ap.add_argument("--press_deg", type=float, default=0.0, help="접촉 때 스토퍼를 넘어 눌린 양 보정 [관절 deg]")
    ap.add_argument("--torque_guard", type=float, default=3.0, help="접촉 판정과 안전 한계 [관절 Nm]")
    ap.add_argument("--coarse_speed", type=float, default=2.0, help="[관절 deg/s]")
    ap.add_argument("--fine_speed", type=float, default=0.7)
    ap.add_argument("--backoff_speed", type=float, default=1.5)
    ap.add_argument("--return_speed", type=float, default=3.0)
    ap.add_argument("--backoff_deg", type=float, default=3.0)
    ap.add_argument("--max_travel", type=float, default=None, help="스토퍼를 찾는 최대 거리 [deg] (기본: |스토퍼 각| + 20)")
    ap.add_argument("--stall_s", type=float, default=0.6, help="정지 판정 시간 [s]")
    ap.add_argument("--stall_span_deg", type=float, default=0.15, help="정지 판정: 이 시간 동안 위치 변화 한계 [deg]")
    ap.add_argument("--min_move_deg", type=float, default=0.3, help="정지 판정에 필요한 최소 이동 [deg]")
    ap.add_argument("--max_track_deg", type=float, default=6.0, help="목표-실제 차이가 이 값을 넘으면 중단 [deg]")
    ap.add_argument("--timeout", type=float, default=90.0, help="한 번의 접근 시간 제한 [s]")
    ap.add_argument("--sim_stop_deg", type=float, default=10.0, help="virtual: 가상 스토퍼까지 거리 [deg]")
    ap.add_argument("--sim_other_deg", type=float, default=None, help="virtual: 반대쪽 가상 스토퍼까지 거리 [deg] (--span 리허설)")
    args = ap.parse_args()

    key = args.joint if args.joint in DRIVE else joint_key(bench_joints.find(args.joint)[0])
    if args.repeat < 1:
        sys.exit("--repeat는 1 이상")
    _, node, motor = bench_joints.find(key)
    side_name, part = key.split("_", 1)
    chain_nodes = [(bench_joints.find(f"{side_name}_{p}")[1], bench_joints.find(f"{side_name}_{p}")[2])
                   for p in CHAIN[:CHAIN.index(part) + 1]]

    if args.interface == "virtual":
        bus = open_virtual(args, key, chain_nodes)
    else:
        args.node, args.sim_motor = node, motor
        bus = cs.open_bus(args)

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now(datetime.timezone.utc).astimezone().strftime("%Y%m%d_%H%M%S")  # noqa: UP017 (timezone.utc: also Python 3.10)
    log_path = LOG_DIR / f"{stamp}_{key}.csv"
    link = Link(bus, [n for n, _ in chain_nodes])
    sess = None
    with open(log_path, "w", newline="", encoding="utf-8") as f:
        log = csv.writer(f)
        log.writerow(["t_s", "phase", "pos_turn", "vel_turn_s", "iq_A", "target_turn"])
        sess = Session(link, key, args, log)
        try:
            report = sess.preflight()
            print(f"{key}: node {node} ({motor}), 고정할 앞쪽 관절 node {sess.holds or '없음'}")
            for n, p in report:
                print(f"  node {n}: 엔코더 {p:.5f} turn")
            shown_travel = reach_deg(sess, True) + START_TOL_DEG + 8 if args.max_travel is None else args.max_travel
            src = "지정" if args.stop_deg is not None else "모델"
            print(f"스토퍼: {sess.side} = {src} {sess.stop_deg:+.2f}° | 접근 방향 {sess.dir_turn:+d} | 접촉 판정 Iq ≥ {sess.iq_guard:.2f} A "
                  f"(관절 {args.torque_guard:g} Nm) | 최대 {shown_travel:.0f}°")
            if args.dry_run:
                print("--dry_run: 여기까지 읽기만 했습니다.")
                return
            if args.check:
                run_check(sess, args)
                return
            input("로봇이 매달려 있고 영점 자세(±12°)이며 전원 차단 수단이 손 닿는 곳에 있나요? Enter로 시작, Ctrl+C로 취소 ")
            if sess.is_hip:
                args.span = True
                print("hip: 다리가 크게 휘두르며 양쪽 스토퍼까지 갑니다. 다리 주변(다른 다리, 몸통, 손)을 비우고 시작하세요.")
                print("     중력 토크가 크면 접촉(Iq)이 스토퍼보다 일찍 잡힙니다: 이동량이 모델 거리보다 많이 짧으면 --torque_guard를 올립니다.")
            sess.start()
            trials = run_measure(sess, args)
            sess.idle_all()
            out = summarize(sess, trials, args)
            (LOG_DIR / f"{stamp}_{key}.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
            print(f"로그: {log_path} / {log_path.with_suffix('.json')}")
            if args.save:
                if out["std_deg"] > 0.5 and not args.force:
                    print(f"재현성이 나쁩니다 (표준편차 {out['std_deg']:.2f}° > 0.5°): 저장하지 않았습니다. 원인을 보고 다시 하거나 --force")
                elif sess.is_hip and args.stop_deg is None and not args.force:
                    print("hip은 --stop_deg로 쓸 스토퍼 각을 정해야 저장합니다 (위 '→ 저장하려면' 줄 참고). 저장하지 않았습니다.")
                elif out.get("span_ok") is False and not args.force:
                    print("가동 폭이 모델과 3° 넘게 달라서 저장하지 않았습니다 (원인을 확인하거나 --force)")
                elif args.repeat < 2 and not args.force:
                    print("--repeat 2 이상이어야 저장합니다 (또는 --force)")
                else:
                    save_calib(args.calib, key, out["enc_ref"])
                    print(f"저장했습니다: {args.calib} [{key}] enc_ref = {out['enc_ref']:.6f}")
            else:
                print("--save가 없어서 파일은 바꾸지 않았습니다.")
        except Abort as e:
            print(f"\n[중단] {e}")
            sys.exit(1)
        except KeyboardInterrupt:
            print("\n[중단] 사용자 취소")
            sys.exit(1)
        finally:
            if sess.started:
                sess.idle_all()
            link.close()
            with contextlib.suppress(Exception):
                bus.shutdown()


if __name__ == "__main__":
    main()
