#!/usr/bin/env python3
"""MotorTestGUI ⇄ Radxa ⇄ CANable 중계 (CAN 프레임을 그대로 주고받음).

PC의 GUI가 SSH로 이 파일을 Radxa에 복사하고 실행한다 (motorgui/radxa_link.py). 연결은 SSH 터널을 거친다:
  GUI ──TCP(127.0.0.1)──ssh -L──> Radxa의 유닉스 소켓 ──> 이 프로그램 ──> CANable(들) ──> 드라이버

표준 라이브러리만 쓴다 (Radxa에 패키지를 설치하지 않음). Python 3.9 이상, Linux.
CAN 장치:
  --slcan auto            CANable 출고 펌웨어(slcan)를 /dev/ttyACM*로 직접 연다 (USB VID:PID 16d0:117e, 기본)
  --slcan /dev/ttyACM0,/dev/ttyACM1
  --socketcan can0,can1   SocketCAN (candleLight 펌웨어나 slcand). 비트레이트는 ip link로 미리 설정
  --pycan virtual:a,b     python-can으로 열기 (PC에서 시험할 때만)

안전:
  - 이 프로그램은 스스로 상태 명령을 보내지 않는다. 예외는 '모두 힘 풀기(IDLE)'뿐:
    GUI에서 아무것도 안 온 지 --watchdog 초(기본 3 s, 2026-12-15 전에는 0.5 s)가 지나면
    지금까지 본 모든 node에 IDLE(Set Axis State 1)을 두 번 보낸다. 그 전에 통신이 돌아오면 힘은 그대로다.
  - 연결이 예고 없이 닫혀도(GUI가 죽음, SSH 끊김) 마지막 수신부터 같은 시간을 기다린 뒤 IDLE.
    GUI에서 '연결 끊기'를 눌러 닫으면(BYE) 바로 IDLE.
  - --exit-on-stdin-eof: SSH가 끊기면(표준 입력이 닫히면) 위 대기가 끝난 뒤 IDLE을 보내고 끝난다.
  - CAN 장치는 TIOCEXCL로 독점해서 다른 프로그램과 동시에 열리지 않는다.

통신 (작은 끝, 메시지 = 머리 <BH>(종류, 길이) + 내용):
  1 FRAME    양방향  <BBBxI8s> 버스 번호, 플래그(1 확장 ID, 2 RTR), DLC, ID, 데이터 8바이트
  2 PING     GUI→    <dI> 보낸 시각, 번호   →  3 PONG 같은 내용
  4 INFO     →GUI    JSON (연결 직후: 버스 목록, 비트레이트, 버전, IMU 지원 여부)
  5 LOG      →GUI    UTF-8 글
  6 IMU      →GUI    JSON 한 줄 (imu_reader.py 출력, 표본은 약 50 Hz로 솎음. 끝나면 {"type": "exit", ...})
  7 IMU_CMD  GUI→    JSON {"cmd": "start", "opts": {sensor, bus, port, baud, axes, out_hz}} 또는 {"cmd": "stop"}
  8 POLICY_CMD GUI→  JSON {"cmd": "start", policy, turn_policy(서기·회전, 없으면 정책 하나), joints, torque_clamp,
                      limit_nm, tilt_limit_deg, command, log_name}
                     / "floor" (v: 켜는 순간의 명령, 없으면 그대로) / "command" (v) / "stand" (정책 끄고 서기 자세 유지)
                     / "stop"
  10 BYE     GUI→    빈 내용. 일부러 끊는다는 알림 (이것 없이 닫히면 --watchdog 초 동안 힘을 유지)
  9 POLICY   →GUI    JSON (started: Radxa가 정한 정책·한계, status 10 Hz (mode: 지금 도는 정책 walk/turn), stopped, error)
  INFO의 policy: {files, missing, policies: [{name, torque_clamp_nm, switch_stand_policy}]} (Radxa ~/motor_bridge/policies/에 있는 정책)

IMU: GUI가 IMU_CMD start를 보내면 같은 폴더의 imu_reader.py를 별도 프로세스로 띄운다 (BMI088이면 numpy·smbus2가
그 프로세스에만 필요). IMU가 멈추거나 오류가 나도 CAN 중계와 감시(IDLE)에는 영향이 없다. GUI 연결이 끊기면 IMU도 끈다.

정책 보행: POLICY_CMD start를 받으면 walk_policy.py(numpy, onnxruntime, PyYAML)를 불러 RL 세션의 run_walk_test()를
이 프로세스의 스레드로 돌린다 (CAN 장치와 IMU 값을 직접 씀). GUI에서 IDLE 프레임이 오거나(Esc), 멈춤 명령, 연결 끊기(BYE),
감시(3 s) 중 하나면 정책을 멈추고 모든 node를 IDLE로 둔다. GUI가 조용한 동안에도 정책은 계속 돌고,
0.5 s 넘게 조용하면 속도 명령을 0으로 본다 (walk_policy.py COMMAND_QUIET_S, 통신이 돌아오면 GUI 명령으로).
"""
import argparse
import errno
import glob
import json
import math
import os
import re
import select
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque

VERSION = "2026-12-15"   # 12-15: GUI 통신이 끊겨도 3 s 동안 힘 유지 (전에는 0.5 s)
WATCHDOG_S = 3.0
CANABLE_IDS = {("16d0", "117e")}
SLCAN_BITRATE = {10000: b"0", 20000: b"1", 50000: b"2", 100000: b"3", 125000: b"4", 250000: b"5",
                 500000: b"6", 750000: b"7", 1000000: b"8"}
HDR = struct.Struct("<BH")
FRAME = struct.Struct("<BBBxI8s")
PING = struct.Struct("<dI")
T_FRAME, T_PING, T_PONG, T_INFO, T_LOG, T_IMU, T_IMU_CMD, T_POLICY_CMD, T_POLICY = 1, 2, 3, 4, 5, 6, 7, 8, 9
T_BYE = 10
QUIET_LOG_S = 0.5               # 이보다 오래 조용했다가 돌아오면 GUI 기록에 남김
F_EXT, F_RTR = 1, 2
SET_AXIS_STATE, STATE_IDLE = 0x007, 1
IMU_READER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "imu_reader.py")
AXIS_RE = re.compile(r"^[+-]?[xyz]$")
IMU_GUI_PERIOD = 0.018          # GUI로 보내는 IMU 표본 간격 (약 50 Hz). 정책은 모든 표본을 씀

try:                            # 정책 보행 (표준 라이브러리만 불러옴. numpy 등은 시작할 때)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import walk_policy
except ImportError:
    walk_policy = None


def log(text):
    try:
        print(f"[bridge] {text}", file=sys.stderr, flush=True)
    except (OSError, ValueError):       # SSH가 죽어 표준 오류가 닫힘: 여기서 예외가 나면 힘 풀기까지 못 간다
        pass


# ---------------------------------------------------------------------- CAN 장치
class SlcanTty:
    """CANable 출고 펌웨어(slcan)를 직렬 장치로 직접 다룬다."""

    kind = "slcan"

    def __init__(self, path, bitrate):
        import fcntl
        import termios
        import tty
        self.name = os.path.basename(path)
        self.path = path
        self._lock = threading.Lock()
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)      # 다른 프로그램이 같이 열지 못하게
        except OSError:
            pass
        tty.setraw(self.fd)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        code = SLCAN_BITRATE.get(int(bitrate))
        if code is None:
            raise ValueError(f"slcan이 지원하지 않는 비트레이트: {bitrate}")
        self._write(b"C\r")
        time.sleep(0.05)
        self._write(b"S" + code + b"\r")
        self._write(b"O\r")
        self.serial = _usb_attr(path, "serial")

    def _write(self, data):
        with self._lock:
            view = memoryview(data)
            while view:
                n = os.write(self.fd, view)
                view = view[n:]

    def send(self, can_id, flags, dlc, data):
        dlc = max(0, min(8, dlc))
        if flags & F_EXT:
            head = (b"R" if flags & F_RTR else b"T") + b"%08X%d" % (can_id & 0x1FFFFFFF, dlc)
        else:
            head = (b"r" if flags & F_RTR else b"t") + b"%03X%d" % (can_id & 0x7FF, dlc)
        body = b"" if flags & F_RTR else data[:dlc].hex().upper().encode()
        self._write(head + body + b"\r")

    def run(self, on_frame, stop):
        buf = b""
        while not stop.is_set():
            r, _, _ = select.select([self.fd], [], [], 0.2)
            if not r:
                continue
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise OSError("장치가 닫힘")
            buf += chunk
            while True:
                i = buf.find(b"\r")
                j = buf.find(b"\x07")
                if i < 0 and j < 0:
                    break
                k = min(x for x in (i, j) if x >= 0)
                line, buf = buf[:k], buf[k + 1:]
                fr = parse_slcan(line)
                if fr is not None:
                    on_frame(*fr)
            if len(buf) > 4096:
                buf = b""

    def close(self):
        try:
            self._write(b"C\r")
        except OSError:
            pass
        try:
            os.close(self.fd)
        except OSError:
            pass


def parse_slcan(line):
    """slcan 한 줄 -> (id, flags, dlc, data8) 또는 None."""
    if not line:
        return None
    c = line[:1]
    try:
        if c in (b"t", b"r"):
            can_id, dlc, p, flags = int(line[1:4], 16), int(line[4:5]), 5, 0
        elif c in (b"T", b"R"):
            can_id, dlc, p, flags = int(line[1:9], 16), int(line[9:10]), 10, F_EXT
        else:
            return None
        dlc = min(dlc, 8)
        if c in (b"r", b"R"):
            return can_id, flags | F_RTR, dlc, bytes(8)
        data = bytes.fromhex(line[p:p + 2 * dlc].decode())
        return can_id, flags, dlc, data.ljust(8, b"\x00")
    except (ValueError, IndexError):
        return None


class SocketCan:
    kind = "socketcan"
    _FMT = struct.Struct("=IB3x8s")

    def __init__(self, ifname, bitrate=None):
        self.name = ifname
        self.serial = None
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((ifname,))
        self.sock.settimeout(0.2)

    def send(self, can_id, flags, dlc, data):
        cid = can_id & (0x1FFFFFFF if flags & F_EXT else 0x7FF)
        if flags & F_EXT:
            cid |= socket.CAN_EFF_FLAG
        if flags & F_RTR:
            cid |= socket.CAN_RTR_FLAG
        self.sock.send(self._FMT.pack(cid, dlc, data[:8].ljust(8, b"\x00")))

    def run(self, on_frame, stop):
        while not stop.is_set():
            try:
                raw = self.sock.recv(16)
            except socket.timeout:
                continue
            cid, dlc, data = self._FMT.unpack(raw)
            if cid & socket.CAN_ERR_FLAG:
                continue
            flags = (F_EXT if cid & socket.CAN_EFF_FLAG else 0) | (F_RTR if cid & socket.CAN_RTR_FLAG else 0)
            on_frame(cid & (0x1FFFFFFF if flags & F_EXT else 0x7FF), flags, dlc, data)

    def close(self):
        self.sock.close()


class PyCan:
    """python-can으로 연다 (PC에서 시험할 때). 예: virtual:a,b  slcan:COM16"""

    kind = "pycan"

    def __init__(self, interface, channel, bitrate):
        import can
        self._can = can
        self.name = f"{interface}:{channel}"
        self.serial = None
        kw = {"receive_own_messages": False} if interface == "virtual" else {"bitrate": bitrate}
        self.bus = can.Bus(interface=interface, channel=channel, **kw)

    def send(self, can_id, flags, dlc, data):
        self.bus.send(self._can.Message(arbitration_id=can_id, is_extended_id=bool(flags & F_EXT),
                                        is_remote_frame=bool(flags & F_RTR), dlc=dlc,
                                        data=None if flags & F_RTR else data[:dlc]))

    def run(self, on_frame, stop):
        while not stop.is_set():
            m = self.bus.recv(0.2)
            if m is None or m.is_error_frame:
                continue
            flags = (F_EXT if m.is_extended_id else 0) | (F_RTR if m.is_remote_frame else 0)
            on_frame(m.arbitration_id, flags, m.dlc, bytes(m.data).ljust(8, b"\x00"))

    def close(self):
        self.bus.shutdown()


def _usb_attr(dev_path, attr):
    """/dev/ttyACM0 -> 그 USB 장치의 sysfs 속성 (idVendor 등). 없으면 None."""
    base = os.path.realpath(f"/sys/class/tty/{os.path.basename(dev_path)}/device")
    for d in (base, os.path.dirname(base), os.path.dirname(os.path.dirname(base))):
        p = os.path.join(d, attr)
        if os.path.isfile(p):
            try:
                with open(p) as f:
                    return f.read().strip()
            except OSError:
                return None
    return None


def find_canables():
    out = []
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        vid, pid = _usb_attr(dev, "idVendor"), _usb_attr(dev, "idProduct")
        if (vid, pid) in CANABLE_IDS:
            out.append(dev)
    return out


# ---------------------------------------------------------------------- IMU (별도 프로세스)
def imu_args(opts):
    """GUI 설정 → imu_reader.py 인자. 알려진 값만 받는다."""
    sensor = opts.get("sensor")
    if sensor not in ("bmi088", "im10a", "fake"):
        raise ValueError(f"모르는 IMU 종류: {sensor!r}")
    axes = [str(s).strip() for s in opts.get("axes", ["+x", "+y", "+z"])]
    if len(axes) != 3 or not all(AXIS_RE.match(s) for s in axes):
        raise ValueError(f"IMU 축 설정이 이상합니다: {axes}")
    out_hz = min(200.0, max(1.0, float(opts.get("out_hz", 50.0))))
    # '-x'처럼 마이너스로 시작하는 값을 argparse가 옵션으로 읽지 않게 한 덩어리로 넘긴다
    args = ["--sensor", sensor, "--json", "--out-hz", f"{out_hz:g}", "--axes=" + ",".join(axes)]
    if sensor == "bmi088":
        args += ["--bus", str(int(opts.get("bus", 3)))]
    elif sensor == "im10a":
        port = str(opts.get("port", "/dev/ttyS4")).strip()
        if not re.match(r"^/dev/[A-Za-z0-9_./-]+$", port):
            raise ValueError(f"IMU 포트 이름이 이상합니다: {port!r}")
        args += ["--port", port, "--baud", str(int(opts.get("baud", 230400)))]
    return args


class ImuProc:
    def __init__(self, send, on_line):
        self.send = send                  # send(종류, 내용): 지금 연결된 GUI로
        self.on_line = on_line            # imu_reader.py의 표준 출력 한 줄 (bytes)
        self.proc = None
        self.lock = threading.Lock()

    def start(self, opts):
        args = imu_args(opts)
        self.stop()
        if not os.path.exists(IMU_READER):
            raise RuntimeError(f"{IMU_READER}가 없습니다 (GUI가 복사하지 못함)")
        p = subprocess.Popen([sys.executable, "-u", IMU_READER, *args], stdin=subprocess.DEVNULL,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        with self.lock:
            self.proc = p
        tail = deque(maxlen=6)
        threading.Thread(target=self._err, args=(p, tail), daemon=True, name="imu-err").start()
        threading.Thread(target=self._out, args=(p, tail), daemon=True, name="imu-out").start()
        log(f"IMU 시작: {' '.join(args)} (pid {p.pid})")

    def _out(self, p, tail):
        for raw in iter(p.stdout.readline, b""):
            line = raw.strip()
            if line:
                self.on_line(line)
        rc = p.wait()
        with self.lock:
            current = self.proc is p
            if current:
                self.proc = None
        if current:                        # 일부러 끈 것이 아니면 GUI에 알림
            time.sleep(0.05)               # stderr 마지막 줄을 tail에 받을 시간
            self.send(T_IMU, json.dumps({"type": "exit", "code": rc, "msg": " / ".join(tail)}).encode())
            log(f"IMU 프로그램 끝남 (코드 {rc}) {' / '.join(tail)}")

    def _err(self, p, tail):
        for raw in iter(p.stderr.readline, b""):
            line = raw.decode(errors="replace").strip()
            if line:
                tail.append(line)
                self.send(T_LOG, f"[IMU] {line}".encode())

    def stop(self):
        with self.lock:
            p, self.proc = self.proc, None
        if p is not None and p.poll() is None:
            if os.name == "nt":       # PC 시험용: 가상환경 python.exe는 진짜 python을 자식으로 띄우므로 같이 끔
                subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True)
            else:
                p.terminate()
            try:
                p.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                p.kill()
            log("IMU 끔")


# ---------------------------------------------------------------------- 중계
class Bridge:
    def __init__(self, devices, bitrate, watchdog_s):
        self.devices = devices
        self.bitrate = bitrate
        self.watchdog_s = watchdog_s
        self.stop = threading.Event()
        self.client = None
        self.client_lock = threading.Lock()
        self.last_rx = 0.0
        self.tripped = False
        self.seen = [set() for _ in devices]        # 버스별로 본 node
        self.dev_err = [None] * len(devices)
        self.counts = {"rx_can": 0, "tx_can": 0, "tx_err": 0}
        self.imu = ImuProc(self.send_client, self.on_imu_line)
        self._imu_fwd_t = 0.0
        self.hb = {}                       # node -> (받은 시각, axis_error, axis_state): 마지막 heartbeat
        self.policy = None                 # walk_policy.PolicyRun (정책 보행 중)
        self.policy_lock = threading.Lock()
        self.policy_imu = None             # walk_policy.FeedImu (IMU 표본이 오면 만듦)

    # -- IMU 표본: 정책에는 모두, GUI에는 솎아서
    def on_imu_line(self, line):
        if line.startswith(b'{"t"'):
            if self.policy_imu is None and walk_policy is not None and not walk_policy.missing_deps():
                try:
                    self.policy_imu = walk_policy.FeedImu()
                except Exception:  # noqa: BLE001
                    pass
            if self.policy_imu is not None:
                try:
                    self.policy_imu.update(json.loads(line))
                except ValueError:
                    pass
            now = time.monotonic()
            if now - self._imu_fwd_t < IMU_GUI_PERIOD:
                return
            self._imu_fwd_t = now
        self.send_client(T_IMU, line)

    # -- 정책 보행
    def policy_report(self, d):
        self.send_client(T_POLICY, json.dumps(d, ensure_ascii=False).encode())
        if d.get("type") in ("started", "stopped", "error"):
            log(f"정책 보행: {d}")

    def policy_active(self):
        p = self.policy
        return p is not None and p.active

    def quiet_s(self):
        """GUI에서 마지막으로 무언가 온 뒤 지난 시간 [s]."""
        return time.monotonic() - self.last_rx

    def stop_policy(self, why):
        """정책을 멈추고(다음 주기에 끝남) 바로 모든 node를 IDLE. 정책이 돌고 있었으면 True."""
        with self.policy_lock:
            p = self.policy
            if p is None or not p.active:
                return False
            p.stop(why)
        self.idle_all(f"정책 멈춤: {why}")
        return True

    def policy_command(self, payload):
        try:
            d = json.loads(payload.decode())
            cmd = d.get("cmd")
            p = self.policy
            if cmd == "start":
                if walk_policy is None:
                    raise RuntimeError("Radxa에 walk_policy.py가 없습니다 (GUI를 새로 연결하면 복사됨)")
                miss = walk_policy.missing_deps()
                if miss:
                    raise RuntimeError(f"Radxa에 없는 패키지: {', '.join(miss)} (README 12절 설치)")
                if not walk_policy.policy_files_ok():
                    raise RuntimeError("Radxa에 정책 파일이 없습니다 (~/motor_bridge/policies/, 끊고 다시 연결)")
                try:
                    walk_policy.policy_dir(str(d.get("policy") or walk_policy.DEFAULT_POLICY))
                    if d.get("turn_policy"):
                        walk_policy.policy_dir(str(d["turn_policy"]))
                except ValueError as e:
                    raise RuntimeError(str(e)) from None
                if self.policy_active():
                    raise RuntimeError("이미 정책 보행 중입니다")
                if self.policy_imu is None:
                    raise RuntimeError("IMU 값이 없습니다 (IMU가 '받는 중'이어야 함)")
                run = walk_policy.PolicyRun(self, d, self.policy_report)
                with self.policy_lock:
                    if self.client is None or self.tripped:
                        raise RuntimeError("GUI 연결이 끊겼거나 감시가 걸린 상태입니다")
                    self.policy = run
                self.policy_report({"type": "started", "log": run.log_path, **run.describe()})
                run.start()
            elif p is None or not p.active:
                if cmd == "stop":
                    return
                raise RuntimeError("정책 보행 중이 아닙니다")
            elif cmd == "floor":
                v = d.get("v")                   # 서기·회전: 정책을 켜는 순간의 명령 (0 = 서기), floor_ev 전에 넣음
                if isinstance(v, list) and len(v) == 3 and all(isinstance(x, (int, float)) and math.isfinite(x)
                                                               for x in v):
                    p.command = [float(x) for x in v]
                p.stand_ev.clear()
                p.floor_ev.set()
                self.policy_report({"type": "floor"})
            elif cmd == "stand":                 # 제자리에 서기: 정책 끄고 서기 자세로 돌아가 PD로 유지
                if p.phase != "walk":
                    raise RuntimeError("정책 보행 중에만 '제자리에 서기'를 합니다")
                p.stand_ev.set()
                self.policy_report({"type": "stand"})
            elif cmd == "command":
                v = [float(x) for x in d.get("v", [0.0, 0.0, 0.0])][:3]
                if len(v) == 3 and all(math.isfinite(x) for x in v):
                    p.command = v
            elif cmd == "stop":
                self.stop_policy(str(d.get("why") or "GUI에서 멈춤"))
            else:
                raise RuntimeError(f"모르는 정책 명령: {cmd!r}")
        except Exception as e:  # noqa: BLE001 - 시작 실패 이유를 GUI에 보여 줌
            self.policy_report({"type": "error", "msg": f"{type(e).__name__}: {e}" if not isinstance(
                e, RuntimeError) else str(e)})

    def send_client(self, typ, payload):
        c = self.client
        if c is not None:
            try:
                c.send_msg(typ, payload)
            except OSError:
                pass

    def imu_command(self, payload):
        try:
            d = json.loads(payload.decode())
            if d.get("cmd") == "start":
                self.imu.start(d.get("opts") or {})
            elif d.get("cmd") == "stop":
                self.imu.stop()
                self.send_client(T_IMU, json.dumps({"type": "stopped"}).encode())
            else:
                raise ValueError(f"모르는 IMU 명령: {d.get('cmd')!r}")
        except Exception as e:  # noqa: BLE001 - 설정 오류를 GUI에 보여 줌
            self.send_client(T_IMU, json.dumps({"type": "error", "msg": f"IMU 시작 실패: {e}"}).encode())

    # -- CAN에서 받음
    def on_frame(self, bus, can_id, flags, dlc, data):
        self.counts["rx_can"] += 1
        if not flags & F_EXT:
            self.seen[bus].add(can_id >> 5)
            if can_id & 0x1F == 0x001 and dlc >= 5 and not flags:     # heartbeat: 정책 보행의 오류 확인용
                self.hb[can_id >> 5] = (time.monotonic(), struct.unpack_from("<I", data, 0)[0], data[4])
        p = self.policy
        if p is not None and p.active:
            p.io.on_frame(bus, can_id, flags, dlc, data)
        c = self.client
        if c is not None:
            try:
                c.send_msg(T_FRAME, FRAME.pack(bus, flags, dlc, can_id, data))
            except OSError:
                pass

    def dev_loop(self, i):
        dev = self.devices[i]
        try:
            dev.run(lambda *fr: self.on_frame(i, *fr), self.stop)
        except Exception as e:  # noqa: BLE001 - USB가 빠지는 등
            self.dev_err[i] = str(e)
            log(f"버스 {i + 1} ({dev.name}) 수신 중단: {e}")
            c = self.client
            if c is not None:
                try:
                    c.send_msg(T_LOG, f"⚠ Radxa: 버스 {i + 1} ({dev.name}) 수신 중단: {e}".encode())
                except OSError:
                    pass

    # -- 모두 힘 풀기
    def idle_all(self, why):
        n = 0
        for _ in range(2):
            for i, dev in enumerate(self.devices):
                for node in sorted(self.seen[i]):
                    try:
                        dev.send((node << 5) | SET_AXIS_STATE, 0, 8, struct.pack("<I", STATE_IDLE).ljust(8, b"\x00"))
                        n += 1
                    except OSError:
                        pass
        log(f"모두 힘 풀기 ({why}): IDLE 프레임 {n}개")
        return n

    def watchdog_loop(self):
        while not self.stop.wait(0.05):
            c = self.client
            if c is not None and not self.tripped and self.quiet_s() > self.watchdog_s:
                self.tripped = True
                why = (f"GUI 연결이 닫히고 {self.watchdog_s:g} s 지남" if c.closed else
                       f"GUI에서 {self.watchdog_s:g} s 동안 아무것도 안 옴")
                self.stop_policy(why)
                n = self.idle_all(why)
                if c is not None:
                    try:
                        c.send_msg(T_LOG, f"⚠ Radxa 감시: GUI 응답이 {self.watchdog_s:g} s 끊겨 모두 힘 풀기 "
                                          f"(IDLE {n}개)".encode())
                    except OSError:
                        pass

    # -- GUI 연결 하나
    def serve_client(self, conn):
        cl = Client(conn)
        info = {"version": VERSION, "bitrate": self.bitrate, "watchdog_s": self.watchdog_s, "host": socket.gethostname(),
                "buses": [{"name": d.name, "kind": d.kind, "serial": d.serial} for d in self.devices],
                "imu": os.path.exists(IMU_READER),
                "policy": None if walk_policy is None else {"files": walk_policy.policy_files_ok(),
                                                            "missing": walk_policy.missing_deps(),
                                                            "policies": walk_policy.list_policies()}}
        with self.client_lock:
            if self.client is not None:
                cl.send_msg(T_LOG, "다른 GUI가 이미 연결되어 있습니다".encode())
                cl.close(flush_s=0.5)
                return
            # client를 알리기 전에: INFO가 CAN 프레임보다 먼저 가야 하고(GUI가 첫 메시지로 기다림), 감시 시각도 새것이어야 한다
            cl.send_msg(T_INFO, json.dumps(info).encode())
            self.last_rx = time.monotonic()
            self.tripped = False
            self.client = cl
        log(f"GUI 연결됨 (버스 {len(self.devices)}개)")
        try:
            for typ, payload in cl.messages():
                quiet = self.quiet_s()
                self.last_rx = time.monotonic()
                if quiet > QUIET_LOG_S:
                    text = (f"GUI 통신이 {quiet:.1f} s 끊겼다가 돌아옴 ("
                            + ("이미 힘을 풀었음)" if self.tripped else "힘은 유지)"))
                    log(text)
                    cl.send_msg(T_LOG, text.encode())
                if self.tripped:
                    self.tripped = False
                if typ == T_BYE:
                    cl.bye = True
                elif typ == T_FRAME and len(payload) == FRAME.size:
                    bus, flags, dlc, can_id, data = FRAME.unpack(payload)
                    # GUI의 IDLE(Esc·모두 힘 풀기·보호 정지)은 정책보다 우선: 먼저 정책을 멈추고(목표 전송·enable 막힘)
                    # 그 IDLE을 보낸다. 힘 풀기 자체는 GUI가 보내는 IDLE 프레임들이 한다
                    if (not flags and can_id & 0x1F == SET_AXIS_STATE and dlc >= 4
                            and struct.unpack_from("<I", data, 0)[0] == STATE_IDLE and self.policy_active()):
                        with self.policy_lock:
                            if self.policy is not None and not self.policy.stop_ev.is_set():
                                self.policy.stop("GUI에서 힘 풀기 (IDLE)")
                    if bus < len(self.devices):
                        if not flags & F_EXT:
                            self.seen[bus].add(can_id >> 5)
                        try:
                            self.devices[bus].send(can_id, flags, dlc, data)
                            self.counts["tx_can"] += 1
                        except OSError as e:
                            self.counts["tx_err"] += 1
                            if self.counts["tx_err"] % 100 == 1:
                                cl.send_msg(T_LOG, f"⚠ Radxa: 버스 {bus + 1} 송신 실패: {e}".encode())
                elif typ == T_PING:
                    cl.send_msg(T_PONG, payload)
                elif typ == T_IMU_CMD:
                    threading.Thread(target=self.imu_command, args=(payload,), daemon=True, name="imu-cmd").start()
                elif typ == T_POLICY_CMD:
                    threading.Thread(target=self.policy_command, args=(payload,), daemon=True,
                                     name="policy-cmd").start()
        except OSError:
            pass
        finally:
            cl.closed = True
            if not cl.bye and not self.tripped and not self.stop.is_set():
                # 예고 없이 닫힘: client를 그대로 두어 감시(watchdog_loop)가 시간이 되면 정책을 멈추고 힘을 풀게 한다
                log(f"GUI 연결이 예고 없이 닫힘: 마지막 수신부터 {self.watchdog_s:g} s 동안 힘 유지")
                while not self.tripped and not self.stop.wait(0.02):
                    pass
            with self.client_lock:
                self.client = None
            cl.close()
            log("GUI 연결 끊김")
            self.stop_policy("GUI 연결 끊김")
            self.idle_all("GUI 연결 끊김")
            self.imu.stop()

    def close(self):
        self.stop.set()
        for d in self.devices:
            d.close()


class Client:
    """GUI 연결 하나. 보내기는 별도 스레드가 한다: 통신이 멈춰 송신 버퍼가 차도 CAN 수신·정책 스레드가 막히지 않게
    (막히면 정책이 엔코더 응답을 못 받아 스스로 멈춘다)."""

    MAX_QUEUE = 1 << 20          # [byte] 이보다 밀리면 CAN 프레임·IMU 표본은 버림 (평소 초당 수십 KB)

    def __init__(self, conn):
        self.conn = conn
        self.bye = False            # GUI가 일부러 끊는다고 알림
        self.closed = False         # 소켓이 닫힘 (힘 유지 대기 중일 수 있음)
        self.dropped = 0
        self._q = deque()
        self._qn = 0
        self._cv = threading.Condition()
        self._end = False
        if conn.family in (socket.AF_INET, socket.AF_INET6):
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._writer_th = threading.Thread(target=self._writer, daemon=True, name="client-tx")
        self._writer_th.start()

    def send_msg(self, typ, payload):
        data = HDR.pack(typ, len(payload)) + payload
        with self._cv:
            if self._end:
                raise OSError("GUI 연결이 닫힘")
            if self._qn > self.MAX_QUEUE and typ in (T_FRAME, T_IMU):
                self.dropped += 1
                return
            self._q.append(data)
            self._qn += len(data)
            self._cv.notify()

    def _writer(self):
        while True:
            with self._cv:
                while not self._q and not self._end:
                    self._cv.wait()
                if not self._q:
                    return
                data = b"".join(self._q)
                self._q.clear()
                self._qn = 0
            try:
                self.conn.sendall(data)
            except OSError:
                with self._cv:
                    self._end = True
                    self._q.clear()
                return

    def close(self, flush_s=0.0):
        with self._cv:
            self._end = True        # 이미 넣은 것은 보내고 끝남
            self._cv.notify()
        if flush_s:
            self._writer_th.join(flush_s)
        for f in (lambda: self.conn.shutdown(socket.SHUT_RDWR), self.conn.close):
            try:
                f()
            except OSError:
                pass

    def messages(self):
        buf = b""
        while True:
            chunk = self.conn.recv(65536)
            if not chunk:
                return
            buf += chunk
            while len(buf) >= HDR.size:
                typ, n = HDR.unpack_from(buf)
                if len(buf) < HDR.size + n:
                    break
                yield typ, buf[HDR.size:HDR.size + n]
                buf = buf[HDR.size + n:]


def open_devices(a):
    devs = []
    try:
        if a.socketcan:
            for name in a.socketcan.split(","):
                devs.append(SocketCan(name.strip()))
        elif a.pycan:
            iface, chans = a.pycan.split(":", 1)
            for ch in chans.split(","):
                devs.append(PyCan(iface, ch.strip(), a.bitrate))
        else:
            paths = find_canables() if a.slcan == "auto" else [p.strip() for p in a.slcan.split(",") if p.strip()]
            for p in paths:
                devs.append(SlcanTty(p, a.bitrate))
    except Exception:
        for d in devs:
            d.close()
        raise
    return devs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--unix", help="이 유닉스 소켓에서 GUI를 기다림 (SSH 터널용)")
    ap.add_argument("--listen", help="HOST:PORT 에서 TCP로 기다림 (시험용. 같은 네트워크 누구나 접속 가능하니 주의)")
    ap.add_argument("--slcan", default="auto")
    ap.add_argument("--socketcan", default="")
    ap.add_argument("--pycan", default="")
    ap.add_argument("--bitrate", type=int, default=500000)
    ap.add_argument("--watchdog", type=float, default=WATCHDOG_S,
                    help="GUI에서 아무것도 안 온 채 이 시간[s]이 지나면 모두 힘 풀기")
    ap.add_argument("--exit-on-stdin-eof", action="store_true")
    ap.add_argument("--allow-empty", action="store_true", help="CAN 장치가 없어도 시작 (통신 시험용)")
    a = ap.parse_args()
    if not a.unix and not a.listen:
        ap.error("--unix 또는 --listen 이 필요합니다")

    t_open = time.monotonic()
    while True:
        try:
            devs = open_devices(a)
            break
        except Exception as e:  # noqa: BLE001
            # 끊긴 앞 연결의 중계가 힘을 유지하며 기다리는 중이면 CAN 장치가 아직 잡혀 있다 → 끝날 때까지 다시 시도
            if isinstance(e, OSError) and e.errno == errno.EBUSY and time.monotonic() - t_open < a.watchdog + 3.0:
                time.sleep(0.2)
                continue
            print(f"ERROR CAN 장치 열기 실패: {e}", flush=True)
            log(f"CAN 장치 열기 실패: {e}")
            return 2
    if not devs and not a.allow_empty:
        print("ERROR Radxa에 CANable(USB 16d0:117e)이 없습니다. USB 연결을 확인하세요", flush=True)
        return 3
    br = Bridge(devs, a.bitrate, a.watchdog)
    for i in range(len(devs)):
        threading.Thread(target=br.dev_loop, args=(i,), daemon=True, name=f"can{i}").start()
    threading.Thread(target=br.watchdog_loop, daemon=True, name="watchdog").start()

    if a.unix:
        try:
            os.unlink(a.unix)
        except FileNotFoundError:
            pass
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(a.unix)
        os.chmod(a.unix, 0o600)
        where = a.unix
    else:
        host, port = a.listen.rsplit(":", 1)
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, int(port)))
        where = f"{host}:{srv.getsockname()[1]}"
    srv.listen(2)
    srv.settimeout(0.5)

    def stdin_watch():
        try:
            while sys.stdin.buffer.read(1):
                pass
        except (OSError, ValueError):
            pass
        try:                        # 이제 읽는 쪽이 없다: 남은 print가 예외를 내지 않게 버림
            null = os.open(os.devnull, os.O_WRONLY)
            os.dup2(null, 1)
            os.dup2(null, 2)
        except OSError:
            pass
        # GUI가 일부러 끊었으면(BYE) 곧 client가 없어진다. 예고 없이 끊겼으면 감시 시간까지 힘을 유지한 뒤 끝낸다
        while br.client is not None and not br.tripped and not br.stop.wait(0.02):
            pass
        br.stop.set()

    if a.exit_on_stdin_eof:
        threading.Thread(target=stdin_watch, daemon=True, name="stdin").start()

    ready = {"where": where, "buses": [d.name for d in devs], "version": VERSION}
    print("READY " + json.dumps(ready), flush=True)
    log(f"대기 중: {where}, 버스 {[d.name for d in devs]}, 비트레이트 {a.bitrate}")
    try:
        while not br.stop.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            threading.Thread(target=br.serve_client, args=(conn,), daemon=True, name="client").start()
    except KeyboardInterrupt:
        pass
    finally:
        br.stop_policy("중계 끝남")
        br.idle_all("중계 끝남")
        br.imu.stop()
        br.close()
        srv.close()
        if a.unix:
            try:
                os.unlink(a.unix)
            except OSError:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
