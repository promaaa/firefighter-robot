# ASMR 로봇 API

비전 프로그램에서 ASMR 이족보행 로봇을 걷게 하는 파이썬 API입니다. English: [README.md](README.md)

```python
from asmr_robot import Robot

robot = Robot()
r = robot.move("turn_left", 1.5)     # 1.5초 동안 왼쪽으로 돌고, 멈추고, 가만히 설 때까지 기다림
if not r:
    print(r.code, r.reason)
```

기본 사용법은 **탐지 → `move()` → 재탐지**를 반복하는 것입니다. `move()`는 끝나면 알아서 멈추므로, 보통은 `stop()`을 쓸 일이 없습니다.

> **현재 상태 (2026-12-17)**
>
> | 항목 | 상태 |
> |---|---|
> | 부팅, 걷기, 회전, 정지, 안전 정지, 비전 루프 | 시뮬레이션에서 시험함 (서버와 정책은 실물과 같음) |
> | `connect`, `align_zero`, `stand_up`(하네스에 매달고 2분), `kill` | 실물에서 확인함 |
> | 바닥에서 `start_balance`와 `move` | **실물 시험 아직 안 함** |
>
> 데모에 쓰기 전에 [실물 첫 시험](#실물-첫-시험)을 먼저 하세요.

## 구조

모두 Radxa에서 돌고, 프로그램은 두 개로 나뉩니다.

```
비전 프로그램 ──(asmr_robot)──> 로봇 서버 ──> 모터 드라이버 12개, IMU
```

**로봇 서버**가 모터를 맡고 보행 정책을 50 Hz로 돌립니다. 비전 프로그램은 서버에 명령만 보냅니다. 비전 프로그램이 끝나거나, 죽거나, Ctrl-C로 멈춰도 로봇은 걷기를 멈추고 **그대로 서 있습니다**. 프로그램을 다시 켜면 바로 이어서 쓸 수 있습니다.

## 로봇 없이 연습하기

Python 3.9 이상이면 어느 컴퓨터에서든 됩니다. 설치할 것은 없습니다.

```bash
cd RobotAPI
python3 examples/detect_and_move.py --sim
```

직접 만든 프로그램에서는 `Robot(sim=True)`를 쓰면 됩니다. 함수, 규칙, 걸리는 시간은 실물과 같고 움직임만 지어낸 값입니다. `Robot(sim=True, sim_speedup=10)`은 10배 빠르게 돕니다. `Robot(sim=True, sim_fail_on_move=3)`은 세 번째 이동을 실패시켜서, 오류 처리를 시험할 수 있습니다.

## 보행 시뮬레이션

`sim/walk_sim.py`는 실제로 걷고, 넘어지고, 방향이 틀어지는 MuJoCo 로봇입니다. 서버, 정책, 안전 정지가 실물과 같아서 데모 전체를 이걸로 개발할 수 있습니다. Linux가 필요하고, Windows에서는 WSL(Ubuntu)을 씁니다. 실제 시간과 같은 속도로 돕니다.

**터미널 1**, `firefighter-robot` 저장소의 맨 위 폴더에서:

```bash
uv sync --extra sim --extra dev
uv run --extra sim --extra dev python RobotAPI/sim/walk_sim.py
```

`--view`를 붙이면 로봇이 창에 보입니다. `walking robot ready`가 나올 때까지 기다립니다.

**터미널 2**, 역시 맨 위 폴더에서:

```bash
cd RobotAPI
python3 -m asmr_robot boot
python3 examples/detect_and_move.py --walk-sim
```

`boot`에서는 단계마다 Enter만 누르면 됩니다. 사람이 할 일(다리 잡기, 로봇 내리기, 놓기)은 가상 하네스가 합니다. 넘어지거나 `kill()`을 하면 2초 안에 로봇을 다시 매달아 주므로 `stand_up`부터 이어서 하면 됩니다.

비전 프로그램은 Radxa에서와 똑같이 `Robot()`으로 연결합니다. 탐지기 대신 `sim/fake_camera.py`를 쓰면, 놓아 둔 목표의 방향과 거리를 알려 줍니다. 오차와 시야각도 정할 수 있습니다.

```python
import sys
sys.path.insert(0, "sim")                        # RobotAPI 폴더에서 실행할 때
from fake_camera import FakeCamera

camera = FakeCamera(forward=1.5, left=0.5, fov_deg=80, noise_deg=2, noise_m=0.05)
seen = camera.look()                             # (각도 [°], +가 왼쪽, 거리 [m]). 시야 밖이면 None
```

**시뮬레이션이 보여 주지 못하는 것:** 모터와 바닥이 이상적이고, 관절 영점이 정확하고, 부품이 부러지지 않습니다. 실물은 회전이 더 들쭉날쭉하고, 특히 좌회전이 그렇습니다([아래](#비전-루프-전체-예) 참고). 시뮬레이션에서 잘 되면 실물로 시험할 준비가 된 것이지, 실물에서 된다는 뜻은 아닙니다.

## Radxa 설치 (처음 한 번)

노트북에서 Radxa에 접속할 수 있어야 합니다. 노트북을 로봇과 같은 Wi-Fi에 연결하세요. Radxa 주소는 `rock-3c.local`, 사용자는 `radxa`이고, 비밀번호는 로봇 담당자에게 받습니다.

1. **영점 파일을 넣습니다.** 로봇 담당자에게 `zero.json`을 받아 노트북의 `RobotAPI/config/zero.json`에 둡니다. 이 파일은 Git에 없습니다.

   > ⚠ 팀 레포의 `legs/calibration.json`으로 만들지 마세요. 왼발목(2026-12-15)과 오른발목(2026-12-17)을 수리하고 다시 잰 영점이 거기에는 아직 없습니다. 그 파일을 쓰면 발목 각도가 틀리고, 특히 왼발목은 크게 틀립니다.

2. **폴더를 Radxa로 복사합니다.** 노트북에서 `RobotAPI` 폴더가 들어 있는 폴더로 가서 실행합니다.

   ```bash
   scp -r RobotAPI radxa@rock-3c.local:~/
   ```

3. **Radxa에 접속해서** 어느 폴더에서든 라이브러리를 불러올 수 있게 합니다.

   ```bash
   ssh radxa@rock-3c.local
   echo 'export PYTHONPATH="$HOME/RobotAPI:$PYTHONPATH"' >> ~/.bashrc
   source ~/.bashrc
   ```

4. **설치를 확인합니다.** 모터는 움직이지 않습니다. 마지막 줄에 `ALL OK`가 나와야 합니다.

   ```bash
   cd ~/RobotAPI
   /usr/bin/python3 server/runtime/walk_policy.py
   ls config/zero.json
   ```

서버는 시스템 파이썬(`/usr/bin/python3`)과 `radxa` 사용자에 이미 설치된 `numpy`, `onnxruntime`, `PyYAML`, `smbus2`를 씁니다. **비전 패키지는 가상환경에 설치하세요.** `pip install --user`로 설치하면 서버가 쓰는 패키지 버전이 바뀌어 서버가 안 켜질 수 있습니다. 가상환경에서도 `asmr_robot`은 그대로 불러올 수 있습니다. Radxa에서는 `python3 -m venv`가 안 되므로 이미 설치된 `uv`를 쓰세요.

```bash
uv venv --python /usr/bin/python3 ~/vision_env
source ~/vision_env/bin/activate
uv pip install <비전 패키지>
```

**관절을 수리했거나 모터를 다시 달았으면** 그 관절의 영점을 다시 재고, 새 `zero.json`을 넣은 뒤 서버를 다시 켭니다. 새 값이 들어 있는 보정 파일이 있으면 `python3 tools/import_zero.py <보정 파일>`로 만들 수 있습니다.

## 로봇 켜기

> ⚠ 항상 하네스를 쓰고, 비상정지 앞에 한 사람이 대기하세요.

**1. 서버를 켭니다.**

```bash
cd ~/RobotAPI
bash server/start_server.sh
```

MotorTestGUI와 서버는 동시에 로봇을 쓸 수 없습니다. GUI 연결을 먼저 끊으세요.

**2. 로봇을 부팅합니다.**

```bash
python3 -m asmr_robot boot
```

단계마다 할 일을 알려 주고 Enter를 기다립니다. 실패한 단계는 다시 시도합니다.

| 단계 | 로봇 상태 | 하는 일 |
|---|---|---|
| `connect` | 드라이버 켜짐, 다리를 폄, **움직이지 않음** | 드라이버 12개, 엔코더, IMU, 배터리 확인 (약 3초) |
| `align_zero` | 사람이 두 다리를 곧게 펴서 가만히 잡음 | 실제 관절 각도를 맞춤 |
| `stand_up` | 하네스에 매달림 | 모터가 켜지고 4초 동안 서기 자세로 이동 |
| `start_balance` | 두 발이 바닥에 닿음, 몸통을 세움, 하네스는 느슨하게 연결 | 균형 잡기 시작 |

여기까지 하면 로봇이 서 있고 `move()`를 받습니다. 이제 비전 프로그램을 켜면 됩니다.

**3. 끝낼 때는** 로봇을 잡고 다음을 실행합니다.

```bash
python3 -m asmr_robot kill
bash server/stop_server.sh
```

## 비전 루프 전체 예

```python
import sys
from asmr_robot import Robot

robot = Robot()
if robot.state().state != "balancing":
    sys.exit("먼저 부팅하세요: python3 -m asmr_robot boot")

while True:
    target = detect()                        # 비전 팀 코드. 이때 로봇은 가만히 서 있음
    if target is None or target.reached:
        break
    action, seconds = plan(target)           # 비전 팀 코드. 예: ("turn_left", 1.2)
    r = robot.move(action, seconds)          # 로봇이 다시 가만히 서면 돌아옴
    if not r:
        print("이동 실패:", r.code, r.reason)
        break
```

바로 실행할 수 있는 예제는 [examples/detect_and_move.py](examples/detect_and_move.py)입니다.

**지속시간은 거리나 각도가 아닙니다.** 로봇은 정한 시간만큼 움직이지만, 실제로 얼마나 가는지는 매번 다릅니다. 실물 시험에서 0.3 rad/s로 5초를 돌면 계산으로는 86°인데, 정책에 따라 53°에서 106°까지 나왔습니다. 멈추면서 조금 더 돌기도 합니다. 그래서 이렇게 쓰는 것이 좋습니다.

- 1–3초씩 짧게 움직이고 다시 봅니다.
- 전진은 처음 0.5초 동안 거의 나아가지 않습니다. 시뮬레이션에서 0.2 m/s로 1초에 0.11 m, 2초에 0.31 m, 3초에 0.48 m 걸었습니다. 걷는 동안 방향도 최대 10° 틀어졌습니다.
- **짧은 좌회전은 거의 안 돌거나 반대로 돌 수 있습니다.** 지금 쓰는 정책(8c)으로 실물에서 0.3 rad/s 좌회전을 했을 때, 1.2초에는 오른쪽으로 10° 돌았고 5초에는 왼쪽으로 53° 돌았습니다. 돌았다고 가정하지 말고 매번 확인하세요.
- 실제로 돈 각도는 `r.yaw_deg`를 씁니다. IMU로 잰 값이고 멈추는 동안 돈 것도 들어 있습니다.
- 앞으로 걸은 거리는 잴 수 없습니다. 카메라로 확인하세요.

## API 설명

모든 함수는 일이 끝날 때까지 기다렸다가 [`Result`](#result)를 돌려줍니다.

### `robot.move(action, duration, speed=None)`

움직이고, 멈추고, 로봇이 가만히 설 때까지 기다린 뒤(최대 5초 추가) 돌아옵니다. `balancing` 상태에서만 됩니다.

| `action` | 움직임 | 기본 속도 | 가능한 속도 |
|---|---|---|---|
| `"forward"` | 전진 | 0.2 m/s | 0.15–0.3 m/s |
| `"turn_left"` | 제자리 좌회전 | 0.3 rad/s | 0.2–0.6 rad/s |
| `"turn_right"` | 제자리 우회전 | 0.3 rad/s | 0.2–0.6 rad/s |

- `duration`: 초 단위 실수. `forward`는 1–10, 회전은 0.3–10. 최솟값은 `asmr_robot.MIN_DURATION[action]`에도 있습니다.
- `forward`에 하한이 있는 이유는 더 느리거나 짧은 명령으로는 로봇이 움직이지 않기 때문입니다. 약 0.15 m/s보다 느리면 보행 정책이 그냥 서 있습니다.
- `speed`: 생략할 수 있고 항상 양수입니다. 방향은 action이 정합니다.
- action, 지속시간, 속도가 잘못되면 `ValueError`가 납니다. 값을 몰래 바꾸지 않습니다.

```python
robot.move("forward", 2.5)
robot.move("turn_right", 1.0, speed=0.5)
```

결과에 함께 들어 있는 값:

| 값 | 뜻 |
|---|---|
| `r.yaw_deg` | 실제로 돈 각도 [°]. +가 왼쪽, 멈추는 동안 포함 |
| `r.elapsed_s` | 움직임 명령이 들어간 시간 [초] |
| `r.settled` | 멈춘 뒤 5초가 지나도 움직이고 있었으면 `False` |
| `r.max_tilt_deg` | 움직이는 동안 가장 크게 기운 각도 |

### `robot.state()`

상태만 읽고 아무것도 바꾸지 않습니다. 값: `r.state`, `r.battery_v`(배터리 전압), `r.tilt_deg`(기울기), `r.yaw_deg`(연결한 뒤의 방향, 천천히 틀어짐), `r.aligned`, `r.problems`(문제 목록), `r.last_stop`(마지막으로 모터가 꺼진 이유), `r.motors_on_s`, `r.loop_period_ms`(20 근처여야 정상).

### `robot.stop()`

진행 중인 `move()`를 일찍 끝내고 제자리에 섭니다. 모터는 켜져 있습니다. `move()`는 끝날 때까지 기다리므로, 다른 스레드나 터미널에서 부를 때만 의미가 있습니다. 중간에 끊긴 `move()`는 `STOPPED`를 돌려줍니다.

### `robot.kill()`

**모든 모터의 힘을 바로 풉니다.** 로봇은 하네스로 주저앉습니다. 언제든, 어느 터미널에서든 됩니다.

```bash
python3 -m asmr_robot kill
```

`kill()`은 비상정지를 대신하지 못합니다. 서버, Radxa, CAN 선에 문제가 있으면 동작하지 않습니다.

`kill()` 뒤에는 `stand_up()`부터 이어서 하면 됩니다. 드라이버 전원이 꺼졌을 때만 `align_zero()`를 다시 합니다.

### 부팅 함수

`python3 -m asmr_robot boot`가 쓰는 함수입니다. 부팅 프로그램을 따로 만들 때만 직접 부르세요.

| 함수 | 필요한 상태 | 설명 |
|---|---|---|
| `robot.connect()` | 아무 때나 | 드라이버가 하나라도 없으면 실패하고 어느 관절인지 알려 줌. 서 있는 동안 다시 불러도 안전함 |
| `robot.align_zero()` | `connected`, `aligned` | 아래 설명 |
| `robot.stand_up()` | `aligned` | 로봇이 하네스에 매달려 있어야 함 |
| `robot.start_balance()` | `standing` | 몸통이 15° 넘게 기울어 있으면 거절 |
| `robot.clear_errors()` | 모터 꺼짐 | 드라이버에 남은 에러를 지움. 원인을 먼저 찾고, 지운 뒤 `connect()`를 다시 부름 |
| `robot.disconnect()` | 모터 꺼짐 | MotorTestGUI가 쓸 수 있게 CAN 장치를 놓아줌. 그 뒤에는 `align_zero()`를 다시 해야 함 |

**`align_zero()`에 대해.** 드라이버는 전원을 켜면 모터 한 바퀴 안의 위치만 압니다. 모터 한 바퀴는 관절 24°입니다. 다리를 곧게 펴고 있으면 서버가 어느 바퀴인지 알아낼 수 있습니다.

- 드라이버 전원을 켤 때마다 부릅니다. 부르기 전에는 `stand_up()`이 거절됩니다.
- 모든 관절이 곧게 편 자세에서 10° 안에 있어야 합니다. 12°부터는 어느 바퀴인지 헷갈리므로 조금 여유를 두었습니다.
- ⚠ **모든 실수를 알아채지는 못합니다.** 실제로 20° 틀어진 관절은 4° 틀어진 것으로 읽혀서 통과합니다. 굽은 무릎도 일부만 알아챕니다. 다리가 정말 펴졌는지 눈으로 확인하세요.
- 관절 영점 보정을 대신하지 않습니다. 관절을 수리했거나 모터를 다시 달았으면 영점을 다시 재고 `config/zero.json`을 바꾸세요.

### Result

| 필드 | 뜻 |
|---|---|
| `bool(r)`, `r.ok` | 성공하면 `True` |
| `r.code` | `"OK"` 또는 아래 표의 코드 |
| `r.reason` | 사람이 읽는 설명 (영어) |
| `r.state` | 함수가 끝난 뒤의 로봇 상태 |
| `r.data` | 추가 값 (딕셔너리). `r.yaw_deg`처럼 바로 읽을 수도 있음 |

### 상태

```
offline ─connect→ connected ─align_zero→ aligned ─stand_up→ rising → standing ─start_balance→ balancing ⇄ moving
```

`kill()`이나 안전 정지 뒤에는 `aligned`로 돌아갑니다. 드라이버 전원이 꺼졌으면 `connected`가 됩니다.

### 결과 코드

| 코드 | 뜻 | 할 일 |
|---|---|---|
| `SERVER_UNREACHABLE` | 서버가 꺼져 있음 | `bash server/start_server.sh` |
| `SETUP` | 패키지, 정책, `config/zero.json` 중 없는 것이 있음 | `r.reason` 확인 |
| `CAN_FAILED` | CAN 장치가 없거나 다른 프로그램이 사용 중 | USB 확인, MotorTestGUI 연결 끊기 |
| `DRIVER_MISSING` | 응답 없는 드라이버가 있음 | 표시된 관절의 전원과 CAN 선 확인 |
| `DRIVER_ERROR` | 드라이버가 에러를 냄 | 원인 확인 → `clear_errors()` → `connect()` |
| `ENCODER_MISSING` | 관절 각도가 오지 않음 | 표시된 관절 확인 |
| `IMU_FAILED` | IMU 값이 없음 | IMU 선 확인, 로봇을 가만히 두고 다시 |
| `LOW_BATTERY` | 배터리 21.5 V 미만 | 충전 |
| `MOTORS_ON` | `connect()`할 때 모터가 이미 켜져 있음 | 로봇을 잡고 `kill()` → `connect()` |
| `NOT_ALIGNED` | `align_zero()`를 안 함 | 다리를 펴서 잡고 `align_zero()` |
| `ALIGN_RANGE` | 곧게 편 자세에서 너무 벗어난 관절이 있음 | 표시된 관절을 펴고 다시 |
| `JOINTS_MOVING` | `align_zero()` 중에 다리가 움직임 | 가만히 잡고 다시 |
| `NOT_UPRIGHT` | 몸통이 너무 기울어 균형 잡기를 시작할 수 없음 | 몸통을 세우고 다시 |
| `WRONG_STATE` | 지금 상태에서는 안 되는 함수 | `r.reason` 확인 |
| `BUSY` | 다른 함수가 아직 실행 중 | 기다림. 비전 프로그램은 한 번에 하나만 |
| `STOPPED` | `stop()`으로 이동이 끊김 | 로봇은 서 있음, 계속하면 됨 |
| `KILLED` | `kill()`이 불림 | 모터가 꺼져 있음 |
| `SAFETY_STOP` | **로봇이 스스로 모터를 껐음** | 아래 '안전' 참고 |
| `KILL_UNCONFIRMED` | 아직 켜진 모터가 있을 수 있음 | **비상정지를 누름** |
| `TIMEOUT`, `INTERNAL`, `BAD_REQUEST` | 예상 밖의 오류 | `logs/server.log` 확인 |

## 안전

다음 경우에는 서버가 스스로 모든 모터를 끄고, 로봇은 하네스로 주저앉습니다.

- 몸통이 30° 넘게 기울어짐
- 관절이 목표에서 30° 넘게 벗어난 채 0.5초가 지남
- 드라이버가 에러를 내거나 응답이 끊김
- IMU나 엔코더 값이 오지 않음
- 배터리가 21.5 V 아래로 내려감
- 50 Hz 제어 주기가 연달아 늦어짐

이때 `move()`는 `SAFETY_STOP`을 돌려주고, 원인은 `r.reason`에 있습니다. 로봇을 다시 하네스에 매달고 `stand_up()`부터 시작하세요. 드라이버 에러였다면 `clear_errors()`와 `connect()`부터 합니다.

사람이 챙겨야 할 것:

- **Radxa 전원이 꺼지거나 서버를 `kill -9`로 죽이면, 모터가 켜진 채 마지막 자세를 붙잡고 있을 수 있습니다.** 이때는 비상정지밖에 방법이 없습니다.
- **`stop_server.sh`는 모터를 끕니다.** 로봇을 먼저 잡으세요.
- **서버가 쓸 계산 여유를 남겨 두세요.** 서버와 비전 프로그램은 CPU 코어 4개와 메모리 1.9 GB를 나눠 씁니다. 무거운 프로그램은 우선순위를 낮추고 코어 3개만 쓰게 켜세요.

  ```bash
  nice -n 10 taskset -c 0-2 python3 my_vision.py
  ```

- **30분 넘게 서 있었다면 `kill()` 뒤 다시 세우세요.** 모터가 켜져 있는 동안 서버가 기록을 메모리에 쌓습니다. `robot.state().problems`에도 알림이 나옵니다.

## 명령줄

```bash
python3 -m asmr_robot state
python3 -m asmr_robot move forward 2
python3 -m asmr_robot move turn_left 1.5 0.4
python3 -m asmr_robot stop
python3 -m asmr_robot kill
```

이 문서의 다른 함수도 모두 같은 이름으로 쓸 수 있습니다.

## 실물 첫 시험

하네스를 걸고 비상정지 앞에 사람이 있는 상태에서 순서대로 합니다. 한 단계가 잘 됐을 때만 다음으로 넘어가세요.

1. 드라이버를 모두 켜고 `connect`. 그다음 드라이버 하나를 끄고 다시 해서, 실패하면서 그 관절 이름이 나오는지 확인합니다.
2. `align_zero`를 하고, 출력된 각도가 실제 다리와 맞는지 봅니다.
3. 하네스에 매단 채 `stand_up`을 하고 2분 동안 둡니다. 그동안 `SAFETY_STOP`이 없고 `state`의 `loop_period_ms`가 20 근처여야 합니다. 이어서 `kill`을 하면 모든 모터의 힘이 바로 풀려야 합니다. (2026-12-17에 한 번 했고 문제없었습니다.) 저절로 힘이 풀리면 바닥 시험으로 넘어가지 말고 `logs/server.log`를 로봇 담당자에게 보내세요.
4. `stand_up` 뒤 바닥에서 `start_balance`. 1분 동안 세워 둡니다.
5. `move forward 1`, `move turn_left 1`, `move turn_right 1`.
6. `move forward 5`를 실행하고 도중에 Ctrl-C를 누릅니다. 로봇이 멈추고 계속 서 있어야 합니다.
7. 로봇을 움직이지 않고 비전 프로그램을 돌리면서, `state`의 `loop_period_ms`가 20 근처로 유지되는지 봅니다.

## 파일

| 경로 | 내용 |
|---|---|
| `asmr_robot/` | 비전 프로그램이 쓰는 라이브러리 (표준 라이브러리만 사용) |
| `server/` | 로봇 서버. `server/runtime/`은 `MotorTestGUI/radxa`를 그대로 복사한 것이니 여기서 고치지 않음 |
| `config/robot.json` | 한계값, 사용할 정책 등 로봇 설정 |
| `config/zero.json` | 이 로봇의 영점 값 (Git에 없음) |
| `examples/` | 비전 루프 예제 |
| `tools/` | `import_zero.py`, `sync_runtime.py` (`server/runtime` 갱신) |
| `sim/` | 보행 시뮬레이션과 가상 카메라 |
| `tests/` | `test_sim.py`는 어디서나 실행. `test_walk_sim.py`는 보행 시뮬레이션으로 시험 (약 8분) |
| `logs/` | `server.log`와 실행마다 기록 하나 (`api_*.npz`, 최근 20개 보관) |

**정책.** 걷기는 `real_clamp12_viblift`, 서기와 회전은 `real_clamp12_stopturn8c`를 씁니다. 회전 정책을 바꾸려면 `config/robot.json`의 `turn_policy`를 `real_clamp12_stopturn6`이나 `real_clamp12_stopturn8b`로 고치고 서버를 다시 켭니다.

**`SOBANG_MotorTest` 저장소에서만 쓰는 것:** `tools/sync_runtime.py`, `tests/test_server_virtual.py`. `server/runtime/`을 그 저장소에서 개발하기 때문입니다.
