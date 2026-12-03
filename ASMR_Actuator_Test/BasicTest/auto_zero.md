# auto_zero.py: 가동 범위 확인과 영점 위치 저장

로봇 관절을 천천히 움직여 기계적인 스토퍼를 찾고, 두 가지를 합니다.

- **가동 범위 확인**: 양쪽 스토퍼 사이의 실제 폭을 재서 시뮬레이션 모델(MJCF)과 메쉬 기구의 가동 범위와 비교하고, 그래프로 그립니다.
- **영점 위치 저장**: 폭이 모델과 맞으면 스토퍼 위치를 모델의 한계각으로 보고, 영점 자세(관절 0°)의 엔코더 각도 `enc_ref`를 계산해
  `legs/calibration.json`에 저장합니다 (`legs/bringup.py calibrate`와 같은 식, 같은 형식).

노트북에 CANable을 꽂아서 돌리고, **한 번에 한 관절, 한 번에 한 다리**만 다룹니다. 명령의 `<joint 이름>`과 `<COM 번호>`는 실제 값으로 바꿔 입력합니다.

## 관절 이름표

`--joint`에는 아래 이름을 그대로 씁니다. 왼쪽 다리는 node 1, 3, 5, 7, 11, 13이고 오른쪽 다리는 2, 4, 6, 8, 12, 14입니다 (다른 CAN 버스).

| 관절 이름 (`--joint`) | node | 모터 | 영점 기준 스토퍼 | 모델(MJCF) 한계 | 메쉬 한계 | 폭 MJCF / 메쉬 | 시험 중 고정되는 앞쪽 관절 (node) |
|---|---|---|---|---|---|---|---|
| `left_hip_roll` | 1 | 6512 | 하한 -10° | -10 ~ 90 | - ~ - | 100 / - | 없음 |
| `left_hip_yaw` | 3 | 6512 | 상한 33.75° | -56.25 ~ 33.75 | -53.38 ~ - | 90 / - | 1 |
| `left_hip_pitch` | 5 | 6512 | 상한 56.25° | -108.75 ~ 56.25 | -133.09 ~ 75.55 | 165 / 208.64 | 1, 3 |
| `left_knee_pitch` | 7 | 6512 | 하한 0° | 0 ~ 140 | 0 ~ 140 | 140 / 140 | 1, 3, 5 |
| `left_ankle_pitch` | 11 | 5010 | 하한 -30° | -30 ~ 60 | -30 ~ 60 | 90 / 90 | 1, 3, 5, 7 |
| `left_ankle_roll` | 13 | 5010 | 하한 -15° | -15 ~ 15 | -15 ~ 15 | 30 / 30 | 1, 3, 5, 7, 11 |
| `right_hip_roll` | 2 | 6512 | 상한 10° | -90 ~ 10 | - ~ - | 100 / - | 없음 |
| `right_hip_yaw` | 4 | 6512 | 하한 -33.75° | -33.75 ~ 56.25 | - ~ 54.85 | 90 / - | 2 |
| `right_hip_pitch` | 6 | 6512 | 상한 56.25° | -108.75 ~ 56.25 | -133.11 ~ 75.55 | 165 / 208.66 | 2, 4 |
| `right_knee_pitch` | 8 | 6512 | 하한 0° | 0 ~ 140 | 0 ~ 140 | 140 / 140 | 2, 4, 6 |
| `right_ankle_pitch` | 12 | 5010 | 하한 -30° | -30 ~ 60 | -30 ~ 60 | 90 / 90 | 2, 4, 6, 8 |
| `right_ankle_roll` | 14 | 5010 | 상한 15° | -15 ~ 15 | -15 ~ 15 | 30 / 30 | 2, 4, 6, 8, 12 |

- 각도는 `legs/robot.py`의 드라이브 좌표 기준(deg)이라 MotorTestGUI의 숫자와 부호가 반대인 관절이 있습니다.
- 메쉬 한계는 수업 모델 v1 메쉬 충돌 검사 값이고 **실측이 아닙니다.** `-`는 자료 없음 (hip roll은 양쪽 모두 없고, hip yaw는 한쪽만 있어 폭을 비교할 수 없습니다).
- 무릎과 발목은 MJCF와 메쉬 한계가 같고, hip pitch는 메쉬가 19~24° 더 넓고, hip yaw는 한쪽이 약 3° 좁습니다.
- 앞쪽 관절은 시험 중 현재 위치에서 힘을 주며 고정됩니다 (hip roll은 고정할 관절이 없음).

## 전체 순서

모든 관절을 같은 순서로 합니다. 앞 단계가 끝나야 다음으로 갑니다.

1. 로봇 연결 준비
2. COM 번호 확인
3. 각 관절의 스토퍼 위치 재현성(표준편차) 확인
4. 각 관절의 가동 범위 확인: 실제 vs 모델(MJCF) vs 메쉬, 그래프
5. 4번이 맞으면 영점 위치 저장, 그리고 영점 자세로 가는지 확인

## 1. 로봇 연결 준비

1. **배터리**: 3S 배터리가 충분해야 합니다 (10.5 V 이상, 10 V 아래에서는 24 V 부스트가 멈춰 드라이버 전원이 끊깁니다).
2. **전원 켜기**: PC POWER(S2)를 켠 뒤 MOTOR POWER(S3)를 켭니다. S3 램프가 들어와야 드라이버에 전원이 갑니다.
3. **로봇 세우기**: 로봇을 매달아 발이 바닥에서 떨어지게 하고 몸통을 수평으로 둡니다. 전원 차단 수단(비상 정지, S3)이 손 닿는 곳에 있어야 합니다.
4. **다른 프로그램 끄기**: MotorTestGUI, Radxa의 정책, `can_bridge.py`, 시리얼 터미널. 한 버스에 컴퓨터가 둘이면 충돌합니다.
5. **CANable 연결**: 시험할 다리의 CANable만 노트북에 꽂습니다 (한 번에 하나).
6. **다리 자세**: 시험할 다리를 영점 자세(곧게, 무릎 펴고, 발바닥 평평하게)에 손으로 **±12° 이내**로 맞춥니다. 12°를 넘으면 24° 칸 판단이 틀려서 `--check --go`가 반대로 움직일 수 있습니다.
7. **폴더**와 환경: `python-can`과 `pyserial`이 설치된 파이썬이어야 합니다.
   ```powershell
   python -m pip install python-can pyserial
   cd <저장소>\ASMR_Actuator_Test\BasicTest
   ```

## 2. COM 번호 확인

CANable을 꽂은 뒤 실행합니다.

```powershell
python -m serial.tools.list_ports
```

꽂기 전에는 없던 **새 번호**가 CANable입니다 (예: COM8). 헷갈리면 CANable을 뽑았다 꽂아 보고, 사라졌다 나타나는 번호를 고르세요. CANable을 바꿔 꽂으면 번호가 달라질 수 있으니 매번 확인합니다.
이하 명령의 `<COM 번호>`는 이 값입니다 (예: `COM8`).

## 3. 각 관절의 스토퍼 위치 재현성(표준편차) 확인

스토퍼를 여러 번 찾아서 같은 위치로 돌아오는지 봅니다. 파일은 바꾸지 않습니다.

**3-1. 읽기만 (움직이지 않음)**: 연결, 에러, 엔코더를 확인합니다.

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --dry_run
```

고정할 앞쪽 관절을 포함해 node별 엔코더 값이 나오면 연결 정상입니다. `에러 없는 IDLE이 아닙니다`가 나오면 아래 "중단과 복구"를 봅니다.

**3-2. 방향 확인 (관절마다)**: 힘이 풀린 상태에서 그 관절을 손으로 스토퍼 쪽으로 조금 밀고 3-1을 다시 실행합니다. 출력된 `접근 방향`이 `-1`이면 엔코더 값이 줄고, `+1`이면 늘어야 합니다. **반대로 변하면 중단하고 알려 주세요.**

**3-3. 재현성 측정 (모터가 움직임)**: Enter를 누르면 앞쪽 관절을 고정하고 스토퍼를 향해 천천히 움직입니다. 손은 멀리 둡니다.

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --repeat 3
```

결과 표에서 볼 것:

| 항목 | 좋음 | 문제 |
|---|---|---|
| 재현성: enc_ref 표준편차 | 0.3° 이하 | 0.5° 초과면 저장을 거부합니다 |
| 눌림 (접촉-놓음) | 1° 안쪽 | 1° 안팎 이상이면 `--press_deg`로 보정을 고려 |
| 거친-정밀 | 1° 안쪽 | 크면 접촉 판정(전류)이 늦거나 이른 것 |
| 저장된 값과의 차이 | 참고 | 지금 `legs/calibration.json`의 영점이 얼마나 달랐는지 |

hip은 중력 토크가 커서 접촉(Iq) 판정이 스토퍼보다 일찍 잡힐 수 있습니다. 거친 접근의 이동량이 모델 거리보다 많이 짧으면 `--torque_guard`를 3보다 올려(한 번에 1 Nm 정도) 다시 합니다.

## 4. 각 관절의 가동 범위 확인

**4-1. 양쪽 스토퍼를 찾아 실제 폭을 잽니다** (모터가 움직임). 무릎은 140°, hip pitch는 200° 안팎을 움직여 한 시험에 수 분 걸립니다. hip은 `--span`이 자동으로 켜지고, 다리가 크게 휘두르니 주변(다른 다리, 몸통, 손)을 비웁니다.

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --span --repeat 2
```

끝나면 `실제 가동 폭`, `모델(MJCF) 폭`, `메쉬 기구 폭`과 각각의 차이가 나옵니다.

**4-2. 그래프** (관절을 몇 개 잰 뒤, 장치 없이 실행):

```powershell
python auto_zero_report.py
```

`data\auto_zero\range_report.svg`(브라우저로 열기)에 관절별로 실제, MJCF, 메쉬 폭의 막대와 차이가 그려집니다. 같은 폴더에 `range_report.csv`(폭)와 `repeatability.csv`(3번의 표준편차 표)도 생기고, 두 표는 화면에도 출력됩니다.

**4-3. 판정** (±3° 안이면 그 모델과 같다고 봅니다):

| 실제 폭이 | 의미 | 다음 |
|---|---|---|
| MJCF와 같음 | 스토퍼가 MJCF 한계에 있음 | 5번으로 |
| 메쉬와만 같음 (hip pitch) | 스토퍼가 메쉬 한계에 있음 | 5번으로, 저장할 때 `--stop_deg`에 메쉬의 스토퍼 각 |
| 둘 다와 3° 넘게 다름 | 스토퍼가 모델과 다름 | **여기서 멈추고 알려 주세요.** 저장도 거부합니다 |

무릎과 발목은 MJCF와 메쉬가 같아서 일치하면 바로 5번입니다. 폭이 맞는 것은 스토퍼가 모델과 같다고 볼 근거일 뿐 **절대 위치의 증명은 아닙니다.**
hip yaw와 hip roll은 메쉬 폭이 없어 MJCF 폭과만 비교됩니다.

## 5. 영점 위치 저장

4번이 맞은 관절만 합니다.

**5-1. 저장**: 같은 스토퍼에 3번 접근해 재현성을 보고 `legs/calibration.json`에 **그 관절만** 갱신합니다. (재현성 0.5° 초과, 폭 불일치, `--repeat` 2 미만이면 거부합니다.)

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --repeat 3 --save
```

**hip은** 실제 스토퍼가 어느 모델 쪽인지 사람이 정해야 하므로 `--stop_deg`(드라이브 좌표, 4-1이 `→ ... --stop_deg +NN.NN`으로 알려 줌)가 없으면 저장하지 않습니다.

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --repeat 3 --stop_deg <각도> --save
```

**5-2. 저장된 영점으로 읽은 각도**: 스토퍼에 기댄 자세에서 0° 근처여야 합니다 (읽기만 함).

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --check
```

**5-3. 영점 자세로 보내기** (모터가 움직임): 앞쪽 관절을 고정하고 그 관절을 저장된 0° 위치로 보낸 뒤 Enter를 기다립니다. 눈으로 곧게 서는지 보고, Enter를 누르면 힘이 풀리니 **다리를 받친 뒤** 누릅니다.

```powershell
python auto_zero.py --joint <joint 이름> --channel <COM 번호> --check --go
```

## 관절 순서와 다리 바꾸기

- 왼쪽 다리: `left_knee_pitch` → `left_ankle_pitch` → `left_ankle_roll` → `left_hip_roll` → `left_hip_yaw` → `left_hip_pitch`. 각 관절마다 3~5번을 합니다.
  hip은 실물에서 한 번도 돌려 보지 않았으니 부하가 작은 hip roll부터, 처음에는 `--repeat 1`로 합니다.
- 오른쪽 다리: 드라이버 전원(S3)을 끄고 왼쪽 CANable을 뽑아 오른쪽 CANable을 꽂고, 2번으로 돌아가 새 `<COM 번호>`를 확인한 뒤 같은 순서로 합니다.
- 다 끝나면 노트북의 `legs/calibration.json`을 Radxa로 옮기고 Radxa에서 `legs/bringup.py check`로 스토퍼에서의 각도 오차를 봅니다.

## 중단과 복구

- 이 스크립트는 Ctrl+C, 엔코더·heartbeat 끊김, 드라이버 에러, CLOSED_LOOP 이탈, 고정한 앞쪽 관절이 2° 넘게 밀림, 반대 방향으로 2° 넘게 이동, 목표와 실제의 차이 6° 초과, 최대 이동 거리 안에서 스토퍼를 못 찾음, 시간 초과에서 멈추고 관련 관절을 IDLE로 만듭니다. IDLE이 되면 중력으로 움직일 수 있으니 다리를 받칩니다.
- **통신(CANable)이 끊기면 힘을 풀라는 명령도 못 보냅니다.** 드라이버가 마지막 목표를 잡은 채(CLOSED_LOOP)로 남고 다음 실행이 `node N이 에러 없는 IDLE이 아닙니다 (상태 8)`로 막힙니다. **다리를 받친 채 MOTOR POWER(S3)를 껐다 켜세요.** 드라이버는 전원이 들어올 때 IDLE로 시작합니다.
- 비상시에는 전원을 차단합니다. 접촉 판정 전류는 관절 토크 3 Nm 상당입니다 (6512 약 3.0 A, 5010 약 2.4 A).

## 옵션

| 옵션 | 뜻 |
|---|---|
| `--joint <joint 이름>` | 위 관절 이름표의 이름 |
| `--channel <COM 번호>`, `--interface` | CANable 포트 (비우면 자동 탐색), `slcan`(기본), `gs_usb`, `pcan`, `virtual` |
| `--dry_run` | 읽기만 |
| `--repeat N` | 접근 횟수 (기본 3) |
| `--span` | 반대쪽 스토퍼까지 폭 측정 (hip은 항상 켜짐) |
| `--save`, `--force` | `legs/calibration.json`에 저장 / 재현성·폭 검사를 무시하고 저장 |
| `--stop_deg D` | 접근하는 스토퍼의 관절 각 (드라이브 좌표). hip은 이걸 줘야 저장 |
| `--calib PATH` | 다른 calibration 파일 |
| `--check`, `--go` | 저장된 영점으로 읽은 각도 / 0°로 이동 |
| `--use free\|contact`, `--press_deg D` | enc_ref에 쓸 위치(밀지 않고 놓은 뒤, 접촉 순간)와 눌림 보정 |
| `--torque_guard Nm` | 접촉 판정과 안전 한계 (기본 3, 관절 토크) |
| `--coarse_speed`, `--fine_speed`, `--backoff_speed`, `--return_speed`, `--backoff_deg` | 속도와 후퇴량 (관절 도 기준) |
| `--max_travel D` | 스토퍼를 찾는 최대 거리 (기본: 모델 한계 중 먼 쪽 + 20°) |

로그는 `data\auto_zero\<시각>_<관절>.csv`(매 주기 위치·속도·전류·목표)와 `.json`(시험별 값)에 남고, `auto_zero_report.py`가 이 JSON을 읽습니다.

## 가상 리허설 (장치 없음)

```powershell
python auto_zero.py --joint left_knee_pitch --interface virtual --sim_stop_deg 8 --repeat 2 --calib $env:TEMP\calib_test.json --save
python auto_zero.py --joint left_ankle_pitch --interface virtual --sim_stop_deg 30 --sim_other_deg 60 --span --repeat 2
```

`bench/sim.py`의 가짜 드라이버와 스토퍼 용수철을 씁니다. `--sim_stop_deg`와 `--sim_other_deg`는 **시작 위치에서 각 스토퍼까지의 거리**입니다. 흐름 확인용이고 실물의 마찰, 눌림, 전류는 반영하지 않습니다.

## 실물에서 확인된 것

왼쪽 무릎의 재현성 측정까지만 실물에서 했습니다 (시작 위치가 달라도 enc_ref 차이 0.01°). 나머지 관절의 `--span`, `--check --go`, hip은 가상 드라이버로만 시험했습니다.
