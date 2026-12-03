# auto_zero.py: 스토퍼 접근으로 영점 기준 재기

`legs/calibration.json`의 `enc_ref`(영점 자세의 엔코더 각도)를 모터가 천천히 스토퍼까지 가서 재는 스크립트입니다. 사람이 손으로 밀던
`legs/bringup.py calibrate`의 자동 버전이고, 같은 식으로 계산해서 같은 형식으로 저장합니다. 노트북에 CANable을 꽂아서 돌리며, 한 번에
한 관절만 다룹니다.

- 대상: 무릎, 발목 pitch, 발목 roll (모델 한계와 메쉬 기구 끝이 같은 관절). hip pitch, hip yaw, hip roll은 다루지 않습니다.
- 실물 시험: 왼쪽 무릎의 영점 측정(`--repeat 3`, 시작 위치 두 가지)까지 했습니다. `--span`(무릎 포함), `--check --go`, 발목, 오른쪽은 실물에서 안 돌려 봤고 가상 드라이버로만 시험했습니다. 첫 실행은 `--dry_run`부터 합니다.
- 영점이 맞는지는 스크립트가 알 수 없습니다. 스토퍼가 모델의 한계각에 있다는 가정이고, 마지막에 각도기로 확인합니다 (아래 7번).

## 원리

관절 각도를 아는 점 하나만 있으면 엔코더 값을 각도로 바꿀 수 있습니다. 스토퍼에 닿은 자리의 관절 각도를 모델(MJCF) 한계각으로 보고
(`legs/robot.py`의 `STOP`), 그 자리의 엔코더 값 `p`에서 영점 자세의 엔코더 각도를 계산합니다.

    enc_ref = (p + 엔코더 부호 × (0 − 스토퍼 각도[rad]) × 2.387) mod 1        # legs/robot.py의 enc_at_zero_pose와 같음

전원을 켤 때마다 `legs/robot.py`의 `zero()`가 이 `enc_ref`와 지금 엔코더 값으로 영점을 복원합니다 (영점 자세에서 ±12° 이내에서 켜야 합니다).

한 시험의 순서: 거친 접근(2°/s) → 접촉 → 3° 후퇴 → 정밀 접근(0.7°/s) → 접촉 → 밀지 않고 0.6초 기다린 위치를 기록 → 시작 위치로 복귀.
접촉은 모터 전류(관절 토크로 3 Nm 상당)나 위치 정지로 판정합니다. `--repeat N`이면 이 과정을 N번 합니다.

## 실물에서 하는 순서

1. **준비**: 전원 차단 수단(전원 스위치나 비상 정지)이 손 닿는 곳에 있어야 합니다. 로봇을 매달아 발이 바닥에서 떨어지게 하고, 몸통이 수평인지 확인합니다.
2. **연결**: 다른 프로그램(MotorTestGUI, 시리얼 터미널)과 Radxa의 정책, `can_bridge.py`를 끕니다. 한 버스에 컴퓨터가 둘이면 충돌합니다.
   시험할 다리의 CANable만 노트북에 꽂습니다 (왼다리와 오른다리는 다른 버스).
   ```powershell
   & "$env:USERPROFILE\odrv051\Scripts\Activate.ps1"
   cd "$env:USERPROFILE\Desktop\ASMR_ActuatorTest\BasicTest"
   ```
3. **자세**: 다리를 영점 자세(곧게, 무릎 펴고, 발바닥 평평, 발끝 앞)에 손으로 ±12° 안에 맞추고 드라이버 전원을 켭니다.
4. **읽기만** (`--dry_run`): 움직이지 않고 연결, 엔코더, 접근 방향을 확인합니다.
   ```powershell
   python auto_zero.py --joint left_knee_pitch --channel COM16 --dry_run
   ```
   방향 확인: 힘이 풀린 상태에서 무릎을 손으로 스토퍼 쪽(펴지는 쪽)으로 조금 움직이고 다시 실행합니다. 엔코더 값이 표시된 접근 방향
   (`-1`이면 감소, `+1`이면 증가)으로 변해야 합니다. 반대로 변하면 중단하고 알려 주세요.
5. **측정만** (`--repeat 3`, 파일은 안 바꿈): Enter를 누르면 앞쪽 관절을 현재 위치로 고정하고 접근을 시작합니다. 손은 멀리 둡니다.
   ```powershell
   python auto_zero.py --joint left_knee_pitch --channel COM16 --repeat 3
   ```
   결과 표에서 볼 것:
   - **재현성**: enc_ref 표준편차 0.3° 이하이면 좋습니다. 0.5°를 넘으면 `--save`가 거부합니다.
   - **눌림**: 접촉 위치와 놓은 뒤 위치의 차이 (관절 도). 1° 안팎이면 `--press_deg`로 보정을 고려합니다.
   - **저장된 값과의 차이**: 지금 `legs/calibration.json`의 영점이 얼마나 다르게 잡혀 있었는지입니다.
   - **중단 메시지**가 나오면 힘이 풀렸다는 뜻입니다 (`[중단]` 뒤의 이유를 보내 주세요).
6. **저장**: 결과가 괜찮으면 같은 명령에 `--save`를 붙입니다. 관절 하나만 `legs/calibration.json`에 갱신되고 나머지는 그대로입니다.
7. **영점 확인**: 각도를 읽어 본 뒤(`--check`), 0° 자세로 보내(`--check --go`) 휴대폰 수평계로 측정합니다. 허용 오차 ±1°.
   ```powershell
   python auto_zero.py --joint left_knee_pitch --channel COM16 --check
   python auto_zero.py --joint left_knee_pitch --channel COM16 --check --go
   ```
   - 무릎: 옆에서 허벅지와 정강이의 평평한 면에 휴대폰을 각각 대고 기울기를 잰다. 두 값의 차이가 무릎 각도 (영점 0°).
   - 발목 pitch: 발바닥이 수평(0°)인지, 정강이 면이 수직(0°)인지 잰다.
   - 발목 roll: 앞에서 발바닥이 수평(0°)인지 잰다.
   - 휴대폰이 45°까지만 되는 것은 영점 근처 측정에는 상관없습니다. 면이 링크 축과 평행한지 먼저 확인합니다.
8. **가동 폭 비교 (`--span`)**: 무릎, 발목 pitch, 발목 roll에서 `--span`을 붙여 반대쪽 스토퍼까지의 실제 폭을 모델 폭과 비교합니다. 3° 넘게 다르면 `--save`가
   거부합니다 (스토퍼가 모델과 다르다는 신호). 무릎은 반대쪽이 140° 굽힌 자세라 한 시험에 약 2분이 걸리고, 그 동안 앞쪽 관절이 힘을 씁니다. 폭이 맞는 것은
   스토퍼가 모델과 같다고 볼 근거일 뿐, 절대 위치의 증명은 아닙니다.
   시험 뒤 `python auto_zero_report.py`가 관절별 실제 폭과 모델 폭을 막대 그래프(SVG)와 표로 만듭니다 (`data/auto_zero/range_report.svg`, `.csv`).
9. **오른쪽 다리**: CANable을 바꿔 꽂고 `--channel`을 바꿔 같은 순서로 합니다.
10. **정책에 쓰기**: 노트북에서 만든 `legs/calibration.json`을 Radxa로 옮기고, Radxa에서 `legs/bringup.py check`로 스토퍼에서의 각도 오차를 확인합니다.

## 옵션

| 옵션 | 뜻 |
|---|---|
| `--joint NAME` | `left_knee_pitch`, `right_ankle_roll` 같은 이름 |
| `--channel COM16`, `--interface` | CANable 포트 (비우면 자동 탐색), `slcan`(기본), `gs_usb`, `pcan`, `virtual` |
| `--dry_run` | 읽기만 |
| `--repeat N` | 접근 횟수 (기본 3) |
| `--save`, `--force` | `legs/calibration.json`에 저장 / 재현성·폭 검사를 무시하고 저장 |
| `--calib PATH` | 다른 calibration 파일 |
| `--span` | 반대쪽 스토퍼까지 폭 측정 (발목만) |
| `--check`, `--go` | 저장된 영점으로 읽은 각도 / 0°로 이동 |
| `--use free|contact`, `--press_deg D` | enc_ref에 쓸 위치(밀지 않고 놓은 뒤, 접촉 순간)와 눌림 보정 |
| `--torque_guard Nm` | 접촉 판정과 안전 한계 (기본 3, 관절 토크) |
| `--coarse_speed`, `--fine_speed`, `--backoff_speed`, `--return_speed`, `--backoff_deg` | 속도와 후퇴량 (관절 도 기준) |
| `--max_travel D` | 스토퍼를 찾는 최대 거리 (기본: 스토퍼 각의 크기 + 20°) |

로그는 `data/auto_zero/<시각>_<관절>.csv`(매 주기 위치·속도·전류·목표)와 `.json`(시험별 값)에 남습니다.

## 중단과 안전

- 이 스크립트가 중단되는 경우: Ctrl+C, 엔코더·heartbeat 끊김, 드라이버 에러, CLOSED_LOOP 이탈, 고정한 앞쪽 관절이 2° 넘게 밀림, 반대 방향으로 2° 넘게 이동,
  목표와 실제의 차이 6° 초과, 최대 이동 거리 안에서 스토퍼를 못 찾음, 시간 초과. 모두 관련 관절을 IDLE로 만듭니다 (IDLE이 되면 중력으로 움직일 수 있습니다).
- 스크립트가 죽어도 드라이버는 마지막 목표를 유지할 수 있습니다. 비상시에는 전원을 차단합니다.
- 접촉 판정 전류는 관절 3 Nm 상당입니다 (6512: 약 3.0 A, 5010: 약 2.4 A). 처음 실행해 보고 낮추거나 높입니다.

## 가상 리허설 (장치 없음)

```powershell
python auto_zero.py --joint left_knee_pitch --interface virtual --sim_stop_deg 8 --repeat 2 --calib $env:TEMP\calib_test.json --save
python auto_zero.py --joint left_ankle_pitch --interface virtual --sim_stop_deg 6 --sim_other_deg 14 --span --repeat 2
```

`bench/sim.py`의 가짜 드라이버와 스토퍼 용수철을 씁니다. 흐름 확인용이고 실물의 마찰, 눌림, 전류는 반영하지 않습니다.
