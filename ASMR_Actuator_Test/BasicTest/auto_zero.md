# auto_zero.py: 가동 범위 확인과 영점 위치 저장

로봇 관절을 천천히 움직여 기계적인 스토퍼를 찾고, 두 가지를 합니다.

- **가동 범위 확인**: 양쪽 스토퍼 사이의 실제 폭을 재서 시뮬레이션 모델(MJCF)과 메쉬 기구의 가동 범위와 비교하고, 그래프로 그립니다.
- **영점 위치 저장**: 폭이 모델과 맞으면 스토퍼 위치를 모델의 한계각으로 보고, 영점 자세(관절 0°)의 엔코더 각도 `enc_ref`를 계산해
  `legs/calibration.json`에 저장합니다 (`legs/bringup.py calibrate`와 같은 식, 같은 형식).

노트북에 CANable을 꽂아서 돌리고, **한 번에 한 관절, 한 번에 한 다리**만 다룹니다. 명령의 `<joint 이름>`과 `<COM 번호>`는 실제 값으로 바꿔 입력합니다.

## 관절 이름표

`--joint`에는 아래 이름을 그대로 씁니다. 왼쪽 다리는 node 1, 3, 5, 7, 11, 13이고 오른쪽 다리는 2, 4, 6, 8, 12, 14입니다 (다른 CAN 버스).

| 관절 이름 (`--joint`) | node | 모터 | 영점 기준 스토퍼 (몸에서 어느 쪽) | 모델(MJCF) 한계 | 메쉬 한계 | 폭 MJCF / 메쉬 | 시험 중 고정되는 앞쪽 관절 (node) |
|---|---|---|---|---|---|---|---|
| `left_hip_roll` | 1 | 6512 | 하한 -10° (발을 몸 안쪽(반대쪽 다리 쪽)으로) | -10 ~ 90 | - ~ - | 100 / - | 없음 |
| `left_hip_yaw` | 3 | 6512 | 상한 33.75° (발끝을 안쪽으로) | -56.25 ~ 33.75 | -53.38 ~ - | 90 / - | 1 |
| `left_hip_pitch` | 5 | 6512 | 상한 56.25° (다리를 뒤로(발이 뒤로 감)) | -108.75 ~ 56.25 | -133.09 ~ 75.55 | 165 / 208.64 | 1, 3 |
| `left_knee_pitch` | 7 | 6512 | 하한 0° (무릎을 완전히 폄(곧게)) | 0 ~ 140 | 0 ~ 140 | 140 / 140 | 1, 3, 5 |
| `left_ankle_pitch` | 11 | 5010 | 하한 -30° (발끝을 위로) | -30 ~ 60 | -30 ~ 60 | 90 / 90 | 1, 3, 5, 7 |
| `left_ankle_roll` | 13 | 5010 | 하한 -15° (발바닥 바깥쪽 가장자리를 아래로) | -15 ~ 15 | -15 ~ 15 | 30 / 30 | 1, 3, 5, 7, 11 |
| `right_hip_roll` | 2 | 6512 | 상한 10° (발을 몸 안쪽(반대쪽 다리 쪽)으로) | -90 ~ 10 | - ~ - | 100 / - | 없음 |
| `right_hip_yaw` | 4 | 6512 | 하한 -33.75° (발끝을 안쪽으로) | -33.75 ~ 56.25 | - ~ 54.85 | 90 / - | 2 |
| `right_hip_pitch` | 6 | 6512 | 상한 56.25° (다리를 뒤로(발이 뒤로 감)) | -108.75 ~ 56.25 | -133.11 ~ 75.55 | 165 / 208.66 | 2, 4 |
| `right_knee_pitch` | 8 | 6512 | 하한 0° (무릎을 완전히 폄(곧게)) | 0 ~ 140 | 0 ~ 140 | 140 / 140 | 2, 4, 6 |
| `right_ankle_pitch` | 12 | 5010 | 하한 -30° (발끝을 위로) | -30 ~ 60 | -30 ~ 60 | 90 / 90 | 2, 4, 6, 8 |
| `right_ankle_roll` | 14 | 5010 | 상한 15° (발바닥 바깥쪽 가장자리를 아래로) | -15 ~ 15 | -15 ~ 15 | 30 / 30 | 2, 4, 6, 8, 12 |

- 엔코더 부호는 `legs/robot.py`가 아니라 MotorTestGUI에 실물로 확인해 저장된 방향(2026-11-17)에서 구한 값입니다. hip roll, hip yaw, ankle roll(좌우 6개)이 `robot.py`의 부호와 반대이고, 왼쪽 hip roll은 모터를 움직여 반대임을 확인했습니다. 나머지는 `robot.py`와 같습니다.
- 영점 기준 스토퍼는 `legs/README.md`의 Calibration stop과 같은 방향입니다. 반대쪽 스토퍼는 그 반대 방향의 끝입니다.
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

## 명령 모음 (복사해서 쓰기)

관절 이름과 COM 번호를 채운 명령입니다. 왼쪽 다리는 COM8, 오른쪽 다리는 COM5로 적었으니 CANable의 실제 COM 번호가 다르면 바꾸세요 (2번에서 확인). 한 줄씩 복사해서 실행하고, `#` 줄은 설명이니 건너뜁니다. 순서는 위에서부터입니다.

**추천 설정** (처음 값입니다. 실물에서 확인된 것은 왼쪽 무릎의 기본 속도뿐이고, 나머지는 결과를 보고 조정하세요):

| 관절 | `--coarse_speed` | `--coarse_speed_other` | `--return_speed` | `--torque_guard` | 이유 |
|---|---|---|---|---|---|
| knee_pitch | 2 | 5 | 8 | 기본 3 | 가까운 쪽(0°)은 실물에서 확인된 속도, 먼 쪽(140°)만 빠르게 |
| ankle_pitch | 3 | 4 | 8 | 기본 3 | 폭 90°, 먼 쪽 60° |
| ankle_roll | 2 | - | 8 | 기본 3 | 폭 30°라 느려도 짧음 |
| hip_roll | 2 | 5 | 8 | 5 | 먼 쪽(바깥 약 90°)을 빠르게, 다리를 드는 토크 때문에 guard를 올림 |
| hip_yaw | 3 | 3 | 8 | 4 | 폭 90°, 중력 토크는 작지만 hip roll을 벌린 자세에서는 생김 |
| hip_pitch | 2 | 5 | 8 | 6 | 중력·관성 토크가 큼 (이전 시험에서 6으로 스토퍼에 닿음). 튕기면 `--coarse_speed 1`이나 손으로 재기 |

- `--return_speed`는 스토퍼에서 물러나 자유 공간을 움직이는 구간이라 8까지 올려도 위험이 작습니다. 목표와 실제 차이가 6°를 넘어 중단되면 낮추세요.
- 접촉 직전 속도(`--coarse_speed`, `--coarse_speed_other`)를 올릴수록 스토퍼에 세게 부딪히고 더 눌립니다. 결과 표의 `거친-정밀`이 1°를 넘거나 튕기면 낮추세요.
- hip은 폭 측정이 자동으로 켜져서 3-3과 4-1이 한 번의 실행입니다. 처음에는 `--repeat 1`로 방향만 보고 Ctrl+C로 끊어도 됩니다.
- `--stop_deg`는 저장할 때 쓸 스토퍼의 관절 각입니다. hip roll과 hip yaw는 MJCF 한계 값을 적었고(메쉬 폭이 없어 MJCF와 비교됨), hip pitch는 폭이 MJCF(약 165°)와 맞으면 56.25, 메쉬(약 209°)와 맞으면 75.55입니다.

### 왼쪽 다리 (COM8)

**CANable**: COM8. 이 다리의 CANable만 꽂습니다.

#### `left_knee_pitch` (node 7, COM8)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --channel COM8 --dry_run
# 3-3 재현성 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --channel COM8 --repeat 3 --coarse_speed 2 --return_speed 8
# 4-1 가동 폭
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --channel COM8 --span --repeat 2 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8
# 5-1 저장
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --channel COM8 --repeat 3 --coarse_speed 2 --return_speed 8 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --channel COM8 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --channel COM8 --check --go
```

#### `left_ankle_pitch` (node 11, COM8)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --channel COM8 --dry_run
# 3-3 재현성 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --channel COM8 --repeat 3 --coarse_speed 3 --return_speed 8
# 4-1 가동 폭
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --channel COM8 --span --repeat 2 --coarse_speed 3 --coarse_speed_other 4 --return_speed 8
# 5-1 저장
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --channel COM8 --repeat 3 --coarse_speed 3 --return_speed 8 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --channel COM8 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --channel COM8 --check --go
```

※ 왼쪽 발목은 node 11(ankle pitch)이 응답해야 시작합니다. 지금은 응답하지 않아 시험할 수 없습니다.

#### `left_ankle_roll` (node 13, COM8)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_roll --channel COM8 --dry_run
# 3-3 재현성 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_roll --channel COM8 --repeat 3 --coarse_speed 2 --return_speed 8
# 4-1 가동 폭
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_roll --channel COM8 --span --repeat 2 --coarse_speed 2 --return_speed 8
# 5-1 저장
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_roll --channel COM8 --repeat 3 --coarse_speed 2 --return_speed 8 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_roll --channel COM8 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_roll --channel COM8 --check --go
```

※ 왼쪽 발목은 node 11(ankle pitch)이 응답해야 시작합니다. 지금은 응답하지 않아 시험할 수 없습니다.

#### `left_hip_roll` (node 1, COM8)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_roll --channel COM8 --dry_run
# 3-3, 4-1 재현성과 가동 폭 (hip은 폭 측정이 자동으로 켜짐, 모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_roll --channel COM8 --repeat 2 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 5
# 5-1 저장 (--stop_deg는 위 결과의 → 줄 값)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_roll --channel COM8 --repeat 3 --stop_deg -10 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 5 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_roll --channel COM8 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_roll --channel COM8 --check --go
```

※ 바깥쪽(약 90°)으로 벌릴 때 다리를 들어 올리는 토크 때문에 접촉이 일찍 잡힐 수 있어서 `--torque_guard`를 5로 시작합니다. `※ ... 일찍 잡혔을 수 있습니다`가 나오면 1씩 올립니다.

#### `left_hip_yaw` (node 3, COM8)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_yaw --channel COM8 --dry_run
# 3-3, 4-1 재현성과 가동 폭 (hip은 폭 측정이 자동으로 켜짐, 모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_yaw --channel COM8 --repeat 2 --coarse_speed 3 --coarse_speed_other 3 --return_speed 8 --torque_guard 4
# 5-1 저장 (--stop_deg는 위 결과의 → 줄 값)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_yaw --channel COM8 --repeat 3 --stop_deg 33.75 --coarse_speed 3 --coarse_speed_other 3 --return_speed 8 --torque_guard 4 --skip_span_check --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_yaw --channel COM8 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_yaw --channel COM8 --check --go
```

**자세(자동)**: 발끝을 안쪽으로 돌리는 쪽이 영점 스토퍼이고 반대쪽(바깥쪽)은 스토퍼가 아니라 다른 부품과의 간섭입니다. 그래서 한 번의 실행에서 **영점 스토퍼는 hip roll 0°에서 재고, 반대쪽을 재기 전에 같은 다리의 hip roll을 저장된 영점 기준으로 바깥쪽 60°까지 5°/s로 벌렸다가** 한 시험이 끝나면 hip roll을 원래 자리로 되돌립니다. 반대쪽이 부품 간섭이라 폭이 모델(90°)과 다르게 나오면 저장할 때 `--skip_span_check`를 붙입니다(재현성 검사는 그대로 적용됩니다). 그래서 **그 다리의 hip roll 영점이 먼저 저장되어 있어야 합니다** (없으면 중단). 시작할 때 hip roll과 hip yaw는 영점 근처(±12°, 다리가 곧게)에 있어야 합니다. 벌리는 각도는 `--pre_roll_deg`(기본 60, 0이면 벌리지 않고 손으로 벌려 둔 자세에서 시작), 속도는 `--pre_roll_speed`(기본 5°/s)입니다. 영점 스토퍼 위치(`enc_ref`)는 hip roll 0°에서 잰 값을 씁니다. 벌리는 동안은 목표보다 6°까지 뒤처져도 괜찮고, 도착한 뒤 hip roll이 목표에서 2° 넘게 밀리면 중단됩니다. 다리 무게로 그렇게 중단되면 `--pre_roll_deg 40`처럼 줄이거나 `--hold_err_deg 4`처럼 한계를 올리세요(중단 메시지에 실제 밀린 값이 찍힙니다). 도중에 중단되면 hip roll의 힘이 풀려 다리가 떨어질 수 있으니 다리를 항상 받치세요. hip pitch는 hip yaw의 뒤쪽 관절이라 스크립트가 자세를 유지해 주지 않으니 돌려 두지 않습니다.

#### `left_hip_pitch` (node 5, COM8)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --dry_run
# 3-3, 4-1 재현성과 가동 폭 (hip은 폭 측정이 자동으로 켜짐, 모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --repeat 2 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 6
# 위가 튕기거나 스토퍼까지 못 가면 손으로 재기 (모터를 풀고 손으로 스토퍼에 댐)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --manual --repeat 2
# 5-1 저장 (--stop_deg는 위 결과의 → 줄 값)  # 폭이 약 209°로 나오면 75.55
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --repeat 3 --stop_deg 56.25 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 6 --save
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --manual --repeat 3 --stop_deg 56.25 --save    # 손으로 잰 값으로 저장할 때
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_hip_pitch --channel COM8 --check --go
```

### 오른쪽 다리 (COM5)

**CANable**: COM5. 이 다리의 CANable만 꽂습니다.

#### `right_knee_pitch` (node 8, COM5)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_knee_pitch --channel COM5 --dry_run
# 3-3 재현성 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_knee_pitch --channel COM5 --repeat 3 --coarse_speed 2 --return_speed 8
# 4-1 가동 폭
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_knee_pitch --channel COM5 --span --repeat 2 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8
# 5-1 저장
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_knee_pitch --channel COM5 --repeat 3 --coarse_speed 2 --return_speed 8 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_knee_pitch --channel COM5 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_knee_pitch --channel COM5 --check --go
```

#### `right_ankle_pitch` (node 12, COM5)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_pitch --channel COM5 --dry_run
# 3-3 재현성 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_pitch --channel COM5 --repeat 3 --coarse_speed 3 --return_speed 8
# 4-1 가동 폭
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_pitch --channel COM5 --span --repeat 2 --coarse_speed 3 --coarse_speed_other 4 --return_speed 8
# 5-1 저장
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_pitch --channel COM5 --repeat 3 --coarse_speed 3 --return_speed 8 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_pitch --channel COM5 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_pitch --channel COM5 --check --go
```

#### `right_ankle_roll` (node 14, COM5)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_roll --channel COM5 --dry_run
# 3-3 재현성 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_roll --channel COM5 --repeat 3 --coarse_speed 2 --return_speed 8
# 4-1 가동 폭
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_roll --channel COM5 --span --repeat 2 --coarse_speed 2 --return_speed 8
# 5-1 저장
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_roll --channel COM5 --repeat 3 --coarse_speed 2 --return_speed 8 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_roll --channel COM5 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_ankle_roll --channel COM5 --check --go
```

#### `right_hip_roll` (node 2, COM5)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_roll --channel COM5 --dry_run
# 3-3, 4-1 재현성과 가동 폭 (hip은 폭 측정이 자동으로 켜짐, 모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_roll --channel COM5 --repeat 2 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 5
# 5-1 저장 (--stop_deg는 위 결과의 → 줄 값)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_roll --channel COM5 --repeat 3 --stop_deg +10 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 5 --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_roll --channel COM5 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_roll --channel COM5 --check --go
```

※ 바깥쪽(약 90°)으로 벌릴 때 다리를 들어 올리는 토크 때문에 접촉이 일찍 잡힐 수 있어서 `--torque_guard`를 5로 시작합니다. `※ ... 일찍 잡혔을 수 있습니다`가 나오면 1씩 올립니다.

#### `right_hip_yaw` (node 4, COM5)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_yaw --channel COM5 --dry_run
# 3-3, 4-1 재현성과 가동 폭 (hip은 폭 측정이 자동으로 켜짐, 모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_yaw --channel COM5 --repeat 2 --coarse_speed 3 --coarse_speed_other 3 --return_speed 8 --torque_guard 4
# 5-1 저장 (--stop_deg는 위 결과의 → 줄 값)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_yaw --channel COM5 --repeat 3 --stop_deg -33.75 --coarse_speed 3 --coarse_speed_other 3 --return_speed 8 --torque_guard 4 --skip_span_check --save
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_yaw --channel COM5 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_yaw --channel COM5 --check --go
```

**자세(자동)**: 발끝을 안쪽으로 돌리는 쪽이 영점 스토퍼이고 반대쪽(바깥쪽)은 스토퍼가 아니라 다른 부품과의 간섭입니다. 그래서 한 번의 실행에서 **영점 스토퍼는 hip roll 0°에서 재고, 반대쪽을 재기 전에 같은 다리의 hip roll을 저장된 영점 기준으로 바깥쪽 60°까지 5°/s로 벌렸다가** 한 시험이 끝나면 hip roll을 원래 자리로 되돌립니다. 반대쪽이 부품 간섭이라 폭이 모델(90°)과 다르게 나오면 저장할 때 `--skip_span_check`를 붙입니다(재현성 검사는 그대로 적용됩니다). 그래서 **그 다리의 hip roll 영점이 먼저 저장되어 있어야 합니다** (없으면 중단). 시작할 때 hip roll과 hip yaw는 영점 근처(±12°, 다리가 곧게)에 있어야 합니다. 벌리는 각도는 `--pre_roll_deg`(기본 60, 0이면 벌리지 않고 손으로 벌려 둔 자세에서 시작), 속도는 `--pre_roll_speed`(기본 5°/s)입니다. 영점 스토퍼 위치(`enc_ref`)는 hip roll 0°에서 잰 값을 씁니다. 벌리는 동안은 목표보다 6°까지 뒤처져도 괜찮고, 도착한 뒤 hip roll이 목표에서 2° 넘게 밀리면 중단됩니다. 다리 무게로 그렇게 중단되면 `--pre_roll_deg 40`처럼 줄이거나 `--hold_err_deg 4`처럼 한계를 올리세요(중단 메시지에 실제 밀린 값이 찍힙니다). 도중에 중단되면 hip roll의 힘이 풀려 다리가 떨어질 수 있으니 다리를 항상 받치세요. hip pitch는 hip yaw의 뒤쪽 관절이라 스크립트가 자세를 유지해 주지 않으니 돌려 두지 않습니다.

#### `right_hip_pitch` (node 6, COM5)

```powershell
# 3-1 읽기만 (움직이지 않음)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --dry_run
# 3-3, 4-1 재현성과 가동 폭 (hip은 폭 측정이 자동으로 켜짐, 모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --repeat 2 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 6
# 위가 튕기거나 스토퍼까지 못 가면 손으로 재기 (모터를 풀고 손으로 스토퍼에 댐)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --manual --repeat 2
# 5-1 저장 (--stop_deg는 위 결과의 → 줄 값)  # 폭이 약 209°로 나오면 75.55
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --repeat 3 --stop_deg 56.25 --coarse_speed 2 --coarse_speed_other 5 --return_speed 8 --torque_guard 6 --save
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --manual --repeat 3 --stop_deg 56.25 --save    # 손으로 잰 값으로 저장할 때
# 5-2 저장된 영점으로 읽은 각도 (읽기만)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --check
# 5-3 영점 자세로 보내기 (모터가 움직임)
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint right_hip_pitch --channel COM5 --check --go
```

## 1. 로봇 연결 준비

1. **배터리**: 3S 배터리가 충분해야 합니다 (10.5 V 이상, 10 V 아래에서는 24 V 부스트가 멈춰 드라이버 전원이 끊깁니다).
2. **전원 켜기**: PC POWER(S2)를 켠 뒤 MOTOR POWER(S3)를 켭니다. S3 램프가 들어와야 드라이버에 전원이 갑니다.
3. **로봇 세우기**: 로봇을 매달아 발이 바닥에서 떨어지게 하고 몸통을 수평으로 둡니다. 전원 차단 수단(비상 정지, S3)이 손 닿는 곳에 있어야 합니다.
4. **다른 프로그램 끄기**: MotorTestGUI, Radxa의 정책, `can_bridge.py`, 시리얼 터미널. 한 버스에 컴퓨터가 둘이면 충돌합니다.
5. **CANable 연결**: 시험할 다리의 CANable만 노트북에 꽂습니다 (한 번에 하나).
6. **다리 자세**: 시험할 다리를 영점 자세(곧게, 무릎 펴고, 발바닥 평평하게)에 손으로 **±12° 이내**로 맞춥니다. 12°를 넘으면 24° 칸 판단이 틀려서 `--check --go`가 반대로 움직일 수 있습니다.
7. **폴더**와 환경: `python-can`과 `pyserial`이 설치된 파이썬이어야 합니다. 모든 명령은 **저장소 최상위 폴더**(`firefighter-robot`)에서 실행합니다 (`BasicTest`로 이동하지 않습니다).
   ```powershell
   python -m pip install python-can pyserial
   cd <저장소>
   ```

## 2. COM 번호 확인

CANable을 꽂은 뒤 실행합니다.

```powershell
python -m serial.tools.list_ports
```

꽂기 전에는 없던 **새 번호**가 CANable입니다 (예: COM8). 헷갈리면 CANable을 뽑았다 꽂아 보고, 사라졌다 나타나는 번호를 고르세요. CANable을 바꿔 꽂으면 번호가 달라질 수 있으니 매번 확인합니다.
이하 명령의 `<COM 번호>`는 이 값입니다 (예: `COM8`).

**2-1. 그 다리 6개 node 확인 (읽기만, 모터는 움직이지 않음)**: 어느 node가 응답하는지, 상태(IDLE/CLOSED_LOOP), 에러, 엔코더, 드라이버가 보는 전원 전압(Vbus)을 한 번에 봅니다. `--joint`에는 그 다리의 아무 관절 이름이나 씁니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --scan
```

응답 없는 node가 있으면 그 드라이버의 전원(MOTOR POWER S3, 배터리 전압), 그 다리 버스의 CAN 배선, node ID를 확인합니다. Vbus는 그 드라이버가 읽는 모터 전원(DC 버스) 전압입니다.

## 3. 각 관절의 스토퍼 위치 재현성(표준편차) 확인

스토퍼를 여러 번 찾아서 같은 위치로 돌아오는지 봅니다. 파일은 바꾸지 않습니다.

**3-1. 읽기만 (움직이지 않음)**: 연결, 에러, 엔코더를 확인합니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --dry_run
```

고정할 앞쪽 관절을 포함해 node별 엔코더 값이 나오면 연결 정상입니다. `에러 없는 IDLE이 아닙니다`가 나오면 아래 "중단과 복구"를 봅니다.

**3-2. 방향 확인 (관절마다)**: 힘이 풀린 상태에서 그 관절을 **위 표 "영점 기준 스토퍼"의 방향으로** 손으로 조금 밀고 3-1을 다시 실행합니다 (예: 무릎은 곧게 펴는 쪽, hip pitch는 다리를 뒤로, 발목 pitch는 발끝을 위로). 출력된 `접근 방향`이 `-1`이면 엔코더 값이 줄고, `+1`이면 늘어야 합니다. **반대로 변하면 중단하고 알려 주세요.** (모터가 그 방향으로 접근한다는 확인입니다.)

**3-3. 재현성 측정 (모터가 움직임)**: Enter를 누르면 앞쪽 관절을 고정하고 스토퍼를 향해 천천히 움직입니다. 손은 멀리 둡니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --repeat 3
```

결과 표에서 볼 것:

| 항목 | 좋음 | 문제 |
|---|---|---|
| 재현성: enc_ref 표준편차 | 0.3° 이하 | 0.5° 초과면 저장을 거부합니다 |
| 눌림 (접촉-놓음) | 1° 안쪽 | 1° 안팎 이상이면 `--press_deg`로 보정을 고려 |
| 거친-정밀 | 1° 안쪽 | 크면 접촉 판정(전류)이 늦거나 이른 것 |
| 저장된 값과의 차이 | 참고 | 지금 `legs/calibration.json`의 영점이 얼마나 달랐는지 |

hip pitch처럼 모터가 스토퍼까지 못 가거나 튕겨 나오면 아래 "손으로 재기 (--manual)"로 같은 측정을 합니다.

hip은 중력 토크가 커서 접촉(Iq) 판정이 스토퍼보다 일찍 잡힐 수 있습니다. 거친 접근의 이동량이 모델 거리보다 많이 짧으면 `--torque_guard`를 3보다 올려(한 번에 1 Nm 정도) 다시 합니다.

## 4. 각 관절의 가동 범위 확인

**4-1. 양쪽 스토퍼를 찾아 실제 폭을 잽니다** (모터가 움직임). 무릎은 140°, hip pitch는 200° 안팎을 움직여 한 시험에 수 분 걸립니다. hip은 `--span`이 자동으로 켜지고, 다리가 크게 휘두르니 주변(다른 다리, 몸통, 손)을 비웁니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --span --repeat 2
```

끝나면 `실제 가동 폭`, `모델(MJCF) 폭`, `메쉬 기구 폭`과 각각의 차이가 나옵니다.

폭 측정 중에는 반대쪽 스토퍼도 가까운 쪽처럼 `접촉(Iq|정지)` 줄이 나옵니다. 거친 접근의 이동량이 모델 거리에 못 미치면 (시작 위치 오차 ±12°를 감안해도) `※ ... 일찍 잡혔을 수 있습니다` 경고가 나옵니다 (스토퍼가 모델보다 가깝거나 중력 토크 때문일 수 있고, 후자면 `--torque_guard`를 올립니다). 먼 쪽이 오래 걸리면 `--coarse_speed_other`로 그쪽만 빠르게 합니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --span --repeat 2 --coarse_speed_other 6
```

**4-2. 그래프** (관절을 몇 개 잰 뒤, 장치 없이 실행):

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero_report.py
```

`ASMR_Actuator_Test\BasicTest\data\auto_zero\range_report.svg`(브라우저로 열기)에 관절별로 실제, MJCF, 메쉬 폭의 막대와 차이가 그려집니다. 같은 폴더에 `range_report.csv`(폭)와 `repeatability.csv`(3번의 표준편차 표)도 생기고, 두 표는 화면에도 출력됩니다.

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
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --repeat 3 --save
```

**hip은** 실제 스토퍼가 어느 모델 쪽인지 사람이 정해야 하므로 `--stop_deg`(드라이브 좌표, 4-1이 `→ ... --stop_deg +NN.NN`으로 알려 줌)가 없으면 저장하지 않습니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --repeat 3 --stop_deg <각도> --save
```

**5-2. 저장된 영점으로 읽은 각도**: 스토퍼에 기댄 자세에서 0° 근처여야 합니다 (읽기만 함).

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --check
```

**5-3. 영점 자세로 보내기** (모터가 움직임): 앞쪽 관절을 고정하고 그 관절을 저장된 0° 위치로 보낸 뒤 Enter를 기다립니다. 눈으로 곧게 서는지 보고, Enter를 누르면 힘이 풀리니 **다리를 받친 뒤** 누릅니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --check --go
```

## 손으로 재기 (--manual)

모터를 쓰지 않고 **사람이 손으로 관절을 스토퍼에 대면 그 자리의 엔코더만 읽습니다.** 모터 방식과 같은 시험 형식(재현성 표, 폭 비교, enc_ref 계산, 저장 조건)이고 로그와 그래프(`auto_zero_report.py`)도 같이 씁니다. 언제 쓰나:

- hip pitch처럼 중력과 관성 때문에 토크가 많이 들고, 모터로 스토퍼까지 가면 튕기거나 회복을 못 할 때
- 전류 한계를 올리기 싫을 때, 처음 한 번 스토퍼 위치만 확인하고 싶을 때

**모터 방식과 다른 점**: 이 관절 모터는 IDLE(힘 풀림)이고 앞쪽 관절도 고정하지 않습니다. 관절 각도는 이 관절 자체의 엔코더가 재므로 앞쪽 관절의 상태는 값에 영향이 없습니다. 대신 **스토퍼에 닿을 때 누르는 힘이 사람마다, 시험마다 다르므로** 재현성(표준편차)이 모터 방식보다 나쁠 수 있습니다. 0.5° 초과면 저장을 거부하는 기준은 그대로입니다.

### 준비

1. 1번(로봇 연결 준비)과 2번(COM 번호)을 합니다. 앞쪽 관절을 고정하지 않으니 6번 항목의 "영점 자세 ±12°"는 필요 없습니다.
2. 이 관절 node가 **에러 없는 IDLE**이어야 합니다. `--scan`으로 확인하고, `CLOSED_LOOP`(상태 8)이면 다리를 받친 뒤 `--release`로 풀거나 MOTOR POWER(S3)를 껐다 켭니다.
3. **다리를 받칩니다.** 모터가 풀려 있어서 다리가 중력으로 처지거나 휘두를 수 있습니다. 한 손으로 다리를 잡고 시작하세요. 스토퍼 근처에서 손가락이 끼지 않게 합니다.

### 명령

처음 한 번은 폭을 보기 위해 `--stop_deg` 없이 읽습니다 (hip은 폭 시험이 자동으로 켜집니다). `--repeat 2`면 충분합니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --manual --repeat 2
```

끝에 `→ 이 모델로 영점을 잡으려면 저장할 때 --stop_deg <각도>`가 나오면(실제 폭이 메쉬나 MJCF와 같을 때) 그 각도로 **다시 재서 저장**합니다.

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --manual --repeat 3 --stop_deg <각도> --save
```

무릎, 발목처럼 모델 스토퍼가 정해진 관절은 `--stop_deg` 없이 `--manual --repeat 3 --save`로 바로 저장할 수 있습니다 (폭 시험까지 하려면 `--span`을 붙입니다).

### 화면을 따라 하는 순서

1. Enter를 누르면 시작합니다. 화면에 "근쪽 스토퍼 = 관절 ±NN° 쪽 (엔코더 값이 커지는/작아지는 방향)"이 나옵니다. 근쪽 스토퍼가 몸에서 어느 쪽인지는 위 관절 이름표의 "영점 기준 스토퍼 (몸에서 어느 쪽)"를 봅니다 (hip pitch는 다리를 뒤로 보내는 쪽, 반대쪽 스토퍼는 다리를 앞으로 보내는 쪽).
2. `시험 1/N: 근쪽 스토퍼에 대고 Enter`: 그 관절을 **손으로 근쪽 스토퍼 방향으로 천천히** 움직여 기계적인 끝에 닿게 합니다. 한 줄이 계속 갱신되며 시작 위치에서 근쪽 방향으로 몇 도 갔는지와 엔코더 값을 보여 줍니다. 이 숫자가 모델의 근쪽 스토퍼 거리 근처에서 더 안 늘면 닿은 것입니다.
3. 닿은 채 **가볍게, 매번 같은 정도로** 누르고 가만히 두고 Enter를 누릅니다. 누르는 힘은 손가락 한두 개로 살짝이 좋습니다. 세게 누르면 구조물이 휘어 값이 달라집니다. 중력이 그 방향으로 당기는 스토퍼면 손을 떼고 중력에 맡긴 상태가 가장 일정합니다.
4. Enter 뒤 1초 동안 위치를 평균합니다. 그 사이 위치가 0.3° 넘게 움직이면 "움직였습니다"가 나오고 다시 받습니다. 가만히 두고 다시 Enter.
5. `--span`이거나 hip이면 이어서 `반대쪽 스토퍼에 대고 Enter`가 나옵니다. 반대쪽 끝까지 손으로 움직여 같은 방식으로 합니다. 근쪽에서 10° 이내 위치면 "같은 쪽 위치입니다"라고 다시 받습니다.
6. 다음 시험 전에는 근쪽 스토퍼에서 **3° 이상 물러났다가** 다시 댑니다. 물러난 적이 없으면 다시 받습니다 (같은 위치를 두 번 읽어서 표준편차가 0으로 나오는 것을 막습니다).
7. 처음 근쪽 스토퍼에 댄 위치가 시작 위치보다 반대 방향으로 2° 넘게 가 있으면 "근쪽 스토퍼 방향이 아니라 반대"라며 중단합니다 (스토퍼를 잘못 골랐거나 방향 부호 확인).

### 결과 보는 법

모터 방식과 같은 표가 나옵니다. 의미가 있는 것은 `정밀 접촉 상대`(시험 사이의 위치 차이), `enc_ref`, 재현성(표준편차), 실제/MJCF/메쉬 폭입니다. `거친-정밀`, `눌림`, `정밀 Iq`는 손 측정에서는 0이거나 `-`입니다 (같은 위치를 한 번 읽을 뿐이라 의미가 없습니다). JSON 로그에는 `"manual": true`가 들어갑니다.

저장 조건(표준편차 0.5° 이하, 폭 일치, hip은 `--stop_deg`, `--repeat` 2 이상)은 모터 방식과 같습니다. 저장 뒤에는 5-2(`--check`, 읽기만)로 확인합니다. 5-3(`--check --go`)은 모터로 0° 자세까지 움직이는 것이라 hip pitch는 이 단계에서 다시 부하가 큽니다 (이 부분은 손으로 대체되지 않습니다).

## 관절 순서와 다리 바꾸기

각 관절의 명령은 위 "명령 모음"에 있습니다.

- 왼쪽 다리: `left_knee_pitch` → `left_ankle_pitch` → `left_ankle_roll` → `left_hip_roll` → `left_hip_yaw` → `left_hip_pitch`. 각 관절마다 3~5번을 합니다.
  hip은 실물에서 한 번도 돌려 보지 않았으니 부하가 작은 hip roll부터, 처음에는 `--repeat 1`로 합니다.
- 오른쪽 다리: 드라이버 전원(S3)을 끄고 왼쪽 CANable을 뽑아 오른쪽 CANable을 꽂고, 2번으로 돌아가 새 `<COM 번호>`를 확인한 뒤 같은 순서로 합니다.
- 다 끝나면 노트북의 `legs/calibration.json`을 Radxa로 옮기고 Radxa에서 `legs/bringup.py check`로 스토퍼에서의 각도 오차를 봅니다.

## 중단과 복구

- 이 스크립트는 Ctrl+C, 엔코더·heartbeat 끊김, 드라이버 에러, CLOSED_LOOP 이탈, 고정한 앞쪽 관절이 2° 넘게 밀림, 반대 방향으로 2° 넘게 이동, 목표와 실제의 차이 6° 초과, 최대 이동 거리 안에서 스토퍼를 못 찾음, 시간 초과에서 멈추고 관련 관절을 IDLE로 만듭니다. IDLE이 되면 중력으로 움직일 수 있으니 다리를 받칩니다.
- 다리를 받친 채 **`--release`로 그 다리 6개 node를 IDLE로 보낼 수 있습니다** (전원을 껐다 켜지 않고 CLOSED_LOOP로 남은 드라이버를 풀 때). 이 명령은 Enter를 눌러 확인한 뒤 응답한 node에만 IDLE을 보내고, 에러 코드는 지우지 않습니다 (에러는 전원을 껐다 켜야 지워집니다).
  ```powershell
  python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint <joint 이름> --channel <COM 번호> --release
  ```
- **통신(CANable)이 끊기면 힘을 풀라는 명령도 못 보냅니다.** 드라이버가 마지막 목표를 잡은 채(CLOSED_LOOP)로 남고 다음 실행이 `node N이 에러 없는 IDLE이 아닙니다 (상태 8)`로 막힙니다. **다리를 받친 채 `--release`를 하거나 MOTOR POWER(S3)를 껐다 켜세요.** (`--release`는 통신이 살아 있어야 합니다.) 드라이버는 전원이 들어올 때 IDLE로 시작합니다.
- 비상시에는 전원을 차단합니다. 접촉 판정 전류는 관절 토크 3 Nm 상당입니다 (6512 약 3.0 A, 5010 약 2.4 A).

## 옵션

| 옵션 | 뜻 |
|---|---|
| `--joint <joint 이름>` | 위 관절 이름표의 이름 |
| `--channel <COM 번호>`, `--interface` | CANable 포트 (비우면 자동 탐색), `slcan`(기본), `gs_usb`, `pcan`, `virtual` |
| `--dry_run` | 읽기만 |
| `--repeat N` | 접근 횟수 (기본 3) |
| `--span` | 반대쪽 스토퍼까지 폭 측정 (hip은 항상 켜짐) |
| `--pre_roll_tol_deg T` | 벌리는 hip roll이 목표 T°(기본 10) 안에만 오면 도착으로 보고 진행. 비키기 위한 자세라 정확할 필요가 없음 |
| `--summary FILE` | `--save` 때 영점과 가동 범위의 확정본을 관절마다 하나씩 갱신하는 파일 (기본 `data/auto_zero/summary.json`). 근쪽/반대쪽 한계 각도, 실제 폭, 모델 폭과의 차이, 반대쪽이 부품 간섭인지(`--skip_span_check`를 쓴 경우), 원본 로그 이름을 담는다 |
| `--span_only` | `--manual --save`와 함께: 손으로 잰 가동 폭만 `summary.json`에 저장하고 영점(`calibration.json`)은 그대로 둠. 모터로는 반대쪽 폭이 안 맞는 관절(예: hip pitch)에 쓴다 |
| `--skip_span_check` | 저장할 때 가동 폭이 모델과 다른 것을 문제 삼지 않음 (반대쪽이 부품 간섭일 때) |
| `--no_span` | hip에서도 반대쪽 스토퍼를 재지 않음 (영점 스토퍼 한쪽만, 폭 검사 없음) |
| `--return_tol_deg T` | 시험 사이에 영점 자리로 돌아올 때 T°(기본 5) 안에만 오면 도착으로 봄. 정확한 자리가 필요 없는 이동이라 크게 둔다 |
| `--hold_err_deg E` | 위쪽 관절을 고정해 둘 때 목표에서 이만큼(기본 2°) 밀리면 중단 |
| `--pre_roll_deg D`, `--pre_roll_speed V` | hip yaw를 재기 전에 같은 다리의 hip roll을 바깥쪽으로 벌릴 각도(기본 60, 0이면 안 함)와 속도(기본 5°/s). 저장된 hip roll 영점이 필요 |
| `--manual` | 모터를 풀고 손으로 스토퍼에 대고 엔코더만 읽음 (위 "손으로 재기") |
| `--scan` | 그 다리 6개 node의 응답, 상태, 에러, 엔코더, Vbus를 읽기만 함 |
| `--release` | 그 다리 6개 node를 IDLE로 보냄 (다리를 받친 뒤 Enter) |
| `--save`, `--force` | `legs/calibration.json`에 저장 / 재현성·폭 검사를 무시하고 저장 |
| `--stop_deg D` | 접근하는 스토퍼의 관절 각 (드라이브 좌표). hip은 이걸 줘야 저장 |
| `--calib PATH` | 다른 calibration 파일 |
| `--check`, `--go` | 저장된 영점으로 읽은 각도 / 0°로 이동 |
| `--use free\|contact`, `--press_deg D` | enc_ref에 쓸 위치(밀지 않고 놓은 뒤, 접촉 순간)와 눌림 보정 |
| `--torque_guard Nm` | 접촉 판정과 안전 한계 (기본 3, 관절 토크) |
| `--coarse_speed`, `--fine_speed`, `--backoff_speed`, `--return_speed`, `--backoff_deg` | 속도와 후퇴량 (관절 도 기준) |
| `--coarse_speed_other` | 반대쪽 스토퍼(`--span`, hip)의 거친 접근 속도. 비우면 `--coarse_speed`와 같음. 먼 쪽(예: hip roll 바깥 약 90°)만 빠르게 할 때 씁니다 |
| `--max_travel D` | 스토퍼를 찾는 최대 거리 (기본: 모델 한계 중 먼 쪽 + 20°) |

로그는 `ASMR_Actuator_Test\BasicTest\data\auto_zero\<시각>_<관절>.csv`(매 주기 위치·속도·전류·목표)와 `.json`(시험별 값)에 남고, `auto_zero_report.py`가 이 JSON을 읽습니다.

## 가상 리허설 (장치 없음)

```powershell
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_knee_pitch --interface virtual --sim_stop_deg 8 --repeat 2 --calib $env:TEMP\calib_test.json --save
python ASMR_Actuator_Test\BasicTest\auto_zero.py --joint left_ankle_pitch --interface virtual --sim_stop_deg 30 --sim_other_deg 60 --span --repeat 2
```

`bench/sim.py`의 가짜 드라이버와 스토퍼 용수철을 씁니다. `--sim_stop_deg`와 `--sim_other_deg`는 **시작 위치에서 각 스토퍼까지의 거리**입니다. 흐름 확인용이고 실물의 마찰, 눌림, 전류는 반영하지 않습니다.

## 실물에서 확인된 것

왼쪽 무릎의 재현성 측정까지만 실물에서 했습니다 (시작 위치가 달라도 enc_ref 차이 0.01°). 나머지 관절의 `--span`, `--check --go`, hip, 그리고 `--manual`, `--scan`, `--release`는 가상 드라이버로만 시험했습니다. 특히 `--manual`의 "손으로 누르는 힘에 따른 재현성"은 실물에서 얼마나 나오는지 아직 모릅니다.

## 저장 파일과 그래프

- **영점**: `--save`를 붙이면 `legs/calibration.json`에 관절마다 `enc_ref`가 저장됩니다 (로봇이 읽는 값).
- **영점+가동 범위 확정본**: 같은 `--save` 때 `data/auto_zero/summary.json`의 그 관절 항목도 갱신됩니다 (재현성, 근쪽/반대쪽 한계 각도, 실제 폭과 모델 폭의 차이, 반대쪽이 부품 간섭인지, 저장 시각, 원본 로그 이름). `--save`로 확정한 시험만 들어갑니다.
- **시각 로그**: 모든 실행이 `data/auto_zero/<시각>_<관절>.json/csv`로 남습니다 (원본 기록, 연습 포함). 그래프에는 쓰지 않습니다.
- **그래프**: `python ASMR_Actuator_Test\BasicTest\auto_zero_report.py` 는 `summary.json`이 있으면 그것만 읽습니다 (`--from_logs`면 시각 로그의 관절별 가장 최근 것). 반대쪽이 부품 간섭으로 기록된 관절은 판정이 "간섭"으로 나옵니다.
- `--save`는 측정을 처음부터 다시 합니다. 화면에서 본 결과를 그대로 저장하는 것이 아니고, 같은 명령에 `--save`를 붙여 새로 잰 결과를 저장합니다.
