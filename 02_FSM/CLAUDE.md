# FSM 시스템 제어

이 폴더는 연구실 자유공간 측정(Free-Space Measurement, FSM) 시스템의 제어 코드를 둔다.
좌우 렌즈 혼과 중앙 시편을 모터 5 개(FASTECH, 이더넷)로 움직이고, PNF 와 같은 R&S ZNA 로 S-파라미터를 잰다.

두 시스템 공통 규칙(언어, 기록 방식, Python·VISA, VNA, FASTECH API 주의, 공통 안전 규칙, GitHub)은 `..\CLAUDE.md` 에 있고,
이 파일에는 FSM 에만 해당하는 내용을 적는다. 코드 구성은 `..\01_PNF` 를 따른다.

## 폴더

```
.vscode/settings.json  이 폴더만 열 때의 VS Code 기본 인터프리터 = ..\.venv.
00_motion_common.py    모터 공용 설정·함수 (PNF 00_motion_common 을 FSM 5 축·단위별로 바꾼 것). 00_Test 와 01_Measure 가 함께 쓴다.
00_Test/          시스템 점검·행정(range) 확인 코드. 사용자가 여기에 점검 코드를 만든다.
01_Measure/       00_Test 로 확인한 내용을 바탕으로 실제 측정을 지원하는 코드.
tests/            01_Measure 를 모터·VNA 없이 시험하는 코드 (가짜 드라이브 fake_fsm.py, 시험 test_fsm_measure.py).
```

00_Test 와 01_Measure 는 서로 import 하지 않는다. 둘 다 이 폴더의 00_motion_common.py 와 `..\00_Common` 의
FASTECH 래퍼(fastech)·VNA 모듈(00_zna_common.py)을 쓴다. 폴더마다 README.txt 에 설명이 있다.

00_Test 에만 있는 파일:

```
  01_range_test_m1m2.py  M1·M2 리미트 ~ 리미트 길이 동시 측정 (PNF 01_travel_range_test 방식).
                           + 방향 2 mm/s 로 +LIMIT (최대 PLUS_SEARCH_MM 650) -> - 방향 20 mm/s 위치 이동 550 mm
                           (FAST_LEG_MM, 사용자 지정. 드라이브가 감속해 목표에 멈추고 도착 확인 뒤 다음 단계)
                           -> 2 mm/s 로 -LIMIT (약 21 mm, 최대 MINUS_SEARCH_MM 50) -> 5 mm 안쪽 대기.
                           STROKE_PULSE_REF 가 있는 축은 FAST_LEG_MM <= 제원 - 10 mm 인지 사전 확인.
                           결과는 화면과 axis_limits.json (잰 축만 덮어씀).
  axis_limits.json         01_range_test_m1m2 의 기록 (실행하면 생김)
  00_rotary_common.py      회전축 pulse/deg 측정 공용 함수 (m3m4, m5 가 씀). 환산값 없이 100 pulse 부터 움직여
                           입력받은 각도로 개략값을 구한다. 개략값은 메모리의 PULSE_PER_UNIT 에만 넣고 끝나면 되돌린다.
  01_range_test_m3m4.py    M3·M4 pulse/deg (한 축씩). 시작 위치 ±45 도에서 각도계 값을 입력받아 직선 맞춤. RF 케이블 때문에 360 도는 안 돈다.
  01_range_test_m5.py      M5 pulse/deg. CW 로 돌며 원점 센서가 켜지는 두 지점 사이 = 360 도 (최대 800 도 회전).
                           두 바퀴 회전이 안 되면 ±90 도에서 각도 입력. 혼-홀더 거리는 확인하지 못해 경고만 한다.
  rotary_scale.json        01_range_test_m3m4·m5 의 기록 (실행하면 생김). PULSE_PER_UNIT 은 사용자가 확인한 뒤 넣는다.
```

01_Measure 에만 있는 파일:

```
  01_fsm_measure.py   통합 측정. 안테나 선택 -> M1·M2 초점 설정(장착할 때 한 번) -> 대상(Air/PEC/FSS)마다
                        TE(M3·M4 0도) 에서 M5 0도 ~ 요청 각도, TM(90도) 에서 같은 각도. 점마다 이동 -> 정지 확인 -> 스윕 -> 저장.
                        인자 focus = 초점 설정만. 필요한 값이 비어 있으면(None) 목록을 보여 주고 연결하지 않음.
                        단 focus 는 M3~M5 값만 비어 있으면 M1·M2 만 연결해 움직임.
  00_antenna_db.py    안테나 제원 모음 (X·Ku·K·Ka). 제원 값은 사용자가 나중에 넣으므로 비워 둔다.
  00_data_files.py    데이터 폴더·파일 형식 (이전 측정 데이터와 같은 이름·변수).
                        Freq_FSS.mat 를 맨 마지막에 쓰며, 이 파일이 있으면 끝난 점이다.
  fsm_state.json      장착한 안테나, 0도 위치, 축마다 있어야 할 위치, 먼 쪽 리미트 위치 (실행하면 생김)
```

01_Measure 나 00_motion_common.py 를 고치면 이 폴더에서 `..\.venv\Scripts\python.exe -X utf8 tests\test_fsm_measure.py` 를 돌린다
(실제 FASTECH 함수는 막혀 있어 모터가 움직이지 않는다). 안전 확인을 바꾸면 그 확인을 지웠을 때 실패하는 시험도 함께 둔다.

00_Test 의 행정·환산 확인 코드 이름은 `01_range_test_<축>.py` 로 한다 (사용자 지정, 예: 01_range_test_m1m2.py).

**00_motion_common.py·00_zna_common.py·fastech 를 00_Test 나 01_Measure 에 복사해 두지 않는다** (시험이 확인한다). 이름이 숫자로 시작하는 모듈은 `importlib.import_module("00_...")` 로 부른다.
파일 번호는 PNF 와 같이 00 = 기본 함수·제원이다. 그 밖의 번호 규칙은 사용자가 정한다.

## 하드웨어

### 축과 IP

| 축 | IP | 보드 번호 | 역할 | 단위 |
|---|---|---|---|---|
| M1 | 192.168.0.2 | 0 | 좌측 리니어 (혼-시편 거리), 리드 10 mm | mm |
| M2 | 192.168.0.3 | 1 | 우측 리니어 (혼-시편 거리), 리드 10 mm | mm |
| M3 | 192.168.0.4 | 2 | 좌측 혼 회전 (편파) | deg |
| M4 | 192.168.0.5 | 3 | 우측 혼 회전 (편파) | deg |
| M5 | 192.168.0.6 | 4 | 중앙 시편 회전 (입사각) | deg |

- PC 쪽은 이더넷 4 (FSM 허브용 USB LAN 동글), 고정 IP 192.168.0.100/24. PNF(이더넷 3)와 같은 대역·같은 IP 를 쓰며
  두 허브를 동시에 쓰지 않는다 (사용자 결정). PNF 드라이브 IP(.2~.4)와 FSM M1~M3 IP 가 겹치고
  사전 확인(#0·#25)으로는 구별되지 않는다. FSM 허브가 연결된 것을 확인하고 실행한다.
- `resolve_axis` 는 "M1" 또는 전체 IP 만 받는다 (숫자만 받으면 M 번호와 IP 끝자리가 헷갈림).

### 드라이브에서 읽은 값 (전원 켠 뒤, 이동·원점 검색 전)

- 다섯 대 모두 Ezi-SERVO2 ST Plus-E (type=100, FW V06.01.030.28). 코드의 `MOTION_EziSERVO2_DEFINE` 과 맞다.
- #0 분해능: M1~M4 = 8 (GUI 설명 파일 표에서 10000 pulse/rev), **M5 = 16000** (0~8 표 밖. 설명 파일의 범위는 0~36000,
  16000 pulse/rev 로 읽히는지는 미확인). `EXPECTED_RESOLUTION` 에 이 값들을 넣었다.
- #25 회전 방향: 다섯 축 모두 0 (`EXPECTED_MOTIONDIR`). CW 가 각 축에서 어느 쪽인지는 모른다.
- #12 하드 리미트 정지 = 0 (E-Stop), #13 리미트 센서 논리 = 0, #1 최대 속도 500000 pps, #3·#4 가감속 100 ms (다섯 축 같음).
- 원점 파라미터: #17 방법 0 (Origin 센서), #18 방향 0 (CW) (다섯 축 같음).
- 상태: 다섯 축 모두 서보 OFF, 위치 0, 리미트 꺼짐. 원점 센서는 M1·M3·M4·M5 켜짐, M2 꺼짐.

### 환산

- M1·M2: **1000 pulse/mm** (10000 pulse/rev (#0 = 8) ÷ 리드 10 mm, 모터-볼스크류 직결. 사용자 확인). `PULSE_PER_UNIT`.
  #0 을 바꾸면 환산이 틀어진다. check_drive 가 #0 = 8 을 확인한다.

### 아직 모르는 값 (추측해서 채우지 말 것)

- M3~M5 pulse 당 각도 → 01_range_test_m3m4·m5 로 재서 `PULSE_PER_UNIT` (도면·구성 파일에 감속비 없음. None 이면 그 축은 이동 함수가 ScaleMissing 으로 거부)
- 축마다 CW 가 어느 쪽인지 (리니어: 시편 쪽/바깥쪽, 회전: 위에서 본 방향)
- M3~M5 리미트 센서 유무와 위치, 원점 센서 위치, 행정
- M3~M5 `STROKE_PULSE_REF` (M1·M2 는 아래 측정값이 들어 있다).
- 회전축 리미트 접근 속도 상한 → `LIMIT_SPEED_MAX` M3~M5 (None 이면 리미트까지 가는 이동 거부)
- 브레이크 유무
- ZNA LAN 주소 (PNF 에서도 아직 비어 있음), 채널·trace 이름, 평균(Average) 기능을 켰을 때 점마다 스윕이 섞이는지
- 안테나 제원 (`00_antenna_db.py` 의 focal_mm, length_mm 등. 사용자가 넣음)
- 01_fsm_measure.py 의 `OUTER_LIMIT`, `OUTER_DIST_MM`, `HOLDER_HALF_WIDTH_MM`, `HOLDER_HALF_DEPTH_MM`, `ANGLE_SIGN`,
  `ROT_RANGE_DEG`, `ROT_DEG_S` (뜻은 01_Measure\README.txt 2 장)
- 혼 장착부가 혼의 회전 방향을 M3·M4 에 대해 늘 같은 각도로 고정하는지 (아니면 안테나를 바꿀 때마다 TE 자세를 맞춰야 함)

### 각도 부호 (01_fsm_measure.py 의 ANGLE_PLUS, 사용자 확인 전)

- + 각도: M3·M4 = 왼쪽 혼 뒤에서 오른쪽 혼을 볼 때 시계 방향 (두 혼이 같은 쪽으로 돌아야 TM 에서 편파가 나란함), M5 = 위에서 볼 때 시계 방향.
- 00_Test 의 회전축 측정은 혼마다 시편 쪽에서 본 방향을 알려 준다. "CW(+pulse) = 시계" 이면 `ANGLE_SIGN` 은 M3 -1, M4 +1, M5 +1.

### M1·M2 행정 (01_range_test_m1m2, axis_limits.json, 1 회 측정)

- 리미트 사이 행정: **M1 571520 pulse = 571.520 mm, M2 571369 pulse = 571.369 mm** (1000 pulse/mm).
  `STROKE_PULSE_REF` 에 이 값이 들어 있다.
  사용자는 약 54 cm 로 알고 있었다. 실제 자로 잰 확인은 아직 없다.
- 두 리미트 모두 동작한다. 리미트가 켜진 뒤 정지(#12 = 0, 2 mm/s)까지 0.025 mm 이하.
  +LIMIT 정지 위치는 두 번 실행에서 같은 pulse 였다 (M1 +357569, M2 +358999, 같은 전원 상태).
- 원점 센서가 켜진 구간: -끝에서 M1 약 212.6 ~ 227.2 mm, M2 약 212.2 ~ 226.3 mm (20 mm/s 로 지나며 잼, 경계 해상도 약 0.25 mm).
- 좌표 기준은 power_on 이다 (전원을 끄면 json 의 끝 위치 pulse 는 무효, 길이만 유효).

## 안전 규칙 (FSM. 공통 안전 규칙은 `..\CLAUDE.md`)

- 연결·파라미터·상태 확인은 00_motion_common.py 단독 실행으로 한다 (모터를 움직이지 않음).
- 리미트에 닿을 수 있는 이동은 저속으로 한다. 리니어는 `LIMIT_SPEED_MAX` 3 mm/s.
- 드라이브 파라미터를 바꾸거나 ROM 에 저장하는 코드는 사용자에게 먼저 묻는다.
- 혼끼리·혼과 시편이 부딪힐 수 있다. M1·M2 를 시편 쪽으로 보내는 이동, M5 회전 중 시편과 혼 사이 거리를 코드에서 확인한다
  (기하 치수는 `03_System\02_구성\FSM system_2D.pdf`).

## 참고 자료

- `..\CLAUDE.local.md` 의 Measurements 폴더 아래 `03_System\02_구성` : FSM 도면(FSM system_2D.pdf), 구성(FSM system.pptx),
  측정실 배치도 (FSM 테이블 2400 x 2400 mm)
- `...\03_System\99_모터제어프로그램 및 예제 파일` : FASTECH GUI 설치 파일, Python 예제, 설명서
- 렌즈 혼: X SAQ-103039-90-S1, Ku LHA-F-WR62, K LHA-F-WR42, Ka SAQ-333039-28-S1
