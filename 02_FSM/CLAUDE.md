# FSM 시스템 제어

이 폴더는 연구실 자유공간 측정(Free-Space Measurement, FSM) 시스템의 제어 코드를 둔다.
좌우 렌즈 혼과 중앙 시편을 모터 5 개(FASTECH, 이더넷)로 움직이고, PNF 와 같은 R&S ZNA 로 S-파라미터를 잰다.

작업 규칙·승인·안전 규칙은 모두 `..\CLAUDE.md` 에 있다. 이 파일에는 제원, 측정값, 코드 설명만 적는다.

## 폴더

제어 코드는 모두 이 폴더 바로 아래에 있다. 파이썬은 `..\.venv` 를, 기본 동작 코드·FASTECH 래퍼·VNA 모듈은 `..\00_Common` 의 것을 쓴다.
VNA 모듈(00_zna_common.py)은 02_fsm_measure.py 가 불러온다. 99_fsm_measure_test.py 는 02_fsm_measure 를 불러 쓰므로 이 모듈도
함께 불러오지만 VNA 에 연결하지 않는다. 01 과 02 는 서로 import 하지 않는다. 사용법은 README.txt 에 있다.

```
..\00_Common\00_motion_common_fsm.py
                        모터 공용 설정·함수 (PNF 의 것을 FSM 5 축·단위별로 바꾼 것).
                        M5 원점 검색도 여기 있고 01_range_test_m5 와 02_fsm_measure 가 부른다. 99_fsm_measure_test 는
                        02_fsm_measure 의 find_sample_zero 로 쓴다 (상수 ORG_*, ZERO_FROM_ORIGIN_PULSE).
                        org_speed: 드라이브에 들어 있는 #14, #15, #17 ~ #21 을 읽어서 확인만 함. 기준과 다르거나 M5 가 아니면 거부.
                        find_origin: 센서가 켜져 있으면 + 방향으로 꺼진 자리까지 -> FAS_MoveOriginSingleAxis (+ 방향).
                        회전마다 최대 3200000 pulse, 반대쪽으로 20000 pulse 넘게 가면 감속 정지. 끝나면 카운터는 원점이 0.
01_range_test_m1m2.py   M1·M2 리미트 ~ 리미트 길이 동시 측정 (PNF 01_travel_range_test 방식).
                        + 방향 2 mm/s 로 +LIMIT (최대 PLUS_SEARCH_MM 650) -> - 방향 20 mm/s 위치 이동 550 mm
                        (FAST_LEG_MM, 사용자 지정. 드라이브가 감속해 목표에 멈추고 도착 확인 뒤 다음 단계)
                        -> 2 mm/s 로 -LIMIT (약 21 mm, 최대 MINUS_SEARCH_MM 50) -> 5 mm 안쪽 대기.
                        STROKE_PULSE_REF 가 있는 축은 FAST_LEG_MM <= 제원 - 10 mm 인지 사전 확인.
                        결과는 화면과 axis_limits.json (잰 축만 덮어씀).
axis_limits.json        01_range_test_m1m2 의 기록 (축마다 최근 1 회)
00_rotary_common.py     회전축 pulse/deg 측정 공용 함수 (m3m4, m5 가 씀). m3m4 는 환산값 없이 100 pulse 부터 움직여
                        입력받은 각도로 개략값을 구한다. 개략값은 메모리의 PULSE_PER_UNIT 에만 넣고 끝나면 되돌린다.
                        measure_turn 은 지금 부르는 코드가 없다.
01_range_test_m3m4.py   M3·M4 pulse/deg (한 축씩). 시작 위치 ±45 도에서 각도계 값을 입력받아 직선 맞춤. RF 케이블 때문에 360 도는 안 돈다.
01_range_test_m5.py     M5 한 바퀴 pulse (사용자 지정 방식). 원점 검색 (find_origin) -> - 방향 20000 pulse ->
                        + 방향 50000 pps 로 계속 돌며 원점(0)의 센서 경계와 같은 쪽 경계가 다시 나오면 감속 정지. 두 경계 사이 = 360 도.
                        끝나면 원점에서 ZERO_FROM_ORIGIN_PULSE 떨어진 시편 0 도에 선다. y 한 번 뒤 자동. 회전마다 최대 3200000 pulse.
                        80000 pulse = 4 도, 사양 1:180 과 비교해 출력한다.
                        혼-홀더 거리는 확인하지 못해 경고만 한다.
rotary_scale.json       01_range_test_m3m4·m5 의 기록 (실행하면 생김). PULSE_PER_UNIT 은 사용자가 확인한 뒤 넣는다.
02_fsm_measure.py       통합 측정. 안테나 선택 -> M1·M2 초점 설정(장착할 때 한 번) -> 대상(Air/PEC/FSS)마다
                        TE(M3·M4 0도) 에서 M5 0도 ~ 요청 각도, TM(90도) 에서 같은 각도. 점마다 이동 -> 정지 확인 -> 스윕 -> 저장.
                        0도 기록을 쓸 수 없으면 M3·M4 는 지금 자세가 0도인지 묻고, M5 는 원점 검색으로 정한다. 이때는 초점이 맞춰져 있어도
                        두 혼을 먼 쪽 리미트까지 물리고, 거리와 달려 있는 안테나 길이를 사람이 확인한(y) 뒤 M5 가 + 방향으로
                        최대 한 바퀴 돌고 (센서 이상이면 두 바퀴 남짓에서 멈춤, 되감지 않음) 초점을 다시 맞춘다.
                        M5 의 0도 기록은 ORIGINRETOK 이 켜져 있고 장착 확인(99 는 눈금 확인)에서 0도라고 확인받은(checked) 것만 쓴다.
                        원점 검색 설정이 다르거나, 물린 혼과 한 바퀴 도는 시편·홀더의 간격이 CLEARANCE_MM 보다 좁으면 움직이기 전에 거부한다.
                        지금 USE_VNA = False: 이동만 하고 측정 파일을 만들지 않는다 (위치 기록 fsm_state.json 은 쓴다). 측정하려면 True 로 바꾸고
                        00_zna_common.py 의 ZNA_RESOURCE (PNF 와 함께 쓰는 설정)를 채운다. S11·S12·S21·S22 를 모두 저장한다.
                        인자 focus = 초점 설정만. 필요한 값이 비어 있으면(None) 목록을 보여 주고 연결하지 않음.
                        단 focus 는 M3~M5 값만 비어 있으면 M1·M2 만 연결해 움직임.
99_fsm_measure_test.py  모터 다섯 개가 도는지만 보는 시험 (모터가 움직임). 안테나·저장 위치를 묻지 않고 VNA 에 연결하지 않는다.
                        이동·정지 함수와 속도·허용 오차는 02_fsm_measure 의 것을 쓴다. 두 혼을 먼 쪽 리미트까지 물리고 돌 자리를
                        사람이 확인한(y) 뒤 (필요하면 M5 원점 검색 -> 눈금 0도 확인 y) M3·M4 0·90도에서 M5 를 M5_DEG 로 돌리고,
                        모두 0도로 돌린 다음 M1·M2 를 시편 쪽으로 HORN_MM (5 ~ 50) 옮기고 끝난다. 초점 위치로는 보내지 않는다.
                        안테나 제원·OUTER_DIST_MM·HOLDER_HALF_*_MM·ROT_RANGE_DEG 의 M5 가 비어 있어도 돈다. 이때 혼-홀더 간격은
                        코드가 확인하지 못한다. fsm_state.json 을 02 와 함께 쓰며 초점 기록은 지운다 (02 가 초점을 다시 맞춤).
                        사람이 확인한 먼 쪽 리미트 자리는 기록해서 다음 실행(99, 02)이 대조한다.
00_antenna_db.py        안테나 제원 모음 (X·Ku·K·Ka). 제원 값은 사용자가 나중에 넣으므로 비워 둔다.
00_data_files.py        데이터 폴더·파일 형식 (이전 측정 데이터와 같은 이름·변수).
                        Freq_FSS.mat 를 맨 마지막에 쓰며, 이 파일이 있으면 끝난 점이다.
fsm_state.json          장착한 안테나, 0도 위치, 축마다 있어야 할 위치, 먼 쪽 리미트 위치 (02 와 99 가 씀. 실행하면 생김)
tests/                  02_fsm_measure, 99_fsm_measure_test, 01_range_test_m5 를 모터·VNA 없이 시험하는 코드
                        (가짜 드라이브 fake_fsm.py, 시험 test_fsm_measure.py).
```

이름이 숫자로 시작하는 모듈은 `importlib.import_module("00_...")` 로 부른다.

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
  사전 확인(#0·#25)으로는 구별되지 않는다.
- `resolve_axis` 는 "M1" 또는 전체 IP 만 받는다 (숫자만 받으면 M 번호와 IP 끝자리가 헷갈림).

### 모터 (라벨 사진, 축은 사용자 확인)

- M3·M4 = EzM2-42S-A, M5 = EzM2-28L-D. M1·M2 의 라벨은 확인하지 않았다.
- 끝 글자는 엔코더 분해능이다: A = 10000, D = 16000 pulse/rev (FASTECH Ezi-SERVO ALL 카탈로그 8쪽 형명 표. EzM2 의 표는 보지 못함).
  드라이브에서 읽은 #0 과 맞는다.
- 모터에는 감속기가 없고, 감속은 아래 회전 스테이지의 웜 기어가 한다.

### 회전 스테이지 (라벨 사진, MMT = Micro Motion Technology)

- M3·M4 = AR-0900-3LX (Φ90), M5 = AR-0600-2KX (Φ60). 모델명의 L / K 는 파스텍 Ezi-SERVO 42각 / 28각용, X 는 모터·드라이버 별도라는 뜻이고
  위 모터와 맞는다 (제조사 형명 표 micromt.com/main/page.html?pid=145).
- 제조사 사양 (AR-0900-3S, AR-0600-N2S 기준. 모터만 다른 같은 계열): **웜 기어 1:180 (모터 1 회전 = 2도)**, 360도 회전,
  최대 20 도/s (표준 5상 모터 기준), 백래시 AR-0900 0.03도 / AR-0600 0.15도, 위치 정밀도 0.025도 / 0.05도.
- 제조사 사양의 센서는 **원점 센서 1 개뿐이고 리미트 센서는 없다.** 실제 장비에 따로 단 리미트가 있는지는 확인하지 않았다.
- M5 스테이지에 2도 간격의 각도 눈금이 새겨져 있다.

### 드라이브에서 읽은 값 (전원 켠 뒤, 이동·원점 검색 전)

- 다섯 대 모두 Ezi-SERVO2 ST Plus-E (type=100, FW V06.01.030.28). 코드의 `MOTION_EziSERVO2_DEFINE` 과 맞다.
- #0 분해능: M1~M4 = 8 (GUI 설명 파일 표에서 10000 pulse/rev), **M5 = 16000** (0~8 표 밖. 설명 파일의 범위는 0~36000.
  모터 엔코더 16000 pulse/rev 와 같고, 한 바퀴를 재서 pulse/rev 값임을 확인함). `EXPECTED_RESOLUTION` 에 이 값들을 넣었다.
- #25 회전 방향: 다섯 축 모두 0 (`EXPECTED_MOTIONDIR`). M3·M4 의 CW(+pulse) 는 시편 쪽에서 혼을 볼 때 반시계 방향이다
  (사용자가 GUI 로 위치를 늘려 확인). **M1·M2 의 CW(+pulse) 는 두 혼 모두 시편에 가까워지는 쪽이다** (사용자 확인. 먼 쪽 = -LIMIT).
  M5 의 CW(+pulse, GUI 의 increase) 는 위에서 볼 때 시계 방향이다 (사용자 확인).
- #12 하드 리미트 정지 = 0 (E-Stop), #13 리미트 센서 논리 = 0, #1 최대 속도 500000 pps, #3·#4 가감속 100 ms (다섯 축 같음).
- 원점 파라미터: #17 방법 0 (Origin 센서), #18 방향 0 (CW), #21 원점 센서 논리 0 (Low Active) (다섯 축 같음).
  M5 의 RAM: #14 원점 속도 50000 pps, #15 정밀 접근 속도 70000 pps, #16 가감속 50 ms, #19 오프셋·#20 위치값 0, #26 = 0. ROM 값은 모른다
  (전원을 껐다 켜면 달라질 수 있음).
- **M5 원점 센서는 한 바퀴 중 약 353 도에서 켜져 있고 약 7.2 ~ 7.3 도에서만 꺼진다.** 원점(0)은 + 방향으로 돌 때 꺼짐 -> 켜짐 으로
  바뀌는 자리다 (01_range_test_m5 로 두 번 측정).
- **M5 원점 검색은 센서가 켜진 자리에서 시작하면 #18 (CW) 과 반대로 - 방향으로 돈다** (-80000 pulse 에서 시작해 -350 도를 돈 것을 봄).
  꺼진 자리에서 시작하면 + 방향으로 간다 (44774 pulse 를 가서 원점에서 끝난 것을 봄). 그래서 find_origin 은 먼저 꺼진 구간에 세운 뒤 찾는다.
- **M5 의 실제 0 도(시편)는 원점에서 -80000 pulse (-10 도) 떨어져 있다** (사용자 확인). `ZERO_FROM_ORIGIN_PULSE`.
  01_range_test_m5 는 끝날 때 이 자리에 서고, 02_fsm_measure 와 99_fsm_measure_test 는 원점 검색 뒤 이 자리를 M5 의 0 도로 쓴다.
  아직 장비로 확인하지 않은 것: 코드가 보낸 이 자리에서 눈금이 정확히 0 도인지, 02_fsm_measure 의 M5 원점 검색.
- ORIGINRETOK 은 원점 검색 뒤 다른 자리로 옮겨도 켜져 있다 (M5 가 -80000 pulse 에 있을 때 읽음).
- 상태: 다섯 축 모두 서보 OFF, 위치 0, 리미트 꺼짐. 원점 센서는 M1·M3·M4·M5 켜짐, M2 꺼짐.

### 환산

- M1·M2: **1000 pulse/mm** (10000 pulse/rev (#0 = 8) ÷ 리드 10 mm, 모터-볼스크류 직결. 사용자 확인). `PULSE_PER_UNIT`.
- M3·M4: **5000 pulse/deg** (10000 pulse/rev (#0 = 8) x 웜 기어 180 ÷ 360도, 제조사 사양). 사용자가 25000 pulse 에 5도 도는 것을 확인.
- M5: **8000 pulse/deg** (16000 pulse/rev x 웜 기어 180 ÷ 360도). 01_range_test_m5 로 한 바퀴를 두 번 재서 2880285 ± 567,
  2879677 ± 554 pulse. 둘 다 사양 2880000 을 포함하고 평균은 7999.9 pulse/deg 다. 80000 pulse 는 10도다.
- #0 을 바꾸면 환산이 틀어진다. check_drive 가 축마다 #0 을 기준값(EXPECTED_RESOLUTION)과 비교한다.

### 아직 모르는 값 (추측해서 채우지 말 것)

- M3~M5 에 따로 단 리미트 센서가 있는지, M3·M4 의 원점 센서 위치와 켜지는 구간, 케이블이 허용하는 회전 범위 (M3·M4 는 0도에서 + 쪽 90도까지만 사용자가 확인)
- M3~M5 `STROKE_PULSE_REF` (M1·M2 는 아래 측정값이 들어 있다).
- 회전축 리미트 접근 속도 상한 → `LIMIT_SPEED_MAX` M3~M5 (None 이면 리미트까지 가는 이동 거부)
- 원점 검색 중 FAS_MoveStop 으로 세운 뒤 ORIGINRETURNING 이 꺼지는지. 남아 있으면 이미 선 축에 5 초 뒤 FAS_EmergencyStop 이 간다
- M5 원점 검색의 #15 (70000 pps) 상한. 코드는 값을 보여 주기만 한다
- 브레이크 유무
- 리미트가 켜진 뒤 기계 끝까지의 여유 (다섯 축)
- #26 리미트 센서 방향 (M1~M4, 읽지 않음)
- ZNA LAN 주소 (PNF 에서도 아직 비어 있음), 채널, 평균(Average) 기능을 켰을 때 점마다 스윕이 섞이는지
- 안테나 제원 (`00_antenna_db.py` 의 focal_mm, length_mm 등. 사용자가 넣음)
- 02_fsm_measure.py 의 `OUTER_DIST_MM`, `HOLDER_HALF_WIDTH_MM`, `HOLDER_HALF_DEPTH_MM`,
  `ROT_RANGE_DEG` 의 M5 (뜻은 README.txt 6 장)
- 혼 장착부가 혼의 회전 방향을 M3·M4 에 대해 늘 같은 각도로 고정하는지 (아니면 안테나를 바꿀 때마다 TE 자세를 맞춰야 함)

### 각도 부호 (02_fsm_measure.py 의 ANGLE_PLUS, 사용자 확인 전)

- + 각도: M3·M4 = 왼쪽 혼 뒤에서 오른쪽 혼을 볼 때 시계 방향 (두 혼이 같은 쪽으로 돌아야 TM 에서 편파가 나란함), M5 = 위에서 볼 때 시계 방향.
- 01_range_test_m3m4 는 혼마다 시편 쪽에서 본 방향을 알려 준다. "CW(+pulse) = 시계" 이면 `ANGLE_SIGN` 은 M3 -1, M4 +1, M5 +1.
  M3·M4 는 반시계라서 M3 +1, M4 -1, M5 는 위에서 볼 때 시계 방향이라서 +1 이 들어 있다.

### M1·M2 행정 (01_range_test_m1m2, axis_limits.json, 1 회 측정)

- 리미트 사이 행정: **M1 571520 pulse = 571.520 mm, M2 571369 pulse = 571.369 mm** (1000 pulse/mm).
  `STROKE_PULSE_REF` 에 이 값이 들어 있다.
  사용자는 약 54 cm 로 알고 있었다. 실제 자로 잰 확인은 아직 없다.
- 두 리미트 모두 동작한다. 리미트가 켜진 뒤 정지(#12 = 0, 2 mm/s)까지 0.025 mm 이하.
  +LIMIT 정지 위치는 두 번 실행에서 같은 pulse 였다 (M1 +357569, M2 +358999, 같은 전원 상태).
- 원점 센서가 켜진 구간: -끝에서 M1 약 212.6 ~ 227.2 mm, M2 약 212.2 ~ 226.3 mm (20 mm/s 로 지나며 잼, 경계 해상도 약 0.25 mm).
- 좌표 기준은 power_on 이다 (전원을 끄면 json 의 끝 위치 pulse 는 무효, 길이만 유효).

## 참고 자료

- `..\CLAUDE.local.md` 의 Measurements 폴더 아래 `03_System\02_구성` : FSM 도면(FSM system_2D.pdf), 구성(FSM system.pptx),
  측정실 배치도 (FSM 테이블 2400 x 2400 mm)
- `...\03_System\99_모터제어프로그램 및 예제 파일` : FASTECH GUI 설치 파일, Python 예제, 설명서
- 렌즈 혼: X SAQ-103039-90-S1, Ku LHA-F-WR62, K LHA-F-WR42, Ka SAQ-333039-28-S1
