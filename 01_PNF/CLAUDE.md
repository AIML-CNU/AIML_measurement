# PNF 시스템 제어

이 폴더는 연구실 평면 근접장(Planar Near-Field, PNF) 안테나 측정 시스템의 제어 코드를 둔다.
3축 스캐너(FASTECH Ezi-SERVO2 Plus-E)로 프로브를 움직이고, 02_xy_scan.py 가 점마다 R&S ZNA 스윕으로 S-파라미터를 잰다
(ZNA 주소를 00_zna_common.py 에 넣어야 연결된다).

작업 규칙·승인·안전 규칙은 모두 `..\CLAUDE.md` 에 있다. 이 파일에는 제원, 측정값, 코드 설명만 적는다.

## 폴더

제어 코드는 모두 이 폴더 바로 아래에 있다. 파이썬은 `..\.venv` 를, 기본 동작 코드·FASTECH 래퍼·VNA 모듈은 `..\00_Common` 의 것을 쓴다.
이름이 숫자로 시작하는 모듈은 import 문을 못 쓰므로 `importlib.import_module("00_...")` 로 부른다.

```
..\00_Common\00_motion_common_pnf.py
                        공용 설정·함수: 축 IP·보드 번호(BOARD_ID),
                        환산(PULSE_PER_REV·LEAD_MM·PULSE_PER_MM), 행정 제원 STROKE_PULSE_REF (02·99 의 격자·탐색 상한,
                        01 의 고속 구간), #25 기준값 EXPECTED_MOTIONDIR,
                        #25 확인·쓰기(motion_dir_ok: 기준값과 다르면 MOTIONDIR_RAM_AXES 의 축(y)만 서보 OFF 일 때 RAM 에 쓰고
                        읽어서 확인, 다른 축이거나 서보가 켜져 있으면 거부),
                        연결, #0 확인, 상태 읽기, 서보 ON, 감속 정지(stop_all·safe_stop), Ex 가감속 옵션,
                        원점 검색 파라미터 쓰기(origin_params·set_origin_params: #14~#18 을 RAM 에만, Method 0,
                        ROM 저장 없음, #19·#21 은 0 인지 확인만),
                        이동(run_group: 한 축·여러 축에 vel_spec·abs_spec·org_spec(FAS_MoveOriginSingleAxis) 을 거의 동시에
                        보내고 함께 봄, 한 축이라도 이상이면 그 축들을 감속 정지하고 MotionAbort. quiet 이면 정상일 때 출력 없음.
                        상태 읽기 실패는 abs_spec 이동과 멈춰 있을 때(read_all_retry)만 COMM_RETRY_S(0.5 초) 다시 읽고,
                        vel_spec·org_spec 은 바로 감속 정지 (코드가 거리 상한을 지키는 이동이라 눈을 감고 가지 않는다).
                        원점 검색은 움직이는 것을 본 뒤의 원점 완료만 받고, 검색 반대쪽으로 max_back 넘게 가거나
                        검색 반대쪽 리미트가 켜지면 감속 정지),
                        리미트 벗어나기(back_off_limits: 리미트가 켜진 축을 반대쪽으로 옮김, 두 리미트 동시 켜짐이면 중단).
                        01·02·99 는 run_group 으로 움직인다 (mc = import_module("00_motion_common_pnf")).
01_travel_range_test.py 사양 확인. 세 축 리미트~리미트 길이 동시 측정. y 한 번 뒤 자동:
                        + 방향 2 mm/s 로 +LIMIT -> - 방향 20 mm/s 위치 이동 (STROKE_PULSE_REF - SLOW_ZONE_MM 20 mm
                        = x 461.9, y 467.6, z 277.0 mm) -> 2 mm/s 로 -LIMIT -> -LIMIT 에서 5 mm 안쪽 대기.
                        한 축이라도 이상이면 세 축 감속 정지, 저장 안 함.
                        결과는 화면(제원 STROKE_PULSE_REF 와의 차이 포함)과 axis_limits.json (잰 축만 덮어씀) 뿐이다.
                        다른 기록 파일은 만들지 않는다. 다른 코드는 axis_limits.json 을 읽지 않는다.
02_xy_scan.py           z 고정 xy 정사각형 격자 스캔. 격자 크기 = 00 의 STROKE_PULSE_REF 로 정한 STEP_MM 간격의
                        가장 큰 정사각형 (리미트에서 MARGIN_MM 10 mm 안쪽), 중심 = 이번 범위(리미트 사이)의 중점.
                        현재 3.7 mm 간격이면 125 x 125 = 15625 점, 한 변 458.8 mm (짧은 x 가 크기를 정함).
                        범위: 좌표는 드라이브 원점 검색으로 잡은 위치 카운터이고 각 축 -LIMIT 정지 위치가 좌표 0 이다.
                        잰 범위는 scan_range.json 에 남는다. 세 축 원점 완료(ORIGINRETOK)가 켜져 있고(전원을 껐다 켜면 꺼짐)
                        #25 가 기준값이고 RAM #14~#18 이 02 의 값과 같고 지금 위치가 기록 범위 ±RANGE_TOL_MM(1 mm) 안이고 FORCE_RANGE 가
                        False 면 기록을 쓰고 z 만 Z_SAFE_MM 으로 옮긴다 (y 입력 전에 보고, y 입력 뒤 서보 ON 전에 다시 봄).
                        아니면 범위 탐색 (기록을 먼저 지움): z 원점 검색(CCW) -> z 2 mm/s 로 -LIMIT -> z 를 Z_SAFE_MM(25 mm)
                        -> x·y 동시 원점 검색(x CCW, y CW, 3 mm/s, 찾기 0.5 mm/s, #14~#18 은 RAM 에만)
                        -> 2 mm/s 로 x -LIMIT·y +LIMIT -> 20 mm/s(가감속 300 ms) 위치 이동으로 반대쪽 리미트 20 mm 앞까지
                        (행정 제원 - SLOW_ZONE_MM) -> 2 mm/s 로 x +LIMIT·y -LIMIT. 원점 검색 전 리미트 위에 있는 축과
                        원점 검색이 리미트에서 멈춘 축은 BACKOFF_MM(25 mm) 물러난다. 다시 찾는 것은 못 찾은 축만, 리미트에서
                        멈춘 것은 축마다 한 번이다. 원점 검색이 검색 반대쪽으로 ORG_BACK_MM(30 mm) 넘게 가면 감속 정지하고 중단한다.
                        잰 행정이 제원보다 짧아 격자가 리미트 10 mm 안쪽에 들지 않으면 스캔 전에 중단한다.
                        01·axis_limits.json 은 쓰지 않는다.
                        GUI 로 원점 검색을 했거나 #25 를 바꿨으면 FORCE_RANGE = True 로 한 번 실행한다 (좌표가 기록과 달라짐).
                        그다음 x·y 동시에 첫 점(20 mm/s, 300 ms) -> z 를 Z_POS_MM -> 스캔
                        -> 끝나면 z 를 먼저 Z_SAFE_MM 으로, 그다음 x·y 를 동시에 PARK_MM (x 25, y 10 mm) 으로.
                        점마다: 이동(5 mm/s, 가감속 100 ms) -> SETTLE_S 대기 -> 위치 확인 -> measure_at_point() -> 기록.
                        점 사이는 한 번에 한 축만, z 는 x·y 와 같이 움직이지 않는다. measure_at_point() 는 USE_VNA 이면 VNA 스윕 1 회를 하고
                        끝날 때까지 기다린다 (정지 후 측정). VNA 는 y 입력 전에 연결·확인한다.
                        VNA 는 `vna = import_module("00_zna_common")` 한 줄로 정한다. 02 는 VNA 모듈의 NAME, VnaError,
                        check_settings(), Vna().open()/sweep()/close(), print_info() 만 쓴다 (다른 VNA = 같은 이름의 새 모듈).
                        복소 S 는 scan_logs\ 의 _sdata.npy ([k, S-파라미터, 주파수], 미측정 NaN), 주파수는 _freq_hz.npy.
                        S-파라미터는 채널에서 읽을 수 있는 것을 모두 저장하고 (이름 순서는 .json 의 vna.params), S11·S12·S21·S22 중
                        하나라도 없으면 y 입력 전에 중단한다.
                        이어 하기: RESUME_FILE 에 중단된 기록 이름을 넣으면 끝낸 점 다음부터 같은 파일에 이어 저장한다. 끝낸 점은
                        파일에서 찾는다 (csv 에 있고 마지막 한 줄의 측정 데이터에 NaN 이 없는 점). 끝난 스캔, 격자·z·VNA 측정 설정이
                        다른 기록은 이동 전에 거부하고, 격자 중심이 POS_TOL_MM 넘게 다르면 첫 점 전에 중단한다. 실행마다의 내용은 .json 의 runs.
                        기록 scan_logs\ 의 x_mm·y_mm 는 격자 중심 기준 mm 다 (중심의 CCW 끝 기준 위치와
                        실행마다의 -LIMIT 정지 위치는 .json 에).
                        Z_POS_MM 은 사용자가 정한 50 mm 다.
                        사전 확인은 #0, #25, 알람, 두 리미트 동시 켜짐을 보고 원점 완료 상태를 출력한다 (위치는 범위를 확인할 때 봄).
                        y 의 #25 가 0 이면 y 입력 뒤, 서보 ON 전에 RAM 에 1 을 쓴다 (01·99 도 같음).
99_xy_scan_test.py      02 의 이동 시험 (VNA 없음, 스캔 기록 파일 없음). 동작 방식은 02 와 같다: 02 를 import_module 로 불러 그 설정과
                        precheck·check_range·prepare(범위)·go_to_first(첫 점, z)·visit_points(점마다 이동·대기·위치 확인)·park 를
                        그대로 쓴다. 02 와 다른 것은 격자 크기(02 격자 중심의 TEST_N x TEST_N, TEST_STEP_MM 간격, None 이면 02 의
                        STEP_MM)와, 측정·기록 대신 점마다 위치 오차·걸린 시간을 출력하는 것이다.
                        지금 설정: 5 x 5, 30 mm (사용자가 정함). z 는 02 처럼 작은 격자 동안 Z_POS_MM (AUT 쪽)에 있다.
99_origin_search_test.py 드라이브 원점 검색 입회 시험 (한 축만 연결·이동, AXIS 로 고름). 02 와 같은 원점 검색 설정으로
                        가까운 끝(원점 검색 방향 리미트: x·z -LIMIT, y +LIMIT)에서 START_MM(40, 12, 3 mm) 안쪽마다 원점 검색 ->
                        결과·상태 플래그와 원점-끝 거리 출력. 원점 센서 구간 안·센서와 리미트 사이에서 시작할 때의
                        실제 드라이브 동작을 보는 용도. 시작할 때 02 의 범위 기록을 지운다. 리미트 위에서는 3 mm 벗어난다.
axis_limits.json        01 의 측정 기록 (축마다 최근 1 회). 다른 제어 코드는 읽지 않는다
                        (tests 의 가짜 드라이브가 가짜 기계의 리미트·원점 센서 자리로 쓴다).
README.txt              현재 코드 구성과 측정 시스템 제원.
tests/          모터 없이 하는 시험 (위의 제어 코드를 불러 씀, 프로젝트 폴더에는 아무것도 쓰지 않음).
                fake_drive.py: 실제 FAS_* 를 모든 모듈에서 먼저 막은 뒤 드라이브 세 대를 흉내 냄 (가상 시계, 고장 주입,
                원점 검색 Method 0, RAM 파라미터, shift_pulse 로 다른 위치에서 전원을 켠 상태, power_cycle 로 전원 껐다 켜기,
                org_limit_reverse 로 원점 검색이 리미트에서 되돌아 찾는 드라이브, wrong_dir 로 #25 값과 달리 실제 회전이 반대인 축).
                실제 드라이브처럼 #25 는 세 축 모두 0 에서 시작하고, 기준값이 아닌 채로 움직이면 규칙 위반으로 잡는다.
                test_motion.py (02: 범위 탐색·기록 사용·전원 껐다 켜기·고장·이어 하기, --full 이면 15625 점 전체),
                test_99.py (99_xy_scan_test·99_origin_search_test), test_stop.py (01·02·99 중단 처리, 리미트에서 멈추지 않는 축),
                test_zna.py (가짜 VISA 세션으로 00_zna_common·02 의 VNA 부분). 실행 (01_PNF 폴더에서):
                ..\.venv\Scripts\python.exe -X utf8 tests\<파일>. 차단 확인은 01_PNF, ..\00_Common, ..\00_Common\fastech 의
                모듈을 보고, FASTECH 래퍼 모듈 5 개를 찾지 못하면 시험을 멈춘다 (폴더를 옮기면 test_motion 의 COMMON 을 고친다).
```

## 하드웨어

### 축과 IP

| 축 | IP | 보드 번호 | 움직이는 방향 | CW 로 돌렸을 때 프로브 이동 (프로브에서 AUT 를 바라본 기준) | #25 MOTIONDIR |
|---|---|---|---|---|---|
| x | 192.168.0.3 | 0 | 좌우 | 오른쪽 | 0 |
| y | 192.168.0.2 | 1 | 위아래 (수직) | 위 | 1 |
| z | 192.168.0.4 | 2 | 앞뒤 (프로브-AUT 거리) | **AUT 쪽** (가까워짐) | 0 |

- 세 드라이브 모두 Ezi-SERVO2 ST Plus-E 다 (type=100, FW V06.01.030.28). 파라미터·상태 비트는 `MOTION_EziSERVO2_DEFINE` 기준이다.
- IP 순서와 축 이름 순서가 다르니 주의한다 (.2 = y, .3 = x).
- FSM 의 M1~M3 과 IP(.2~.4)가 겹치고 사전 확인(#0·#25)으로는 구별되지 않는다. PC 어댑터는 이더넷 3, 고정 IP 192.168.0.100/24 다.
- #25 를 바꾸면 회전 방향이 뒤집힌다. 표의 #25 는 위 방향 관계를 잰 때의 값(EXPECTED_MOTIONDIR)이다.
  **지금 y 드라이브의 #25 는 0 (RAM=ROM) 이라 기준값 1 과 다르다.** 01·02·99 가 움직이기 전에
  RAM 에만 1 을 쓴다 (사용자 승인, y 만, y 입력 뒤 서보 ON 전, 읽어서 확인). ROM 은 바꾸지 않으므로 전원을 껐다 켜면 0 으로 돌아가고
  다음 실행 때 다시 쓴다. 서보가 켜져 있으면 쓰지 않고 거부한다. x·z 가 기준값과 다르면 쓰지 않고 거부한다.
  RAM 에 쓴 뒤 실제 y 회전 방향이 바뀌는지는 실제 장비로 아직 확인하지 않았다.
  **y 가 #25 = 0, #26 = 0 인 상태에서는 y 끝의 리미트가 모터를 세우지 못할 수 있다** (실제 장비로는 확인 안 함).
  FASTECH Ezi-SERVOII CC-Link 설명서(150~151 쪽, Plus-E 설명서는 아님)에 따르면 #26 = 0 이면 CW 이동은 +LIMIT 신호로 멈추고,
  보통은 #26 을 #25 와 같게 둔다. y 는 #25 = 0 이면 CW 이동이 아래(-LIMIT 센서 쪽)로 가므로 짝이 맞지 않는다.
  #25 = 1, #26 = 0 은 리미트에서 멈추는 것을 01 로 확인한 조합이다.
- CW 일 때 위치 카운터는 세 축 모두 증가(+)한다. z 좌표가 클수록 프로브가 AUT 에 가깝고, x 는 클수록 오른쪽, y 는 클수록 위다.
- 리미트 배치는 세 축 모두 -LIMIT = CCW 끝, +LIMIT = CW 끝이다 (z 의 -LIMIT 은 AUT 에서 먼 쪽). 두 입력은 따로 동작한다.

### 구동부·분해능·환산

- 모터: FASTECH EzM2-60L-A (엔코더 10000 ppr). 모터-브레이크-액추에이터는 커플링 직결(감속 없음)이다.
- 액추에이터: 세 축 모두 MISUMI C-KSC60 계열, 볼스크류 지름 12 mm, **리드 5 mm** (사용자 확인).
- 분해능: 세 축 모두 #0 = 8 → **10000 pulse/rev** (RAM=ROM=공장 기본값).
- **환산: 2000 pulse/mm (1 pulse = 0.5 µm, 1 mm/s = 2000 pps), 세 축 공통.**
  KS60 최대 스트로크(600 베이스 510 mm, 400 베이스 310 mm)가 줄자로 잰 x·y 510, z 310 mm 와 같고,
  측정 행정 ÷ 2000 이 그보다 조금 짧다.
- #0 을 바꾸면 환산이 전부 틀어진다. 코드는 #0 을 읽어서 확인만 한다 (check_resolution).
- 적어도 한 축에 MIKI PULLEY BXW-02-10 전자 브레이크(24 VDC, 0.70 N·m)가 있다. 수직축인 y 일 가능성이 높지만 미확인이다.
  그래서 드라이브 전원을 끄면 y 가 내려올 수 있다.

### 드라이브 파라미터 (RAM=ROM)

- 세 드라이브의 #0~#32 가 모두 같은 공장 기본값이다 (RAM=ROM). y 의 #25 = 0 은 위 축 표 참고.
- 최대 속도 #1 = 500000 pps (250 mm/s), 시작 속도 #2 = 1 pps, 가감속 #3·#4 = 100 ms, 조그 가감속 #8 = 100 ms, InPosition #23 = 0 이다.
- S/W 리미트는 사실상 꺼져 있다 (#9·#10 = ±2³¹). 하드 리미트에 닿으면 E-Stop 이다 (#12=0, 센서 Low Active).
- 파라미터 이름·범위·기본값은 GUI 설치 폴더 `C:\Program Files (x86)\FASTECH\Ezi-MOTION Plus-E V6\model_desc\Desc_Ezi-SERVO2 Plus-E ST (ver.6.1.30.21).xml` 에 있다.
  #12 는 0 = E-Stop, 1 = Stop(감속 정지) 두 값뿐이다. 감속 시간 #4·#8 은 1~9999 ms, 정지 전류 #32 는 운전 전류의 20~100 % (기본 50 %).
  리미트 감속 정지가 #4 와 그 이동의 감속 시간 중 어느 것을 쓰는지는 설명 파일에 없다.
- 원점 파라미터 (세 축 같음, RAM=ROM): Method #17 = 0 (Origin 센서), **Dir #18 = 0 (CW)**, Speed #14 = 5000 pps (2.5 mm/s),
  Search Speed #15 = 1000 pps (0.5 mm/s), 가감속 #16 = 50 ms, Offset #19 = 0, Position Set #20 = 0, 센서 논리 #21 = 0.
  #13(리미트 센서 논리) = 0, #26(리미트 센서 방향) = 0.
  **z 도 #18 = 0 (CW = AUT 쪽)이라 GUI 원점 검색은 z 를 AUT 쪽으로 보낸다.**
  02·99 와 99_origin_search_test 는 원점 검색 전에 #14~#18 을 RAM 에 쓴다 (x·z CCW, y CW, 3 mm/s, 0.5 mm/s, 50 ms, Method 0).
  RAM 값은 전원을 껐다 켜면 ROM 값으로 돌아간다.
- 원점 검색 방법 번호: 0 Origin, 1 Origin+Z, 2 Limit, 3 Limit+Z, 4 Set Origin, 5 Z-Phase, 6 Torque, 7 Torque+Z.

### 측정한 행정·리미트·원점 센서

- **01 로 잰 리미트 사이 행정 (axis_limits.json): x 963861 pulse = 481.931 mm, y 975129 = 487.565 mm, z 593967 = 296.984 mm.**
  좌표 기준은 power_on (전원을 켠 뒤 원점 검색 없이 잼)이고, json 의 끝 위치(pulse)는 그 전원 상태의 값이다.
- **행정 제원 (00_motion_common_pnf.STROKE_PULSE_REF): x 963845, y 975121, z 593939 pulse.** 02·99 는 이 값으로 격자 크기와
  범위 탐색 고속 구간·탐색 상한을 정하고, x·y 행정은 범위 탐색에서 다시 잰다 (z 는 제원). 01 이 잰 행정과
  제원의 차이를 보여 준다.
- 반복성: 행정 차이는 x·y 10 pulse(0.005 mm) 이하, z 28 pulse(0.014 mm) 이하이고,
  리미트가 켜진 뒤 정지까지는 60 pulse(0.03 mm) 이하다. λ/100(0.075 mm)보다 작지만 횟수가 적어 통계는 아니다.
- 리미트 센서가 켜진 뒤 기계 끝까지 약 30 mm 여유가 있다 (사용자 확인).
- x·y 행정은 5.6 mm 다르다 (사용자는 같은 크기라고 알고 있었음).
- 원점 센서가 켜지는 구간 (CCW 끝에서): x 약 5.27~19.72 mm, z 약 6.03~20.32 mm (12050~40630 pulse, AUT 에서 먼 끝 근처),
  y 약 466.6~480.9 mm (= CW 끝(위)에서 약 6.6~20.9 mm, y 원점 방향 CW 와 맞는 쪽).
  저속 경계 반복성은 0.025 mm 안이다. 히스테리시스는 0.25 mm 이하로 보이지만 한 방향은 고속 경계라 해상도가 낮다.
- 리미트 정지(#12=0) 뒤 z 상태: ERRORALL 꺼짐, 알람 비트 없음, 서보 ON 유지, Command = Actual.
  눌린 리미트의 반대쪽으로 가는 이동은 알람 리셋 없이 받아들여진다.
- 서보 ON 순간, 이동 명령 없이 Actual 이 z -71, x +53, y +5 pulse 바뀌었다 (각 1회 관찰).
  λ/100 수준이다.

## 아직 모르는 값 (추측해서 채우지 말 것)

- 행정·리미트 위치의 반복성 통계 (세 번만 잼). Measurements 의 `03_System\02_구성` 문서에는 액추에이터 행정이 없다.
- 원점 센서 구간 안에서 시작하거나 검색 방향 리미트에 닿았을 때의 실제 원점 검색 동작 (원점 완료 비트, 위치 카운터)
- 브레이크가 달린 축
- 리미트 정지(#12=0) 뒤 EMGSTOP 비트 상태 (z 에서 ERRORALL 은 꺼져 있었음). 01 이 리미트 정지 직후 상태 플래그를 출력한다.
- 원점 센서 히스테리시스의 정확한 값

## 측정 참고

- Ka-band 40 GHz 의 λ/2 = 3.747 mm (= 7495 pulse) 가 스캔 간격 상한이다. 위치 오차 목표는 λ/100 ≈ 0.075 mm 정도다.
