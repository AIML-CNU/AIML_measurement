FSM 시스템 제어 코드
====================

자유공간 측정(FSM) 시스템의 모터 5 개를 움직이고 R&S ZNA 로 S-파라미터를 재는 코드입니다.
이 폴더의 코드와 저장소 맨 위의 공용 파일(..\00_Common), 가상환경(..\.venv)으로 동작합니다.
- 파일 번호 (PNF 와 같은 규칙): 00 = 공용 함수·제원, 01 = 시스템 사양 확인 (행정, pulse/deg), 02 = 실제 측정.
- 01 에서 확인한 값은 ..\00_Common\00_motion_common_fsm.py 맨 위의 제원(PULSE_PER_UNIT, EXPECTED_*, STROKE_PULSE_REF 등)에 넣습니다.
  01 과 02 는 서로 부르지 않고 이 제원을 함께 쓰므로 한 번만 고치면 됩니다.

1. 폴더 구성
------------
  ..\00_Common\00_motion_common_fsm.py
                         모터 공용 설정·함수 (3 장). 단독 실행하면 연결·상태만 읽음
  ..\00_Common\00_zna_common.py
                         R&S ZNA 연결·스윕 (9 장, PNF 와 함께 씀)
  ..\00_Common\fastech\  FASTECH 파이썬 래퍼와 DLL (PNF 와 함께 씀)
  00_rotary_common.py    회전축 pulse/deg 측정 공용 함수 (01_range_test_m3m4, 01_range_test_m5 가 씀)
  00_antenna_db.py       안테나 제원 모음 (대역마다 한 줄). 측정할 때는 이름만 고릅니다.
  00_data_files.py       데이터 폴더 구성과 파일 형식 (이전 측정 데이터와 같음)
  01_range_test_m1m2.py  M1·M2 리미트 ~ 리미트 길이 측정 -> 화면, axis_limits.json
  01_range_test_m3m4.py  M3·M4 pulse/deg 측정 (각도계 값 입력) -> 화면, rotary_scale.json
  01_range_test_m5.py    M5 pulse/deg 측정 (원점 센서로 한 바퀴) -> 화면, rotary_scale.json
  02_fsm_measure.py      통합 측정: 안테나 초점 설정(M1·M2) -> TE·TM 편파(M3·M4), 입사각(M5)별 측정·저장
  axis_limits.json       01_range_test_m1m2 의 측정 기록 (축마다 최근 1 회)
  rotary_scale.json      01_range_test_m3m4·m5 의 측정 기록 (축마다 최근 1 회, 실행하면 생김)
  fsm_state.json         02 의 위치 기록 (실행하면 생김. 장착한 안테나, 0도 위치, 축마다 있어야 할 위치, 먼 쪽 리미트 위치)
  tests\                 모터 없이 하는 시험 (10 장)

2. 축
-----
  M1  192.168.0.2  보드 0  좌측 리니어 (혼-시편 거리, 리드 10 mm)  mm
  M2  192.168.0.3  보드 1  우측 리니어 (혼-시편 거리, 리드 10 mm)  mm
  M3  192.168.0.4  보드 2  좌측 혼 회전 (편파)                     deg
  M4  192.168.0.5  보드 3  우측 혼 회전 (편파)                     deg
  M5  192.168.0.6  보드 4  중앙 시편 회전 (입사각)                 deg

3. ..\00_Common\00_motion_common_fsm.py : 공용 설정·함수
--------------------------------------------------------
- 설정: AXES, BOARD_ID, ROLE, UNIT, PULSE_PER_UNIT, EXPECTED_RESOLUTION, EXPECTED_MOTIONDIR,
  STROKE_PULSE_REF, LIMIT_SPEED_MAX, 정지·도착 판정 시간과 허용 오차.
- EXPECTED_RESOLUTION(#0)·EXPECTED_MOTIONDIR(#25)는 드라이브에서 읽은 값입니다
  (#0: M1~M4 = 8, M5 = 16000 / #25: 모두 0).
  코드는 드라이브 파라미터를 읽기만 합니다. 드라이브 ROM 은 바꾸지 않습니다 (GUI 로도 저장하지 않음).
  기준값과 다르면 먼저 FSM 허브가 연결된 것인지 확인하세요.
- PULSE_PER_UNIT: M1·M2 = 1000 pulse/mm (10000 pulse/rev ÷ 리드 10 mm, 직결). M3~M5 는 비어 있습니다(None).
  PULSE_PER_UNIT 이 빈 축은 이동 함수가 명령을 보내기 전에 ScaleMissing 으로 멈춥니다.
- STROKE_PULSE_REF: M1 571520 (571.520 mm), M2 571369 (571.369 mm) = 01_range_test_m1m2 측정값. M3~M5 는 비어 있습니다.
- 함수
  단위: scale, to_pulse, to_unit, fmt_pos, fmt_dist, pps (속도 단위/s -> pulse/s)
  연결·상태: connect, connect_axes, close_axes, read_param, check_drive (환산값·#0·#25 확인),
             read_all, clear_error_if_any, servo_on, show_axis
  정지: stop_all, safe_stop, hold_ctrl_c, wait_stopped
  이동: move_abs (한 축, 목표 pulse, 속도 단위/s),
        run_group (여러 축 동시: abs_spec 위치 이동 / vel_spec 리미트까지 속도 이동. 한 축이라도 이상이면 모두 감속 정지),
        find_minus_limits (고른 축을 동시에 CCW 로 -LIMIT 까지. 속도는 LIMIT_SPEED_MAX 이하만, mm 축과 deg 축은 따로)
- 위치는 pulse 로 다룹니다. 이동 완료 판정(run_group)은 MOTIONING 이 꺼지고, INPOSITION 이 켜지거나 2 초가 지난 뒤 목표와 50 pulse 이내.
- 상태 비트·파라미터 번호는 Ezi-SERVO2 기준입니다 (다섯 드라이브 모두 Ezi-SERVO2 ST Plus-E, FW V06.01.030.28).

4. 01_range_test_m1m2.py : M1·M2 행정 측정
------------------------------------------
- 순서: 사전 확인(연결, check_drive, 두 리미트 동시 켜짐) -> 계획 출력 -> y 입력 -> 서보 ON
  1. + 방향(CW) 2 mm/s 로 +LIMIT 까지 (최대 650 mm. 시작 때 +LIMIT 위면 먼저 5 mm 벗어남)
  2. - 방향 20 mm/s 로 550 mm 위치 이동. 드라이브가 목표 앞에서 감속해 그 지점에 멈추고(급정지 아님),
     도착(목표 ±50 pulse)을 확인한 뒤 다음 단계로 갑니다.
     550 mm 는 행정 제원(약 571.4 mm)보다 약 21 mm 짧습니다.
  3. - 방향 2 mm/s 로 -LIMIT 까지 (약 21 mm. 최대 50 mm 더, 즉 +LIMIT 에서 최대 600 mm)
  4. 결과 출력과 axis_limits.json 저장 (잰 축만 덮어씀)
  5. -LIMIT 에서 5 mm 안쪽으로 나와 대기
- 결과: 양 끝 위치(pulse), 길이(pulse, mm), 고속 구간 끝 위치, 리미트가 켜진 위치 범위와 정지까지 더 간 거리, 원점 센서 경계.
- 이상(예상과 다른 리미트, 탐색 상한까지 리미트 없음, 알람, 통신 실패, 시간 초과) 또는 Ctrl+C -> 감속 정지.
  4 단계 전이면 axis_limits.json 은 바꾸지 않습니다.
- 설정 (파일 맨 위): FAST_LEG_MM 550, PLUS_SEARCH_MM 650, MINUS_SEARCH_MM 50 (10 ~ 100), SLOW_MM_S 2 (LIMIT_SPEED_MAX 이하),
  FAST_MM_S 20 (상한 50), BACKOFF_MM 5, PARK_MM 5, MIN_SLOW_ZONE_MM 10, SLOW_ACCDEC_MS 100, FAST_ACCEL_MS 300, FAST_DECEL_MS 300.
  FAST_LEG_MM 는 PLUS_SEARCH_MM 보다 작아야 합니다. STROKE_PULSE_REF 가 있는 축은 사전 확인에서
  FAST_LEG_MM <= 제원 - MIN_SLOW_ZONE_MM, FAST_LEG_MM + MINUS_SEARCH_MM >= 제원 인지 봅니다 (아니면 움직이지 않고 멈춤).
- 최대 예상 시간 약 6.3 분 (1 단계가 650 mm 전체일 때 약 5.4 분, 고속 구간 약 28 초).
  보통은 +LIMIT 까지 거리에 따라 그보다 짧습니다.
- 주의
  - 실제 행정이 550 mm 보다 짧으면 고속으로 -LIMIT 에 닿습니다 (E-Stop).
  - 어느 끝이 시편 쪽인지 아직 모릅니다. 시편·홀더를 치웠더라도 두 혼이 끝까지 가서
    서로나 구조물에 부딪히지 않는지 확인하세요.

5. 01_range_test_m3m4.py, 01_range_test_m5.py : 회전축 pulse/deg 측정
---------------------------------------------------------------------
- 공통: 축마다 y 확인 -> 서보 ON -> 개략값 -> 정밀 측정 -> 결과 출력·rotary_scale.json 저장 -> 시작 위치로 복귀.
  개략값: 100 pulse 부터 움직이고 돌아간 각도를 입력합니다. 2 도 미만이면 5 배씩 늘립니다 (한 번에 시작점에서 10 도 이내).
  그다음 약 20 도(M5 는 45 도)에서 한 번 더 입력해 다듬습니다. 안 돌아간 것처럼 보일 때만 0 을 넣으세요.
- M3·M4 (한 축씩): 디지털 각도계를 혼과 함께 도는 부분에 붙입니다. 시작 위치 ±45 도를 22.5 도 간격으로 멈추며
  CW 로 5 점, CCW 로 5 점 입력 -> 직선 맞춤. CW/CCW 차이는 백래시와 읽기 오차입니다.
  부호: 시편 쪽에서 혼 입구를 마주 봤을 때 시계 방향 +.
- M5: CW 로 돌며 원점 센서가 켜지는 두 지점 사이 = 한 바퀴. 5 도/s 로 찾고(최대 800 도) 0.5 도/s 로 3 번씩 다시 잽니다.
  개략값으로 360 도에서 10 % 넘게 다르면 중단합니다. 두 바퀴 연속 회전을 허락하지 않으면 ±90 도를 45 도 간격으로
  각도를 입력하는 방식으로 잽니다. 부호: 위에서 내려다봤을 때 시계 방향 +.
- 결과: pulse/deg 와 오차, 한 바퀴 pulse, CW 방향, 감속비 (M5 는 #0 = 16000 이 모터 1 회전 pulse 라는 미확인 가정).
  00_motion_common_fsm.py 의 PULSE_PER_UNIT 은 바꾸지 않습니다. 결과를 확인한 뒤 직접 넣습니다.
- 입력 중 q, 이상, 리미트 감지, Ctrl+C -> 멈추고 끝냅니다 (축은 그 위치에 둠).
- 주의
  - M3·M4: 혼이 양쪽으로 약 48 도 돕니다. RF 케이블이 당기지 않는지 확인하세요.
  - M5: 혼과 시편 홀더 사이 거리를 코드가 확인하지 못합니다. 시편을 빼고 혼을 멀리 둔 뒤 실행하세요.

6. 02_fsm_measure.py : 측정 전에 채워야 할 값
---------------------------------------------
통합 측정은 비어 있는 값(None)이 하나라도 있으면 목록을 보여 주고 연결하지 않습니다. 추측한 값을 넣지 마세요.
focus 실행은 M3~M5 의 값이 비어 있으면 M1·M2 만 연결해서 돕니다.

  00_antenna_db.py
    focal_mm             렌즈 앞면 ~ 초점 거리 (mm)
    length_mm            혼 장착면 ~ 렌즈 앞면 길이 (mm)
    freq_ghz             비어 있어도 됩니다. (시작, 끝) GHz 를 넣으면 VNA 주파수와 비교해서, 겹치지 않으면 멈추고
                         일부만 벗어나면 알립니다.
    (lens_diameter_mm, spot_mm, gain_dbi 는 비어 있어도 됩니다. 측정 기록에 함께 남습니다)
  ..\00_Common\00_motion_common_fsm.py
    PULSE_PER_UNIT       M3·M4·M5 의 pulse/deg. 비어 있음 (M1·M2 는 1000 pulse/mm)
                         01_range_test_m3m4, 01_range_test_m5 로 잽니다.
  02_fsm_measure.py 맨 위
    OUTER_LIMIT          M1·M2 마다 시편에서 먼 쪽이 +LIMIT("+") 인지 -LIMIT("-") 인지
    OUTER_DIST_MM        그 리미트에서 멈췄을 때 혼 장착면 ~ 시편 중심(M5 회전축) 거리 (mm)
                         먼 쪽이 -LIMIT 이면 01_range_test_m1m2 가 끝난 자리는 리미트에서 5 mm 안쪽이므로,
                         거기서 잰 거리에 5 mm 를 더합니다.
    HOLDER_HALF_WIDTH_MM 시편·홀더의 회전축 ~ 옆 끝 거리 (mm)
    HOLDER_HALF_DEPTH_MM 시편·홀더의 회전축 ~ 앞(또는 뒤) 면 거리 (mm, 큰 쪽)
    ANGLE_SIGN           M3·M4·M5 가 + 각도로 돌 때 위치 카운터가 늘면 +1, 줄면 -1
                         + 각도: M3·M4 는 왼쪽 혼 뒤에서 오른쪽 혼을 볼 때 시계 방향 (두 혼이 같은 쪽으로 돎),
                                 M5 는 위에서 볼 때 시계 방향
                         01 측정 결과가 "CW(+pulse) = 시계" 이면 M3 -1, M4 +1, M5 +1
                                        "CW(+pulse) = 반시계" 이면 M3 +1, M4 -1, M5 -1
                         (01_range_test_m3m4 는 혼마다 시편 쪽에서 본 방향을 알려 주므로 M3 만 부호가 반대가 됩니다)
    ROT_RANGE_DEG        0도에서 + 쪽으로 리미트·케이블·구조물에 걸리지 않고 돌 수 있음을 확인한 각도
                         M3·M4 는 90 이상, M5 는 요청 각도 이상이어야 측정합니다.
    ROT_DEG_S            M3·M4·M5 회전 속도 (deg/s, 30 이하)
  VNA 연계 (USE_VNA = True 로 쓸 때)
    ..\00_Common\00_zna_common.py 의 ZNA_RESOURCE, CHANNEL, TRACES (PNF 와 함께 쓰는 설정). TRACES 에 이름을 적은 trace 만 읽어 저장합니다.
    S21 은 꼭 있어야 합니다. S11·S12·S22 도 저장하려면 그 trace 이름을 TRACES 에 적으세요.

7. 02_fsm_measure.py : 실행 설정과 측정 순서
--------------------------------------------
- 안테나, 저장 위치, 시편 이름, 대상, 요청 각도, 간격을 차례로 묻습니다. Enter 는 파일 맨 위 [측정 설정] 의 값입니다.
- DRY_RUN = True 면 빈 값이 있어도 계획(폴더·순서)과 채워야 할 값을 볼 수 있습니다. 연결하지 않습니다.
- USE_VNA = False 면 이동만 하고 측정 파일을 만들지 않습니다 (지금 설정. 위치 기록 fsm_state.json 은 씁니다). 측정하려면 True 로 바꾸세요.
- focus 는 M3~M5 의 값이 다 있으면 다섯 축을 연결하고 M5, M3·M4 를 0도로 돌립니다. 비어 있으면 M1·M2 만 움직이고
  혼 방향과 시편 각도를 사용자에게 묻습니다.
- 순서
  1) 확인 (이동 없음). 필요한 것만 묻습니다.
       - M3~M5 각도: 기록으로 계산한 지금 각도를 보여 줍니다. 실제 자세와 같으면 y, 0도를 다시 정하려면 z.
         기록이 없으면 지금 자세가 0도인지 묻습니다 (0도 = M3·M4 는 TE, M5 는 시편이 빔에 수직).
       - M1·M2: 초점을 맞춘 뒤 전원이나 서보가 꺼졌을 수 있으면 그대로 쓸지(y) 다시 맞출지(Enter) 묻습니다.
         카운터가 0 근처면 전원을 껐다 켠 것과 구별되지 않아, 그대로 쓰기로 한 뒤에는 실행할 때마다 묻습니다.
         카운터가 기록과 다르면 묻지 않고 다시 맞춥니다.
       - 이미 있는 데이터: s = 건너뛰고 이어 하기, overwrite = 모두 다시 재기.
       - 마지막으로 진행하려면 y.
  2) 안테나 초점 설정 (같은 안테나로 이미 맞춰 두었으면 건너뜀):
       먼 쪽 리미트까지 후퇴 (3 mm/s) -> M5 0도 -> M3·M4 0도 -> 안테나 장착 확인 (y)
       -> 5 mm 다가가 리미트가 꺼지는지 확인 -> 초점 위치로 접근 (5 mm/s)
       먼 쪽 리미트가 지난번과 1 mm 넘게 다른 자리에서 켜지면 멈춥니다. 전원을 껐다 켰거나 M1·M2 가 기록한 자리에서
       벗어나 있으면 대조할 수 없으므로 그렇게 알립니다. 그때는 장착하면서 시편까지의 거리를 꼭 재서 확인하세요.
  3) 대상(Air, PEC, FSS)마다 M5 를 0도로 두고 준비가 끝났는지 묻습니다 (y 를 넣을 때까지 다시 물음).
     VNA 설정을 다시 읽어 시작할 때와 다르면 멈춥니다. 그다음
       TE (M3·M4 0도)  : M5 0도 ~ 요청 각도를 간격마다 이동 -> 1 초 대기 -> 위치 확인 -> 스윕 -> 저장
       TM (M3·M4 90도) : 같은 각도를 반복
  4) M5, M3·M4 를 0도로 돌립니다.
- 멈출 때는 Ctrl+C (감속 정지). 다시 실행해서 s 를 고르면 끝난 점은 건너뜁니다.
- overwrite 를 고르면 첫 스윕이 성공했을 때 다시 잴 점들의 Freq_FSS.mat 를 모두 지웁니다. 도중에 멈추면 아직 재지 않은 점은
  '끝나지 않은 점'이 되고, 다음 실행에서 s 를 고르면 그 점들을 마저 잽니다.
- 남겨 두는 데이터(같은 시편·편파·대역·각도의 다른 대상 포함)와 VNA 주파수가 다르면 시작하지 않습니다.
  주파수를 바꿔 다시 재려면 이미 있는 대상을 모두 (예: Air,PEC,FSS) 고르고 overwrite 를 고르거나 다른 시편 이름을 쓰세요.

8. 데이터
---------
  <저장 위치>\<시편><편파>\<대역>\<각도>\<대상>\       예: SAMPLE1TE\Kaband\15\FSS\
    Freq_FSS.mat (freq_data, Hz), S21_MagdB_FSS.mat (S21_mag_dB_data, dB), S21_Phase_FSS.mat (S21_phase_data, deg)
    S11·S12·S22 도 같은 방식. Freq_FSS.txt, S21_MagdB_FSS.txt, S21_Phase_FSS.txt 는 쉼표로 나눈 한 줄.
  <저장 위치>\<시편>_log\fsm_날짜_시각.json             설정, 안테나 제원, VNA 설정, 점마다 위치 오차
- 이전 측정 데이터와 폴더·파일·변수 이름이 같아 그 MATLAB 코드로 읽을 수 있습니다.
  파일 이름 끝의 _FSS 는 Air·PEC 폴더에서도 붙습니다. RIS 시편도 FSS 폴더에 저장합니다.

9. ..\00_Common\00_zna_common.py : ZNA
--------------------------------------
- 설정 (파일 맨 위): ZNA_RESOURCE (TCPIP::<ZNA IP>::hislip0::INSTR, <ZNA IP> 를 채워야 연결), CHANNEL, TRACES,
  TIMEOUT_MS, DISPLAY_OFF.
- 측정 조건(주파수, 점 수, IFBW, 전력, 교정, trace)은 ZNA 앞 패널에서 맞춥니다. 코드는 *RST 를 쓰지 않고 측정 설정을 바꾸지 않습니다.
  바꾸는 것은 단일 스윕 모드·데이터 형식·화면 갱신과 활성 trace 입니다. close() 는 연속 스윕·ASCII·화면 켬으로 두고,
  활성 trace 와 바이트 순서는 되돌리지 않습니다.
- ZNA 의 평균(Average) 기능은 읽거나 지우지 않습니다. 켜 두면 앞 자세의 스윕이 섞일 수 있는지 실제 장비로 확인하지 않았습니다.
- 공통 이름: NAME, VnaError, check_settings(), Vna().open() -> info dict, Vna().sweep() -> complex128 [trace, 주파수],
  Vna().close(), print_info(info).
- 측정 코드는 vna = import_module("00_zna_common") 한 줄로 VNA 모듈을 정합니다.

10. 실행 (PowerShell)
--------------------
  (저장소의 02_FSM 폴더에서)
  ..\.venv\Scripts\python.exe ..\00_Common\00_motion_common_fsm.py         (다섯 축 연결·드라이브 정보·상태 읽기, 이동 없음)
  ..\.venv\Scripts\python.exe ..\00_Common\00_motion_common_fsm.py M1 M5   (고른 축만. M1 ~ M5 또는 전체 IP)
  ..\.venv\Scripts\python.exe ..\00_Common\00_zna_common.py     (ZNA 만 시험. ZNA_RESOURCE 를 채워야 함)
  ..\.venv\Scripts\python.exe 00_antenna_db.py                   (안테나 제원 표)
  ..\.venv\Scripts\python.exe 01_range_test_m1m2.py              (M1·M2 행정 측정, 동시. 한 축만: 뒤에 M1 또는 M2)
  ..\.venv\Scripts\python.exe 01_range_test_m3m4.py              (M3 다음 M4. 한 축만: 뒤에 M3 또는 M4)
  ..\.venv\Scripts\python.exe 01_range_test_m5.py                (M5)
  ..\.venv\Scripts\python.exe 02_fsm_measure.py                  (통합 측정)
  ..\.venv\Scripts\python.exe 02_fsm_measure.py focus            (안테나 초점 설정만. 늘 다시 맞춤)

- 모터 없이 하는 시험 (02_FSM 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_fsm_measure.py
  02_fsm_measure 를 가짜 드라이브·가짜 VNA 로 시험합니다. 01_range_test_* 의 이동 동작은 시험이 없습니다.
- 터미널의 "python" 은 Anaconda 라 RsInstrument 가 없습니다. ..\.venv\Scripts\python.exe 를 씁니다.
- FSM 허브가 연결된 것을 확인하고 실행하세요. 두 시스템의 드라이브 IP 가 겹쳐서 (.2~.4) 다른 허브가 연결돼 있어도
  연결이 되고, 사전 확인으로는 구별되지 않습니다.
- PC 의 FSM 허브용 이더넷 어댑터(이더넷 4)에 고정 IP 192.168.0.100/24 가 있어야 연결됩니다.
- 같은 드라이브에 MainGUIPlusE 가 접속해 있으면 통신이 충돌합니다. 하나씩 쓰세요.
- 모터를 움직이는 코드는 하드웨어 E-STOP 을 손에 두고 실행하세요. 멈출 때는 터미널에서 Ctrl+C (감속 정지).
- VS Code: 저장소 맨 위 폴더(AIML_measurement)를 엽니다. 02_FSM 폴더만 열면 공용 .venv 설정이 적용되지 않습니다.
