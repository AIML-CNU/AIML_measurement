00_Test : FSM 시스템 점검·행정(range) 확인 코드
=============================================

시스템을 점검하고 축마다 행정·방향·센서를 확인하는 코드를 두는 폴더입니다.
여기서 확인한 값은 ..\00_motion_common.py 맨 위의 제원(PULSE_PER_UNIT, EXPECTED_*, STROKE_PULSE_REF 등)에 넣습니다.
01_Measure 도 같은 파일을 쓰므로 한 번만 고치면 됩니다.

1. 파일
-------
  ..\00_motion_common.py 모터 공용 설정·함수 (01_Measure 와 함께 씀)
  ..\..\00_Common\       FASTECH 파이썬 래퍼와 DLL (fastech), R&S ZNA 모듈 (00_zna_common.py). PNF 와 함께 씀
  00_rotary_common.py    회전축 pulse/deg 측정 공용 함수 (01_range_test_m3m4, 01_range_test_m5 가 씀. 이 폴더에만 있음)
  01_range_test_m1m2.py  M1·M2 리미트 ~ 리미트 길이 측정 -> 화면, axis_limits.json
  01_range_test_m3m4.py  M3·M4 pulse/deg 측정 (각도계 값 입력) -> 화면, rotary_scale.json
  01_range_test_m5.py    M5 pulse/deg 측정 (원점 센서로 한 바퀴) -> 화면, rotary_scale.json
  axis_limits.json       01_range_test_m1m2 의 측정 기록 (축마다 최근 1 회, 실행하면 생김)
  rotary_scale.json      01_range_test_m3m4·m5 의 측정 기록 (축마다 최근 1 회, 실행하면 생김)

2. 축
-----
  M1  192.168.0.2  보드 0  좌측 리니어 (혼-시편 거리, 리드 10 mm)  mm
  M2  192.168.0.3  보드 1  우측 리니어 (혼-시편 거리, 리드 10 mm)  mm
  M3  192.168.0.4  보드 2  좌측 혼 회전 (편파)                     deg
  M4  192.168.0.5  보드 3  우측 혼 회전 (편파)                     deg
  M5  192.168.0.6  보드 4  중앙 시편 회전 (입사각)                 deg

3. ..\00_motion_common.py
-------------------------
- 설정: AXES, BOARD_ID, ROLE, UNIT, PULSE_PER_UNIT, EXPECTED_RESOLUTION, EXPECTED_MOTIONDIR,
  STROKE_PULSE_REF, LIMIT_SPEED_MAX, 정지·도착 판정 시간과 허용 오차.
- EXPECTED_RESOLUTION(#0)·EXPECTED_MOTIONDIR(#25)는 드라이브에서 읽은 값입니다
  (#0: M1~M4 = 8, M5 = 16000 / #25: 모두 0).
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
- 위치는 pulse 로 다룹니다. 이동 완료 판정은 MOTIONING 꺼짐 + INPOSITION 켜짐, 목표와 50 pulse 이내.
- 상태 비트·파라미터 번호는 Ezi-SERVO2 기준입니다 (다섯 드라이브 모두 Ezi-SERVO2 ST Plus-E, FW V06.01.030.28).

4. 01_range_test_m1m2.py : M1·M2 행정 측정
---------------------------------------------
- 순서: 사전 확인(연결, check_drive, 두 리미트 동시 켜짐) -> 계획 출력 -> y 입력 -> 서보 ON
  1. + 방향(CW) 2 mm/s 로 +LIMIT 까지 (최대 650 mm. 시작 때 +LIMIT 위면 먼저 5 mm 벗어남)
  2. - 방향 20 mm/s 로 550 mm 위치 이동. 드라이브가 목표 앞에서 감속해 그 지점에 멈추고(급정지 아님),
     도착(INPOSITION, 목표 ±50 pulse)을 확인한 뒤 다음 단계로 갑니다.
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
  - 어느 끝이 시편 쪽인지 아직 모릅니다. 시편·홀더를 치우거나 혼이 끝까지 가도 부딪히지 않는지 확인하세요.

5. 01_range_test_m3m4.py, 01_range_test_m5.py : 회전축 pulse/deg 측정
--------------------------------------------------------------------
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
  00_motion_common.py 의 PULSE_PER_UNIT 은 바꾸지 않습니다. 결과를 확인한 뒤 직접 넣습니다.
- 입력 중 q, 이상, 리미트 감지, Ctrl+C -> 멈추고 끝냅니다 (축은 그 위치에 둠).
- 주의
  - M3·M4: 혼이 양쪽으로 약 48 도 돕니다. RF 케이블이 당기지 않는지 확인하세요.
  - M5: 혼과 시편 홀더 사이 거리를 코드가 확인하지 못합니다. 시편을 빼고 혼을 멀리 둔 뒤 실행하세요.

6. 실행 (PowerShell)
--------------------
  (저장소의 02_FSM\00_Test 폴더에서)
  ..\..\.venv\Scripts\python.exe 01_range_test_m1m2.py          (M1·M2 행정 측정, 동시. 한 축만: 뒤에 M1 또는 M2)
  ..\..\.venv\Scripts\python.exe 01_range_test_m3m4.py          (M3 다음 M4. 한 축만: 뒤에 M3 또는 M4)
  ..\..\.venv\Scripts\python.exe 01_range_test_m5.py            (M5)
  ..\..\.venv\Scripts\python.exe ..\00_motion_common.py         (다섯 축 연결·드라이브 정보·상태 읽기, 이동 없음)
  ..\..\.venv\Scripts\python.exe ..\00_motion_common.py M1 M5   (고른 축만. M1 ~ M5 또는 전체 IP)
  ..\..\.venv\Scripts\python.exe ..\..\00_Common\00_zna_common.py  (ZNA 만 시험. ZNA_RESOURCE 를 채워야 함)

- 터미널의 "python" 은 Anaconda 라 RsInstrument 가 없습니다. ..\..\.venv\Scripts\python.exe 를 씁니다.
- FSM 허브가 연결된 것을 확인하고 실행하세요. 두 시스템의 드라이브 IP 가 겹쳐서 (.2~.4) 다른 허브가 연결돼 있어도
  연결이 되고, 사전 확인으로는 구별되지 않습니다.
- PC 의 FSM 허브용 이더넷 어댑터(이더넷 4)에 고정 IP 192.168.0.100/24 가 있어야 연결됩니다.
- 같은 드라이브에 MainGUIPlusE 가 접속해 있으면 통신이 충돌합니다. 하나씩 쓰세요.
- 모터를 움직이는 코드는 하드웨어 E-STOP 을 손에 두고 실행하세요. 멈출 때는 터미널에서 Ctrl+C (감속 정지).
