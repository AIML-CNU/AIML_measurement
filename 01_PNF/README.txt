PNF 스캐너 제어 코드
====================

평면 근접장(PNF) 안테나 측정 시스템의 3축 스캐너 제어 코드입니다.
이 폴더의 코드와 저장소 맨 위의 공용 파일(..\00_Common), 가상환경(..\.venv)으로 동작합니다.
- 파이썬: ..\.venv (Python 3.14 64-bit 기반). RsInstrument 1.132.0, PyVISA 1.16.2, numpy 2.5.5 가 들어 있습니다.
  패키지 목록은 ..\requirements.txt 입니다. .venv 를 지우고 다시 만들 때 (저장소 맨 위 폴더에서):
    & "$env:LOCALAPPDATA\Programs\Python\Python314\python.exe" -m venv .venv
    .venv\Scripts\python.exe -m pip install -r requirements.txt
- 모터 코드는 Python 표준 라이브러리(ctypes)만 써서 64-bit 파이썬이면 어느 것으로도 돕니다.
  VNA 측정(00_zna_common.py, 02 의 USE_VNA = True)은 위 패키지가 있는 .venv 로 실행해야 합니다.
- VISA 는 파이썬 밖, 윈도우에 설치된 R&S VISA 7.2.6 을 씁니다 (RsInstrument 옵션 SelectVisa='rs' -> RsVisa32.dll).
- 파일 번호: 00 = FASTECH 예제를 바탕으로 한 시스템 기본 동작 함수·제원 (직접 실행하는 단계가 아님),
  01 = 시스템 사양 확인, 02 이후 = 이를 바탕으로 만든 실제 스캔 코드, 99 = 시험 코드.
  01 은 사양 확인과 새 코드를 짤 때의 기본 틀일 뿐입니다. 02 이후·99 는 01 이나 그 기록(axis_limits.json)에
  기대지 않고 00 의 제원만 씁니다. 01 을 하지 않아도 02·99 가 돕니다.
- 스캔 코드 이름은 번호_경로_방식_scan 입니다 (시험 코드는 뒤에 _test).
    경로: raster = ㄹ 모양(한 줄씩 지그재그), spiral = 중심에서 도는 회오리 모양
    방식: step = 점마다 멈춰서 측정, continuous = 저속으로 계속 움직이면서 측정
  지금 있는 것은 raster_step (02, 99) 입니다.
- 이름이 숫자로 시작하는 모듈은 import 문으로 못 불러서, 코드 안에서는 importlib.import_module("00_...") 로 부릅니다.


1. 폴더 구성
------------
  ..\00_Common\fastech\     FASTECH 파이썬 래퍼와 DLL (FSM 과 함께 씀)
                            EziMOTIONPlusE.dll, FAS_EziMOTIONPlusE.py, FAS_EziMOTIONPlusE_Internal.py,
                            MOTION_DEFINE.py, MOTION_EziSERVO2_DEFINE.py, ReturnCodes_Define.py
  ..\00_Common\00_motion_common_pnf.py
                          공용 설정·함수 (축 IP·보드 번호, mm 환산, 행정 제원, 연결, 상태 읽기, 서보 ON, 감속 정지,
                          원점 검색 파라미터(RAM), 이동(한 축·여러 축 동시: 속도·위치·원점 검색), 리미트 벗어나기,
                          원점 검색·양쪽 리미트 찾기 순서 (01·99 가 씀))
  ..\00_Common\00_zna_common.py
                          R&S ZNA 연결·스윕·데이터 읽기 (LAN HiSLIP, RsInstrument, FSM 과 함께 씀). 단독 실행하면 ZNA 만 시험.
                          02 가 쓰는 VNA 모듈이다 (02 에서는 vna 라는 이름으로 부름)
  01_travel_range_test.py 사양 확인: 세 축 동시 원점 검색 -> 양쪽 리미트 사이 길이 측정 -> 화면, axis_limits.json
  02_raster_step_scan.py  xy 스캔: 실행할 때마다 범위 탐색(원점 검색·리미트 탐색), z 고정,
                          범위 중점 중심의 정사각형 격자 -> scan_logs\
  99_raster_step_scan_test.py 이동 시험 (VNA 없음): 02 와 같은 동작으로 중심의 작은 격자를 돌며 위치 오차·시간 출력. 02 를 불러오지 않음
  axis_limits.json        01 의 측정 기록 (축마다 최근 측정 1 회). 다른 코드는 읽지 않음
  scan_logs\              02 의 스캔 기록 (실행하면 생김)
  tests\                  모터 없이 하는 시험 (8 절). 99 는 모터를 움직이고, tests 의 것은 움직이지 않음


2. 측정 시스템 제원
-------------------
2.1 축
  축  드라이브 IP    보드 번호  움직임            CW 방향 (프로브에서 AUT 를 바라본 기준)  #25 MOTIONDIR
  x   192.168.0.3    0          좌우              오른쪽                                  0
  y   192.168.0.2    1          위아래 (수직)     위                                      1
  z   192.168.0.4    2          프로브-AUT 거리   AUT 쪽 (가까워짐)                       0
  - #25 는 위 방향 관계일 때의 값(00_motion_common_pnf.EXPECTED_MOTIONDIR)입니다. 지금 y 드라이브는 전원을 켜면
    #25 = 0 이라, 01·02·99 가 y 입력 뒤 서보를 켜기 전에 RAM 에만 1 을 쓰고 읽어서 확인합니다 (motion_dir_ok).
    ROM 은 바꾸지 않으므로 전원을 껐다 켜면 다시 0 이 되고, 다음 실행 때 다시 씁니다.
    y 의 서보가 이미 켜져 있으면 쓰지 않고 멈춥니다. 먼저 PNF 허브가 연결된 것인지 확인하세요.
    맞으면 y 가 내려와도 되는지 본 뒤 드라이브 전원을 껐다 켜고 다시 실행하세요 (전원을 끄면 y 가 내려올 수 있음). x·z 의 #25 가 다르면 쓰지 않고 이동을 거부합니다.
    RAM 에 1 을 쓰고 움직이면 y 가 기준 방향(CW = 위)으로 돌고 양쪽 리미트에서 멈추는 것을 01 로 확인했습니다.
    y 의 첫 이동(원점 검색)은 위쪽입니다. 아래로 가면 바로 Ctrl+C 를 누르세요.
    원점 검색 중 검색 반대쪽 리미트가 켜지면 감속 정지합니다.
    y 가 #25 = 0 인 동안은 GUI 로도 y 를 끝까지 보내지 마세요. 방향과 리미트 신호의 짝이 맞지 않아
    리미트에서 멈추지 않을 수 있습니다 (다른 FASTECH 기종 설명서 기준, 실제 장비로는 확인 안 함).
  - CW 일 때 위치 카운터는 세 축 모두 증가합니다.
  - 리미트: -LIMIT = CCW 끝, +LIMIT = CW 끝 (세 축 공통).

2.2 구동부 (세 축 공통)
  드라이브      FASTECH Ezi-SERVO2 ST Plus-E (FW V06.01.030.28), Ethernet TCP
  모터          FASTECH EzM2-60L-A (엔코더 10000 ppr)
  액추에이터    MISUMI C-KSC60 계열, 볼스크류 지름 12 mm, 리드 5 mm. 모터와 커플링 직결 (감속 없음)
  브레이크      MIKI PULLEY BXW-02-10 (24 VDC, 0.70 N·m), 적어도 한 축 (어느 축인지 미확인)

2.3 분해능·환산
  분해능 (#0 = 8)   10000 pulse/rev
  환산              10000 pulse/rev ÷ 리드 5 mm = 2000 pulse/mm
                    1 pulse = 0.5 µm, 1 mm/s = 2000 pps
  - 00_motion_common_pnf 의 PULSE_PER_REV, LEAD_MM, PULSE_PER_MM 에 있습니다.
  - check_resolution() 이 #0 = 8 인지 확인하고, 아니면 이동하지 않습니다.

2.4 행정
  제원 (00_motion_common_pnf.STROKE_PULSE_REF. 01·02·99 의 고속 구간·탐색 상한, 02·99 의 격자 크기에 씀)
    x 963845 pulse = 481.923 mm, y 975121 pulse = 487.560 mm, z 593939 pulse = 296.969 mm
  01 측정값 (axis_limits.json)
  축  리미트 사이 행정              원점 센서 켜지는 구간 (CCW 끝에서)
  x   963882 pulse = 481.941 mm     약 5.3 ~ 19.7 mm
  y   975116 pulse = 487.558 mm     약 466.6 ~ 480.9 mm (CW 끝에서 약 6.6 ~ 20.9 mm)
  z   593982 pulse = 296.991 mm    약 6.0 ~ 20.3 mm (AUT 에서 먼 끝 근처)
  - 원점 (원점 검색으로 잡은 위치 0, 1 회): CCW 끝에서 x 19.66, y 466.62, z 20.28 mm
  - 리미트는 고정이고 원점 센서는 옮길 수 있습니다. 옮기면 검색 방향(ORG_DIR)과 물러나는 거리 25 mm, 검색 반대쪽 한도 30 mm 가
    맞는지 봅니다 (00_motion_common_pnf.py 와 02_raster_step_scan.py 두 곳에 있음). 범위는 실행할 때마다 새로 찾습니다.
  - 반복성: 지금까지 잰 행정의 차이는 x 37 pulse(0.019 mm), y 13 pulse(0.007 mm), z 43 pulse(0.022 mm) 이하.
    리미트가 켜진 뒤 정지까지 62 pulse(0.031 mm) 이하.
  - json 의 끝 위치(pulse)는 원점 센서 자리 = 0 기준입니다 (coordinate_frame = origin).
  - 02·99 는 01 의 기록을 쓰지 않습니다. 격자 크기·범위 탐색 거리는 제원으로 정하고, x·y 범위는 범위 탐색으로 다시 잽니다.
    01 을 하지 않아도 그대로 돕니다.
  - 01 로 잰 행정이 제원과 많이 다르면(리미트 센서를 옮기는 등) 확인한 뒤 STROKE_PULSE_REF 를 고칩니다. 01 이 그 차이를 보여 줍니다.

2.5 드라이브 파라미터 (세 축 모두 공장 기본값, RAM=ROM)
  최대 속도 #1 = 500000 pps, 가감속 #3·#4 = 100 ms, InPosition #23 = 0
  하드 리미트 정지 #12 = 0 (E-Stop), 센서 Low Active. S/W 리미트는 사실상 꺼짐
  원점 검색 (ROM, 세 축 같음): Origin 센서(#17 = 0), CW(#18 = 0), 5000 pps, 찾기 1000 pps, 50 ms
    -> GUI 로 원점 검색을 하면 z 도 CW(AUT 쪽)로 갑니다.
  - 코드가 RAM 에 쓰는 것은 두 가지뿐입니다. 그 밖의 파라미터는 바꾸지 않습니다.
      원점 검색 전 #14~#18 (01·02·99: x·z CCW, y CW, 3 mm/s, 찾기 0.5 mm/s, 50 ms, Origin 센서)
      움직이기 전 y 의 #25 = 1 (01·02·99, 2.1)
  - 드라이브 ROM 은 바꾸지 않습니다. 코드에도 ROM 에 쓰는 부분이 없습니다.
  - 이동의 가감속은 Ex 함수 옵션으로 이동마다 보냅니다.

2.6 측정 기준
  주파수 상한  Ka-band 40 GHz -> λ/2 = 3.747 mm (스캔 간격 상한), 위치 오차 목표 λ/100 ≈ 0.075 mm
  VNA          Rohde & Schwarz R&S ZNA (모델·IP 미정). LAN HiSLIP: TCPIP::<ZNA IP>::hislip0::INSTR (포트 4880)


3. 01_travel_range_test.py : 행정 측정 (사양 확인)
---------------------------------------------------
- 세 축을 동시에 움직여 리미트 ~ 리미트 길이를 잽니다. VNA 는 쓰지 않습니다. 처음에 y(yes) 한 번 받고 끝까지 자동입니다.
- 순서 (고른 축이 단계마다 함께 출발하고, 모두 끝나야 다음 단계로 갑니다)
  0. 사전 확인 (이동 없음): 연결, #0 = 8, #25 = 기준값, 두 리미트가 동시에 켜져 있지 않음. 계획·경고 출력 후 y 입력.
     y 의 #25 가 0 이면 y 입력 뒤 서보 ON 전에 RAM 에 1 을 씁니다 (2.1).
  1. 원점 검색 (x·z CCW, y CW, 3 mm/s, 찾기 0.5 mm/s). 파라미터 #14~#18 을 RAM 에만 씁니다.
     리미트 위에서 시작한 축은 먼저 25 mm 벗어나고, 원점 센서와 리미트 사이에서 시작해 리미트에서 멈춘 축은
     25 mm 물러나 한 번 더 찾습니다.
  2. 원점 센서가 가까운 리미트까지 2 mm/s (x·z -LIMIT, y +LIMIT). 약 20 mm 입니다.
  3. 반대쪽으로 20 mm/s 위치 이동. 거리 = 행정 제원(00_motion_common_pnf.STROKE_PULSE_REF) - 20 mm
     = x 461.9, y 467.6, z 277.0 mm. 가속·감속 300 ms.
  4. 2 mm/s 로 나머지(약 20 mm)를 반대쪽 리미트까지. 결과 출력과 axis_limits.json 저장 (잰 축만 덮어씀).
  5. 원점 센서 자리(위치 0)에서 축 가운데 쪽으로 3 mm 나온 곳까지 20 mm/s 로 가서 대기.
     센서 자리에 딱 맞춰 세우면 다음 원점 검색이 움직이지 않은 것으로 보여 실패할 수 있어 조금 비켜 둡니다.
- 걸리는 시간 (가짜 드라이브 기준): 가운데에서 시작 약 2 분 20 초, 원점 센서에서 가장 먼 끝에서 시작 약 3 분 40 초,
  앞 실행이 끝난 자리에서 시작 약 1 분 10 초.
- 결과 (화면, axis_limits.json): 양 끝 위치(pulse, 원점 센서 자리 = 0), 행정(pulse·mm), 제원(STROKE_PULSE_REF)·이전 측정과의 차이,
  리미트가 켜진 위치 범위와 정지까지 더 간 거리, 원점 센서 경계.
- 리미트에서는 드라이브가 E-Stop(#12 = 0)으로 멈추므로, 리미트에 닿을 수 있는 이동은 3 mm/s 이하입니다.
- 이상(예상과 다른 리미트, 탐색 상한까지 리미트 없음, 알람, 통신 실패, 시간 초과) 또는 Ctrl+C
  -> 고른 축 감속 정지(FAS_MoveStop). 저장하기 전이면 axis_limits.json 은 바꾸지 않습니다.
  FAS_EmergencyStop 은 감속 정지가 5 초 안에 확인되지 않을 때만 씁니다.
- 탐색 상한: 원점 검색과 가까운 리미트는 행정 제원 + 30 mm, 반대쪽 저속은 20 + 30 mm.
- 설정 (파일 맨 위): SLOW_MM_S 2 (상한 3), FAST_MM_S 20 (상한 50), SLOW_ZONE_MM 20 (10 ~ 100), PARK_MM 3 (1 ~ 10),
  SEARCH_EXTRA_MM 30, SLOW_ACCDEC_MS 100, FAST_ACCEL_MS 300, FAST_DECEL_MS 300.
  원점 검색 설정(ORG_*)은 00_motion_common_pnf.py 에 있습니다.
- 주의
  - 3 단계부터 z 는 AUT 쪽 끝까지 가고 그동안 x·y 도 움직입니다. AUT 를 떼었거나 부딪히지 않는지 먼저 확인하세요.
  - 실제 행정이 제원보다 20 mm 넘게 짧아지면 20 mm/s 로 반대쪽 리미트에 닿습니다.
    리미트 센서를 옮겼으면 00_motion_common_pnf.STROKE_PULSE_REF 를 먼저 고치세요.
  - 끝나면 y 는 위쪽(CCW 끝에서 약 464 mm)에 있습니다. 드라이브 전원을 끄면 내려올 수 있으니, y 브레이크가 잡는지 확인하기 전에는
    전원을 끄지 마세요. 02·99 도 같은 자리에서 끝납니다.


4. 02_raster_step_scan.py : xy 정사각형 격자 스캔
-----------------------------------------
- 격자: 행정 제원(00_motion_common_pnf.STROKE_PULSE_REF)으로 STEP_MM 간격으로 놓을 수 있는 가장 큰 정사각형의 크기를 정하고
  (양 끝 리미트에서 MARGIN_MM 안쪽, 짧은 축 x 가 크기를 정함), 중심은 이번 범위(리미트 사이)의 중점에 둡니다.
  3.7 mm 간격이면 125 x 125 = 15625 점, 한 변 458.8 mm, 중심 약 x 241.0 mm, y 243.8 mm (CCW 끝에서),
  예상 약 6 시간 (측정·범위 탐색 시간 제외).
- 좌표: 드라이브 원점 검색으로 잡은 위치 카운터. 각 축 -LIMIT 정지 위치가 좌표 0 입니다. 01 과 axis_limits.json 은 쓰지 않습니다.
- 범위 탐색 (실행할 때마다):
    1. z: 원점 검색 (CCW = AUT 에서 멀어지는 쪽, 3 mm/s) -> 2 mm/s 로 -LIMIT -> Z_SAFE_MM (25 mm)
    2. x·y 동시: 원점 검색 (x CCW, y CW, 3 mm/s, 찾기 0.5 mm/s) -> 2 mm/s 로 x -LIMIT·y +LIMIT
       -> 20 mm/s (가감속 300 ms) 위치 이동으로 반대쪽 리미트 20 mm 앞까지 (거리 = 행정 제원 - 20 mm)
       -> 2 mm/s 로 x +LIMIT·y -LIMIT. 잰 x·y 행정과 제원의 차이를 화면에 냅니다.
  원점 검색 파라미터(#14~#18)는 실행마다 RAM 에만 씁니다 (#19 오프셋·#20 원점 위치 값·#21 센서 논리는 0 인지 확인만).
  리미트 위에서 시작한 축은 먼저 25 mm 벗어나고 (원점 센서 구간 바깥까지), 원점 검색이 리미트에서 멈춘 축
  (원점 센서와 리미트 사이에서 시작)은 25 mm 물러난 뒤 원점을 못 찾은 축만 다시 찾습니다 (리미트에서 멈춘 것은 축마다 한 번).
  원점 검색이 검색 반대쪽으로 30 mm 넘게 가거나 (드라이브가 리미트에서 되돌아 센서를 못 찾는 경우, z 면 AUT 쪽)
  검색 반대쪽 리미트가 켜지면 (실제 회전 방향이 반대인 경우) 감속 정지하고 중단합니다.
  원점 검색은 축이 움직이는 것을 본 뒤에 켜진 원점 완료만 인정합니다.
  잰 x·y 행정이 제원보다 짧아 격자가 리미트 10 mm 안쪽에 들지 않으면 스캔 전에 중단합니다
  (STROKE_PULSE_REF 를 확인하라는 문구가 나옵니다).
  리미트에서는 드라이브가 #12 = 0 대로 E-Stop 으로 멈추므로 리미트에 닿을 수 있는 이동은 3 mm/s 이하입니다.
  예외로 20 mm/s 구간은 실제 행정이 제원보다 20 mm 넘게 짧아지면 20 mm/s 로 리미트에 닿습니다 (사용자가 받아들인 위험).
  탐색 상한(첫 리미트 탐색 행정 + 10 mm, 마지막 20 + 10 mm)을 넘어도 리미트가 없으면 감속 정지하고 중단합니다.
  범위 탐색 시간 (가짜 드라이브 기준): 앞 실행이 끝난 자리에서 시작 약 1 분, 가운데에서 약 3 분, 원점 센서에서 가장 먼 끝에서 약 5 분
  (원점 검색이 가장 김).
- 순서: 사전 확인(이동 없음) -> VNA 연결·측정 설정 읽기(USE_VNA, 이동 없음) -> y 입력
  -> y 의 #25 가 0 이면 RAM 에 1 쓰기 -> 서보 ON -> 범위 탐색
  -> x·y 동시에 첫 점으로 (20 mm/s, 300 ms) -> z 를 Z_POS_MM 으로
  -> 점마다 [이동 -> SETTLE_S 대기 -> 위치 확인 -> 측정 -> 기록]
  -> 원점 센서 자리에서 축 가운데 쪽으로 3 mm (PARK_MM) 나온 곳으로. z 를 먼저 물린 뒤 x·y 를 동시에 옮깁니다.
     (리미트에서 MARGIN_MM 안쪽까지만 갑니다)
  왼쪽 아래 점에서 x 방향으로 한 줄씩 지그재그(ㄹ)로 가며, 점 사이는 한 번에 한 축만 움직입니다.
  z 는 x·y 와 같이 움직이지 않고, x·y 가 스캔 밖에서 움직일 때 z 는 Z_SAFE_MM 에 있습니다.
- 측정: measure_at_point() 가 VNA 스윕 1 회를 하고 끝날 때까지 기다린 뒤 데이터를 읽습니다.
  모터가 멈추고 위치 확인이 끝난 뒤에만 스윕하고, 스윕이 끝나야 다음 이동을 합니다.
  VNA 는 vna = import_module("00_zna_common") 한 줄로 정해집니다. 주소·채널은 00_zna_common.py 맨 위에서 정합니다 (6 장).
  채널에서 읽을 수 있는 S-파라미터를 모두 저장합니다. S11, S12, S21, S22 중 하나라도 없으면 y 입력 전에 중단합니다.
- 사전 확인: #0, #25, 알람, 두 리미트가 동시에 켜져 있지 않음.
  USE_VNA 이면 VNA 설정·연결·S-파라미터·오류 큐와 디스크 공간도 확인합니다.
- 이상(리미트, 알람, 위치 오차, 통신 실패, VNA 오류·응답 없음) 또는 Ctrl+C -> 세 축 감속 정지 후 그 자리에 둡니다.
  다시 실행하면 z 원점 검색(AUT 에서 멀어지는 쪽)부터 합니다.
  통신: 드라이브 상태를 읽지 못하면 0.5 초(COMM_RETRY_S) 동안 다시 읽습니다
  (위치 이동은 드라이브가 목표에서 스스로 멈추므로 기다려도 됩니다). 그 안에 돌아오면 [알림] 을 출력하고 계속하고,
  계속 실패하면 정지합니다. 원점 검색과 리미트까지 가는 이동은 기다리지 않고 바로 정지합니다. 이동 명령이나 VNA 가 실패하면 다시 하지 않고 정지합니다.
  스윕 중에는 모터가 멈춰 있습니다. 스윕을 기다리는 중의 Ctrl+C 는 바로 먹고,
  데이터를 읽는 중이면 그 읽기가 끝난 뒤 먹습니다.
- 이어 하기: 중단되면 기록 이름이 출력됩니다 (예: scan_20270105_093000). 그 이름을 RESUME_FILE 에 넣고 다시 실행하면
  끝낸 점 다음부터 같은 csv·_sdata.npy·json 에 이어 저장합니다. 다 끝나면 RESUME_FILE 을 "" 로 돌려놓으세요.
  - 끝낸 점은 파일에서 찾습니다. 파이썬이 강제로 끝나 마지막 줄이 덜 적혔거나 측정 데이터가 비어 있으면 그 점부터 다시 잽니다.
  - 움직이기 전에 거부하는 경우: 이미 끝난 스캔, STEP_MM·MARGIN_MM·Z_POS_MM·USE_VNA 가 앞 기록과 다름,
    VNA 측정 설정(채널, S-파라미터, 주파수 점, IFBW, 전력, 스윕 횟수)이 다름.
  - 격자 중심이 앞 기록과 POS_TOL_MM 넘게 다르면 첫 점으로 가기 전에 중단합니다 (실행할 때마다 범위를 다시 찾으므로 조금 달라질 수 있음).
  - 멈춘 동안 생긴 VNA 드리프트나 케이블·AUT 의 움직임은 코드가 알 수 없습니다. 이어진 자리는 json 의 runs 에 남습니다.
- 설정 (파일 맨 위)
  STEP_MM 3.7         격자 간격 (x·y 같음)
  MARGIN_MM 10        리미트에서 띄우는 최소 거리
  Z_POS_MM 50         스캔할 때 z 위치 (AUT 에서 먼 끝에서 잰 mm, 사용자 지정 값)
  Z_SAFE_MM 25        x·y 가 스캔 밖에서 움직일 때 z 위치 (z 원점 센서 구간 바깥)
  PARK_MM 3           끝나면 세 축을 원점 센서 자리에서 축 가운데 쪽으로 이만큼 나온 곳에 둠 (1 ~ 10)
  STEP_SPEED_MM_S 5   점 사이 이동 속도 (가감속 100 ms)
  SETTLE_S 0.5        점에 멈춘 뒤 측정까지 기다리는 시간 (초)
  POS_TOL_MM 0.05     측정 직전 위치 오차 허용값
  USE_VNA True        True 면 점마다 VNA 측정, False 면 이동만
  DRY_RUN             True 면 연결·이동 없이 격자와 예상 시간만 출력 (VNA 설정 문제는 알림만)
  RESUME_FILE ""      "" 면 새 스캔, 중단된 스캔을 이어 하려면 그 기록 이름
  그 아래 고정값: 첫 점·대기 이동 20 mm/s·300 ms, z 5 mm/s, 리미트 탐색 2 mm/s, 원점 검색 3 / 0.5 mm/s·50 ms,
  고속 구간 20 mm/s·300 ms, 저속 구간 20 mm (20 ~ 100), 탐색 상한 여유 10 mm,
  원점 검색 전·다시 찾기 전 리미트에서 물러나기 BACKOFF_MM 25 mm, 원점 검색 반대쪽 이동 상한 ORG_BACK_MM 30 mm.
  리미트에 닿을 수 있는 속도는 3 mm/s 이하만 받습니다.
- 기록: scan_logs\scan_날짜_시각.csv
    k (점 번호), ix·iy (격자 번호), x_mm·y_mm (격자 중심 기준 mm), x/y/z_err_um (위치 오차 µm),
    meas_s (측정에 걸린 초), t_s (그 실행의 스캔 시작부터 경과 초)
  같은 이름의 .json: 설정, 격자 중심(CCW 끝에서 mm), 한 변, 점 수, 상태(running / done / aborted), 마지막으로 끝낸 점,
    runs (실행마다 하나. 이어 하면 늘어남): 시작한 점 start_k, 시각, 상태, 마지막으로 끝낸 점, 설정,
      범위(reference: 축마다 -LIMIT 정지 위치 ccw_end_pulse 와 행정 stroke_pulse),
    USE_VNA 이면 "vna": 모델(model)·모듈(module), 장비(*IDN?), 주소, 채널, S-파라미터 이름 params,
    주파수 범위·점 수, IFBW, 전력, 스윕 시간.
  USE_VNA 이면 추가로
    _sdata.npy    복소 S (complex128), 모양 [점 번호 k, S-파라미터, 주파수]. 측정하지 않은 점은 NaN.
                  점마다 쓰고 줄 끝마다 디스크에 내려씁니다. 15625 점 x S-파라미터 4 개 x 201 주파수면 약 200 MB.
    _freq_hz.npy  주파수 (Hz)
  읽기 예: s = numpy.load("..._sdata.npy", mmap_mode="r"); i = meta["vna"]["params"].index("S21"); s[k, i, :] 가 점 k 의 S21.


5. ..\00_Common\00_motion_common_pnf.py : 공용 설정·함수
----------------------------------------
- 설정: 축 IP(AXES), 보드 번호(BOARD_ID),
  환산(PULSE_PER_REV, LEAD_MM, PULSE_PER_MM), 행정 제원(STROKE_PULSE_REF),
  #25 기준값(EXPECTED_MOTIONDIR)과 RAM 에 써도 되는 축(MOTIONDIR_RAM_AXES = y), 정지·도착 판정 시간과 허용 오차.
- 함수: connect, check_resolution, read_param, read_all, clear_error_if_any, servo_on,
  read_all_retry (read_all 이 실패하면 COMM_RETRY_S 동안 다시 읽음. 모터가 멈춰 있을 때만 씀),
  motion_dir_ok (#25 확인. 다르면 y 만, 서보 OFF 일 때 RAM 에 기준값을 쓰고 읽어서 확인),
  stop_all (여러 축: 모든 축에 FAS_MoveStop 을 먼저 보내고 함께 정지 확인 -> 5 초 안에 안 멈춘 축만 FAS_EmergencyStop),
  safe_stop (한 축, 같은 방식), hold_ctrl_c (정지 처리 중 Ctrl+C 를 또 눌러도 처리가 끊기지 않게 함),
  origin_params·set_origin_params (원점 검색 파라미터 #14~#18 을 RAM 에만 쓰고 읽어서 확인. Method 0 원점 센서.
                                   #19 오프셋·#20 원점 위치 값·#21 센서 논리는 0 인지 확인만),
  run_group (한 축·여러 축에 vel_spec(리미트까지 속도 이동)·abs_spec(위치 이동)·org_spec(원점 검색)을 거의 동시에
             보내고 함께 봄. 한 축이라도 이상이면 그 축들을 모두 감속 정지하고 MotionAbort. quiet 이면 정상일 때 출력 없음.
             이상 처리로 세우는 중에 Ctrl+C 를 누르면 정지가 끝난 뒤 Ctrl+C 로 나감.
             상태 읽기 실패는 abs_spec 이동만 COMM_RETRY_S 동안 다시 읽고, vel_spec·org_spec 은 바로 정지),
  back_off_limits (리미트가 켜진 축을 반대쪽으로 정한 거리만큼 옮김. 두 리미트가 함께 켜져 있으면 중단),
  origin_search (고른 축을 동시에 원점 검색. 리미트 위의 축은 먼저 벗어나고, 리미트에서 멈춘 축은 물러나 한 번 더 찾음),
  find_limits (원점 검색 뒤 가까운 리미트 저속 -> 반대쪽 고속 -> 반대쪽 리미트 저속. 가까운 리미트로 갈 때 위치 카운터가
               예상과 반대로 바뀌면 고속 구간 전에 중단),
  near_end (원점 센서가 가까운 끝의 방향·리미트·카운터 부호),
  이동마다 보내는 가감속 옵션 motion_option·velocity_option.
  01·02·99 는 run_group 으로 움직입니다. origin_search·find_limits 와 그 설정(ORG_DIR, ORG_MM_S, ORG_SEARCH_MM_S,
  ORG_ACCDEC_MS, ORG_BACKOFF_MM, ORG_BACK_MM)은 01·99 가 쓰고, 02 는 같은 동작을 자기 파일에 갖고 있습니다.
  두 설정이 다르거나 99 와 02 의 동작이 달라지면 tests\test_99.py 가 실패합니다.
- 이동 완료 판정: MOTIONING 이 꺼지고, INPOSITION 이 켜지거나 2 초가 지난 뒤 목표와 50 pulse(0.025 mm) 이내.
  원점 검색은 움직이는 것(MOTIONING 또는 ORIGINRETURNING)을 본 뒤 둘 다 꺼지고 원점 완료(ORIGINRETOK)가 켜지면 완료,
  원점 완료 없이 검색 방향 리미트에서 멈추면 "리미트에서 멈춤" 입니다. 정지 확인도 두 비트가 모두 꺼져야 합니다.
- 리미트까지 가는 속도 이동과 원점 검색은 탐색 상한(max_travel)을 넘으면 감속 정지합니다.
  원점 검색은 원점 설정으로 위치 카운터가 바뀌므로 읽을 때마다의 이동을 더해 순 이동을 세고 (한 번에 2 mm 넘게
  바뀐 것은 빼고), 검색 반대쪽으로 max_back 을 넘거나 검색 반대쪽 리미트가 켜지면 감속 정지합니다.
- 라이브러리는 ..\00_Common\fastech\ 에서 불러옵니다. 없으면 ImportError 로 멈춥니다.


6. 00_zna_common.py : R&S ZNA 측정
-----------------------------------
- 설정 (파일 맨 위)
  ZNA_RESOURCE   TCPIP::<ZNA IP>::hislip0::INSTR   <ZNA IP> 를 채워야 연결합니다 (지금은 비어 있음)
  CHANNEL 1      스윕할 채널
  REQUIRED_PARAMS S11, S12, S21, S22   꼭 있어야 하는 S-파라미터. 하나라도 없으면 측정하지 않음
  TIMEOUT_MS 10000  VISA 타임아웃 (일반 명령·데이터 읽기). 스윕 완료 대기 한도 = max(이 값, 스윕 시간 x 스윕 수 x 2 + 5 초)
  DISPLAY_OFF True  측정 중 ZNA 화면 갱신을 끔 (매뉴얼: 측정이 빨라짐)
- 통신: R&S 공식 RsInstrument (PyVISA 위에서 동작) -> R&S VISA -> LAN HiSLIP.
  RsInstrument 가 *IDN? 으로 R&S 장비인지 확인하고, 명령마다 *STB? 로 오류 큐를 봐서 오류가 있으면 예외를 냅니다.
- 측정 조건(주파수, 점 수, IFBW, 전력, 교정, trace 와 S-파라미터)은 ZNA 앞 패널에서 맞춥니다.
  코드는 *RST 를 쓰지 않고 측정 설정을 바꾸지 않습니다. 읽어서 .json 에 기록만 합니다.
- S-파라미터: 채널에서 읽을 수 있는 것을 모두 저장합니다. ZNA 는 채널에 trace 로 만들어 둔 S-파라미터를 주고,
  full n-port 교정이 켜져 있으면 trace 가 없어도 교정한 포트의 S-파라미터를 모두 줍니다 (ZNA 설명서).
  교정 없이 재려면 ZNA 앞 패널에서 S11, S12, S21, S22 trace 를 모두 만들어 두세요. 코드가 trace 를 만들지는 않습니다.
  S12·S22 를 재려면 ZNA 가 포트 2 에서도 신호를 내보내야 하므로 S21 만 잴 때보다 스윕이 길어집니다.
  이 읽기 명령은 실제 ZNA 로 아직 확인하지 않았습니다.
- 평균(Average) 기능은 읽거나 지우지 않습니다. 켜 두면 앞 점의 스윕이 섞일 수 있는지 실제 장비로 확인하지 않았습니다.
- 연결할 때 (open): RsInstrument 가 viClear, *CLS, *IDN?, *ESE 1, *SRE 0 (상태 보고용)
  -> S-파라미터 목록 확인(CALC<Ch>:DATA:CALL:CAT?)
  -> INIT:CONT:ALL OFF(단일 스윕) -> FORM REAL,64 + FORM:BORD SWAP -> 주파수(CALC<Ch>:DATA:STIM?),
  스윕 시간·횟수, IFBW, 전력 읽기 -> SYST:DISP:UPD OFF -> 오류 큐 확인.
- 점마다 (sweep): "INIT<Ch>:IMM;*OPC" 를 보내고 상태 바이트를 짧은 간격으로 읽어 스윕이 끝날 때까지 기다림
  -> CALC<Ch>:DATA:CALL? SDAT 로 모든 S-파라미터를 한 번에 읽음 (실수·허수, 64-bit little endian 이진).
  오류·응답 없음·데이터 길이 이상이면 VnaError -> 02 가 세 축 감속 정지.
- 끝날 때 (close): device clear, SYST:DISP:UPD ON, FORM ASC, INIT:CONT:ALL ON, 로컬 전환, 연결 닫기
  (연속 스윕·화면 켬으로 둠. 활성 trace 는 채널의 첫 trace 로 남고, 바이트 순서도 되돌리지 않음).
- 단독 실행 (00_zna_common.py): 모터 없이 연결 -> 설정 출력 -> 스윕 1 회 -> 처음·가운데·끝 주파수의 dB·위상 출력.
- 스캔 중에는 R&S VISA Tester 등 다른 프로그램을 ZNA 에 연결하지 마세요 (명령이 섞임).
- 다른 VNA 로 바꿀 때: 02 는 VNA 모듈의 아래 이름만 씁니다. 같은 이름을 갖춘 새 모듈(예: 다른 회사 VNA 용)을 만들고
  02_raster_step_scan.py 의 vna = import_module("00_zna_common") 한 줄에서 모듈 이름만 바꿉니다.
    NAME (장비 이름 문자열), VnaError (예외), check_settings() (연결 없이 찾은 문제 목록),
    Vna().open() -> info dict (resource, idn, channel, params ["S11", ...], n_freq, freq_start_hz, freq_stop_hz,
                               if_bw_hz, power_dbm, sweep_time_s, sweep_count, timeout_ms, freq_hz),
    Vna().sweep() -> complex128 배열 [S-파라미터, 주파수], Vna().close(), print_info(info).


7. 99_raster_step_scan_test.py : 스캔 이동 시험 (VNA 없음)
--------------------------------------------------
- 이동이 원활한지 보는 시험입니다. 동작 방식은 02 와 같고, 다른 것은 VNA 를 쓰지 않는 것과 점 수가 적은 격자를 도는 것입니다.
  02_raster_step_scan.py 를 불러오지 않고 이 파일과 00_motion_common_pnf.py 만으로 실행됩니다. 그래서 속도·가감속·대기 시간·z 위치 같은
  스캔 설정이 이 파일에도 따로 있습니다. 02 의 설정을 바꾸면 이 파일의 [스캔 설정] 도 같은 값으로 바꾸세요.
  값이 다르거나 같은 격자에서 드라이브에 보내는 명령이 02 와 다르면 tests\test_99.py 가 실패합니다.
  결과는 화면에만 나오고 파일은 만들지 않습니다.
- 02 처럼 작은 격자 동안 z 가 Z_POS_MM (AUT 쪽)에 있습니다. 실행 전에 AUT 와의 거리를 확인하세요.
- 순서: 사전 확인(02 와 같음) -> y 입력 -> y 의 #25 가 0 이면 RAM 에 1 쓰기 -> 서보 ON -> 범위 탐색 (02 와 같음)
  -> x·y 를 동시에 작은 격자 첫 점으로 (20 mm/s) -> z 를 Z_POS_MM 으로
  -> 격자 중심에 TEST_N x TEST_N 작은 격자를 TEST_STEP_MM 간격, 02 와 같은 속도·지그재그로 돌며 점마다 위치 확인
     (점 사이는 한 축씩)
  -> 02 와 같은 대기 위치로 (원점 센서 자리에서 3 mm 안쪽, z 먼저).
- 결과: 점마다 x·y·z 위치 오차(µm)와 걸린 시간, 축별 최대·평균·RMS 오차, 점당 평균 시간.
  TEST_STEP_MM = None (02 와 같은 간격)일 때만 02 전체 스캔(15625 점)의 이동 시간 환산도 출력합니다.
- 설정 (파일 맨 위)
  TEST_N 5            작은 격자 한 변 점 수 (2 ~ 21)
  TEST_STEP_MM 30     작은 격자 간격 (mm). None = STEP_MM (02 와 같은 간격)
  DRY_RUN False       True = 연결·이동 없이 계획과 예상 시간만 출력
- 지금 설정이면 5 x 5 = 25 점, 한 변 120 mm, 작은 격자 약 2 분 40 초
  (범위 탐색, 첫 점·대기 위치로 가는 이동 제외).
- 이상(리미트, 알람, 위치 오차, 통신 실패) 또는 Ctrl+C -> 세 축 감속 정지 후 그 자리에 두고, 그때까지의 결과를 출력합니다.
  다시 실행하면 z 원점 검색(AUT 에서 멀어지는 쪽)부터 합니다.


8. 실행 (PowerShell)
--------------------
  (저장소의 01_PNF 폴더에서)
  ..\.venv\Scripts\python.exe ..\00_Common\00_zna_common.py  (ZNA 만 시험, 모터 이동 없음)
  ..\.venv\Scripts\python.exe 01_travel_range_test.py        (사양 확인: 행정, 세 축 동시)
  ..\.venv\Scripts\python.exe 01_travel_range_test.py x y    (사양 확인, 고른 축만. x / y / z 또는 IP 끝자리)
  ..\.venv\Scripts\python.exe 02_raster_step_scan.py         (xy 스캔)
  ..\.venv\Scripts\python.exe 99_raster_step_scan_test.py    (스캔 이동 시험, VNA 없음)

- 모터 없이 하는 시험은 tests 폴더에 있습니다 (가짜 드라이브·가짜 ZNA, 모터·ZNA 에 연결하지 않음).
  코드를 고친 뒤 같은 01_PNF 폴더에서 돌립니다. test_motion.py 는 2 ~ 4 분, 나머지는 각각 1 분 안팎이고, 끝에 "N/N passed" 가 나오면 통과입니다.
    ..\.venv\Scripts\python.exe -X utf8 tests\test_motion.py    (02 범위 탐색·전원 껐다 켜기·이동·중단·이어 하기·사전 확인,
                                                               --full 이면 15625 점 전체도)
    ..\.venv\Scripts\python.exe -X utf8 tests\test_99.py        (99_raster_step_scan_test, 02 와 설정·동작이 같은지)
    ..\.venv\Scripts\python.exe -X utf8 tests\test_stop.py      (01 의 순서·끝 위치, 01·02·99 의 안전 확인·중단 처리, 두 번째 Ctrl+C,
                                                               리미트에서 멈추지 않는 축)
    ..\.venv\Scripts\python.exe -X utf8 tests\test_zna.py       (00_zna_common·02 의 VNA 부분)
  fake_drive.py 는 실제 FAS 함수를 모두 막은 뒤 드라이브 세 대를 흉내 냅니다 (가상 시계라 기다리지 않음).
- 터미널에서 그냥 "python" 이라고 치면 Anaconda 가 돌아 RsInstrument 가 없습니다. 위처럼 .venv 의 python.exe 를 씁니다.
- VS Code: 저장소 맨 위 폴더(AIML_measurement)를 엽니다. 그 폴더의 .vscode\settings.json 이 공용 .venv 를 기본 인터프리터로 지정합니다.
  01_PNF 폴더만 열면 이 설정이 적용되지 않습니다.
  이미 다른 파이썬을 골라 둔 상태면 Ctrl+Shift+P -> "Python: Select Interpreter" -> .venv 를 고릅니다.
  오른쪽 아래 상태 표시줄에 3.14 (.venv) 가 보이면 실행 버튼도 .venv 로 돕니다.

- PNF 허브가 연결된 것을 확인하고 실행하세요. 두 시스템의 드라이브 IP 가 겹쳐서 (.2~.4) 다른 허브가 연결돼 있어도
  연결이 되고, 사전 확인으로는 구별되지 않습니다.
- 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두고 실행하세요. 멈출 때는 터미널에서 Ctrl+C (감속 정지).
  세 축 모두에 정지 명령이 먼저 가고, 정지를 확인하는 동안 Ctrl+C 를 또 눌러도 정지 처리는 끊기지 않습니다.
  VS Code 디버그 정지 버튼은 감속 정지를 보내지 못할 수 있습니다.
- 같은 드라이브에 MainGUIPlusE 등 다른 프로그램이 동시에 접속하면 통신이 충돌합니다. 하나씩 쓰세요.
- 연결을 끊어도 위치·서보 상태·원점 완료·RAM 파라미터는 드라이브에 남습니다. 전원을 껐다 켜면 위치 0, 원점 미확인,
  RAM = ROM 으로 돌아갑니다. 01·02·99 는 실행할 때마다 원점 검색부터 하므로 어느 쪽이든 그대로 실행하면 됩니다.
