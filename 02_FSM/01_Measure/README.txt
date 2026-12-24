01_Measure : FSM 실제 측정 코드
==============================

안테나 초점 설정(M1·M2)부터 TE·TM 편파(M3·M4), 입사각(M5)별 측정과 저장까지 하나로 묶은 코드입니다.
VNA 는 PNF 와 같은 R&S ZNA 이고, 측정 코드는 vna = import_module("00_zna_common") 한 줄로 VNA 모듈을 정합니다.

1. 파일
-------
  01_fsm_measure.py      통합 측정. 실행하는 파일은 이것 하나입니다.
  00_antenna_db.py       안테나 제원 모음 (대역마다 한 줄). 측정할 때는 이름만 고릅니다.
  00_data_files.py       데이터 폴더 구성과 파일 형식 (이전 측정 데이터와 같음)
  ..\00_motion_common.py 모터 공용 설정·함수 (00_Test 와 함께 씀. 설명은 00_Test\README.txt 3 장)
  ..\..\00_Common\       FASTECH 파이썬 래퍼와 DLL (fastech), R&S ZNA 모듈 (00_zna_common.py). PNF 와 함께 씀
  fsm_state.json         위치 기록 (실행하면 생김. 장착한 안테나, 0도 위치, 축마다 있어야 할 위치, 먼 쪽 리미트 위치)

2. 측정 전에 채워야 할 값
-------------------------
통합 측정은 비어 있는 값(None)이 하나라도 있으면 목록을 보여 주고 연결하지 않습니다. 추측한 값을 넣지 마세요.
focus 실행은 M3~M5 의 값이 비어 있으면 M1·M2 만 연결해서 돕니다.

  00_antenna_db.py
    focal_mm             렌즈 앞면 ~ 초점 거리 (mm)
    length_mm            혼 장착면 ~ 렌즈 앞면 길이 (mm)
    freq_ghz             비어 있어도 됩니다. (시작, 끝) GHz 를 넣으면 VNA 주파수와 비교해서, 겹치지 않으면 멈추고
                         일부만 벗어나면 알립니다.
    (lens_diameter_mm, spot_mm, gain_dbi 는 비어 있어도 됩니다. 측정 기록에 함께 남습니다)
  ..\00_motion_common.py
    PULSE_PER_UNIT       M3·M4·M5 의 pulse/deg. 비어 있음 (M1·M2 는 1000 pulse/mm)
                         00_Test 의 01_range_test_m3m4, 01_range_test_m5 로 잽니다.
  01_fsm_measure.py 맨 위
    OUTER_LIMIT          M1·M2 마다 시편에서 먼 쪽이 +LIMIT("+") 인지 -LIMIT("-") 인지
    OUTER_DIST_MM        그 리미트에서 멈췄을 때 혼 장착면 ~ 시편 중심(M5 회전축) 거리 (mm)
                         먼 쪽이 -LIMIT 이면 01_range_test_m1m2 가 끝난 자리는 리미트에서 5 mm 안쪽이므로,
                         거기서 잰 거리에 5 mm 를 더합니다.
    HOLDER_HALF_WIDTH_MM 시편·홀더의 회전축 ~ 옆 끝 거리 (mm)
    HOLDER_HALF_DEPTH_MM 시편·홀더의 회전축 ~ 앞(또는 뒤) 면 거리 (mm, 큰 쪽)
    ANGLE_SIGN           M3·M4·M5 가 + 각도로 돌 때 위치 카운터가 늘면 +1, 줄면 -1
                         + 각도: M3·M4 는 왼쪽 혼 뒤에서 오른쪽 혼을 볼 때 시계 방향 (두 혼이 같은 쪽으로 돎),
                                 M5 는 위에서 볼 때 시계 방향
                         00_Test 결과가 "CW(+pulse) = 시계" 이면 M3 -1, M4 +1, M5 +1
                                        "CW(+pulse) = 반시계" 이면 M3 +1, M4 -1, M5 -1
                         (00_Test 는 혼마다 시편 쪽에서 본 방향을 알려 주므로 M3 만 부호가 반대가 됩니다)
    ROT_RANGE_DEG        0도에서 + 쪽으로 리미트·케이블·구조물에 걸리지 않고 돌 수 있음을 확인한 각도
                         M3·M4 는 90 이상, M5 는 요청 각도 이상이어야 측정합니다.
    ROT_DEG_S            M3·M4·M5 회전 속도 (deg/s, 30 이하)
  VNA 연계 (USE_VNA = True 로 쓸 때)
    ..\..\00_Common\00_zna_common.py 의 ZNA_RESOURCE, CHANNEL, TRACES (PNF 와 함께 쓰는 설정). TRACES 에 이름을 적은 trace 만 읽어 저장합니다.
    S21 은 꼭 있어야 합니다. S11·S12·S22 도 저장하려면 그 trace 이름을 TRACES 에 적으세요.

3. 실행 (PowerShell)
--------------------
  (저장소의 02_FSM\01_Measure 폴더에서)
  ..\..\.venv\Scripts\python.exe 01_fsm_measure.py              (통합 측정)
  ..\..\.venv\Scripts\python.exe 01_fsm_measure.py focus        (안테나 초점 설정만. 늘 다시 맞춤)
  ..\..\.venv\Scripts\python.exe 00_antenna_db.py               (안테나 제원 표)
  ..\..\.venv\Scripts\python.exe ..\00_motion_common.py         (다섯 축 연결·정보 확인, 이동 없음)
  ..\..\.venv\Scripts\python.exe ..\..\00_Common\00_zna_common.py  (ZNA 만 시험)
  모터 없이 코드 시험 (02_FSM 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_fsm_measure.py

- FSM 허브가 연결된 것을 확인하고 실행하세요. 두 시스템의 드라이브 IP 가 겹쳐서 (.2~.4) 다른 허브가 연결돼 있어도
  연결이 되고, 사전 확인으로는 구별되지 않습니다.
- 안테나, 저장 위치, 시편 이름, 대상, 요청 각도, 간격을 차례로 묻습니다. Enter 는 파일 맨 위 [측정 설정] 의 값입니다.
- DRY_RUN = True 면 빈 값이 있어도 계획(폴더·순서)과 채워야 할 값을 볼 수 있습니다. 연결하지 않습니다.
- USE_VNA = False 면 이동만 하고 파일을 만들지 않습니다.
- focus 는 M3~M5 의 값이 다 있으면 다섯 축을 연결하고 M5, M3·M4 를 0도로 돌립니다. 비어 있으면 M1·M2 만 움직이고
  혼 방향과 시편 각도를 사용자에게 묻습니다.

4. 측정 순서
------------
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

5. 데이터
---------
  <저장 위치>\<시편><편파>\<대역>\<각도>\<대상>\       예: SAMPLE1TE\Kaband\15\FSS\
    Freq_FSS.mat (freq_data, Hz), S21_MagdB_FSS.mat (S21_mag_dB_data, dB), S21_Phase_FSS.mat (S21_phase_data, deg)
    S11·S12·S22 도 같은 방식. Freq_FSS.txt, S21_MagdB_FSS.txt, S21_Phase_FSS.txt 는 쉼표로 나눈 한 줄.
  <저장 위치>\<시편>_log\fsm_날짜_시각.json             설정, 안테나 제원, VNA 설정, 점마다 위치 오차
- 이전 측정 데이터와 폴더·파일·변수 이름이 같아 그 MATLAB 코드로 읽을 수 있습니다.
  파일 이름 끝의 _FSS 는 Air·PEC 폴더에서도 붙습니다. RIS 시편도 FSS 폴더에 저장합니다.

6. 00_Common\00_zna_common.py
-----------------------------
- 설정 (파일 맨 위): ZNA_RESOURCE (TCPIP::<ZNA IP>::hislip0::INSTR, <ZNA IP> 를 채워야 연결), CHANNEL, TRACES,
  TIMEOUT_MS, DISPLAY_OFF.
- 측정 조건(주파수, 점 수, IFBW, 전력, 교정, trace)은 ZNA 앞 패널에서 맞춥니다. 코드는 *RST 를 쓰지 않고 측정 설정을 바꾸지 않습니다.
  바꾸는 것은 단일 스윕 모드·데이터 형식·화면 갱신뿐이고 close() 에서 되돌립니다.
- ZNA 의 평균(Average) 기능은 읽거나 지우지 않습니다. 켜 두면 앞 자세의 스윕이 섞일 수 있는지 실제 장비로 확인하지 않았습니다.
- 공통 이름: NAME, VnaError, check_settings(), Vna().open() -> info dict, Vna().sweep() -> complex128 [trace, 주파수],
  Vna().close(), print_info(info).
