# AIML_measurement

연구실 안테나·전파 측정 시스템 두 개의 제어 코드를 둔다. 두 시스템은 파이썬 환경, FASTECH 래퍼, VNA 모듈을 함께 쓴다.

- `01_PNF` : 평면 근접장(Planar Near-Field) 안테나 측정. 3축 스캐너.
- `02_FSM` : 자유공간 측정(Free-Space Measurement). 모터 5 개.

시스템별 하드웨어·코드·안전 규칙은 각 폴더의 CLAUDE.md 에 있다. 그 시스템의 코드를 고치거나 실행하기 전에 읽는다.

**사용자에게 하는 모든 답변·진행 메시지·요약·질문은 한국어로 쓴다.** 코드 식별자·명령어·경로는 원문 그대로 둔다.

**CLAUDE.md, README, 코드 주석에는 현재 상태만 적는다.** 코드·값이 바뀌면 해당 내용을 고쳐 쓰고,
변경 이력(날짜, 이전 값, 이름 변경, 지운 파일)은 남기지 않는다. 사용자가 따로 요청할 때까지 이 방식을 따른다.

## 폴더

```
.venv/                   두 시스템 공용 가상환경 (저장소에는 올리지 않음)
requirements.txt         .venv 패키지 버전 목록
.vscode/settings.json    VS Code 기본 인터프리터 = .venv (01_PNF, 02_FSM 에도 하나씩 있음)
00_Common/               두 시스템이 똑같이 쓰는 파일만 둔다
  fastech/               FASTECH 래퍼와 DLL 6 개 (EziMOTIONPlusE.dll, FAS_EziMOTIONPlusE*.py 2 개, MOTION_DEFINE.py,
                         MOTION_EziSERVO2_DEFINE.py, ReturnCodes_Define.py). 두 00_motion_common 이 여기서 불러온다.
                         저장소에는 README.md 만 올린다.
  00_zna_common.py       R&S ZNA 용 VNA 모듈 (R&S 공식 RsInstrument, LAN HiSLIP, SelectVisa='rs').
                         설정: ZNA_RESOURCE (IP 자리 비어 있음, 채워야 연결), CHANNEL, TRACES. *RST 를 쓰지 않고
                         측정 설정도 바꾸지 않는다 (측정 조건은 ZNA 앞 패널에서). 바꾸는 것은 단일 스윕·전송 형식·화면 갱신뿐이고
                         close() 에서 되돌린다. 스윕은 write_str_with_opc("INIT<Ch>:IMM") (STB 폴링, 기다리는 중 Ctrl+C 가 먹음).
                         RsInstrument 가 *IDN? 으로 R&S 장비인지 보고, 명령마다 *STB? 로 오류 큐를 확인한다.
                         단독 실행하면 모터 없이 ZNA 만 시험한다.
00_VNA/                  ZNA 설명서 PDF (저장소에는 올리지 않음)
01_PNF/                  PNF 코드 (01_Modified), 시험 (tests), FASTECH 예제 원본 (00_Origin, 저장소에는 올리지 않음)
02_FSM/                  FSM 코드 (00_motion_common.py, 00_Test, 01_Measure), 시험 (tests)
```

- **00_motion_common.py 는 시스템마다 따로 있고 내용이 다르다** (축, IP, 환산, 행정 제원, 이동 함수). 이름이 같고 두 시스템의
  드라이브 IP 가 겹치므로(192.168.0.2~.4) 다른 시스템 폴더의 것을 불러오지 않는다. 환산값도 달라 이동 거리가 틀어진다.
  양쪽에 같은 함수가 있으므로, 한쪽에서 고친 버그가 다른 쪽에도 있는지 확인한다.
- 00_Common 을 고치면 두 시스템의 시험을 모두 돌린다.
- 두 시스템의 모터 허브는 동시에 쓰지 않는다 (사용자 결정).

## Python·VISA

Python 은 저장소 맨 위의 공용 가상환경 `.venv\Scripts\python.exe` 를 쓴다 (기반 Python 3.14.0 64-bit `AppData\Local\Programs\Python\Python314`).
들어 있는 것: RsInstrument 1.132.0, PyVISA 1.16.2, numpy 2.5.5, typing_extensions, defusedxml (requirements.txt).
모터 코드는 표준 ctypes 만 써서 다른 64-bit 파이썬으로도 돌지만, VNA 측정은 .venv 로만 된다.
이 PC 의 다른 파이썬 두 개(Anaconda 3.13 = 터미널의 `python`, Python 3.14 본체)에는 RsInstrument·pyvisa 가 없고,
Python 3.14 본체에는 numpy 도 없다. 패키지는 .venv 에만 설치한다.

VISA: 이 PC 에는 R&S VISA 7.2.6 과 IVI VISA Shared Components 7.2 (`visa32.dll`·`visa64.dll` 라우터)가 설치되어 있고, NI·Keysight VISA 는 없다.
설명서는 `C:\Program Files (x86)\Rohde-Schwarz\RsVisa\VisaManual.pdf`, 도구는 시작 메뉴 "R&S VISA" (Tester 64bit, Configure, Trace Tool).
.venv 에서 RsInstrument 의 SelectVisa='rs' 는 `c:\Windows\system32\RsVisa32.dll` (R&S VISA 7.2.6) 을,
pyvisa 의 기본 ResourceManager() 는 `C:\WINDOWS\system32\visa32.dll` (64-bit IVI 라우터)을 불러온다 (연결 없이 확인).

## VNA (두 시스템 공용)

- VNA 는 Rohde & Schwarz R&S ZNA 다. 정확한 모델(주파수 범위·포트 수), 펌웨어 버전, LAN 주소, 트리거 방식은 모른다 (추측해서 채우지 말 것).
  Ka-band 40 GHz 를 재려면 40 GHz 이상 모델이어야 한다 (제품 페이지 기준 ZNA43·50·67·67EXT 는 되고 ZNA26(26.5 GHz)은 안 된다).
  ZNA 온라인 매뉴얼(V42, FW 3.30 이상)에 나온 LAN 원격 제어는 RSIB·VXI-11·HiSLIP 이다 (raw socket 은 나오지 않음).
  HiSLIP 주소는 `TCPIP::<ZNA IP>::hislip0` 이고, 연결이 안 되면 ZNA 의 Windows 에서 포트 4880 을 연다.
  뒷면 Trigger In A(BNC, TTL)와 User Port(25핀)가 있다.

## FASTECH API 주의

- 조그(`FAS_MoveVelocity`)는 CW=1/CCW=0, 원점 방향 파라미터(ORGDIR)는 CW=0/CCW=1 이다. 값이 반대다.
- 이동 완료 판정은 `FFLAG_MOTIONING` 꺼짐 + `FFLAG_INPOSITION` 켜짐 이다 (공식 예제 07).
- 연결을 끊어도 위치·서보 상태·RAM 파라미터는 드라이브에 남는다. 전원을 껐다 켜야 위치 0, 원점 미확인, RAM=ROM 으로 돌아간다.
- 같은 드라이브에 MainGUIPlusE 와 스크립트가 동시에 접속하면 통신이 충돌한다. 하나씩 쓴다.

## 공통 안전 규칙

- **모터를 움직이는 코드는 사용자가 명시적으로 요청할 때만 실행한다.** 장비 앞에 사람이 있는지 Claude 는 알 수 없다.
  연결 확인이나 파라미터·상태 읽기처럼 이동이 없는 작업은 실행해도 된다.
- **모터를 움직이거나 파라미터를 쓰는 코드를 실행하기 전에 어느 허브(PNF/FSM)가 연결돼 있는지 사용자에게 확인하고,
  그 시스템 폴더의 코드만 실행한다.** 두 시스템의 드라이브 IP(.2~.4)가 겹치고, 사전 확인(#0·#25)으로는 구별되지 않는다.
- **모든 이동은 감속 정지(slow stop)를 기본으로 설계한다** (사용자 지시: E-Stop 은 장치 수명에 나쁘다).
  정지는 `FAS_MoveStop`, 이동은 가감속 프로파일로 한다. `FAS_EmergencyStop` 은 감속 정지가 시간 안에 확인되지 않을 때의 마지막 수단이다.
  리미트에는 빠른 속도로 닿지 않게 하고, 끝 근처에서는 저속으로 접근한다.
- 이동 코드에는 Ctrl+C·예외 시 정지(`FAS_MoveStop` → 확인 → 필요시 `FAS_EmergencyStop`)를 넣는다.
  여러 축은 (시스템별) 00_motion_common.stop_all 로 세운다: 모든 축에 `FAS_MoveStop` 을 먼저 보내고 함께 확인하며,
  정지 처리 중에는 Ctrl+C 를 또 눌러도 끊기지 않는다 (hold_ctrl_c). 한 축은 safe_stop (같은 방식).
- Set Origin(방법 4)은 쓰지 않는다. 현재 위치를 원점으로 선언하고 Org Ret OK 까지 켜서, 원점이 확인된 것처럼 보이게 만든다.
- 원점 검색 코드를 만들 때 FASTECH 예제의 기본값(Limit 원점, 빠른 속도)을 그대로 쓰지 않는다.
- 드라이브 파라미터를 RAM 에 쓰는 코드는 사용자에게 먼저 묻는다. 이미 승인된 것은 시스템별 CLAUDE.md 에 있다.
- 드라이브 ROM 은 PNF 에서는 쓰지도, 쓰자고 권하지도 않는다 (사용자 결정, `01_PNF\CLAUDE.md`). FSM 에서는 사용자에게 먼저 묻는다.

## GitHub (공개 저장소)

- 누구나 볼 수 있다. `.gitignore` 로 뺀 것을 강제로 올리지 않는다: FASTECH 래퍼·DLL·예제 원본(재배포 허락을 확인하지 못함),
  R&S 설명서 PDF, `.venv`, 장비 상태 기록(scan_range.json, fsm_state.json), 스캔·측정 데이터.
  한 번 올린 파일은 지워도 기록에 남는다.
- 장비 상태 기록을 올리지 않는 것은 안전 때문이기도 하다. 예전 좌표 기록이 되살아나면 지금 위치와 맞지 않는다.
- axis_limits.json 은 행정을 잰 결과라 올린다 (PNF 의 것은 시험이 읽는다).
- 비밀번호·토큰·개인 이메일·PC 사용자 경로·실제 시편 이름을 파일에 적지 않는다. 이런 메모는 `CLAUDE.local.md` 에 둔다 (저장소에 올리지 않음). 커밋 이메일은 이 저장소 설정의 GitHub noreply 주소를 쓴다.
- 커밋과 push 는 사용자가 요청할 때만 한다.

## 참고 자료

- 연구 자료(시스템 구성·도면, FASTECH 프로그램·예제)가 있는 Measurements 폴더의 위치는 `CLAUDE.local.md` 에 적는다.
