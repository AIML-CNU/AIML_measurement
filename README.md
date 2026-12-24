# AIML_measurement

연구실 안테나·전파 측정 시스템 두 개의 제어 코드입니다. Windows 와 64-bit Python 에서 돕니다.

| 폴더 | 시스템 | 구성 |
|---|---|---|
| [01_PNF](01_PNF) | 평면 근접장(PNF) 안테나 측정 | 3축 스캐너 (x, y, z), xy 격자 스캔 |
| [02_FSM](02_FSM) | 자유공간 측정(FSM) | 모터 5 개 (M1~M5), 편파·입사각별 S-파라미터 측정 |
| [00_Common](00_Common) | 공용 | FASTECH 라이브러리 자리, R&S ZNA 모듈 |

모터는 FASTECH Ezi-SERVO2 Plus-E (Ethernet), VNA 는 Rohde & Schwarz ZNA (LAN, HiSLIP) 입니다.

## 주의

**이 코드는 실제 모터를 움직입니다.** 축 IP, pulse 환산, 행정, 속도, 회전 방향이 이 연구실 장비에 맞춰져 있습니다.
다른 장비에서는 그대로 실행하지 마세요. 두 시스템의 드라이브 IP 가 겹치므로, 연결된 시스템의 폴더에 있는 코드만 실행합니다.
실행할 때는 하드웨어 E-STOP 을 손에 두고, 멈출 때는 터미널에서 Ctrl+C 를 누릅니다 (감속 정지).

## 설치 (PowerShell, 저장소 맨 위 폴더에서)

Python 3.14 64-bit 가 필요합니다 (numpy 2.5.5 때문에 최소 3.12). 다른 위치에 설치했으면 첫 줄의 `python.exe` 경로를 바꾸세요.

```powershell
& "$env:LOCALAPPDATA\Programs\Python\Python314\python.exe" -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

저장소에 들어 있지 않아 따로 준비할 것:

- FASTECH 파이썬 래퍼와 DLL: [00_Common/fastech/README.md](00_Common/fastech/README.md)
- R&S VISA (VNA 측정에 필요, Rohde & Schwarz 에서 설치)
- ZNA 설명서: ZNA User Manual, ZNA Specifications (Rohde & Schwarz)

## 실행

- PNF: [01_PNF/01_Modified/README.txt](01_PNF/01_Modified/README.txt)
- FSM 점검: [02_FSM/00_Test/README.txt](02_FSM/00_Test/README.txt), 측정: [02_FSM/01_Measure/README.txt](02_FSM/01_Measure/README.txt)

## 모터 없이 하는 시험

가짜 드라이브로 돌리므로 장비에 연결하지 않습니다. FASTECH 파일은 있어야 합니다.

```powershell
cd 01_PNF
..\.venv\Scripts\python.exe -X utf8 tests\test_motion.py
..\.venv\Scripts\python.exe -X utf8 tests\test_99.py
..\.venv\Scripts\python.exe -X utf8 tests\test_stop.py
..\.venv\Scripts\python.exe -X utf8 tests\test_zna.py
cd ..\02_FSM
..\.venv\Scripts\python.exe -X utf8 tests\test_fsm_measure.py
```
