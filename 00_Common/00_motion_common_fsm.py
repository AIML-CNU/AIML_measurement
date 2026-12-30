# -*- coding: utf-8 -*-
#####################################################################
# 00_motion_common_fsm.py  (FSM 공용 모듈)
#
# FSM(자유공간 측정) 모터 5 축을 다루는 공용 설정(시스템 제원)·기본 동작 함수 모음입니다 (FASTECH 예제 기반,
# PNF 의 00_motion_common_pnf.py 와 같은 구조). 02_FSM 의 01_range_test_*(점검·행정 확인)와 02_fsm_measure(측정)가 씁니다.
# 이름이 숫자로 시작해 import 문으로는 못 부릅니다. 쓰는 쪽은 importlib.import_module("00_motion_common_fsm") 로 부릅니다.
# 이 파일만 실행하면 (python 00_motion_common_fsm.py [M1 M3 ...]) 모터를 움직이지 않고 연결·드라이브 정보·상태만 읽습니다.
#
# [축]  M1 좌측 리니어, M2 우측 리니어 (혼-시편 거리, 리드 10 mm)
#       M3 좌측 혼 회전, M4 우측 혼 회전 (편파), M5 중앙 시편 회전 (입사각)
#       위치 단위는 pulse 이고, 표시·속도 단위는 리니어 mm, 회전 deg 입니다 (UNIT).
#
# [제원이 비어 있으면 움직이지 않음]
#   PULSE_PER_UNIT(축마다 pulse/mm 또는 pulse/deg)이 None 인 축은 속도·거리를 pulse 로 바꿀 수 없어
#   이동 함수가 ScaleMissing 을 내고 명령을 보내지 않습니다. 사용자에게 받은 값만 채웁니다 (추측해서 채우지 않음).
#   check_drive() 는 환산값이 있는지, #0(분해능)·#25(회전 방향)가 EXPECTED_* 와 같은지 봅니다.
#
# [이동 함수]
#   - move_abs: 한 축 위치 이동.
#   - run_group: 여러 축에 이동(위치 이동 abs_spec / 리미트까지 속도 이동 vel_spec)을 거의 동시에 보내고 함께 본다.
#     한 축이라도 이상이면 그 축들을 모두 감속 정지하고 MotionAbort.
#   - find_minus_limits: 여러 축을 동시에 -LIMIT(CCW 끝)까지 보내 멈춘 위치를 돌려준다 (그 실행의 좌표 기준).
#     LIMIT_SPEED_MAX 가 None 인 축이나 그보다 빠른 속도는 거부한다.
#
# [이동·정지 원칙] (PNF 와 같음)
#   - 이동은 모두 가감속 프로파일로 합니다. 가감속 시간은 Ex 함수 옵션으로
#     이동 명령마다 보내고, 드라이브 파라미터(#3, #4, #8)는 바꾸지 않습니다.
#   - 코드가 세울 때는 FAS_MoveStop(감속 정지)을 씁니다. FAS_EmergencyStop 은
#     감속 정지가 STOP_TIMEOUT 안에 확인되지 않을 때만 쓰는 마지막 수단입니다.
#   - 여러 축은 stop_all 로 세웁니다: 모든 축에 FAS_MoveStop 을 먼저 보내고(확인을 기다리지 않음) 그다음 함께 확인합니다.
#     정지 처리 중에는 Ctrl+C 가 처리를 끊지 못합니다 (hold_ctrl_c). 그래서 Ctrl+C 를 여러 번 눌러도 모든 축에 정지가 갑니다.
#   - 리미트에 닿았을 때의 정지는 드라이브 #12 를 따릅니다. 리미트에 닿을 수 있는 이동은 저속(LIMIT_SPEED_MAX 이하)으로 합니다.
#   - 드라이브 파라미터는 읽기만 합니다 (FAS_SetParameter, FAS_SaveAllParameters 없음).
#
# [라이브러리] 저장소 맨 위 00_Common\fastech\ 의 FASTECH 파이썬 래퍼와 DLL 을 씁니다 (PNF 와 함께 씀).
#   상태 비트·파라미터 번호는 MOTION_EziSERVO2_DEFINE 기준입니다
#   (FSM 다섯 드라이브 모두 Ezi-SERVO2 ST Plus-E, type=100, FW V06.01.030.28).
#####################################################################

import sys
import os
import time
import signal

LIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fastech")
if not os.path.isfile(os.path.join(LIB_PATH, "EziMOTIONPlusE.dll")):
    raise ImportError(f"FASTECH 라이브러리가 없습니다: {LIB_PATH}\\EziMOTIONPlusE.dll\n"
                      "저장소에는 들어 있지 않습니다. 00_Common\\fastech\\README.md 를 보고 넣으세요.")
if LIB_PATH not in sys.path:
    sys.path.insert(0, LIB_PATH)

from FAS_EziMOTIONPlusE import *
from MOTION_DEFINE import *
from ReturnCodes_Define import *
from MOTION_EziSERVO2_DEFINE import *


# ========================= [공통 설정] =========================
AXES = {                        # 축 이름 -> 드라이브 IP
    "M1": [192, 168, 0, 2],
    "M2": [192, 168, 0, 3],
    "M3": [192, 168, 0, 4],
    "M4": [192, 168, 0, 5],
    "M5": [192, 168, 0, 6],
}
BOARD_ID = {"M1": 0, "M2": 1, "M3": 2, "M4": 3, "M5": 4}   # 축 이름 -> 연결할 때 쓰는 보드 번호 (nBdID)
ROLE = {
    "M1": "좌측 리니어 (혼-시편 거리)",
    "M2": "우측 리니어 (혼-시편 거리)",
    "M3": "좌측 혼 회전 (편파)",
    "M4": "우측 혼 회전 (편파)",
    "M5": "중앙 시편 회전 (입사각)",
}
UNIT = {"M1": "mm", "M2": "mm", "M3": "deg", "M4": "deg", "M5": "deg"}
USE_TCP = True                  # True: TCP 연결, False: UDP 연결

LEAD_MM = {"M1": 10.0, "M2": 10.0}  # 리니어 리드 (사용자 확인). 참고값이며 환산은 PULSE_PER_UNIT 만 씀
                                    # PULSE_PER_UNIT 의 리니어 값은 #0(EXPECTED_RESOLUTION) 과 함께 바꿔야 함

PULSE_PER_UNIT = {              # pulse/mm (리니어) 또는 pulse/deg (회전). None = 미입력 -> 이 축은 이동 거부
    "M1": 1000.0,               #   10000 pulse/rev (#0 = 8) ÷ 리드 10 mm, 직결 (사용자 확인)
    "M2": 1000.0,
    "M3": 5000.0,               #   10000 pulse/rev (#0 = 8) x 웜 기어 180 ÷ 360 도 (사용자가 25000 pulse 에 5 도 확인)
    "M4": 5000.0,
    "M5": 8000.0,               #   16000 pulse/rev (#0 = 16000) x 웜 기어 180 ÷ 360 도 (01_range_test_m5 로 두 번 잰 8000.8, 7999.1 (± 1.6) 과 맞음)
}
ZERO_FROM_ORIGIN_PULSE = {      # 드라이브 원점 검색으로 찾은 원점 -> 실제 0 도 (pulse). 적힌 축만 앎
    "M5": -80000,               #   -10 도. 사용자가 원점 검색 뒤 80000 pulse 를 decrease 하면 0 도에 오는 것을 확인
}
EXPECTED_RESOLUTION = {         # 드라이브 #0 기준값 (드라이브에서 읽은 값). 다르면 check_drive 가 False
    "M1": 8, "M2": 8, "M3": 8, "M4": 8,     #   8 = 10000 pulse/rev (GUI 설명 파일의 0~8 표)
    "M5": 16000,                            #   0~8 표 밖의 값. 모터(EzM2-28L-D) 엔코더 16000 pulse/rev 와 같음
}
EXPECTED_MOTIONDIR = {          # 드라이브 #25 회전 방향 기준값 (드라이브에서 읽은 값). 다르면 check_drive 가 False
    "M1": 0, "M2": 0, "M3": 0, "M4": 0, "M5": 0,   # CW(+pulse) 가 어느 쪽인지는 02_FSM\CLAUDE.md 에 있음
}
STROKE_PULSE_REF = {            # 리미트 사이 행정 제원 (pulse). None = 미측정 (01_range_test_* 로 채움)
    "M1": 571520,               #   = 571.520 mm (01_range_test_m1m2 측정)
    "M2": 571369,               #   = 571.369 mm
    "M3": None, "M4": None, "M5": None,
}
LIMIT_SPEED_MAX = {             # 리미트에 닿을 수 있는 이동의 속도 상한 (단위/s). None = 미정 -> 그런 이동 거부
    "M1": 3.0,                  #   리니어: PNF 와 같은 3 mm/s (리미트 정지가 E-Stop 이어도 충격이 작은 속도)
    "M2": 3.0,
    "M3": None,
    "M4": None,
    "M5": None,
}

CW = 1                          # FAS_MoveVelocity(Ex) 방향값
CCW = 0                         # (원점 방향 파라미터 ORGDIR 은 CW=0 이라 반대이니 주의)

POLL_S = 0.01                   # 상태 확인 주기 (초)
START_GRACE_S = 0.5             # 이동 명령 후 MOTIONING 이 켜지기를 기다리는 시간 (초)
SERVO_ON_TIMEOUT = 3.0          # 서보 ON 완료 대기 최대 시간 (초)
ALARM_RESET_TIMEOUT = 1.0       # 알람 리셋 후 에러 비트가 꺼지기를 기다리는 시간 (초)
STOP_TIMEOUT = 5.0              # 감속 정지 명령 후 정지 확인 최대 대기 시간 (초)
INPOS_TIMEOUT = 2.0             # 이동이 끝난 뒤 INPOSITION 이 켜지기를 기다리는 시간 (초)
ORG_AXES = ("M5",)              # 원점 검색을 해도 되는 축 (사용자 지정). 다른 축은 방향과 센서 구간을 확인하지 않음
ORG_PPS = 50000                 # 원점 검색 앞뒤로 도는 속도이자 드라이브 #14 원점 속도의 상한 (pps, 사용자 지정)
ORG_MAX_PULSE = 3200000         # 원점 검색에서 회전 한 번에 이만큼 가도 센서를 못 만나면 감속 정지 (M5 한 바퀴 2880000 보다 조금 김)
ORG_BACK_PULSE = 20000          # 원점 검색이 반대쪽으로 이보다 멀리 가면 감속 정지 (M5 2.5 도)
ORG_CHATTER_PULSE = 5000        # 원점 센서가 바뀐 뒤 이 거리 안에서 또 바뀌면 떨림으로 봄
ORG_ZERO_TOL_PULSE = 2000       # 원점 검색이 끝났을 때 위치가 0 에서 이만큼 넘게 벗어나 있으면 이상
ORG_ACCDEC_MS = 300             # 센서가 꺼진 자리로 갈 때의 가감속 시간 (원점 검색 자체는 드라이브의 #16)
ORG_JUMP_PULSE = 20000          # 원점 검색 중 한 번 읽을 때 이보다 크게 바뀐 위치는 원점 설정(카운터 변경)으로 보고 이동으로 치지 않음
ARRIVE_TOL_PULSE = 50           # 위치 이동 도착 판정 허용 오차 (pulse)
TIMEOUT_MARGIN_S = 10.0         # 이동 예상 시간에 더하는 여유 (초)
LATE_LIMIT_S = 0.3              # 속도 이동이 멈춘 뒤 리미트 비트가 늦게 보이는지 기다리는 시간 (초)
SIGN_MIN = {"mm": 1.0, "deg": 1.0}  # 이보다 많이 움직였으면 이동 방향과 위치 카운터 증감이 맞는지 확인 (단위)
# ============================================================

S = EZISERVO2_AXISSTATUS
LIMIT_MASK = S.FFLAG_HWPOSILMT | S.FFLAG_HWNEGALMT
ALARM_MASK = (S.FFLAG_ERRPOSOVERFLOW | S.FFLAG_ERROVERCURRENT | S.FFLAG_ERROVERSPEED
              | S.FFLAG_ERRPOSTRACKING | S.FFLAG_ERROVERLOAD | S.FFLAG_ERROVERHEAT
              | S.FFLAG_ERRBACKEMF | S.FFLAG_ERRMOTORPOWER | S.FFLAG_ERRINPOSITION)
FLAG_NAMES = sorted((getattr(S, n), n[len("FFLAG_"):]) for n in dir(S)
                    if n.startswith("FFLAG_") and "RESERVED" not in n)

# 이동 결과(reason) 설명
REASON_TEXT = {
    "arrived": "목표 위치 도착",
    "limit": "리미트 감지로 정지",
    "timeout": "시간 초과로 감속 정지",
    "stopped": "드라이브가 스스로 멈춤 (목표 도착도 새 리미트도 아님 - 알람/E-Stop 입력/상태 확인)",
    "comm": "통신(상태 읽기) 실패로 감속 정지",
    "cmd_fail": "이동 명령 실패 (응답만 실패했을 수 있어 감속 정지를 보냄)",
    "max_travel": "탐색 상한까지 가도 찾지 못해 감속 정지",
    "until": "찾던 곳을 지나 감속 정지",
    "origin": "원점 검색 완료",
    "org_back": "원점 검색이 정한 방향과 반대로 가서 감속 정지",
    "org_fail": "원점 검색이 끝났지만 원점 완료(ORIGINRETOK)가 켜지지 않음 (움직이지 않았거나 센서 이상)",
    "missed": "멈췄지만 목표 위치와 다름",
    "alarm": "알람 비트가 켜짐",
    "estop": "감속 정지가 듣지 않아 비상 정지함",
    "no_stop": "정지가 확인되지 않음 (감속 정지·비상 정지 뒤에도 움직임)",
}


class MotionAbort(Exception):
    """run_group·find_minus_limits 가 축들을 감속 정지한 뒤 올린다. results = 축별 결과, bad = 이상이 생긴 축."""

    def __init__(self, message, results=None, bad=()):
        super().__init__(message)
        self.results, self.bad = results or {}, list(bad)


class ScaleMissing(ValueError):
    """PULSE_PER_UNIT 이 비어 있는 축을 단위(mm, deg)로 다루려 할 때. 이동 명령을 보내기 전에 난다."""


def _now() -> float:
    """경과 시간 측정용 시계. 벽시계(time.time)는 시간 동기화로 건너뛸 수 있어 쓰지 않는다."""
    return time.monotonic()


# ------------------------- 단위·표시 -------------------------
def scale(axis: str) -> float:
    """축의 pulse/단위. 비어 있으면 ScaleMissing."""
    v = PULSE_PER_UNIT.get(axis)
    if v is None or v <= 0:
        raise ScaleMissing(f"{axis}: PULSE_PER_UNIT 이 비어 있어 {UNIT[axis]} 환산을 못 합니다 "
                           "(00_motion_common_fsm.py 맨 위에 pulse/" + UNIT[axis] + " 를 넣으세요)")
    return float(v)


def has_scale(axis: str) -> bool:
    v = PULSE_PER_UNIT.get(axis)
    return v is not None and v > 0


def to_pulse(axis: str, value: float) -> int:
    return int(round(value * scale(axis)))


def to_unit(axis: str, pulse) -> float:
    return pulse / scale(axis)


def fmt_pos(axis: str, pulse) -> str:
    if has_scale(axis):
        return f"{pulse:+d} pulse ({pulse / scale(axis):+.3f} {UNIT[axis]})"
    return f"{pulse:+d} pulse"


def fmt_dist(axis: str, pulse) -> str:
    """거리(부호 없음) 표시."""
    if has_scale(axis):
        return f"{abs(pulse) / scale(axis):.3f} {UNIT[axis]}"
    return f"{abs(pulse)} pulse"


def dir_name(direction: int) -> str:
    return "CW" if direction == CW else "CCW"


def ip_text(ip) -> str:
    return ".".join(map(str, ip))


def resolve_axis(text: str):
    """'M1' / 'm1' / '192.168.0.2' -> ('M1', [192,168,0,2]). 모르면 None.
    숫자만은 받지 않는다 (M 번호와 IP 끝자리가 겹쳐 헷갈림: M1 = .2)."""
    key = text.strip()
    for name, ip in AXES.items():
        if key.upper() == name or key == ip_text(ip):
            return name, ip
    return None


def flag_text(st) -> str:
    names = [name for bit, name in FLAG_NAMES if st & bit]
    return ", ".join(names) if names else "-"


def limit_text(bits) -> str:
    names = []
    if bits & S.FFLAG_HWPOSILMT:
        names.append("+LIMIT")
    if bits & S.FFLAG_HWNEGALMT:
        names.append("-LIMIT")
    return ", ".join(names) if names else "없음"


# ------------------------- 연결·상태 -------------------------
def connect(nBdID: int, ip) -> bool:
    if USE_TCP:
        result = FAS_ConnectTCP(ip[0], ip[1], ip[2], ip[3], nBdID)
    else:
        result = FAS_Connect(ip[0], ip[1], ip[2], ip[3], nBdID)
    if result == 0:
        print(f"[실패] {'TCP' if USE_TCP else 'UDP'} 연결 실패 (IP: {ip_text(ip)})")
        return False
    print(f"[성공] 드라이버에 연결되었습니다. (IP: {ip_text(ip)})")
    return True


def connect_axes(axes) -> bool:
    """고른 축들을 모두 연결. 하나라도 실패하면 False."""
    ok = True
    for a in axes:
        print(f"{a} ({ROLE[a]}): ", end="")
        ok = connect(BOARD_ID[a], AXES[a]) and ok
    return ok


def close_axes(axes):
    """연결 닫기 (위치·서보 상태는 드라이브에 남음)."""
    for a in axes:
        try:
            FAS_Close(BOARD_ID[a])
        except Exception:                # noqa: BLE001
            pass


def read_param(nBdID: int, param_no: int):
    """RAM 파라미터 값을 읽는다 (읽기만). 실패 시 None."""
    result, value = FAS_GetParameter(nBdID, param_no)
    return value if result == FMM_OK else None


def check_drive(axis: str) -> bool:
    """이동 전 확인: 환산값이 있고, #0(분해능)·#25(회전 방향)가 기준값과 같은지. 아니면 이동 금지."""
    bd, ok = BOARD_ID[axis], True
    if not has_scale(axis):
        print(f"[중단] {axis}: PULSE_PER_UNIT 이 비어 있습니다 ({UNIT[axis]} 환산 불가)")
        ok = False
    for no, name, expect in ((SERVO2_PULSEPERREVOLUTION, f"#{SERVO2_PULSEPERREVOLUTION} 분해능", EXPECTED_RESOLUTION[axis]),
                             (SERVO2_MOTIONDIR, f"#{SERVO2_MOTIONDIR} 회전 방향", EXPECTED_MOTIONDIR[axis])):
        value = read_param(bd, no)
        if value is None:
            print(f"[중단] {axis}: {name} 을 읽지 못했습니다")
            ok = False
        elif expect is None:
            print(f"[중단] {axis}: {name} 기준값이 비어 있습니다 (드라이브 값 {value}). "
                  "확인 후 00_motion_common_fsm.py 에 넣으세요")
            ok = False
        elif value != expect:
            print(f"[중단] {axis}: {name} = {value} (기준 {expect}). 환산·방향이 맞지 않아 이동하지 않습니다")
            ok = False
    return ok


def read_all(nBdID: int):
    """상태 플래그와 위치를 한 번에 읽는다 (같은 시점의 값). 실패 시 None."""
    r = FAS_GetAllStatus(nBdID)
    if r[0] != FMM_OK:
        return None
    _, in_status, _out, axis_status, cmd, act, pos_err, act_vel, _item = r
    return {"in": in_status, "st": axis_status, "cmd": cmd, "act": act,
            "err": pos_err, "vel": act_vel}


def clear_error_if_any(nBdID: int) -> bool:
    """에러 비트가 켜져 있으면 알람 리셋 (공식 예제와 같은 방식)."""
    result, axis_status = FAS_GetAxisStatus(nBdID)
    if result != FMM_OK:
        print("[실패] FAS_GetAxisStatus 호출 실패")
        return False
    if not (axis_status & S.FFLAG_ERRORALL):
        return True
    print(f"드라이브 에러 감지됨 ({flag_text(axis_status)}) -> 알람 리셋 시도")
    if FAS_ServoAlarmReset(nBdID) != FMM_OK:
        print("[실패] FAS_ServoAlarmReset 호출 실패")
        return False
    start = _now()
    last = None
    while _now() - start < ALARM_RESET_TIMEOUT:
        time.sleep(POLL_S)
        result, axis_status = FAS_GetAxisStatus(nBdID)
        if result == FMM_OK:
            last = axis_status
            if not (axis_status & S.FFLAG_ERRORALL):
                print("알람 리셋 완료")
                return True
    if last is None:
        print("[실패] 알람 리셋 후 상태 읽기 실패")
    else:
        print(f"[실패] 알람 리셋 후에도 에러 비트가 남아 있습니다: {flag_text(last)}")
    return False


def servo_on(nBdID: int) -> bool:
    result, axis_status = FAS_GetAxisStatus(nBdID)
    if result != FMM_OK:
        print("[실패] FAS_GetAxisStatus 호출 실패")
        return False
    if axis_status & S.FFLAG_SERVOON:
        return True
    if FAS_ServoEnable(nBdID, 1) != FMM_OK:
        print("[실패] FAS_ServoEnable 호출 실패")
        return False
    start = _now()
    while not (axis_status & S.FFLAG_SERVOON):
        if _now() - start > SERVO_ON_TIMEOUT:
            print(f"[실패] {SERVO_ON_TIMEOUT}초 안에 서보 ON 이 되지 않았습니다. (E-STOP/전원/알람 확인)")
            return False
        time.sleep(POLL_S)
        result, axis_status = FAS_GetAxisStatus(nBdID)
        if result != FMM_OK:
            print("[실패] FAS_GetAxisStatus 호출 실패")
            return False
    print("서보 ON 완료")
    return True


# ------------------------- 정지 -------------------------
RUNNING = S.FFLAG_MOTIONING | S.FFLAG_ORIGINRETURNING     # 둘 다 꺼져야 멈춘 것 (원점 검색은 단계 사이에 MOTIONING 이 꺼질 수 있음)


def wait_stopped(nBdID: int, timeout: float = STOP_TIMEOUT) -> bool:
    start = _now()
    while _now() - start < timeout:
        time.sleep(POLL_S)
        result, axis_status = FAS_GetAxisStatus(nBdID)
        if result == FMM_OK and not (axis_status & RUNNING):
            return True
    return False


class hold_ctrl_c:
    """with 블록 안에서는 Ctrl+C 가 KeyboardInterrupt 를 내지 않고 pressed 에 기록만 된다.
    정지 처리가 두 번째 Ctrl+C 로 중간에 끊겨 일부 축에 정지가 안 가는 일을 막는다. 겹쳐 써도 된다."""

    def __enter__(self):
        self.pressed = False
        try:
            self._old = signal.signal(signal.SIGINT, self._on_sigint)
        except (ValueError, OSError):        # 주 스레드가 아니면 바꿀 수 없음
            self._old = None
        return self

    def _on_sigint(self, signum, frame):
        self.pressed = True

    def __exit__(self, *exc):
        if self._old is not None:
            signal.signal(signal.SIGINT, self._old)
        return False


def stop_all(axes: dict, quiet: bool = False, reraise: bool = True) -> bool:
    """여러 축 감속 정지. axes = {이름: 보드 번호} (이름 "" 이면 출력에 이름을 붙이지 않음).
    1) 모든 축에 FAS_MoveStop 을 먼저 보낸다 (확인을 기다리지 않아 거의 동시에 간다).
    2) 모든 축이 멈췄는지 함께 확인한다. MoveStop 이 통신 실패로 안 간 축에는 다시 보낸다.
    3) STOP_TIMEOUT 안에 멈추지 않은 축만 FAS_EmergencyStop (마지막 수단).
    이 안에서는 Ctrl+C·통신 예외가 정지 처리를 끊지 못한다. reraise=True 면 그동안 눌린 Ctrl+C 를
    정지가 끝난 뒤 KeyboardInterrupt 로 다시 낸다 (이미 중단 처리 중이면 False 로 부른다).
    이미 멈춰 있어도 불러도 된다. 모두 감속 정지로 멈췄으면 True."""
    if not axes:
        return True
    tag = lambda n: f"{n}: " if n else ""
    with hold_ctrl_c() as hold:
        errors = set()

        def call(fn, default=None):
            try:
                return fn()
            except KeyboardInterrupt:        # 신호 처리기를 걸기 전에 들어온 Ctrl+C 등
                hold.pressed = True
            except Exception as e:           # noqa: BLE001 - 정지 처리는 계속해야 함
                if str(e) not in errors:
                    errors.add(str(e))
                    print(f"  [경고] 정지 처리 중 오류: {e}  -> 필요하면 하드웨어 E-STOP 을 누르세요!")
            return default

        def stopped(bd):
            r = call(lambda: FAS_GetAxisStatus(bd))
            return r is not None and r[0] == FMM_OK and not (r[1] & RUNNING)

        sent = {n: call(lambda bd=bd: FAS_MoveStop(bd) == FMM_OK, False) for n, bd in axes.items()}
        waiting, start = dict(axes), _now()
        while waiting and _now() - start < STOP_TIMEOUT:
            call(lambda: time.sleep(POLL_S))
            for n, bd in list(waiting.items()):
                if not sent[n]:
                    sent[n] = call(lambda bd=bd: FAS_MoveStop(bd) == FMM_OK, False)
                if stopped(bd):
                    del waiting[n]
        for n, bd in waiting.items():
            print(f"  [경고] {tag(n)}감속 정지가 확인되지 않음 -> FAS_EmergencyStop 호출 (마지막 수단)")
            call(lambda bd=bd: FAS_EmergencyStop(bd))
        left, start = dict(waiting), _now()
        while left and _now() - start < STOP_TIMEOUT:
            call(lambda: time.sleep(POLL_S))
            left = {n: bd for n, bd in left.items() if not stopped(bd)}
        for n in left:
            print(f"  [경고] {tag(n)}정지가 확인되지 않습니다 -> 하드웨어 E-STOP 을 누르세요!")
        if not waiting and not quiet:
            print(f"  {tag(', '.join(n for n in axes if n))}모터 정지 확인 (감속 정지)")
    if hold.pressed:
        if reraise:
            raise KeyboardInterrupt
        print("  (정지 처리 중 누른 Ctrl+C 는 이미 정지 중이라 넘어갔습니다)")
    return not waiting


def safe_stop(nBdID: int, quiet: bool = False) -> bool:
    """한 축 감속 정지 (stop_all 과 같은 방식). 정지 중 눌린 Ctrl+C 는 정지가 끝난 뒤 KeyboardInterrupt 로 낸다."""
    return stop_all({"": nBdID}, quiet)


# ------------------------- 이동 -------------------------
def motion_option(accel_ms: int, decel_ms: int):
    """위치 이동용 Ex 옵션: 이 이동에만 쓰는 가속·감속 시간 (드라이브 파라미터는 그대로)."""
    return MOTION_OPTION_EX(BIT_IGNOREEXSTOP=0,
                            BIT_USE_CUSTOMACCEL=1, BIT_USE_CUSTOMDECEL=1,
                            wCustomAccelTime=int(accel_ms), wCustomDecelTime=int(decel_ms))


def velocity_option(accdec_ms: int):
    """속도(조그) 이동용 Ex 옵션: 이 이동에만 쓰는 가감속 시간."""
    return VELOCITY_OPTION_EX(BIT_IGNOREEXSTOP=0,
                              BIT_USE_CUSTOMACCDEC=1, wCustomAccDecTime=int(accdec_ms))


def pps(axis: str, speed: float) -> int:
    """속도 (단위/s) -> pulse/s. 환산값이 없으면 ScaleMissing."""
    return max(1, to_pulse(axis, speed))


def _monitor(nBdID: int, s0: dict, timeout_s: float):
    """이동이 끝날 때까지 상태를 본다. (reason, 새로 켜진 리미트 비트, 원점 센서 변화 목록, trip).

    - 새 리미트: 드라이브가 #12 대로 이미 멈추고 있어야 하지만, 혹시 계속 움직이면
      감속 정지(safe_stop)를 보낸다. 이미 멈췄으면 MoveStop 은 영향이 없다.
    - 시간 초과·통신 실패: 감속 정지.
    - 출발 때 이미 켜져 있던 리미트는 무시하고, 새로 켜지는 것만 본다.
    - trip: 리미트가 켜진 위치 범위. {"off": 꺼져 있던 마지막 읽기의 Actual, "on": 처음 켜진 읽기의 Actual}.
      'stopped' 일 때는 {"off": 아직 움직이던 마지막 읽기, "on": None}. 그 밖에는 None.
    - edges: 원점 센서 변화. (켜짐 여부, 바뀐 것을 본 읽기의 Actual, 그 직전 읽기의 Actual).
    """
    prev_lim = s0["st"] & LIMIT_MASK
    prev_org = s0["st"] & S.FFLAG_ORIGINSENSOR
    prev_act = s0["act"]
    edges = []
    start = _now()
    seen_motion = False
    while True:
        time.sleep(POLL_S)
        s = read_all(nBdID)
        if s is None:
            print("  [실패] 이동 중 상태 읽기 실패 -> 감속 정지")
            safe_stop(nBdID)
            return "comm", 0, edges, None
        st = s["st"]

        org = st & S.FFLAG_ORIGINSENSOR
        if org != prev_org:
            edges.append((bool(org), s["act"], prev_act))
            prev_org = org

        lim = st & LIMIT_MASK
        hit = lim & ~prev_lim
        prev_lim = lim
        if hit:
            trip = {"off": prev_act, "on": s["act"]}
            safe_stop(nBdID, quiet=True)
            return "limit", hit, edges, trip

        if st & S.FFLAG_MOTIONING:
            seen_motion = True
        if _now() - start > timeout_s:
            print("  [시간 초과] -> 감속 정지")
            safe_stop(nBdID)
            return "timeout", 0, edges, None
        if not (st & S.FFLAG_MOTIONING) and (seen_motion or _now() - start > START_GRACE_S):
            return "stopped", 0, edges, {"off": prev_act, "on": None}
        prev_act = s["act"]


def _finish(nBdID: int, s0: dict, reason: str, hit: int, edges: list, extra: dict, trip=None):
    """정지 뒤 최종 상태를 읽고 결과 dict 를 만든다. 멈춘 뒤에야 보인 리미트도 잡는다.
    trip 은 reason 이 'limit' 일 때만 남긴다."""
    s1 = read_all(nBdID)
    if s1 is None:
        print("  [실패] 정지 후 상태 읽기 실패")
        return dict(extra, reason="comm", hit=hit, start=s0, end=None, edges=edges, trip=None)
    if reason == "stopped":
        late = (s1["st"] & LIMIT_MASK) & ~(s0["st"] & LIMIT_MASK)
        if late:
            reason, hit = "limit", late
            off = trip["off"] if trip else s0["act"]
            trip = {"off": off, "on": s1["act"], "late": True}
    if reason != "limit":
        trip = None
    return dict(extra, reason=reason, hit=hit, start=s0, end=s1, edges=edges, trip=trip)


def trip_overtravel(r: dict):
    """리미트가 켜진 뒤 정지 위치까지 더 간 거리 범위 (lo, hi) pulse. 알 수 없으면 None."""
    trip, s0, s1 = r.get("trip"), r.get("start"), r.get("end")
    if not trip or trip.get("on") is None or s0 is None or s1 is None:
        return None
    d = 1 if s1["act"] >= s0["act"] else -1
    lo = max(0, (s1["act"] - trip["on"]) * d)
    hi = max(0, (s1["act"] - trip["off"]) * d)
    return lo, max(lo, hi)


def print_result(axis: str, r: dict):
    s0, s1 = r["start"], r["end"]
    if s1 is not None:
        d = s1["act"] - s0["act"]
        print(f"  [정지] Actual = {fmt_pos(axis, s1['act'])}   이동량 = {fmt_pos(axis, d)}")
    print(f"  결과: {REASON_TEXT.get(r['reason'], r['reason'])}"
          + (f"  ({limit_text(r['hit'])})" if r["reason"] == "limit" else ""))
    trip = r.get("trip")
    if r["reason"] == "limit" and trip and trip.get("on") is not None:
        note = (" (멈춘 뒤에야 리미트가 보임: 꺼짐 = 아직 움직이던 마지막 읽기, 켜짐 = 정지 위치)"
                if trip.get("late") else "")
        print(f"  리미트 켜진 위치: Actual {trip['off']:+d} (꺼짐) ~ {trip['on']:+d} (켜짐) 사이{note}")
        ot = trip_overtravel(r)
        if ot is not None:
            print(f"  켜진 뒤 정지까지 더 간 거리: {fmt_dist(axis, ot[0])} ~ {fmt_dist(axis, ot[1])}")
    if r["reason"] == "limit" and s1 is not None:
        print(f"  상태 플래그 (리미트 정지 직후): {flag_text(s1['st'])}")
    elif r["reason"] != "arrived" and s1 is not None:
        print(f"  상태 플래그: {flag_text(s1['st'])}")


def move_abs(axis: str, target: int, speed: float, accel_ms: int, decel_ms: int,
             label: str = "", verbose: bool = True) -> dict:
    """한 축 위치 이동(FAS_MoveSingleAxisAbsPosEx). target 은 pulse, speed 는 단위/s (mm/s 또는 deg/s).
    드라이브가 가속 -> 정속 -> 감속 프로파일로 목표 Command 위치에 멈춘다.
    reason: arrived, limit, stopped, timeout, comm, cmd_fail
    환산값이 없으면 명령을 보내기 전에 ScaleMissing.
    verbose=False 면 도착했을 때는 출력하지 않고, 도착하지 못했을 때만 출력한다 (측정처럼 이동이 많을 때)."""
    nBdID = BOARD_ID[axis]
    speed_pps = pps(axis, speed)
    label = label or f"{axis} 위치 이동"
    s0 = read_all(nBdID)
    if s0 is None:
        print(f"  [실패] 상태 읽기 실패 ({label})")
        return {"reason": "comm", "hit": 0, "start": None, "end": None, "edges": [], "trip": None,
                "target": target, "speed_pps": speed_pps}
    dist = abs(target - s0["cmd"])

    def header():
        print(f"\n--- {label} ---")
        print(f"  목표 {fmt_pos(axis, target)}, 거리 {fmt_dist(axis, dist)}, "
              f"{speed:g} {UNIT[axis]}/s, 가속 {accel_ms} ms / 감속 {decel_ms} ms")
        print(f"  [출발] Actual = {fmt_pos(axis, s0['act'])}, 켜진 리미트: {limit_text(s0['st'])}")

    if verbose:
        header()

    if FAS_MoveSingleAxisAbsPosEx(nBdID, int(target), int(speed_pps),
                                  motion_option(accel_ms, decel_ms)) != FMM_OK:
        if not verbose:
            header()
        print("  [실패] FAS_MoveSingleAxisAbsPosEx 호출 실패 -> 감속 정지")
        safe_stop(nBdID)
        return {"reason": "cmd_fail", "hit": 0, "start": s0, "end": read_all(nBdID),
                "edges": [], "trip": None, "target": target, "speed_pps": speed_pps}

    timeout = dist / speed_pps + (accel_ms + decel_ms) / 1000 + TIMEOUT_MARGIN_S
    reason, hit, edges, trip = _monitor(nBdID, s0, timeout)

    if reason == "stopped":
        # 공식 예제 07/08 과 같은 완료 판정: MOTIONING 꺼짐 + INPOSITION 켜짐
        start = _now()
        while _now() - start < INPOS_TIMEOUT:
            s = read_all(nBdID)
            if s is not None and (s["st"] & S.FFLAG_INPOSITION):
                if abs(s["act"] - target) <= ARRIVE_TOL_PULSE:
                    reason = "arrived"
                break
            time.sleep(POLL_S)

    r = _finish(nBdID, s0, reason, hit, edges, {"target": target, "speed_pps": speed_pps}, trip)
    if r["reason"] == "arrived" and r["end"] is not None:
        if verbose:
            print(f"  [도착] Actual = {fmt_pos(axis, r['end']['act'])}, "
                  f"목표와 차이 = {r['end']['act'] - target:+d} pulse")
    else:
        if not verbose:
            header()
        print_result(axis, r)
    return r


# ------------------------- 여러 축 동시 이동 -------------------------
def vel_spec(axis: str, direction: int, speed: float, expect: int, max_travel: int, accdec_ms: int) -> dict:
    """리미트까지 속도 이동. speed 단위/s, expect = 닿아야 할 리미트 비트,
    max_travel = 이만큼(pulse) 가도 없으면 감속 정지. LIMIT_SPEED_MAX 를 넘거나 그 값이 없으면 ValueError."""
    cap = LIMIT_SPEED_MAX.get(axis)
    if cap is None:
        raise ValueError(f"{axis}: LIMIT_SPEED_MAX 가 비어 있어 리미트까지 가는 이동을 하지 않습니다")
    if speed > cap:
        raise ValueError(f"{axis}: 리미트 접근 속도 {speed:g} {UNIT[axis]}/s 가 상한 {cap:g} 보다 큽니다")
    p = pps(axis, speed)
    return {"axis": axis, "kind": "vel", "dir": direction, "pps": p, "accel": accdec_ms, "expect": expect,
            "max_travel": int(max_travel),
            "timeout": max_travel / p * 1.5 + accdec_ms / 1000 + TIMEOUT_MARGIN_S}


def abs_spec(axis: str, start_act: int, target: int, speed: float, accel_ms: int, decel_ms: int) -> dict:
    """위치 이동 (드라이브가 목표 앞에서 감속해 멈춤). target pulse, speed 단위/s."""
    p = pps(axis, speed)
    dist = abs(target - start_act)
    return {"axis": axis, "kind": "abs", "target": int(target), "pps": p, "accel": accel_ms, "decel": decel_ms,
            "dist": dist, "timeout": dist / p * 1.5 + (accel_ms + decel_ms) / 1000 + TIMEOUT_MARGIN_S}


def abs_pulse_spec(axis: str, start_act: int, target: int, speed_pps: int, accdec_ms: int, **extra) -> dict:
    """환산값 없이 pulse 와 pps 로 만드는 위치 이동 명령. extra 로 "until" 을 넣을 수 있다 (run_group 참고)."""
    dist = abs(target - start_act)
    return {"axis": axis, "kind": "abs", "target": int(target), "pps": int(speed_pps), "accel": accdec_ms, "decel": accdec_ms,
            "dist": dist, "timeout": dist / speed_pps * 1.5 + TIMEOUT_MARGIN_S, **extra}


def org_spec(axis: str, direction: int, org_pps: int, max_travel: int, max_back: int) -> dict:
    """원점 검색 (FAS_MoveOriginSingleAxis). 드라이브에 들어 있는 #14 ~ #21 대로 움직인다. 부르는 쪽이 먼저 읽어 확인하고
    #14 를 org_pps, #18 방향을 direction(CW/CCW)으로 넘긴다. 시작점에서 max_travel(pulse) 만큼 가거나 direction 의 반대쪽으로
    max_back 넘게 가면 감속 정지. 원점 센서가 켜진 자리에서 시작하면 드라이브가 반대쪽으로 돌아 센서를 벗어나므로, 꺼진 자리에서 부른다.
    리미트가 켜지면 이상으로 보고 멈춘다 (리미트가 없는 회전축용)."""
    return {"axis": axis, "kind": "org", "dir": direction, "pps": int(org_pps), "max_travel": int(max_travel),
            "sign": 1 if direction == CW else -1, "max_back": int(max_back),
            "timeout": max_travel / org_pps * 1.5 + 60 + TIMEOUT_MARGIN_S}      # 60 s: 센서 경계 정밀 접근 몫


def describe(sp: dict) -> str:
    a = sp["axis"]
    if sp["kind"] == "org":
        return f"원점 검색 {dir_name(sp['dir'])} {sp['pps']} pps (최대 {sp['max_travel']} pulse)"
    if not has_scale(a):            # 환산값을 재는 코드가 pulse 로 직접 만든 명령 (abs_spec·vel_spec 은 환산값 없이는 못 만듦)
        return f"목표 {sp['target']:+d} pulse 로 {sp['pps']} pps 위치 이동 ({sp['dist']} pulse)"
    speed = round(sp["pps"] / scale(a), 3)
    if sp["kind"] == "vel":
        return (f"{dir_name(sp['dir'])} {speed:g} {UNIT[a]}/s 로 {limit_text(sp['expect'])} 까지 "
                f"(최대 {fmt_dist(a, sp['max_travel'])})")
    return f"목표 {sp['target']:+d} pulse 로 {speed:g} {UNIT[a]}/s 위치 이동 ({fmt_dist(a, sp['dist'])})"


def _is_ok(x: dict) -> bool:
    sp = x["sp"]
    if sp["kind"] == "vel":
        return x["reason"] == "limit" and x["hit"] == sp["expect"]
    if sp["kind"] == "org":
        return x["reason"] == "origin"
    return x["reason"] in ("arrived", "until")           # until = 명령에 넣은 조건이 되어 일부러 세운 것


def result_text(x: dict) -> str:
    if x["reason"] == "stopped_by_other":
        return "다른 축 이상으로 감속 정지"
    a, end = x["sp"]["axis"], x["end"]
    txt = REASON_TEXT.get(x["reason"], str(x["reason"]))
    if x["reason"] == "limit":
        txt += f" ({limit_text(x['hit'])})"
    if end is not None:
        # 원점 검색은 위치 카운터를 다시 정하므로 순 이동을 따로 센다
        d = x["net"] if x["sp"]["kind"] == "org" else end["act"] - x["s0"]["act"]
        txt += f", 정지 {end['act']:+d} pulse, 이동 {fmt_pos(a, d)}"
    return txt


def _bad_text(axis: str, x: dict) -> str:
    sp = x["sp"]
    if x["reason"] == "limit" and sp["kind"] != "vel":
        return f"{axis} {'원점 검색' if sp['kind'] == 'org' else '위치 이동'} 중 {limit_text(x['hit'])} 에 닿음"
    if x["reason"] == "limit":
        return (f"{axis} 예상과 다른 리미트 ({limit_text(x['hit'])}, 예상 {limit_text(sp['expect'])}). "
                "배선이나 방향 설정을 확인하세요")
    return f"{axis} {REASON_TEXT.get(x['reason'], x['reason'])}"


def _begin_stop(bd, x, now):
    try:
        x["stop_sent"] = FAS_MoveStop(bd) == FMM_OK
    except Exception:                # noqa: BLE001
        x["stop_sent"] = False
    x["phase"], x["t_stop"] = "stopping", now


def _step_axis(axis: str, x: dict, now: float):
    """한 축의 상태를 한 번 읽고 상태 기계를 한 단계 진행한다 (run -> stopping/settle -> done)."""
    bd, sp = BOARD_ID[axis], x["sp"]
    s = read_all(bd)
    if s is None:
        x.update(phase="done", reason="comm")
        return
    st = s["st"]

    org = st & S.FFLAG_ORIGINSENSOR
    if org != x["prev_org"]:
        x["edges"].append((bool(org), s["act"], x["prev_act"]))
        x["prev_org"] = org
    lim = st & LIMIT_MASK
    new = lim & ~x["prev_lim"]
    x["prev_lim"] = lim
    org_search = sp["kind"] == "org"
    moving = bool(st & RUNNING)
    if moving:
        x["seen"] = True
    if org_search and abs(s["act"] - x["prev_act"]) <= ORG_JUMP_PULSE:    # 원점 설정으로 카운터가 바뀐 순간은 뺀다
        x["net"] += s["act"] - x["prev_act"]

    if x["phase"] == "run":
        if new:
            x.update(reason="limit", hit=new, trip={"off": x["prev_act"], "on": s["act"]})
            _begin_stop(bd, x, now)              # 드라이브는 #12 대로 이미 멈추는 중. 혹시 몰라 감속 정지도 보냄
        elif st & (ALARM_MASK | S.FFLAG_ERRORALL):
            x["reason"] = "alarm"
            _begin_stop(bd, x, now)
        elif sp["kind"] == "vel" and abs(s["act"] - x["s0"]["act"]) >= sp["max_travel"]:
            x["reason"] = "max_travel"
            _begin_stop(bd, x, now)
        elif org_search and x["net"] * sp["sign"] >= sp["max_travel"]:
            x["reason"] = "max_travel"
            _begin_stop(bd, x, now)
        elif org_search and -x["net"] * sp["sign"] > sp["max_back"]:
            x["reason"] = "org_back"
            _begin_stop(bd, x, now)
        elif sp.get("until") and sp["until"](x):     # 부르는 쪽이 넣은 조건 (예: 원점 센서를 다시 만남)
            x["reason"] = "until"
            _begin_stop(bd, x, now)
        elif now > sp["timeout"]:
            x["reason"] = "timeout"
            _begin_stop(bd, x, now)
        elif not moving and (x["seen"] or now > START_GRACE_S):
            x["phase"], x["t_stop"] = "settle", now
            x["last_moving_act"] = x["prev_act"]
    elif x["phase"] == "stopping":
        if not moving:
            if x["reason"] == "until" and (new or st & (ALARM_MASK | S.FFLAG_ERRORALL)):    # 세우는 사이에 생긴 이상
                x["reason"] = "alarm" if st & (ALARM_MASK | S.FFLAG_ERRORALL) else "limit"
                x["hit"] = new
            x.update(phase="done", end=s)
        elif now - x["t_stop"] > STOP_TIMEOUT:   # 재전송이 계속 실패해도 여기로 온다
            print(f"  [경고] {axis}: 감속 정지가 확인되지 않음 -> FAS_EmergencyStop (마지막 수단)")
            FAS_EmergencyStop(bd)
            if not wait_stopped(bd):
                print(f"  [경고] {axis}: 정지가 확인되지 않습니다 -> 하드웨어 E-STOP 을 누르세요!")
            end = read_all(bd)
            if end is None:
                x["reason"] = "comm"
            elif end["st"] & RUNNING:
                x["reason"] = "no_stop"
            elif x["reason"] in ("limit", "until"):  # 비상 정지까지 간 축을 정상으로 넘기지 않는다
                x["reason"] = "estop"
            x.update(phase="done", end=end)
        elif not x.get("stop_sent"):
            _begin_stop(bd, x, x["t_stop"])      # 감속 정지가 통신 실패로 안 갔으면 다시 보냄
    elif x["phase"] == "settle":
        if org_search:
            if moving:                            # 다음 단계로 다시 움직임
                x["phase"] = "run"
            elif st & S.FFLAG_ORIGINRETOK and x["seen"] and now - x["t_stop"] > LATE_LIMIT_S:   # 단계 사이의 짧은 멈춤이 아님
                x.update(phase="done", end=s, reason="origin")
            elif now - x["t_stop"] > INPOS_TIMEOUT:
                x.update(phase="done", end=s, reason="org_fail")
        elif sp["kind"] == "vel":
            late = lim & ~(x["s0"]["st"] & LIMIT_MASK)
            if late:                              # 멈춘 뒤에야 리미트가 보임
                x.update(phase="done", end=s, reason="limit", hit=late,
                         trip={"off": x["last_moving_act"], "on": s["act"], "late": True})
            elif now - x["t_stop"] > LATE_LIMIT_S:
                x.update(phase="done", end=s, reason="stopped")
        else:
            if (st & S.FFLAG_INPOSITION) or now - x["t_stop"] > INPOS_TIMEOUT:
                ok = abs(s["act"] - sp["target"]) <= ARRIVE_TOL_PULSE
                x.update(phase="done", end=s, reason="arrived" if ok else "missed")
    x["prev_act"] = s["act"]


def run_group(title: str, specs: dict) -> dict:
    """여러 축에 이동 명령을 거의 동시에 보내고, 모든 축이 끝날 때까지 함께 본다. specs = {축 이름: vel_spec/abs_spec/org_spec}.
    abs 명령에 "until" (축 상태 dict -> bool) 을 넣으면 True 가 되는 순간 감속 정지하고 reason "until" 로 끝낸다.
    한 축이라도 이상이면 즉시 그 축들을 모두 감속 정지(stop_all)하고 MotionAbort.
    정상이면 축별 결과 dict {sp, s0, end, reason, hit, trip, edges, ...}.
    Ctrl+C(KeyboardInterrupt)는 잡지 않는다 (부르는 쪽이 축들을 세운다)."""
    print(f"\n=== {title} ===")
    for a, sp in specs.items():
        if sp["axis"] != a:
            raise ValueError(f"specs[{a!r}] 가 {sp['axis']} 축용으로 만들어졌습니다")
    group = {a: BOARD_ID[a] for a in specs}
    st = {}
    for a, sp in specs.items():
        s0 = read_all(BOARD_ID[a])
        if s0 is None:
            stop_all(group, reraise=False)
            raise MotionAbort(f"{title}: {a} 상태 읽기 실패 (시작 전)")
        st[a] = {"sp": sp, "s0": s0, "prev_act": s0["act"], "prev_lim": s0["st"] & LIMIT_MASK,
                 "prev_org": s0["st"] & S.FFLAG_ORIGINSENSOR, "edges": [], "seen": False, "net": 0,
                 "phase": "run", "reason": None, "hit": 0, "trip": None, "end": None}
        print(f"  {a}: 출발 {s0['act']:+d} pulse, {describe(sp)}")

    t0 = _now()
    for a, sp in specs.items():
        bd = BOARD_ID[a]
        if sp["kind"] == "vel":
            rc = FAS_MoveVelocityEx(bd, int(sp["pps"]), sp["dir"], velocity_option(sp["accel"]))
            name = "FAS_MoveVelocityEx"
        elif sp["kind"] == "org":
            rc = FAS_MoveOriginSingleAxis(bd)
            name = "FAS_MoveOriginSingleAxis"
        else:
            rc = FAS_MoveSingleAxisAbsPosEx(bd, int(sp["target"]), int(sp["pps"]),
                                            motion_option(sp["accel"], sp["decel"]))
            name = "FAS_MoveSingleAxisAbsPosEx"
        if rc != FMM_OK:
            print(f"  [실패] {a}: {name} 호출 실패 -> 감속 정지 (명령이 닿고 응답만 실패했을 수 있음)")
            stop_all(group, reraise=False)
            raise MotionAbort(f"{title}: {a} 이동 명령 실패", st, [a])

    while True:
        time.sleep(POLL_S)
        now = _now() - t0
        for a, x in st.items():
            if x["phase"] != "done":
                _step_axis(a, x, now)
        bad = [a for a, x in st.items() if x["reason"] is not None and x["phase"] in ("stopping", "done")
               and not _is_ok(x)]
        if bad:
            for a in bad:
                if st[a]["reason"] == "comm":
                    print(f"  [실패] {a}: 이동 중 상태 읽기 실패")
            print(f"  [이상] {', '.join(bad)} -> {', '.join(group)} 감속 정지")
            stop_all(group, reraise=False)
            for a, x in st.items():
                if x["end"] is None:
                    x["end"] = read_all(BOARD_ID[a])
                if x["reason"] is None:
                    x["reason"] = "stopped_by_other"
                print(f"  {a}: {result_text(x)}")
                if x["end"] is not None and x["reason"] not in ("arrived", "stopped_by_other"):
                    print(f"      상태 플래그: {flag_text(x['end']['st'])}")
            raise MotionAbort(f"{title}: " + ", ".join(_bad_text(a, st[a]) for a in bad), st, bad)
        if all(x["phase"] == "done" for x in st.values()):
            break

    for a, x in st.items():
        print(f"  {a}: {result_text(x)}")
        if x["reason"] == "limit":
            trip = x["trip"]
            note = " (멈춘 뒤에야 리미트가 보임)" if trip.get("late") else ""
            print(f"      리미트 켜진 위치: {trip['off']:+d} (꺼짐) ~ {trip['on']:+d} (켜짐) 사이{note}")
            print(f"      상태 플래그 (리미트 정지 직후): {flag_text(x['end']['st'])}")
    return st


def find_minus_limits(axes, speed: float, max_travel: dict, accdec_ms: int, backoff: float) -> dict:
    """axes 를 동시에 CCW 로 -LIMIT 까지 보내 멈춘 위치(Actual pulse)를 돌려준다 {축: 위치}.
    speed·backoff 는 단위/s·단위 (리니어 mm, 회전 deg. 단위가 다른 축은 따로 부른다).
    -LIMIT 위에서 시작한 축은 먼저 CW 로 backoff 만큼 벗어난 뒤 함께 간다.
    speed 는 축마다 LIMIT_SPEED_MAX 이하만 받는다 (vel_spec 이 확인).
    max_travel = {축: pulse}: 이만큼 가도 -LIMIT 이 없으면 감속 정지하고 MotionAbort (센서 고장 대비)."""
    axes = list(axes)
    if len({UNIT[a] for a in axes}) > 1:
        raise ValueError("단위가 다른 축(mm, deg)을 한 번에 부르지 마세요")
    specs = {a: vel_spec(a, CCW, speed, S.FFLAG_HWNEGALMT, max_travel[a], accdec_ms) for a in axes}  # 먼저 검사
    starts = {}
    for a in axes:
        s = read_all(BOARD_ID[a])
        if s is None:
            raise MotionAbort(f"{a}: 상태 읽기 실패 (-LIMIT 찾기 전)")
        starts[a] = s
    on_minus = [a for a in axes if starts[a]["st"] & S.FFLAG_HWNEGALMT]
    if on_minus:
        back = {a: abs_spec(a, starts[a]["act"], starts[a]["act"] + to_pulse(a, backoff), speed, accdec_ms, accdec_ms)
                for a in on_minus}
        r0 = run_group(f"{', '.join(on_minus)}: -LIMIT 위라 먼저 CW 로 {backoff:g} {UNIT[axes[0]]} 벗어남", back)
        for a in on_minus:
            if r0[a]["end"]["st"] & S.FFLAG_HWNEGALMT:
                raise MotionAbort(f"{a}: {backoff:g} {UNIT[a]} 벗어났는데도 -LIMIT 이 켜져 있습니다")
            starts[a] = r0[a]["end"]
    r = run_group(f"{', '.join(axes)}: CCW {speed:g} {UNIT[axes[0]]}/s 로 -LIMIT 까지"
                  + (" (동시)" if len(axes) > 1 else ""), specs)
    ends = {}
    for a in axes:
        end = r[a]["end"]["act"]
        if end - starts[a]["act"] > to_pulse(a, SIGN_MIN[UNIT[a]]):
            raise MotionAbort(f"{a}: CCW 로 갔는데 위치 카운터가 늘었습니다 ({end - starts[a]['act']:+d} pulse). "
                              "#25 회전 방향을 확인하세요")
        ends[a] = end
    return ends


# ------------------------- 단독 실행: 연결·정보 확인 (이동 없음) -------------------------
PARAMS_TO_SHOW = (              # (번호, 이름). 번호는 MOTION_EziSERVO2_DEFINE 기준
    (SERVO2_PULSEPERREVOLUTION, "분해능"),
    (SERVO2_MOTIONDIR, "회전 방향"),
    (SERVO2_HARDLMTSTOPMETHOD, "하드 리미트 정지 방식 (0 E-Stop, 1 감속)"),
    (SERVO2_LIMITSENSORLOGIC, "리미트 센서 논리"),
    (SERVO2_AXISMAXSPEED, "최대 속도 (pps)"),
    (SERVO2_AXISACCTIME, "가속 시간 (ms)"),
    (SERVO2_AXISDECTIME, "감속 시간 (ms)"),
    (SERVO2_ORGMETHOD, "원점 방법"),
    (SERVO2_ORGDIR, "원점 방향 (0 CW, 1 CCW)"),
)


# 원점 검색 설정 중 이 값이 아니면 원점 검색을 하지 않는 것: 번호 -> (이름, 값)
ORG_EXPECT = {
    SERVO2_ORGMETHOD: ("원점 방법 (0 = 원점 센서)", 0),
    SERVO2_ORGDIR: ("원점 방향 (0 = CW, + 방향)", 0),
    SERVO2_ORGOFFSET: ("원점 오프셋", 0),
    SERVO2_ORGPOSITIONSET: ("원점 위치값", 0),
    SERVO2_ORGSENSORLOGIC: ("원점 센서 논리", 0),
}


def org_speed(axis: str) -> int:
    """원점 검색 설정을 읽어 확인하고 #14 원점 속도(pps)를 돌려준다 (이동 없음, 쓰지 않음). 쓸 수 없으면 MotionAbort."""
    if axis not in ORG_AXES:
        raise MotionAbort(f"{axis}: 원점 검색은 {', '.join(ORG_AXES)} 만 합니다")
    bd = BOARD_ID[axis]
    for no, (name, want) in ORG_EXPECT.items():
        v = read_param(bd, no)
        if v != want:
            raise MotionAbort(f"{axis}: #{no} {name} = {v} (기준 {want}). 이 설정으로는 원점 검색을 하지 않습니다")
    speed, slow = read_param(bd, SERVO2_ORGSPEED), read_param(bd, SERVO2_ORGSEARCHSPEED)
    if not speed or not slow:
        raise MotionAbort(f"{axis}: 원점 검색 속도(#14, #15)를 읽지 못했습니다")
    if speed > ORG_PPS:
        raise MotionAbort(f"{axis}: #14 원점 속도 = {speed} pps 가 {ORG_PPS} 보다 빠릅니다. GUI 에서 낮춘 뒤 다시 실행하세요")
    return speed


def find_origin(axis: str) -> int:
    """+ 방향으로 돌아 원점을 찾고 멈춘 위치(0 근처, pulse)를 돌려준다. 끝나면 드라이브의 위치 카운터는 원점이 0 이다.
    서보가 켜져 있어야 하고, 축이 최대 한 바퀴 남짓 돌아도 되는지는 부르는 쪽이 확인한다. 이상이면 세우고 MotionAbort.
    원점 센서가 켜진 자리에서 원점 검색을 부르면 드라이브가 - 방향으로 거의 한 바퀴를 돌므로, 먼저 + 방향으로 꺼진 자리까지 간다."""
    def read() -> dict:
        s = read_all(BOARD_ID[axis])
        if s is None:
            raise MotionAbort(f"{axis}: 상태 읽기 실패")
        return s

    def off(x: dict) -> bool:                    # 꺼진 뒤 ORG_CHATTER_PULSE 넘게 갔으면 떨림이 아니다
        return bool(x["edges"]) and not x["edges"][-1][0] and x["prev_act"] - x["edges"][-1][1] > ORG_CHATTER_PULSE

    speed, s = org_speed(axis), read()
    if s["st"] & S.FFLAG_ORIGINSENSOR:
        r = run_group(f"{axis} + 방향으로 원점 센서가 꺼지는 자리까지",
                      {axis: abs_pulse_spec(axis, s["act"], s["act"] + ORG_MAX_PULSE, ORG_PPS, ORG_ACCDEC_MS, until=off)})[axis]
        if r["reason"] != "until":
            raise MotionAbort(f"{axis}: {ORG_MAX_PULSE} pulse 를 도는 동안 원점 센서가 꺼지지 않았습니다. 센서 배선을 확인하세요")
        if read()["st"] & S.FFLAG_ORIGINSENSOR:
            raise MotionAbort(f"{axis}: 센서가 꺼진 구간이 좁아서 그 안에 멈추지 못했습니다. 원점 검색이 반대쪽으로 돌 수 있어 중단합니다")
    act = run_group(f"{axis} 원점 검색 (+ 방향)",
                    {axis: org_spec(axis, CW, speed, ORG_MAX_PULSE, ORG_BACK_PULSE)})[axis]["end"]["act"]
    if abs(act) > ORG_ZERO_TOL_PULSE:
        raise MotionAbort(f"{axis}: 원점 검색이 끝났는데 위치가 {act:+d} pulse 입니다 (0 이어야 함)")
    print(f"  원점을 찾았습니다. 지금 위치 {act:+d} pulse")
    return act


def show_axis(axis: str):
    """한 축의 드라이브 정보·주요 파라미터·상태를 읽어 출력 (이동 없음)."""
    bd = BOARD_ID[axis]
    r = FAS_GetSlaveInfo(bd)
    if r[0] == FMM_OK:
        print(f"  드라이브: type={r[1]}, {r[2]}")
    else:
        print(f"  [실패] FAS_GetSlaveInfo (코드 {r[0]})")
    for no, name in PARAMS_TO_SHOW:
        v = read_param(bd, no)
        print(f"  #{no} {name}: {v if v is not None else '읽기 실패'}")
    s = read_all(bd)
    if s is None:
        print("  [실패] 상태 읽기 실패")
        return
    print(f"  위치: Command {fmt_pos(axis, s['cmd'])}, Actual {fmt_pos(axis, s['act'])}")
    print(f"  리미트: {limit_text(s['st'])}, 원점 센서: {'켜짐' if s['st'] & S.FFLAG_ORIGINSENSOR else '꺼짐'}")
    print(f"  상태 플래그: {flag_text(s['st'])}")


def main(argv):
    axes = []
    for t in argv:
        r = resolve_axis(t)
        if r is None:
            print(f"[중단] 모르는 축: {t} (M1 ~ M5 또는 드라이브 IP)")
            return
        if r[0] not in axes:
            axes.append(r[0])
    axes = axes or list(AXES)
    print("=== FSM 드라이브 연결·정보 확인 (모터는 움직이지 않음) ===")
    print("MainGUIPlusE 등 다른 프로그램이 같은 드라이브에 접속해 있으면 먼저 닫으세요.")
    try:
        for a in axes:
            print(f"\n[{a}] {ROLE[a]}  IP {ip_text(AXES[a])}, 보드 {BOARD_ID[a]}")
            if not connect(BOARD_ID[a], AXES[a]):
                continue
            show_axis(a)
    except KeyboardInterrupt:
        print("\n[중단] Ctrl+C")
    finally:
        close_axes(axes)


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    finally:
        try:
            input("\nEnter 키를 누르면 종료합니다...")
        except (EOFError, KeyboardInterrupt):
            pass
