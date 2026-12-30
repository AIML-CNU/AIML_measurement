# -*- coding: utf-8 -*-
# 00_motion_common_pnf.py : PNF 3축 스캐너(FASTECH Ezi-SERVO2 Plus-E)의 공용 제원과 기본 동작 함수
# 연결, 상태 읽기, 서보 ON, 이동(run_group), 감속 정지(stop_all), 원점 검색(origin_search), 범위 찾기(find_limits)를 둔다.
# 단독으로 실행하지 않는다. PNF 코드가 import_module("00_motion_common_pnf") 로 불러 쓴다. 설명은 01_PNF\README.txt 에 있다.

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
    "x": [192, 168, 0, 3],
    "y": [192, 168, 0, 2],
    "z": [192, 168, 0, 4],
}
BOARD_ID = {"x": 0, "y": 1, "z": 2}     # 축 이름 -> 연결할 때 쓰는 보드 번호 (nBdID)
USE_TCP = True                  # True: TCP 연결, False: UDP 연결

PULSE_PER_REV = 10000           # 모터 1 회전 펄스 (#0 = 8, 공장 기본값)
LEAD_MM = 5.0                   # 볼스크류 리드 (MISUMI C-KSC60, 리드 5 mm 형)
PULSE_PER_MM = int(PULSE_PER_REV / LEAD_MM)     # = 2000 pulse/mm, 1 pulse = 0.5 µm. 세 축 공통

STROKE_PULSE_REF = {            # 리미트 사이 행정 제원 (pulse). 01 로 잰 값이 많이 다르면 여기를 고친다
    "x": 963845,                #   = 481.9 mm
    "y": 975121,                #   = 487.6 mm
    "z": 593939,                #   = 297.0 mm
}                               # 스캔 격자 크기, 범위 찾기의 고속 구간 길이와 탐색 상한에 씀
EXPECTED_RESOLUTION = 8         # #0 이 이 값이 아니면 이동하지 않음
EXPECTED_MOTIONDIR = {          # 드라이브 #25 회전 방향 기준값. 다르면 이동 거부 (y 는 RAM 에 써서 맞춤)
    "x": 0,                     # (값이 바뀌면 CW/CCW 가 뒤집혀 "z 의 CCW = AUT 에서 멀어짐" 이 깨짐)
    "y": 1,                     # y 드라이브의 ROM 값은 0 이라 전원을 켤 때마다 0 으로 시작한다
    "z": 0,
}
MOTIONDIR_RAM_AXES = ("y",)     # #25 가 기준값과 다를 때 motion_dir_ok 가 RAM 에 기준값을 써도 되는 축

CW = 1                          # FAS_MoveVelocity(Ex) 방향값
CCW = 0                         # (원점 방향 파라미터 ORGDIR 은 CW=0 이라 반대이니 주의)
ORGDIR = {CW: 0, CCW: 1}        # 위 방향값 -> 원점 방향 파라미터 #18 값

# 원점 검색 (origin_search). 속도는 리미트에 닿을 수 있어 3 mm/s 이하 (CLAUDE.md)
ORG_DIR = {"x": CCW, "y": CW, "z": CCW}     # 검색 방향 = 원점 센서가 가까운 끝 쪽 (z 의 CCW = AUT 에서 멀어지는 쪽)
ORG_MM_S, ORG_SEARCH_MM_S, ORG_ACCDEC_MS = 3.0, 0.5, 50     # #14 속도, #15 찾기 속도, #16 가감속
ORG_BACKOFF_MM = 25.0           # 리미트 위에 있거나 원점 검색이 리미트에서 멈춘 축이 물러나는 거리 (원점 센서 구간 약 5~21 mm 바깥까지)
ORG_BACK_MM = 30.0              # 원점 검색이 검색 반대쪽으로 갈 수 있는 거리 상한 (원점 센서 구간 폭 약 15 mm)

POLL_S = 0.01                   # 상태 확인 주기 (초)
START_GRACE_S = 0.5             # 이동 명령 후 MOTIONING 이 켜지기를 기다리는 시간 (초)
SERVO_ON_TIMEOUT = 3.0          # 서보 ON 완료 대기 최대 시간 (초)
ALARM_RESET_TIMEOUT = 1.0       # 알람 리셋 후 에러 비트가 꺼지기를 기다리는 시간 (초)
STOP_TIMEOUT = 5.0              # 감속 정지 명령 후 정지 확인 최대 대기 시간 (초)
INPOS_TIMEOUT = 2.0             # 이동이 끝난 뒤 INPOSITION 이 켜지기를 기다리는 시간 (초)
ARRIVE_TOL_PULSE = 50           # 위치 이동 도착 판정 허용 오차 (pulse, = 0.025 mm)
TIMEOUT_MARGIN_S = 10.0         # 이동 예상 시간에 더하는 여유 (초)
COMM_RETRY_S = 0.5              # 상태 읽기가 실패했을 때 다시 읽어 보는 시간 (초). 넘게 계속 실패하면 통신 이상
LATE_LIMIT_S = 0.3              # 속도 이동이 멈춘 뒤 리미트 비트가 늦게 보이는지 기다리는 시간 (초)
ORG_JUMP_PULSE = 4000           # 원점 검색 중 한 번 읽을 때 이보다 크게 바뀐 위치는 원점 설정(카운터 변경)으로 보고 이동으로 치지 않음
SIGN_MIN_MM = 1.0               # 이보다 많이 움직였으면 이동 방향과 위치 카운터 증감이 맞는지 확인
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
    "max_travel": "탐색 상한까지 가도 끝나지 않아 감속 정지",
    "missed": "멈췄지만 목표 위치와 다름",
    "alarm": "알람 비트가 켜짐",
    "origin": "원점 검색 완료",
    "org_limit": "원점 검색이 검색 방향 리미트에서 멈춤 (원점 센서를 못 만남)",
    "org_fail": "원점 검색이 끝났지만 원점 완료(ORIGINRETOK)가 켜지지 않음 (움직이지 않았거나 센서 이상)",
    "org_back": "원점 검색이 검색 반대쪽으로 상한보다 멀리 가서 감속 정지 (리미트에서 되돌아 센서를 못 찾음)",
    "estop": "감속 정지가 듣지 않아 비상 정지함",
    "group_estop": "세우는 중 감속 정지가 확인되지 않아 비상 정지까지 감",
    "no_stop": "정지가 확인되지 않음 (감속 정지·비상 정지 뒤에도 움직임)",
}


class MotionAbort(Exception):
    """run_group·back_off_limits 가 축들을 감속 정지한 뒤 올린다. results = 축별 결과, bad = 이상이 생긴 축."""

    def __init__(self, message, results=None, bad=()):
        super().__init__(message)
        self.results, self.bad = results or {}, list(bad)


def _now() -> float:
    """경과 시간 측정용 시계. 벽시계(time.time)는 시간 동기화로 건너뛸 수 있어 쓰지 않는다."""
    return time.monotonic()


# ------------------------- 단위·표시 -------------------------
def mm_to_pulse(value_mm: float) -> int:
    return int(round(value_mm * PULSE_PER_MM))


def pulse_to_mm(pulse) -> float:
    return pulse / PULSE_PER_MM


def fmt_pos(pulse) -> str:
    return f"{pulse:+d} pulse ({pulse / PULSE_PER_MM:+.3f} mm)"


def dir_name(direction: int) -> str:
    return "CW" if direction == CW else "CCW"


def ip_text(ip) -> str:
    return ".".join(map(str, ip))


def resolve_axis(text: str):
    """'x' / '3' / '192.168.0.3' -> ('x', [192,168,0,3]). 모르면 None."""
    key = text.strip().lower()
    for name, ip in AXES.items():
        if key == name or key == ip_text(ip) or (key.isdigit() and int(key) == ip[3]):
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


def read_param(nBdID: int, param_no: int):
    """RAM 파라미터 값을 읽는다 (읽기만). 실패 시 None."""
    result, value = FAS_GetParameter(nBdID, param_no)
    return value if result == FMM_OK else None


def origin_params(direction: int, speed_mm_s: float, search_mm_s: float, accdec_ms: int) -> dict:
    """원점 검색 파라미터 {번호: 값}: #14 속도, #15 탐색 속도, #16 가감속, #17 방법 0 (Origin 센서),
    #18 방향 (direction = CW/CCW)."""
    return {SERVO2_ORGSPEED: _pps(speed_mm_s), SERVO2_ORGSEARCHSPEED: _pps(search_mm_s),
            SERVO2_ORGACCDECTIME: int(accdec_ms), SERVO2_ORGMETHOD: 0, SERVO2_ORGDIR: ORGDIR[direction]}


def set_origin_params(nBdID: int, want: dict) -> bool:
    """want(origin_params) 를 RAM 에만 쓰고 다시 읽어 확인한다 (ROM 저장 없음).
    #19 오프셋·#20 원점 위치 값·#21 원점 센서 논리는 쓰지 않고 0 (공장 기본값)인지만 본다
    (#20 이 0 이 아니면 원점 센서 자리가 위치 0 이 아니어서, 0 을 기준으로 돌아가는 이동이 엉뚱한 곳으로 간다)."""
    for no in (SERVO2_ORGOFFSET, SERVO2_ORGPOSITIONSET, SERVO2_ORGSENSORLOGIC):
        v = read_param(nBdID, no)
        if v != 0:
            print(f"[실패] 원점 검색 파라미터 #{no} 가 {v} 입니다 (0 이어야 함). GUI 에서 확인하세요")
            return False
    for no, v in want.items():
        if FAS_SetParameter(nBdID, no, v) != FMM_OK or read_param(nBdID, no) != v:
            print(f"[실패] 원점 검색 파라미터 #{no} 를 {v} 로 쓰지 못했습니다")
            return False
    return True


def check_resolution(nBdID: int) -> bool:
    """#0 분해능이 EXPECTED_RESOLUTION(8 = 10000 pulse/rev)인지 확인. 아니면 이동 금지."""
    value = read_param(nBdID, SERVO2_PULSEPERREVOLUTION)
    if value is None:
        print("[중단] #0 분해능을 읽지 못했습니다. mm 환산을 확인할 수 없어 이동하지 않습니다.")
        return False
    if value != EXPECTED_RESOLUTION:
        print(f"[중단] #0 분해능이 {value} 입니다 (예상 {EXPECTED_RESOLUTION} = {PULSE_PER_REV} pulse/rev).")
        print(f"       {PULSE_PER_MM} pulse/mm 환산이 맞지 않아 이동하지 않습니다. GUI 에서 #0 을 확인하세요.")
        return False
    return True


def read_all(nBdID: int):
    """상태 플래그와 위치를 한 번에 읽는다 (같은 시점의 값). 실패 시 None."""
    r = FAS_GetAllStatus(nBdID)
    if r[0] != FMM_OK:
        return None
    _, in_status, _out, axis_status, cmd, act, pos_err, act_vel, _item = r
    return {"in": in_status, "st": axis_status, "cmd": cmd, "act": act,
            "err": pos_err, "vel": act_vel}


def read_all_retry(nBdID: int):
    """read_all 이 실패하면 COMM_RETRY_S 동안 다시 읽는다 (적어도 한 번 더). 계속 실패하면 None.
    기다리는 동안 다른 축을 보지 못하므로 모터가 멈춰 있을 때만 쓴다."""
    s, start = read_all(nBdID), _now()
    while s is None and _now() - start <= COMM_RETRY_S:
        time.sleep(POLL_S)
        s = read_all(nBdID)
    return s


def motion_dir_ok(axis: str, write: bool = False) -> bool:
    """#25 회전 방향이 EXPECTED_MOTIONDIR 인지 본다. 아니면 이동 금지 (False).
    MOTIONDIR_RAM_AXES 의 축은 달라도 서보가 꺼져 있으면 맞출 수 있다: write=False(사전 확인)면 알리기만 하고 True,
    write=True(실행 확인 뒤, 서보 ON 전)면 RAM 에만 기준값을 쓰고 다시 읽어 확인한다 (ROM 저장 없음).
    서보가 켜져 있으면 쓰지 않는다 (서보 OFF 에서 바꾸는 파라미터)."""
    bd, want = BOARD_ID[axis], EXPECTED_MOTIONDIR[axis]
    md = read_param(bd, SERVO2_MOTIONDIR)
    if md == want:
        return True
    text = f"{axis}: #25 회전 방향이 {md} 입니다 (기준값 {want})"
    if md is None or axis not in MOTIONDIR_RAM_AXES:
        print(f"[중단] {text}. 방향이 뒤집혔을 수 있어 이동하지 않습니다.")
        return False
    s = read_all(bd)
    if s is None or s["st"] & S.FFLAG_SERVOON:
        print(f"[중단] {text}. " + ("상태 읽기 실패" if s is None else
              "서보가 켜져 있어 바꾸지 않습니다. 드라이브 전원을 껐다 켠 뒤 다시 실행하세요 (전원을 끄면 y 가 내려올 수 있으니 주의)"))
        return False
    if not write:
        print(f"  {text} -> 시작할 때 RAM 에만 {want} 로 씁니다")
        return True
    if FAS_SetParameter(bd, SERVO2_MOTIONDIR, want) != FMM_OK or read_param(bd, SERVO2_MOTIONDIR) != want:
        print(f"[실패] {axis}: #25 회전 방향을 {want} 로 쓰지 못했습니다")
        return False
    print(f"{axis}: #25 회전 방향 {md} -> {want} (RAM 에만 씀). 처음 움직일 때 방향이 맞는지 보세요")
    return True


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
        for bd in waiting.values():
            call(lambda bd=bd: FAS_EmergencyStop(bd))
        for n in waiting:
            print(f"  [경고] {tag(n)}감속 정지가 확인되지 않음 -> FAS_EmergencyStop 호출 (마지막 수단)")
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


# ------------------------- 이동 명령 (한 축·여러 축) -------------------------
def _pps(mm_s: float) -> int:
    return max(1, mm_to_pulse(mm_s))


def vel_spec(direction: int, mm_s: float, expect: int, max_travel: int, accdec_ms: int) -> dict:
    """리미트까지 속도 이동. expect = 닿아야 할 리미트 비트, max_travel = 이만큼(pulse) 가도 없으면 감속 정지."""
    p = _pps(mm_s)
    return {"kind": "vel", "dir": direction, "pps": p, "accel": accdec_ms, "expect": expect,
            "max_travel": int(max_travel),
            "timeout": max_travel / p * 1.5 + accdec_ms / 1000 + TIMEOUT_MARGIN_S}


def abs_spec(start_act: int, target: int, mm_s: float, accel_ms: int, decel_ms: int) -> dict:
    """위치 이동 (드라이브가 목표 앞에서 감속해 멈춤)."""
    p = _pps(mm_s)
    dist = abs(target - start_act)
    return {"kind": "abs", "target": int(target), "pps": p, "accel": accel_ms, "decel": decel_ms,
            "dist": dist, "timeout": dist / p * 1.5 + (accel_ms + decel_ms) / 1000 + TIMEOUT_MARGIN_S}


def org_spec(direction: int, mm_s: float, max_travel: int, max_back: int) -> dict:
    """원점 검색 (FAS_MoveOriginSingleAxis). 파라미터는 먼저 set_origin_params 로 같은 direction·mm_s 를 쓴다.
    direction 쪽 리미트에서 멈추면 reason 'org_limit'. 시작점에서 max_travel 만큼 가거나, 검색 반대쪽으로
    max_back 넘게 가면(드라이브가 리미트에서 되돌아 센서를 지나친 경우, z 면 AUT 쪽) 감속 정지.
    검색 반대쪽 리미트가 켜져도(실제 회전 방향이 #25 와 다른 경우) 감속 정지 (reason 'limit')."""
    p = _pps(mm_s)
    return {"kind": "org", "dir": direction, "sign": 1 if direction == CW else -1, "pps": p,
            "max_travel": int(max_travel), "max_back": int(max_back),
            "expect": S.FFLAG_HWPOSILMT if direction == CW else S.FFLAG_HWNEGALMT,
            "timeout": max_travel / p * 1.5 + 60 + TIMEOUT_MARGIN_S}      # 60 s: 센서 경계 저속 탐색 몫


def describe(sp: dict) -> str:
    speed = round(sp["pps"] / PULSE_PER_MM, 2)
    if sp["kind"] == "vel":
        return (f"{dir_name(sp['dir'])} {speed:g} mm/s 로 {limit_text(sp['expect'])} 까지 "
                f"(최대 {sp['max_travel'] / PULSE_PER_MM:.0f} mm)")
    if sp["kind"] == "org":
        return f"원점 검색 {dir_name(sp['dir'])} {speed:g} mm/s (최대 {sp['max_travel'] / PULSE_PER_MM:.0f} mm)"
    return f"목표 {sp['target']:+d} pulse 로 {speed:g} mm/s 위치 이동 ({sp['dist'] / PULSE_PER_MM:.1f} mm)"


def _is_ok(x: dict) -> bool:
    sp = x["sp"]
    if sp["kind"] == "vel":
        return x["reason"] == "limit" and x["hit"] == sp["expect"]
    if sp["kind"] == "org":
        return x["reason"] == "origin"
    return x["reason"] == "arrived"


def result_text(x: dict) -> str:
    if x["reason"] == "stopped_by_other":
        return "다른 축 이상으로 감속 정지"
    end = x["end"]
    txt = REASON_TEXT.get(x["reason"], str(x["reason"]))
    if x["reason"] == "limit":
        txt += f" ({limit_text(x['hit'])})"
    if end is not None and x["sp"]["kind"] == "org":       # 원점 검색은 위치 카운터를 다시 정하므로 순 이동을 따로 센다
        txt += f", 정지 {end['act']:+d} pulse, 검색 방향 순 이동 {x['net'] / PULSE_PER_MM:+.2f} mm"
    elif end is not None:
        d = end["act"] - x["s0"]["act"]
        txt += f", 정지 {end['act']:+d} pulse, 이동 {d:+d} pulse ({d / PULSE_PER_MM:+.2f} mm)"
    return txt


def _bad_text(axis: str, x: dict) -> str:
    sp = x["sp"]
    if x["reason"] == "limit" and sp["kind"] == "abs":
        return f"{axis} 위치 이동 중 {limit_text(x['hit'])} 에 닿음"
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
        if x["t_fail"] is None:
            x["t_fail"] = now
        if sp["kind"] != "abs" or now - x["t_fail"] > COMM_RETRY_S:
            x.update(phase="done", reason="comm")
        return
    if x["t_fail"] is not None:
        print(f"  [알림] {axis}: 상태 읽기가 잠깐 실패했다가 돌아옴 ({now - x['t_fail']:.2f} 초). 계속합니다")
        x["t_fail"] = None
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
    if org_search:                               # 원점 검색 순 이동 (검색 방향 +). 원점 설정으로 카운터가 바뀐 순간은 뺀다
        d = s["act"] - x["prev_act"]
        if abs(d) <= ORG_JUMP_PULSE:
            x["net"] += d * sp["sign"]
        travel = x["net"]
    else:
        travel = abs(s["act"] - x["s0"]["act"])

    if x["phase"] == "run":
        if new and not (org_search and new == sp["expect"]):    # 원점 검색 방향 리미트만 드라이브에 맡김 (settle 에서 봄)
            x.update(reason="limit", hit=new, trip={"off": x["prev_act"], "on": s["act"]})
            _begin_stop(bd, x, now)              # 드라이브는 #12 대로 이미 멈추는 중. 혹시 몰라 감속 정지도 보냄
        elif st & (ALARM_MASK | S.FFLAG_ERRORALL):
            x["reason"] = "alarm"
            _begin_stop(bd, x, now)
        elif sp["kind"] != "abs" and travel >= sp["max_travel"]:
            x["reason"] = "max_travel"
            _begin_stop(bd, x, now)
        elif org_search and -travel > sp["max_back"]:
            x["reason"] = "org_back"
            _begin_stop(bd, x, now)
        elif now > sp["timeout"]:
            x["reason"] = "timeout"
            _begin_stop(bd, x, now)
        elif not moving and (x["seen"] or now > START_GRACE_S):
            x["phase"], x["t_stop"] = "settle", now
            x["last_moving_act"] = x["prev_act"]
    elif x["phase"] == "stopping":
        if not moving:
            x.update(phase="done", end=s)
        elif now - x["t_stop"] > STOP_TIMEOUT:   # 재전송이 계속 실패해도 여기로 온다
            FAS_EmergencyStop(bd)
            print(f"  [경고] {axis}: 감속 정지가 확인되지 않음 -> FAS_EmergencyStop (마지막 수단)")
            if not wait_stopped(bd):
                print(f"  [경고] {axis}: 정지가 확인되지 않습니다 -> 하드웨어 E-STOP 을 누르세요!")
            end = read_all(bd)
            if end is None:
                x["reason"] = "comm"
            elif end["st"] & RUNNING:
                x["reason"] = "no_stop"
            elif x["reason"] == "limit":             # 비상 정지까지 간 축을 정상(리미트 도착)으로 넘기지 않는다
                x["reason"] = "estop"
            x.update(phase="done", end=end)
        elif not x.get("stop_sent"):
            _begin_stop(bd, x, x["t_stop"])      # 감속 정지가 통신 실패로 안 갔으면 다시 보냄
    elif x["phase"] == "settle":
        if org_search:                            # 원점 검색 중 리미트는 드라이브가 처리한다. 끝난 뒤 결과만 본다
            if moving:                            # 다음 단계로 다시 움직임
                x["phase"] = "run"
            elif st & S.FFLAG_ORIGINRETOK and x["seen"]:   # 움직이는 것을 본 뒤의 완료만 믿는다
                x.update(phase="done", end=s, reason="origin")
            elif now - x["t_stop"] > INPOS_TIMEOUT:
                x.update(phase="done", end=s, reason="org_limit" if lim & sp["expect"] else "org_fail")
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


def run_group(title: str, specs: dict, quiet: bool = False) -> dict:
    """여러 축에 이동 명령을 거의 동시에 보내고, 모든 축이 끝날 때까지 함께 본다.
    specs = {축 이름: vel_spec/abs_spec/org_spec}. 한 축이라도 이상이면 즉시 그 축들을 모두 감속 정지(stop_all)하고
    MotionAbort. 정상이면 축별 결과 dict {sp, s0, end, reason, hit, trip, edges, ...}.
    quiet=True 면 정상일 때는 출력하지 않는다 (스캔처럼 이동이 많을 때). 이상이 생기면 출력한다.
    이상이 생기면 정지 명령을 먼저 보내고 출력은 그 뒤에 한다 (화면 출력이 막혀도 정지가 늦지 않게).
    Ctrl+C(KeyboardInterrupt)는 잡지 않는다 (부르는 쪽이 세 축을 세운다). 이상 처리로 세우는 중에 눌린 Ctrl+C 는
    정지가 끝난 뒤 MotionAbort 대신 KeyboardInterrupt 로 나간다."""
    if not quiet:
        print(f"\n=== {title} ===")
    group = {a: BOARD_ID[a] for a in specs}
    st = {}
    for a, sp in specs.items():
        s0 = read_all_retry(BOARD_ID[a])
        if s0 is None:
            stop_all(group)
            raise MotionAbort(f"{title}: {a} 상태 읽기 실패 (시작 전)")
        st[a] = {"sp": sp, "s0": s0, "prev_act": s0["act"], "prev_lim": s0["st"] & LIMIT_MASK,
                 "prev_org": s0["st"] & S.FFLAG_ORIGINSENSOR, "edges": [], "seen": False, "net": 0,
                 "phase": "run", "reason": None, "hit": 0, "trip": None, "end": None, "t_fail": None}
        if not quiet:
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
            try:
                stop_all(group)
            finally:                         # 정지 중 Ctrl+C 를 또 눌러 KeyboardInterrupt 로 나가도 이유는 남긴다
                if quiet:
                    print(f"\n=== {title} ===")
                print(f"  [실패] {a}: {name} 호출 실패 -> 정지 명령을 보냄 (명령이 닿고 응답만 실패했을 수 있음)")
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
            try:
                slow_ok = stop_all(group)
            finally:
                if quiet:
                    print(f"\n=== {title} ===")
                for a in bad:
                    if st[a]["reason"] == "comm":
                        print(f"  [실패] {a}: 이동 중 상태 읽기 실패")
                print(f"  [이상] {', '.join(bad)} -> {', '.join(group)} 에 정지 명령을 보냄")
            if not slow_ok:                  # 비상 정지까지 갔으면 원점 검색을 다시 하지 않도록 (org_limit 만이면 다시 찾음) 이상 축에 넣는다
                hit = [a for a, x in st.items() if x["reason"] is None] or [a for a in bad if st[a]["reason"] == "org_limit"]
                for a in hit:
                    st[a]["reason"] = "group_estop"
                bad += [a for a in hit if a not in bad]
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

    if not quiet:
        for a, x in st.items():
            print(f"  {a}: {result_text(x)}")
            if x["reason"] == "limit":
                trip = x["trip"]
                note = " (멈춘 뒤에야 리미트가 보임)" if trip.get("late") else ""
                print(f"      리미트 켜진 위치: {trip['off']:+d} (꺼짐) ~ {trip['on']:+d} (켜짐) 사이{note}")
                print(f"      상태 플래그 (리미트 정지 직후): {flag_text(x['end']['st'])}")
    return st


def back_off_limits(axes, dist_mm: float, mm_s: float, accdec_ms: int) -> list:
    """axes 중 리미트가 켜진 축을 그 반대쪽으로 dist_mm 옮긴다 (함께). 옮긴 축 목록을 돌려준다.
    두 리미트가 함께 켜져 있거나 옮긴 뒤에도 리미트가 켜져 있으면 MotionAbort."""
    specs = {}
    for a in axes:
        s = read_all_retry(BOARD_ID[a])
        if s is None:
            raise MotionAbort(f"{a}: 상태 읽기 실패")
        lim = s["st"] & LIMIT_MASK
        if lim == LIMIT_MASK:
            raise MotionAbort(f"{a}: +LIMIT 과 -LIMIT 이 함께 켜져 있습니다 (센서·배선 확인)")
        if lim:
            d = mm_to_pulse(dist_mm) * (1 if lim == S.FFLAG_HWNEGALMT else -1)
            specs[a] = abs_spec(s["act"], s["act"] + d, mm_s, accdec_ms, accdec_ms)
    if specs:
        r = run_group(f"{', '.join(specs)}: 켜진 리미트에서 {dist_mm:g} mm 벗어남", specs)
        for a in specs:
            if r[a]["end"]["st"] & LIMIT_MASK:
                raise MotionAbort(f"{a}: {dist_mm:g} mm 옮겼는데도 리미트가 켜져 있습니다")
    return list(specs)


# ------------------------- 원점 검색·범위 찾기 (한 축·여러 축) -------------------------
def near_end(axis: str):
    """원점 센서가 가까운 끝: (방향, 리미트 비트, 위치 카운터 부호)."""
    d = ORG_DIR[axis]
    return (d, S.FFLAG_HWPOSILMT, 1) if d == CW else (d, S.FFLAG_HWNEGALMT, -1)


def origin_search(axes, slow_mm_s: float, extra_mm: float, accdec_ms: int):
    """axes 를 동시에 원점 검색한다 (드라이브 Method 0, #14~#18 은 RAM 에만 씀). 끝나면 원점 센서 자리가 위치 0 이다.
    리미트 위에 있거나 검색 방향 리미트에서 멈춘 축은 ORG_BACKOFF_MM 물러나고, 원점을 못 찾은 축만 다시 찾는다
    (리미트에서 멈춰 다시 찾는 것은 축마다 한 번). slow_mm_s = 물러나는 속도, extra_mm = 검색 상한 여유. 이상이면 MotionAbort."""
    for a in axes:
        if not set_origin_params(BOARD_ID[a], origin_params(ORG_DIR[a], ORG_MM_S, ORG_SEARCH_MM_S, ORG_ACCDEC_MS)):
            raise MotionAbort(f"{a} 원점 검색 파라미터 쓰기 실패")
    todo, retried = list(axes), set()
    back_off_limits(todo, ORG_BACKOFF_MM, slow_mm_s, accdec_ms)
    while todo:
        specs = {a: org_spec(ORG_DIR[a], ORG_MM_S, STROKE_PULSE_REF[a] + mm_to_pulse(extra_mm), mm_to_pulse(ORG_BACK_MM))
                 for a in todo}
        try:
            run_group(f"{'·'.join(todo)}: 원점 검색 {ORG_MM_S:g} mm/s" + (" (다시)" if retried else ""), specs)
            return
        except MotionAbort as ex:
            if not ex.bad or any(ex.results[a]["reason"] != "org_limit" or a in retried for a in ex.bad):
                raise
            print(f"  {', '.join(ex.bad)}: 원점 센서와 리미트 사이에서 시작함 -> {ORG_BACKOFF_MM:g} mm 물러나 다시 찾음")
            todo = [a for a in todo if ex.results[a]["reason"] != "origin"]
            retried.update(ex.bad)
            back_off_limits(todo, ORG_BACKOFF_MM, slow_mm_s, accdec_ms)      # 리미트에서 멈춘 축은 모두


def find_limits(axes, slow_mm_s: float, fast_mm_s: float, zone_mm: float, extra_mm: float, accdec_ms: int,
                fast_accel_ms: int, fast_decel_ms: int) -> dict:
    """axes 를 동시에 양쪽 리미트까지 보낸다 (원점 검색 뒤에 부름): 원점 센서가 가까운 리미트까지 저속
    -> 행정 제원 - zone_mm 만큼 반대쪽으로 고속 위치 이동 -> 반대쪽 리미트까지 저속. 이상이면 MotionAbort.
    저속 탐색 상한: 가까운 쪽 행정 제원 + extra_mm, 반대쪽 zone_mm + extra_mm. {축: (가까운 리미트, 고속, 반대쪽 리미트)} 의 run_group 결과."""
    zone, extra = mm_to_pulse(zone_mm), mm_to_pulse(extra_mm)
    names = "·".join(axes)
    ends = {a: near_end(a) for a in axes}
    near = run_group(f"{names}: {slow_mm_s:g} mm/s 로 원점 센서가 가까운 리미트까지",
                     {a: vel_spec(d, slow_mm_s, lim, STROKE_PULSE_REF[a] + extra, accdec_ms)
                      for a, (d, lim, _sign) in ends.items()})
    for a, (d, _lim, sign) in ends.items():         # 다음 고속 이동의 방향은 위치 카운터로 정해진다
        moved = near[a]["end"]["act"] - near[a]["s0"]["act"]
        if abs(moved) >= mm_to_pulse(SIGN_MIN_MM) and moved * sign < 0:
            raise MotionAbort(f"{a}: {dir_name(d)} 로 갔는데 위치 카운터가 {moved:+d} pulse 바뀌었습니다. 방향 설정을 확인하세요", near, [a])
    start = {a: near[a]["end"]["act"] for a in axes}
    fast = run_group(f"{names}: {fast_mm_s:g} mm/s 로 반대쪽 리미트 {zone_mm:g} mm 앞까지 (행정 제원 기준)",
                     {a: abs_spec(start[a], start[a] - ends[a][2] * (STROKE_PULSE_REF[a] - zone), fast_mm_s,
                                  fast_accel_ms, fast_decel_ms) for a in axes})
    far = run_group(f"{names}: {slow_mm_s:g} mm/s 로 반대쪽 리미트까지",
                    {a: vel_spec(CCW if d == CW else CW, slow_mm_s, LIMIT_MASK & ~lim, zone + extra, accdec_ms)
                     for a, (d, lim, _sign) in ends.items()})
    return {a: (near[a], fast[a], far[a]) for a in axes}
