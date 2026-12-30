# -*- coding: utf-8 -*-
#####################################################################
# 02_fsm_measure.py : FSM 통합 측정 (안테나 초점 설정 -> TE 각도별 -> TM 각도별)
#
# [축]  M1·M2 = 혼 ~ 시편 거리 (안테나를 장착했을 때 한 번만), M3·M4 = 혼 회전 (TE 0도, TM 90도), M5 = 시편 회전 (입사각)
#
# [순서]
#   1. 입력: 안테나(00_antenna_db.py), 저장 위치, 시편 이름, 측정 대상(Air/PEC/FSS), 요청 각도·간격. Enter 는 아래 설정값.
#   2. 확인 (이동 없음): 빈 값, 드라이브 연결·상태, 0도 기준, VNA, 이미 있는 데이터 (필요한 것만 물음). 마지막에 진행 y 를 받음.
#   3. 안테나 초점 설정 (M1·M2): 같은 안테나로 이미 맞춰 두었으면 건너뜀.
#        시편에서 먼 쪽 리미트까지 후퇴 (OUTER_MM_S) -> (M5 의 0도 기록을 못 쓰면: 한 바퀴 돌 자리 확인 y -> M5 원점 검색)
#        -> M5 0도, M3·M4 0도 -> 안테나 장착 확인 -> 초점 위치로 접근 (FOCUS_MM_S)
#   4. 대상마다 (M5 를 0도로 두고, 대상을 준비했는지 y 를 받음):
#        TE: M5 0도 -> M3·M4 0도  -> M5 를 0도부터 요청 각도까지 간격마다 [이동 -> 대기 -> 위치 확인 -> 측정 -> 저장]
#        TM: M5 0도 -> M3·M4 90도 -> 같은 각도를 반복
#   5. M5 0도 -> M3·M4 0도.
#   M5 와 M3·M4, M1·M2 는 서로 같이 움직이지 않습니다 (M1·M2 끼리, M3·M4 끼리는 동시).
#   M5 를 돌리기 전마다 M1·M2 가 초점 위치에 있는지, 시편·홀더가 렌즈에 닿지 않는 각도인지 확인합니다.
#
# [실행]  (02_FSM 폴더에서)
#   ..\.venv\Scripts\python.exe 02_fsm_measure.py           통합 측정
#   ..\.venv\Scripts\python.exe 02_fsm_measure.py focus     안테나 초점 설정만 (늘 다시 맞춤)
#       M3~M5 의 값이 비어 있으면 M1·M2 만 연결하고, 혼 방향과 시편 각도는 사용자에게 묻습니다.
#
# [M1·M2 초점 위치]  혼 장착면 ~ 시편 중심 거리 = length_mm + focal_mm (00_antenna_db) 이 되는 위치입니다.
#   먼 쪽 리미트에서 멈췄을 때의 거리(OUTER_DIST_MM)에서 그만큼 뺀 거리를 시편 쪽으로 갑니다.
# [0도 기준]  M3·M4 의 0도는 사람이 맞춰 놓은 자세를 y 로 확인받아 그때의 위치 카운터로 정합니다.
#   M5 의 0도는 드라이브 원점 검색으로 정합니다: 원점에서 00_motion_common_fsm.ZERO_FROM_ORIGIN_PULSE 떨어진 자리.
#   원점 검색은 M5 의 0도 기록을 쓸 수 없을 때만 합니다: 처음, 드라이브 전원이나 서보가 꺼졌음, 원점 완료 신호가 꺼짐,
#   다른 프로그램이 M5 를 움직임, 장착 확인에서 M5 가 0도라고 확인받지 못함, ZERO_FROM_ORIGIN_PULSE 를 고침, z 를 고름.
#   M5 가 + 방향으로 최대 한 바퀴 (센서 이상이면 두 바퀴 남짓에서 멈춤) 돌므로, 초점이 맞춰져 있어도 두 혼을 먼 쪽 리미트까지
#   물리고 사람이 거리를 확인한 뒤에 하고, 초점을 다시 맞춥니다.
#   되감지 않으므로 M5 에 감길 케이블이 없어야 합니다. 드라이브 파라미터는 읽어서 확인만 합니다.
# [위치 기록]  fsm_state.json 에 장착한 안테나, 0도 위치, 축마다 있어야 할 위치(카운터)를 남깁니다. 다음 실행에서 서보가
#   켜져 있고 위치가 기록과 맞으면 그 기록을 씁니다. M3~M5 는 기록으로 계산한 각도를 보여 주고 실제 자세와 같은지 묻습니다
#   (z 를 고르면 0도를 다시 정함). 드라이브 전원을 껐다 켜면 서보가 꺼지고 카운터가 0 이 되므로 0도를 다시 정합니다.
#   다른 프로그램이 서보를 켜면 이것을 알아볼 수 없어서, M1·M2 카운터가 0 근처이면 혼이 그대로인지 묻습니다.
#   M1·M2 는 전원을 껐다 켰어도 혼이 움직이지 않았다고 사용자가 확인하면 그 자리를 그대로 씁니다. 단 M5 의 0도 기록도
#   함께 없어졌으면 (다섯 축의 전원을 모두 껐다 켬) 원점 검색을 해야 하므로 묻지 않고 초점을 다시 맞춥니다.
#   카운터가 기록한 자리도 0 근처도 아니면 혼이 움직인 것이므로 묻지 않고 다시 맞춥니다.
#   먼 쪽 리미트 위치도 남겨서 다음 초점 설정 때 같은 자리에서 켜졌는지 대조합니다. 전원을 껐다 켰거나 M1·M2 가
#   기록한 자리에서 벗어나 있으면 카운터가 이어지는지 알 수 없으므로, 대조하지 못했다고 알리고 새로 기록합니다.
#
# [데이터]  폴더 구성과 파일 형식은 00_data_files.py (이전 측정 데이터와 같음).
#   실행마다 <저장 위치>\<시편>_log\fsm_날짜_시각.json 에 설정·안테나 제원·VNA 설정·점마다의 위치 오차를 남깁니다.
#   이미 끝난 점이 있으면 건너뛸지(이어 하기) 다시 잴지 묻습니다. 다시 재기로 하면 첫 스윕이 성공했을 때 그 점들의
#   Freq_FSS.mat 를 모두 지워 '끝나지 않은 점'으로 바꿉니다 (도중에 멈춘 뒤 s 로 이어 하면 남은 점을 마저 잼).
#   남겨 두는 점(같은 시편·편파·대역·각도의 다른 대상 포함)과 VNA 주파수가 다르면 시작하지 않습니다.
# [VNA]  vna = import_module("00_zna_common") 의 NAME, VnaError, check_settings(), Vna().open()/sweep()/close(),
#   print_info() 만 씁니다. 모터가 멈추고 위치 확인이 끝난 뒤에만 스윕하고, 스윕이 끝나야 다음 이동을 합니다.
#   S11, S12, S21, S22 를 모두 저장합니다 (VNA 모듈의 REQUIRED_PARAMS. 하나라도 없으면 시작하지 않음). USE_VNA = False 면 이동만 하고 파일을 만들지 않습니다.
#   대상을 바꿀 때마다 VNA 설정을 다시 읽어 시작할 때와 다르면 중단합니다.
#
# [정지]  Ctrl+C·리미트·알람·위치 오차·통신 실패·VNA 오류 -> 연결한 축 모두 감속 정지 후 그 자리에 둡니다.
#   VS Code 정지 버튼 대신 Ctrl+C 를 씁니다.
#
# [빈 값]  None 은 아직 조사하지 않은 값입니다. 필요한 값이 하나라도 비어 있으면 목록을 보여 주고 연결하지 않습니다.
#   DRY_RUN = True 면 빈 값이 있어도 계획(폴더·순서)까지 볼 수 있습니다.
#####################################################################

import sys
import os
import json
import math
import time
import msvcrt
import datetime
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON_DIR = os.path.join(os.path.dirname(HERE), "00_Common")     # 00_motion_common_fsm.py, 00_zna_common.py 가 있는 공용 폴더
for _p in (COMMON_DIR, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

mc = import_module("00_motion_common_fsm")      # 파일 이름이 숫자로 시작하면 import 문을 못 써서 이렇게 부른다
db = import_module("00_antenna_db")
df = import_module("00_data_files")
vna = import_module("00_zna_common")        # VNA 모듈. 다른 VNA 는 같은 이름을 갖춘 모듈로 이 이름만 바꾼다
S, BOARD_ID = mc.S, mc.BOARD_ID


# ========================= [측정 설정] =========================
# 실행할 때 묻는 값의 기본값 (Enter 를 누르면 이 값)
ANTENNA = ""                    # 안테나 이름 (00_antenna_db.ANTENNAS 의 이름)
SAVE_ROOT = ""                  # 저장 위치 (전체 경로)
SAMPLE = ""                     # 시편 이름. 폴더는 <시편>TE, <시편>TM
TARGETS = "Air,PEC,FSS"         # 측정 대상과 순서
MAX_ANGLE_DEG = 60.0            # 요청 각도 (0 ~ 90). 0도부터 이 각도까지 잰다
STEP_ANGLE_DEG = 15.0           # 각도 간격

USE_VNA = False                 # True = 점마다 VNA 측정·저장. False = 이동만 (VNA 연계를 정하기 전)
DRY_RUN = False                 # True = 연결·이동 없이 계획만 출력
SETTLE_S = 1.0                  # 멈춘 뒤 측정까지 기다리는 시간 (초)

# ========================= [조사한 뒤 채울 값] =========================
# None = 아직 모름. 추측해서 채우지 않는다. M3~M5 의 pulse/deg 는 00_motion_common_fsm.PULSE_PER_UNIT 에 넣는다.
OUTER_LIMIT = {"M1": "-", "M2": "-"}        # 시편에서 먼 쪽 리미트: "+" (+LIMIT, CW 끝) 또는 "-" (-LIMIT, CCW 끝).
                                            #   +pulse 로 가면 두 혼 모두 시편에 가까워짐 (사용자 확인)
OUTER_DIST_MM = {"M1": None, "M2": None}    # 그 리미트에서 멈췄을 때 혼 장착면 ~ 시편 중심(M5 회전축) 거리 (mm)
HOLDER_HALF_WIDTH_MM = None                 # 시편·홀더의 회전축 ~ 옆 끝 거리 (mm). M5 회전 때 혼과 부딪히는지 계산
HOLDER_HALF_DEPTH_MM = None                 # 시편·홀더의 회전축 ~ 앞(또는 뒤) 면 거리 (mm, 큰 쪽)
ANGLE_SIGN = {"M3": 1, "M4": -1, "M5": 1}   # + 각도(ANGLE_PLUS)로 돌 때 위치 카운터가 늘면 +1, 줄면 -1.
                                            #   +pulse = M3·M4 반시계 (시편 쪽에서 혼을 볼 때), M5 시계 (위에서 볼 때). 사용자 확인
ROT_RANGE_DEG = {"M3": 90.0, "M4": 90.0, "M5": None}   # 0도에서 + 쪽으로 리미트·케이블·구조물에 걸리지 않고 돌 수 있음을 확인한 각도
ROT_DEG_S = {"M3": 10.0, "M4": 10.0, "M5": 10.0}    # 회전 속도 (deg/s). 사용자 지정, 스테이지 사양 최대 20
# + 각도의 방향. M3·M4 는 두 혼이 같은 쪽으로 돌아야 TM 에서 좌우 편파가 나란하고 위상이 180도 어긋나지 않는다
ANGLE_PLUS = "M3·M4 = 왼쪽 혼 뒤에서 오른쪽 혼을 볼 때 시계 방향 (두 혼 같은 쪽), M5 = 위에서 볼 때 시계 방향"
# 01_range_test_m3m4 는 혼마다 시편 쪽에서 본 방향을 알려 주므로 M3 만 부호가 반대가 된다
ANGLE_SIGN_HELP = "01_range_test_m3m4·m5 결과가 CW(+pulse) = 시계 이면 M3 -1, M4 +1, M5 +1. 반시계이면 M3 +1, M4 -1, M5 -1"

# ========================= [이동 설정] (보통 바꾸지 않음) =========================
OUTER_MM_S = 3.0                # M1·M2 가 먼 쪽 리미트로 갈 때 (리미트에서 E-Stop 으로 멈추므로 저속)
FOCUS_MM_S = 5.0                # M1·M2 가 시편 쪽 초점 위치로 갈 때
BACKOFF_MM = 5.0                # 먼 쪽 리미트에서 벗어나 리미트가 꺼지는지 보는 거리
SEARCH_EXTRA_MM = 10.0          # 리미트 찾기 상한 = 행정 제원 + 이 값. 넘으면 감속 정지 (센서 고장 대비)
MARGIN_MM = 5.0                 # 초점 위치가 양쪽 리미트에서 떨어져야 하는 거리
CLEARANCE_MM = 10.0             # M5 회전 때 렌즈 앞면과 시편·홀더 사이에 남겨야 하는 거리
LINEAR_ACCDEC_MS = 300          # M1·M2 가감속 시간
ROT_ACCDEC_MS = 300             # M3~M5 가감속 시간
ROT_MAX_DEG_S = 30.0            # ROT_DEG_S 상한 (잘못 적은 값 대비)
SERVO_JUMP_PULSE = 200          # 서보를 켜거나 끌 때 위치가 튀는 것을 봐주는 한도 (PNF 의 같은 드라이브에서 71 pulse 까지 봄)
ZERO_WARN_DEG = 1.0             # 0도를 새로 정할 때, 마지막 기록이 0도에서 이보다 벗어나 있었으면 알림
LIMIT_REPEAT_MM = 1.0           # 먼 쪽 리미트가 지난번과 이보다 다른 자리에서 켜지면 중단
POS_TOL_MM = 0.05               # 측정 직전 M1·M2 위치 오차 허용값. 넘으면 중단
ANG_TOL_DEG = 0.1               # 측정 직전 M3~M5 각도 오차 허용값. 넘으면 중단
# ============================================================

LINEAR, HORNS, SAMPLE_AXIS = ("M1", "M2"), ("M3", "M4"), "M5"
ROTARY = HORNS + (SAMPLE_AXIS,)
POL_DEG = {"TE": 0.0, "TM": 90.0}           # 편파마다 M3·M4 각도
LIMIT_BIT = {"+": S.FFLAG_HWPOSILMT, "-": S.FFLAG_HWNEGALMT}
STATE_FILE = os.path.join(HERE, "fsm_state.json")


class Abort(Exception):
    """더 진행하지 않아야 하는 상황. 부른 쪽(session)이 모든 축을 감속 정지한다."""


class Cancel(Exception):
    """사용자가 이동 전에 그만둠."""


# ------------------------- 입력 -------------------------
def ask(text: str, default, parse):
    """parse 가 받아들일 때까지 묻는다. Enter 만 누르면 default."""
    default = str(default)
    while True:
        raw = input(f"{text}{f' [{default}]' if default else ''}: ").strip() or default
        try:
            return parse(raw)
        except ValueError as ex:
            print(f"  다시 입력하세요: {ex}")


def answer(text: str) -> str:
    """묻기 전에 미리 눌린 키를 버리고 답을 소문자로 돌려준다 (이동 중에 누른 Enter 가 답이 되지 않도록)."""
    if sys.stdin is not None and sys.stdin.isatty():
        while msvcrt.kbhit():
            msvcrt.getwch()
    return input(text).strip().lower()


def yes(text: str) -> bool:
    return answer(text) in ("y", "yes")


def parse_antenna(text: str) -> str:
    name = db.find(text)
    if name is None:
        raise ValueError(f"목록에 없는 안테나입니다 ({', '.join(db.ANTENNAS)} 또는 번호)")
    return name


def parse_root(text: str) -> str:
    path = text.strip().strip('"').strip()
    if not os.path.isabs(path):
        raise ValueError(r"전체 경로를 입력하세요 (예: C:\data\fsm)")
    return os.path.normpath(path)


def parse_targets(text: str) -> list:
    names, out = {t.lower(): t for t in df.TARGETS}, []
    for part in text.replace(" ", ",").split(","):
        if not part:
            continue
        t = names.get(part.lower())
        if t is None:
            raise ValueError(f"{part!r} 는 대상이 아닙니다 ({', '.join(df.TARGETS)})")
        if t not in out:
            out.append(t)
    if not out:
        raise ValueError("대상을 하나 이상 입력하세요")
    return out


def parse_number(lo: float, hi: float):
    def parse(text: str) -> float:
        try:
            v = float(text)
        except ValueError:
            raise ValueError("숫자를 입력하세요") from None
        if not lo <= v <= hi:
            raise ValueError(f"{lo:g} ~ {hi:g} 사이로 입력하세요")
        if abs(v * 100 - round(v * 100)) > 1e-6:
            raise ValueError("0.01 도 단위로 입력하세요")
        return round(v, 2)
    return parse


def angle_list(max_deg: float, step_deg: float) -> list:
    """0 부터 max_deg 까지 step_deg 간격. 나누어떨어지지 않으면 ValueError."""
    top, step = round(max_deg * 100), round(step_deg * 100)      # 0.01 도 정수로 계산
    if top == 0:
        return [0.0]
    if top % step:
        raise ValueError(f"요청 각도 {max_deg:g} 도가 간격 {step_deg:g} 도로 나누어떨어지지 않습니다")
    return [i / 100 for i in range(0, top + 1, step)]


def ask_angles() -> list:
    while True:
        top = ask("요청 각도 (0 ~ 90 도)", f"{MAX_ANGLE_DEG:g}", parse_number(0, 90))
        step = ask("각도 간격 (도)", f"{STEP_ANGLE_DEG:g}", parse_number(0.1, 90)) if top else 1.0
        try:
            return angle_list(top, step)
        except ValueError as ex:
            print(f"  다시 입력하세요: {ex}")


# ------------------------- 계산 (이동 없음) -------------------------
def focus_travel_mm(antenna: str) -> dict:
    """먼 쪽 리미트에서 시편 쪽으로 가야 할 거리 {축: mm}."""
    spec = db.ANTENNAS[antenna]
    return {a: OUTER_DIST_MM[a] - (spec["length_mm"] + spec["focal_mm"]) for a in LINEAR}


def focus_offset(travel: dict) -> dict:
    """먼 쪽 리미트 ~ 초점 위치 {축: 부호 있는 pulse}. 환산값이나 리미트 방향을 고쳐도 달라진다."""
    return {a: inward(a) * mc.to_pulse(a, travel[a]) for a in LINEAR}


def holder_reach_mm(max_deg: float) -> float:
    """M5 가 0 ~ max_deg 로 도는 동안 시편·홀더가 회전축에서 혼 쪽으로 나오는 최대 거리."""
    w, d = HOLDER_HALF_WIDTH_MM, HOLDER_HALF_DEPTH_MM
    worst = min(math.radians(max_deg), math.atan2(w, d))        # w sin + d cos 이 가장 큰 각도
    return w * math.sin(worst) + d * math.cos(worst)


def longest_mm() -> float:
    """길이를 아는 안테나 가운데 가장 긴 것 (mm). 원점 검색 때 달려 있는 안테나를 코드가 모르므로 이것으로 간격을 본다."""
    return max(spec["length_mm"] for name, spec in db.ANTENNAS.items() if not db.missing(name))


def full_turn_problem():
    """두 혼이 먼 쪽 리미트에 있을 때 M5 가 한 바퀴 돌면 시편·홀더가 렌즈에 가까워지는지. 문제 없으면 None."""
    reach, longest = math.hypot(HOLDER_HALF_WIDTH_MM, HOLDER_HALF_DEPTH_MM), longest_mm()
    for a in LINEAR:
        gap = OUTER_DIST_MM[a] - longest
        if reach + CLEARANCE_MM > gap:
            return (f"M5 를 한 바퀴 돌리면 시편·홀더가 혼 쪽으로 {reach:.1f} mm 나와서, 먼 쪽 리미트에 있는 {a} 렌즈(가장 긴 안테나 "
                    f"{longest:g} mm 기준 {gap:.1f} mm)와의 간격이 {CLEARANCE_MM:g} mm 보다 작습니다. 원점 검색처럼 한 바퀴 도는 이동을 할 수 없습니다")
    return None


def missing_rotary() -> list:
    """M3~M5 를 돌리는 데 필요한데 비어 있는 값 목록."""
    out = []
    for a in ROTARY:
        if not mc.has_scale(a):
            out.append(f"00_motion_common_fsm.PULSE_PER_UNIT['{a}'] (pulse/deg)")
        for name, table, text in (("ANGLE_SIGN", ANGLE_SIGN, "+ 각도로 돌 때 카운터가 늘면 +1, 줄면 -1"),
                                  ("ROT_RANGE_DEG", ROT_RANGE_DEG, "0도에서 + 쪽으로 걸림 없이 돌 수 있는 각도"),
                                  ("ROT_DEG_S", ROT_DEG_S, "회전 속도 deg/s")):
            if table[a] is None:
                out.append(f"{name}['{a}'] ({text})")
    return out


def missing_values(antenna: str, axes) -> list:
    """이동에 필요한데 비어 있는 값 목록."""
    out = [f"00_antenna_db.ANTENNAS['{antenna}']['{k}']" for k in db.missing(antenna)]
    for a in LINEAR:
        if not mc.has_scale(a):
            out.append(f"00_motion_common_fsm.PULSE_PER_UNIT['{a}'] (pulse/mm)")
        if OUTER_LIMIT[a] is None:
            out.append(f"OUTER_LIMIT['{a}'] (시편에서 먼 쪽 리미트)")
        if OUTER_DIST_MM[a] is None:
            out.append(f"OUTER_DIST_MM['{a}'] (그 리미트에서 혼 장착면 ~ 시편 중심 거리)")
        if mc.STROKE_PULSE_REF[a] is None:
            out.append(f"00_motion_common_fsm.STROKE_PULSE_REF['{a}'] (행정)")
    for name, v, text in (("HOLDER_HALF_WIDTH_MM", HOLDER_HALF_WIDTH_MM, "회전축 ~ 옆 끝 거리"),
                          ("HOLDER_HALF_DEPTH_MM", HOLDER_HALF_DEPTH_MM, "회전축 ~ 앞뒤 면 거리")):
        if v is None:
            out.append(f"{name} (시편·홀더의 {text})")
    return out + (missing_rotary() if SAMPLE_AXIS in axes else [])


def check_motion(axes) -> list:
    """안테나·치수와 관계없이 이동에 쓰는 값(방향, 속도)을 확인해 문제 목록을 돌려준다."""
    e = []
    for a in LINEAR:
        if OUTER_LIMIT[a] not in LIMIT_BIT:
            e.append(f"OUTER_LIMIT['{a}'] 는 \"+\" 또는 \"-\"")
        if not 0 < OUTER_MM_S <= (mc.LIMIT_SPEED_MAX[a] or 0):
            e.append(f"OUTER_MM_S 는 0 초과, 00_motion_common_fsm.LIMIT_SPEED_MAX['{a}'] 이하")
    for a in axes:
        if a in ROTARY:
            if ANGLE_SIGN[a] not in (1, -1):
                e.append(f"ANGLE_SIGN['{a}'] 는 1 또는 -1")
            if not 0 < (ROT_DEG_S[a] or 0) <= ROT_MAX_DEG_S:
                e.append(f"ROT_DEG_S['{a}'] 는 0 초과 {ROT_MAX_DEG_S:g} 이하")
    if not 0 < FOCUS_MM_S <= 20:
        e.append("FOCUS_MM_S 는 0 초과 20 이하")
    return e


def check_settings(antenna: str, axes, max_deg: float) -> list:
    """빈 값이 없을 때 부른다. 값의 범위와 초점 위치·간섭을 확인해 문제 목록을 돌려준다."""
    e = check_motion(axes)
    for a in axes:
        if a in ROTARY:
            need = max_deg if a == SAMPLE_AXIS else max(POL_DEG.values())
            if ROT_RANGE_DEG[a] < need:
                e.append(f"{a} 는 {need:g} 도까지 돌아야 하는데 확인한 범위(ROT_RANGE_DEG)가 {ROT_RANGE_DEG[a]:g} 도입니다")
    if not (HOLDER_HALF_WIDTH_MM > 0 and HOLDER_HALF_DEPTH_MM >= 0):
        e.append("HOLDER_HALF_WIDTH_MM 는 0 초과, HOLDER_HALF_DEPTH_MM 는 0 이상")
    band = db.ANTENNAS[antenna]["freq_ghz"]
    if band is not None and not (len(band) == 2 and 0 < band[0] < band[1]):
        e.append(f"00_antenna_db.ANTENNAS['{antenna}']['freq_ghz'] 는 (시작, 끝) GHz")
    if e:
        return e

    for a, x in focus_travel_mm(antenna).items():
        lo, hi = max(MARGIN_MM, BACKOFF_MM), mc.to_unit(a, mc.STROKE_PULSE_REF[a]) - MARGIN_MM
        if not lo <= x <= hi:
            e.append(f"{a}: 초점 위치가 먼 쪽 리미트에서 {x:.3f} mm 로, 갈 수 있는 범위 {lo:g} ~ {hi:.1f} mm 밖입니다")
    focal, reach = db.ANTENNAS[antenna]["focal_mm"], holder_reach_mm(max_deg)
    if reach + CLEARANCE_MM > focal:
        e.append(f"M5 를 {max_deg:g} 도까지 돌리면 시편·홀더가 혼 쪽으로 {reach:.1f} mm 나와서 렌즈 앞면(초점 거리 {focal:g} mm)과의 "
                 f"간격이 {CLEARANCE_MM:g} mm 보다 작습니다. 요청 각도를 줄이거나 홀더 크기를 확인하세요")
    return e


def build_plan(root: str, sample: str, band: str, targets, angles) -> list:
    """측정할 점 목록. 순서 = 대상 -> TE, TM -> 각도."""
    return [{"target": t, "pol": pol, "deg": deg, "dir": df.point_dir(root, sample, pol, band, deg, t)}
            for t in targets for pol in df.POLS for deg in angles]


# ------------------------- 위치 기록 (fsm_state.json) -------------------------
class State:
    """장착한 안테나와 축마다 있어야 할 위치 범위 [lo, hi] (pulse), M3~M5 의 0도 위치.
    이동 전에 출발 ~ 목표 범위를, 도착하면 멈춘 위치를 적는다. 그래서 이동 중에 끊겨도 0도 기준을 계속 쓸 수 있다.
    outer = {축: [먼 쪽 리미트 "+"/"-", 그 리미트에서 멈춘 위치]}. 카운터가 이어진다고 볼 수 있을 때만 남긴다 (decide_focus)."""

    def __init__(self):
        self.antenna, self.offset, self.axes, self.outer = None, {}, {}, {}
        try:
            with open(STATE_FILE, encoding="utf-8") as f:
                d = json.load(f)
            axes = {a: {k: int(v) for k, v in r.items()} for a, r in d["axes"].items()}
            if any(not {"lo", "hi"} <= set(r) for r in axes.values()):
                raise ValueError("lo, hi 없음")
            offset = {a: int(v) for a, v in d["offset"].items()}
            outer = {a: [side, int(v)] for a, (side, v) in d["outer"].items()}
            self.antenna, self.offset, self.axes, self.outer = d["antenna"], offset, axes, outer
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as ex:
            print(f"[알림] 위치 기록을 읽지 못해 처음부터 확인합니다 ({ex!r})")

    def save(self):
        d = {"antenna": self.antenna, "offset": self.offset, "axes": self.axes, "outer": self.outer,
             "saved_at": datetime.datetime.now().isoformat(timespec="seconds")}
        try:
            df.write_file(STATE_FILE, json.dumps(d, ensure_ascii=False, indent=2).encode("utf-8"))
        except OSError as ex:
            raise Abort(f"위치 기록을 저장하지 못함 ({ex})")

    def track(self, axis: str, lo: int, hi: int):
        self.axes.setdefault(axis, {}).update(lo=int(lo), hi=int(hi))

    def trusted(self, axis: str, s: dict) -> bool:
        """서보가 켜져 있고(전원을 껐다 켜지 않음) 지금 위치가 기록 범위 안인지."""
        r = self.axes.get(axis)
        if r is None or (axis in ROTARY and "zero" not in r):
            return False
        # M5: 사용자가 0도를 확인했고(checked), 그 뒤 원점이 살아 있고, 0도까지의 거리를 고치지 않았을 때만 쓴다
        if axis == SAMPLE_AXIS and not (r.get("checked") and s["st"] & S.FFLAG_ORIGINRETOK
                                        and r["zero"] == mc.ZERO_FROM_ORIGIN_PULSE[axis]):
            return False
        tol = mc.ARRIVE_TOL_PULSE
        return bool(s["st"] & S.FFLAG_SERVOON) and r["lo"] - tol <= s["act"] <= r["hi"] + tol

    def near(self, axis: str, act: int) -> bool:
        """서보 상태와 관계없이, 카운터가 기록한 자리 근처인지."""
        r = self.axes.get(axis)
        return r is not None and r["lo"] - SERVO_JUMP_PULSE <= act <= r["hi"] + SERVO_JUMP_PULSE

    def focused(self, antenna: str, offset: dict) -> bool:
        """M1·M2 를 이 안테나의 초점 위치에 맞춰 두었는지 (제원·거리·환산값·리미트 방향을 고쳤으면 False)."""
        return self.antenna == antenna and self.offset == offset

    def degree(self, axis: str, act: int) -> float:
        """0도 기준에서 잰 각도."""
        return mc.to_unit(axis, act - self.axes[axis]["zero"]) * ANGLE_SIGN[axis]


# ------------------------- 상태 확인·이동 -------------------------
def read(axis: str) -> dict:
    s = mc.read_all(BOARD_ID[axis])
    if s is None:
        raise Abort(f"{axis}: 상태 읽기 실패")
    return s


def precheck(axis: str) -> dict:
    """이동 전 확인 (이동 없음). 문제가 있으면 Abort."""
    if not mc.check_drive(axis):
        raise Abort(f"{axis}: 환산값·#0·#25 확인 실패 (위 메시지 참고)")
    s = read(axis)
    if s["st"] & mc.LIMIT_MASK == mc.LIMIT_MASK:
        raise Abort(f"{axis}: +LIMIT 과 -LIMIT 이 동시에 켜져 있습니다. 배선·센서를 확인하세요")
    if s["st"] & (mc.ALARM_MASK | S.FFLAG_ERRORALL):
        raise Abort(f"{axis}: 알람이 켜져 있습니다 ({mc.flag_text(s['st'])})")
    if s["st"] & mc.RUNNING:
        raise Abort(f"{axis}: 이미 움직이고 있습니다. 다른 프로그램(MainGUIPlusE 등)을 끄고 다시 실행하세요")
    print(f"  {axis} {mc.ROLE[axis]}: {mc.fmt_pos(axis, s['act'])}, 서보 {'ON' if s['st'] & S.FFLAG_SERVOON else 'OFF'}, "
          f"켜진 리미트 {mc.limit_text(s['st'])}")
    return s


def group(title: str, specs: dict) -> dict:
    try:
        return mc.run_group(title, specs)
    except mc.MotionAbort as ex:
        raise Abort(str(ex))


def move(ctx: dict, title: str, targets: dict, speeds: dict, accdec_ms: int):
    """targets = {축: 목표 pulse} 로 동시에 위치 이동. 이미 목표에 있는 축은 명령을 보내지 않는다."""
    state, specs = ctx["state"], {}
    for a, target in targets.items():
        s = read(a)
        ctx["hold"][a] = target
        if s["cmd"] == target and abs(s["act"] - target) <= mc.ARRIVE_TOL_PULSE:
            continue
        specs[a] = mc.abs_spec(a, s["act"], target, speeds[a], accdec_ms, accdec_ms)
        state.track(a, min(s["act"], target), max(s["act"], target))
    if not specs:
        return
    state.save()
    r = group(title, specs)
    for a in specs:
        state.track(a, r[a]["end"]["act"], r[a]["end"]["act"])
    state.save()


def rotate(ctx: dict, title: str, degs: dict):
    """degs = {축: 각도} 로 회전. 각도는 0도 기준에서 잰 값."""
    targets = {a: ctx["state"].axes[a]["zero"] + ANGLE_SIGN[a] * mc.to_pulse(a, d) for a, d in degs.items()}
    move(ctx, title, targets, ROT_DEG_S, ROT_ACCDEC_MS)


def turn_sample(ctx: dict, title: str, deg: float):
    """M1·M2 가 초점 위치에 있고 시편·홀더가 렌즈에 닿지 않는 각도인지 확인한 뒤 M5 를 돌린다."""
    check_axes(ctx, LINEAR)
    now = ctx["state"].degree(SAMPLE_AXIS, read(SAMPLE_AXIS)["act"])
    reach, focal = holder_reach_mm(max(abs(now), deg)), db.ANTENNAS[ctx["antenna"]]["focal_mm"]
    if reach + CLEARANCE_MM > focal:
        raise Abort(f"M5 를 {now:+.1f} 도에서 {deg:g} 도로 돌리면 시편·홀더가 혼 쪽으로 {reach:.1f} mm 나와 렌즈(초점 거리 "
                    f"{focal:g} mm)에 너무 가깝습니다. focus 로 실행하면 혼을 먼저 뒤로 뺍니다")
    rotate(ctx, title, {SAMPLE_AXIS: deg})


def inward(axis: str) -> int:
    """시편 쪽으로 갈 때 위치 카운터의 부호 (+LIMIT = CW 끝 = 카운터가 큰 쪽)."""
    return 1 if OUTER_LIMIT[axis] == "-" else -1


def on_outer(axis: str, s: dict) -> bool:
    return bool(s["st"] & LIMIT_BIT[OUTER_LIMIT[axis]])


def note_pressed(status: dict):
    """이미 먼 쪽 리미트 위에 있는 축은 후퇴할 때 시편 쪽으로 먼저 나온다 (to_outer_limit). 움직이기 전에 알린다."""
    pressed = [a for a in LINEAR if on_outer(a, status[a])]
    if pressed:
        print(f"  {'·'.join(pressed)} 는 이미 먼 쪽 리미트 위에 있어, 먼저 시편 쪽으로 {BACKOFF_MM:g} mm 나왔다가 다시 물러납니다")


def unmatched_outer(state) -> list:
    """먼 쪽 리미트에서 멈춘 자리를 지난번과 대조하지 못한 축 (이어지는 기록이 없음)."""
    return [a for a in LINEAR if state.outer.get(a, (None,))[0] != OUTER_LIMIT[a]]


def to_outer_limit(state) -> dict:
    """M1·M2 를 동시에 시편에서 먼 쪽 리미트까지 보내고 멈춘 위치 {축: pulse} 를 돌려준다."""
    start = {a: read(a) for a in LINEAR}
    for a, s in start.items():          # 도중에 끊겨도 카운터가 이어지는지 다음 실행이 알 수 있도록
        span = mc.STROKE_PULSE_REF[a] + mc.to_pulse(a, SEARCH_EXTRA_MM + BACKOFF_MM)
        state.track(a, s["act"] - span, s["act"] + span)
    state.save()
    pressed = {a: s for a, s in start.items() if on_outer(a, s)}
    if pressed:             # 이미 리미트 위면 켜지는 순간을 볼 수 없어 먼저 벗어난다
        r = group(f"{'·'.join(pressed)}: 먼 쪽 리미트에서 {BACKOFF_MM:g} mm 벗어남",
                  {a: mc.abs_spec(a, s["act"], s["act"] + inward(a) * mc.to_pulse(a, BACKOFF_MM), OUTER_MM_S,
                                  LINEAR_ACCDEC_MS, LINEAR_ACCDEC_MS) for a, s in pressed.items()})
        for a in pressed:
            if on_outer(a, r[a]["end"]):
                raise Abort(f"{a}: {BACKOFF_MM:g} mm 벗어났는데도 먼 쪽 리미트가 켜져 있습니다. 센서·배선을 확인하세요")
    r = group(f"M1·M2: {OUTER_MM_S:g} mm/s 로 시편에서 먼 쪽 리미트까지 (동시)",
              {a: mc.vel_spec(a, mc.CCW if inward(a) > 0 else mc.CW, OUTER_MM_S, LIMIT_BIT[OUTER_LIMIT[a]],
                              mc.STROKE_PULSE_REF[a] + mc.to_pulse(a, SEARCH_EXTRA_MM), LINEAR_ACCDEC_MS)
               for a in LINEAR})
    for a in LINEAR:        # 이 위치를 기준으로 시편 쪽 거리를 정하므로 정말 리미트에 서 있는지 확인한다
        end, one_mm = r[a]["end"], mc.to_pulse(a, 1.0)
        if not on_outer(a, end) or end["st"] & mc.RUNNING:
            raise Abort(f"{a}: 먼 쪽 리미트가 켜졌다가 꺼졌거나 멈추지 않았습니다. 센서·배선을 확인하세요")
        if (end["act"] - r[a]["s0"]["act"]) * inward(a) > one_mm:
            raise Abort(f"{a}: 시편에서 멀어지는 명령을 보냈는데 카운터가 반대로 변했습니다. #25 와 OUTER_LIMIT 을 확인하세요")
        if abs(end["act"] - r[a]["trip"]["on"]) > one_mm:
            raise Abort(f"{a}: 리미트가 켜진 뒤 바로 멈추지 않았습니다. 드라이브 #12 와 센서를 확인하세요")
        state.track(a, end["act"], end["act"])
    state.save()
    ends = {a: r[a]["end"]["act"] for a in LINEAR}
    for a, act in ends.items():
        side, before = state.outer.get(a, (None, 0))
        if side == OUTER_LIMIT[a] and abs(act - before) > mc.to_pulse(a, LIMIT_REPEAT_MM):
            raise Abort(f"{a}: 먼 쪽 리미트가 지난번과 {mc.to_unit(a, act - before):+.3f} mm 다른 자리에서 켜졌습니다. 지난 실행 뒤 드라이브 "
                        "전원을 껐다 켠 적이 없으면 센서·배선에 이상이 없는지 먼저 확인하세요 (확인한 뒤 전원을 껐다 켜면 새로 기록합니다)")
    return ends


def check_outer(ends: dict):
    """M1·M2 가 먼 쪽 리미트에서 멈춘 자리(ends)에 그대로 서 있는지."""
    for a in LINEAR:
        s = read(a)
        if (not (on_outer(a, s) and s["st"] & S.FFLAG_SERVOON) or s["st"] & mc.RUNNING
                or abs(s["act"] - ends[a]) > mc.ARRIVE_TOL_PULSE):
            raise Abort(f"{a}: 먼 쪽 리미트 위치에서 벗어났습니다 ({s['act'] - ends[a]:+d} pulse, {mc.flag_text(s['st'])})")


def confirm_full_turn():
    """M5 가 한 바퀴 돌 자리가 있는지 사람이 확인한다. 리미트가 엉뚱한 자리에서 켜졌거나 코드가 모르는 긴 안테나가 달려 있으면
    코드로는 알 수 없다."""
    a = SAMPLE_AXIS
    blank = [name for name in db.ANTENNAS if db.missing(name)]
    print("\n[확인] 다음은 M5 가 + 방향으로 최대 한 바퀴 돕니다 (센서 이상이면 두 바퀴 남짓에서 멈춤, "
          f"{mc.to_unit(a, mc.ORG_PPS):g} 도/s, 되감지 않음).")
    print("  - 두 혼이 시편에서 가장 먼 끝에 있고, 혼 장착면 ~ 시편 중심 거리가 "
          + ", ".join(f"{x} {OUTER_DIST_MM[x]:g} mm" for x in LINEAR) + " 로 보여야 합니다 (OUTER_DIST_MM)")
    print(f"  - 지금 달려 있는 안테나가 {longest_mm():g} mm 보다 길면 안 됩니다 (간격을 이 길이로 계산함"
          + (f". 제원이 비어 있어 계산에 넣지 못한 안테나: {', '.join(blank)}" if blank else "") + ")")
    print("  - 시편·홀더가 한 바퀴 도는 동안 닿는 것과 감길 케이블이 없어야 합니다")
    if not yes("모두 맞으면 y 를 입력하세요. M5 가 바로 돕니다 (그 외 = 중단): "):
        raise Abort("M5 가 한 바퀴 돌 자리를 확인하지 않음")


def find_sample_zero(ctx: dict, ends: dict):
    """M5 의 0도를 드라이브 원점 검색으로 정한다. M5 가 최대 한 바퀴 돌므로 두 혼이 먼 쪽 리미트(ends)에 있을 때만 한다.
    부르기 전에 돌 자리가 있는지 사람이 확인해야 한다 (confirm_full_turn)."""
    state, a = ctx["state"], SAMPLE_AXIS
    check_outer(ends)       # 확인하는 동안 밀리지 않았는지
    try:
        act = mc.find_origin(a)
    except mc.MotionAbort as ex:
        raise Abort(str(ex))
    # 원점 검색이 끝나면 카운터는 원점이 0 이다. 장착 확인에서 0도라고 확인받기 전에는 checked 가 없어 다음 실행이 쓰지 않는다
    state.axes[a] = {"zero": mc.ZERO_FROM_ORIGIN_PULSE[a], "lo": act, "hi": act}
    state.save()


def leave_outer(ctx: dict, ends: dict):
    """먼 쪽 리미트(ends)에서 시편 쪽으로 BACKOFF_MM 가서 리미트가 꺼지는지 확인한다."""
    move(ctx, f"M1·M2: 시편 쪽으로 {BACKOFF_MM:g} mm (리미트가 꺼지는지 확인)",
         {a: ends[a] + inward(a) * mc.to_pulse(a, BACKOFF_MM) for a in LINEAR},
         {a: OUTER_MM_S for a in LINEAR}, LINEAR_ACCDEC_MS)
    for a in LINEAR:
        if on_outer(a, read(a)):
            raise Abort(f"{a}: {BACKOFF_MM:g} mm 벗어났는데도 먼 쪽 리미트가 켜져 있습니다. 센서·배선을 확인하세요")


def set_focus(ctx: dict):
    """안테나 초점 설정: M1·M2 후퇴 -> (필요하면 M5 원점 검색) -> M5, M3·M4 0도 -> 장착 확인 -> 초점 위치로 접근."""
    state, antenna, travel = ctx["state"], ctx["antenna"], ctx["travel"]
    rotary = SAMPLE_AXIS in ctx["axes"]
    ends = to_outer_limit(state)
    if ctx["home"]:
        confirm_full_turn()
        find_sample_zero(ctx, ends)
    if rotary:              # 혼을 뒤로 뺀 다음에 돌린다
        rotate(ctx, "M5: 0 도", {SAMPLE_AXIS: 0.0})
        rotate(ctx, "M3·M4: 0 도 (안테나 장착 전)", {a: 0.0 for a in HORNS})

    print(f"\n혼이 시편에서 가장 먼 위치에 있습니다. 좌우에 {antenna} 안테나({db.ANTENNAS[antenna]['model']})를 TE 편파 방향으로 장착하세요.")
    print("  혼 장착면 ~ 시편 중심 거리가 " + ", ".join(f"{a} {OUTER_DIST_MM[a]:g} mm" for a in LINEAR)
          + " 로 보이지 않으면 중단하세요 (OUTER_DIST_MM)")
    new = unmatched_outer(state)
    if new:
        print(f"  [알림] {'·'.join(new)}: 먼 쪽 리미트 위치를 지난번과 대조하지 못했습니다 (이어지는 기록이 없음). 위 거리를 꼭 재서 확인하세요")
    print("  M3·M4 는 " + ("0도(TE)에 있습니다" if rotary else "연결하지 않아 각도를 모릅니다. 0도(TE) 자세인지 눈으로 확인하세요"))
    if ctx["home"]:
        print("  M5 는 원점 검색으로 찾은 0도에 있습니다. 눈금이 0도이고 시편·홀더가 빔에 수직인지 눈으로 확인하세요")
    print("  다음 이동은 혼이 시편 쪽으로 다가갑니다: "
          + ", ".join(f"{a} {travel[a]:.3f} mm" for a in LINEAR) + f" ({FOCUS_MM_S:g} mm/s)")
    if not yes(f"장착이 끝났고 두 혼이 TE 편파 방향{', M5 가 0도' if ctx['home'] else ''}이면 y 를 입력하세요 (그 외 = 중단): "):
        raise Abort("안테나 장착을 확인하지 않음" + (". M5 눈금이 0도가 아니었으면 00_motion_common_fsm.ZERO_FROM_ORIGIN_PULSE 를 "
                                                 "확인하세요 (다음 실행은 원점을 다시 찾습니다)" if ctx["home"] else ""))
    if ctx["home"]:
        state.axes[SAMPLE_AXIS]["checked"] = 1
        state.save()
    if rotary:
        check_axes(ctx, ROTARY)
    elif not yes("시편이 0도(빔에 수직)이거나 비어 있으면 y 를 입력하세요 (M5 를 연결하지 않아 코드가 모름. 그 외 = 중단): "):
        raise Abort("시편 각도를 확인하지 않음")
    check_outer(ends)       # 장착하는 동안 밀리지 않았는지
    for a in LINEAR:
        state.outer[a] = [OUTER_LIMIT[a], ends[a]]          # 사용자가 거리를 확인한 뒤에만 기록한다

    leave_outer(ctx, ends)
    move(ctx, "M1·M2: 초점 위치로 (동시)", {a: ends[a] + ctx["offset"][a] for a in LINEAR},
         {a: FOCUS_MM_S for a in LINEAR}, LINEAR_ACCDEC_MS)
    check_axes(ctx, LINEAR)
    state.antenna, state.offset = antenna, dict(ctx["offset"])
    state.save()
    print(f"\n{antenna} 안테나 초점 설정 완료.")


def check_axes(ctx: dict, axes) -> dict:
    """축이 있어야 할 자리에 이상 없이 멈춰 있는지 확인한다. {축: 오차 (mm, deg)}"""
    err = {}
    for a in axes:
        s = read(a)
        st = s["st"]
        if (st & (mc.LIMIT_MASK | mc.ALARM_MASK | S.FFLAG_ERRORALL | S.FFLAG_EMGSTOP | mc.RUNNING)
                or not st & S.FFLAG_SERVOON):
            raise Abort(f"{a}: 측정할 수 없는 상태 ({mc.flag_text(st)})")
        err[a] = mc.to_unit(a, s["act"] - ctx["hold"][a])
        tol = POS_TOL_MM if a in LINEAR else ANG_TOL_DEG
        if abs(err[a]) > tol:
            raise Abort(f"{a}: 위치 오차 {err[a]:+.4f} {mc.UNIT[a]} (허용 ±{tol:g})")
    return err


# ------------------------- 측정·기록 -------------------------
class RunLog:
    """실행 한 번의 기록 (json). 점을 끝낼 때마다 다시 쓴다."""

    def __init__(self, ctx: dict):
        folder = os.path.join(ctx["root"], ctx["sample"] + "_log")
        try:
            os.makedirs(folder, exist_ok=True)
        except OSError as ex:
            raise Abort(f"저장 위치를 만들지 못함 ({ex})")
        self.path = os.path.join(folder, datetime.datetime.now().strftime("fsm_%Y%m%d_%H%M%S.json"))
        info = ctx["vinfo"]
        self.meta = {
            "started_at": datetime.datetime.now().isoformat(timespec="seconds"), "status": "running", "message": "",
            "sample": ctx["sample"], "targets": ctx["targets"], "angles_deg": ctx["angles"], "pol_deg": POL_DEG,
            "antenna": dict(db.ANTENNAS[ctx["antenna"]], name=ctx["antenna"]),
            "focus": {"mode": ctx["focus"], "travel_mm_from_outer_limit": ctx["travel"], "outer_limit": OUTER_LIMIT,
                      "outer_dist_mm": OUTER_DIST_MM},
            "settings": {"SETTLE_S": SETTLE_S, "ROT_DEG_S": ROT_DEG_S, "ANGLE_SIGN": ANGLE_SIGN, "ANGLE_PLUS": ANGLE_PLUS,
                         "PULSE_PER_UNIT": mc.PULSE_PER_UNIT, "zero_pulse": {}},
            "vna": dict({k: v for k, v in info.items() if k != "freq_hz"}, model=vna.NAME),
            "points": [],
        }
        try:
            self.write()
        except OSError as ex:
            raise Abort(f"기록 파일 저장 실패 ({ex})")

    def write(self):
        df.write_file(self.path, json.dumps(self.meta, ensure_ascii=False, indent=2).encode("utf-8"))

    def save(self):
        """늘 전체를 다시 쓰므로 한 번 실패해도 다음 저장 때 채워진다. 그래서 측정을 멈추지 않는다."""
        try:
            self.write()
        except OSError as ex:
            print(f"  [경고] 기록 파일을 저장하지 못했습니다. 다른 프로그램이 열고 있으면 닫으세요 ({ex})")

    def point(self, p: dict, err: dict, meas_s: float):
        self.meta["points"].append({
            "target": p["target"], "pol": p["pol"], "deg": p["deg"], "dir": p["dir"],
            "error": {a: round(v, 5) for a, v in err.items()}, "meas_s": round(meas_s, 3),
            "at": datetime.datetime.now().isoformat(timespec="seconds")})
        self.save()

    def close(self, status: str, message: str = ""):
        self.meta.update(status=status, message=message,
                         ended_at=datetime.datetime.now().isoformat(timespec="seconds"))
        try:
            self.write()
        except OSError:                 # 마지막 저장이라 다음 기회가 없다
            self.path = self.path[:-len(".json")] + "_2.json"
            print(f"  [알림] 기록 파일이 막혀 있어 새 이름으로 저장합니다: {self.path}")
            self.save()


def measure(ctx: dict, p: dict):
    """VNA 스윕 1 회 -> 저장. 모터가 멈추고 위치 확인이 끝난 뒤 불린다. 스윕이 끝나야 돌아온다."""
    where = f"{p['target']} {p['pol']} {p['deg']:g} 도"
    try:
        data = ctx["vna"].sweep()
    except vna.VnaError as ex:
        raise Abort(f"{where}: {vna.NAME} 측정 실패 ({ex})")
    try:
        files = df.point_files(ctx["vinfo"]["freq_hz"], data, ctx["rows"])
        start_overwrite(ctx)            # 새 데이터가 정상인 것을 본 뒤에 예전 점을 건드린다
        df.write_point(p["dir"], files)
    except (OSError, ValueError) as ex:
        raise Abort(f"{where}: 저장 실패 ({ex})")


def start_overwrite(ctx: dict):
    """다시 잴 점의 끝남 표시를 첫 저장 직전에 모두 지운다. 도중에 멈춰도 예전 점이 끝난 점으로 보이지 않는다.
    하나라도 지우지 못하면 지운 것을 되돌린다 (일부만 지워지면 s 로 이어 할 때 예전 점과 새 점이 섞임)."""
    gone = []
    with mc.hold_ctrl_c() as hold:          # 지운 개수와 ctx["redo"] 가 어긋나지 않게
        try:
            while ctx["redo"]:
                data = df.remove_file(os.path.join(ctx["redo"][-1], df.DONE_FILE))
                gone.append((ctx["redo"].pop(), data))
        except OSError:
            while gone:
                folder, data = gone[-1]
                if data is not None:
                    df.write_file(os.path.join(folder, df.DONE_FILE), data)
                ctx["redo"].append(folder)
                gone.pop()
            raise
    if hold.pressed:
        raise KeyboardInterrupt


def scan(ctx: dict):
    """대상마다 TE 각도별 -> TM 각도별."""
    todo = [p for p in ctx["plan"] if not p["skip"]]
    total = len(todo)
    for target in ctx["targets"]:
        if not any(p["target"] == target for p in todo):
            continue
        turn_sample(ctx, "M5: 0 도 (대상 준비 전)", 0.0)
        print(f"\n>>> 대상 {target}: {df.TARGETS[target]} 상태로 준비하세요. y 를 입력하면 곧 모터가 움직입니다 (중단은 Ctrl+C)")
        while not yes(f"{target} 준비가 끝났으면 y: "):
            pass
        if ctx["vna"] is not None:
            check_vna_same(ctx)
        for pol in df.POLS:
            points = [p for p in todo if p["target"] == target and p["pol"] == pol]
            if not points:
                continue
            turn_sample(ctx, "M5: 0 도 (편파를 바꾸기 전)", 0.0)
            rotate(ctx, f"M3·M4: {pol} 편파 {POL_DEG[pol]:g} 도 (동시)", {a: POL_DEG[pol] for a in HORNS})
            for p in points:
                turn_sample(ctx, f"M5: 입사각 {p['deg']:g} 도 ({target} {pol})", p["deg"])
                time.sleep(SETTLE_S)
                err = check_axes(ctx, ctx["axes"])
                t0 = time.monotonic()
                if ctx["vna"] is not None:
                    measure(ctx, p)
                meas_s = time.monotonic() - t0
                ctx["done"] += 1
                if ctx["log"] is not None:
                    ctx["log"].point(p, err, meas_s)
                print(f"  [{ctx['done']}/{total}] {target} {pol} {p['deg']:g} 도 "
                      + (f"저장 ({meas_s:.1f} s): {p['dir']}" if ctx["vna"] is not None else "이동만 (측정 없음)"))
    turn_sample(ctx, "M5: 0 도 (끝)", 0.0)
    rotate(ctx, "M3·M4: 0 도 (끝)", {a: 0.0 for a in HORNS})


# ------------------------- 준비 -------------------------
def decide_focus(ctx: dict, status: dict):
    """M1·M2 를 어떻게 할지 ctx["focus"] 에 정한다: set(맞춤) / ready(이미 맞춰짐) / keep(사용자가 확인한 자리)."""
    state, antenna = ctx["state"], ctx["antenna"]
    act = {a: status[a]["act"] for a in LINEAR}
    at_zero = [a for a in LINEAR if abs(act[a]) <= SERVO_JUMP_PULSE]        # 전원을 막 켠 것과 구별되지 않음
    # 카운터가 이어진다고 볼 수 없으면 먼 쪽 리미트 위치의 기록도 버린다: 기록한 자리가 아니거나, 0 근처인데 서보가 꺼짐
    for a in LINEAR:
        if not state.near(a, act[a]) or (a in at_zero and not status[a]["st"] & S.FFLAG_SERVOON):
            state.outer.pop(a, None)
    ctx["focus"] = "set"
    if ctx["focus_only"] or ctx["home"] or not state.focused(antenna, ctx["offset"]):
        return              # M5 원점 검색을 하려면 혼을 물려야 하므로 초점이 맞춰져 있어도 다시 맞춘다
    if not at_zero and all(state.trusted(a, status[a]) for a in LINEAR):
        ctx["focus"] = "ready"
    elif any(a not in at_zero and not state.near(a, act[a]) for a in LINEAR):
        print("\n[알림] M1·M2 의 위치가 기록한 초점 위치와 다릅니다 (혼이 밀렸거나 다른 프로그램이 움직임). 초점을 다시 맞춥니다")
    else:
        print(f"\nM1·M2 는 {antenna} 초점에 맞춰 두었지만, 그 뒤 드라이브 전원이나 서보가 꺼졌는지 확실하지 않습니다.")
        for a in LINEAR:
            diff = act[a] - state.axes[a]["lo"]
            if a not in at_zero and diff:
                print(f"  {a} 는 기록한 초점 위치와 {mc.to_unit(a, diff):+.3f} mm 다릅니다")
        if yes("맞춘 뒤로 혼이 움직이지 않았으면 y (그대로 씀), 아니면 Enter (다시 맞춤): "):
            ctx["focus"] = "keep"
            ctx["confirmed"].update({a: read(a)["act"] for a in LINEAR})


def decide_zero(ctx: dict, status: dict, turn_problem=full_turn_problem):
    """M3~M5 의 0도 기준을 정한다. 기록이 있으면 실제 자세와 같은지 묻는다. 없으면 M3·M4 는 지금 자세가 0도인지 묻고,
    M5 는 원점 검색으로 정하기로 한다 (ctx["home"]). 원점 검색을 할 수 있는지는 움직이기 전에 여기서 확인한다.
    turn_problem = 한 바퀴 돌 자리가 없으면 그 이유를 돌려주는 함수."""
    state = ctx["state"]
    known = [a for a in ROTARY if state.trusted(a, status[a])]
    if known:
        print("\n기록된 0도 기준으로 계산한 지금 각도: "
              + ", ".join(f"{a} {state.degree(a, status[a]['act']):+.2f} 도" for a in known))
        ans = answer("실제 자세와 같으면 y, 0도를 다시 정하려면 z (그 외 = 취소): ")
        if ans == "z":
            known = []
        elif ans not in ("y", "yes"):
            raise Cancel("M3~M5 자세를 확인한 뒤 다시 실행하세요")
    ctx["home"] = SAMPLE_AXIS not in known
    if ctx["home"]:
        problem = turn_problem()
        if problem:
            raise Abort(problem)
        try:
            speed = mc.org_speed(SAMPLE_AXIS)
        except mc.MotionAbort as ex:
            raise Abort(str(ex))
        slow = mc.read_param(BOARD_ID[SAMPLE_AXIS], mc.SERVO2_ORGSEARCHSPEED)
        print("\nM5 의 0도는 드라이브 원점 검색으로 정합니다. 두 혼을 먼 쪽 리미트까지 물리고, 한 번 더 확인받은 뒤 M5 가 + 방향으로 "
              "최대 한 바퀴 돕니다.")
        print(f"  원점 검색 속도: #14 = {speed} pps, 센서 경계 정밀 접근 #15 = {slow} pps")
    ctx["rezero"] = [a for a in HORNS if a not in known]
    if ctx["rezero"]:
        names = "·".join(ctx["rezero"])
        print(f"\n{names} 의 0도를 지금 자세로 정합니다. 0도 = TE 편파. y 를 누르면 이 자세에서 + 쪽으로 {max(POL_DEG.values()):g} 도까지 "
              "돌게 됩니다.")
        for a in ctx["rezero"]:
            r = state.axes.get(a, {})
            last = [state.degree(a, r[k]) for k in ("lo", "hi")] if "zero" in r else [0.0]
            if max(abs(d) for d in last) > ZERO_WARN_DEG:
                print(f"  [주의] 마지막 기록에서 {a} 는 {' ~ '.join(dict.fromkeys(f'{d:+.1f}' for d in sorted(last)))} 도였습니다. 전원만 껐다 켰다면 "
                      "지금도 그 자세입니다. 그러면 y 를 누르지 말고, 0도로 돌려놓은 뒤 다시 실행하세요")
        if not yes(f"{names} 가 지금 0도 자세이면 y (그 외 = 취소): "):
            raise Cancel("0도로 맞춘 뒤 다시 실행하세요")
        ctx["confirmed"].update({a: read(a)["act"] for a in ctx["rezero"]})


def open_vna(ctx: dict):
    print(f"\n--- {vna.NAME} 연결·측정 설정 읽기 (이동 없음) ---")
    ctx["vna"] = vna.Vna()
    try:
        info = ctx["vinfo"] = ctx["vna"].open()
    except vna.VnaError as ex:
        raise Abort(f"{vna.NAME}: {ex}")
    vna.print_info(info)
    try:
        ctx["rows"] = df.trace_rows(info["params"])
    except ValueError as ex:
        raise Abort(f"{ex}. VNA 에서 읽은 S-파라미터: {', '.join(info['params'])}")

    f0, f1 = info["freq_hz"][0] / 1e9, info["freq_hz"][-1] / 1e9
    spec = db.ANTENNAS[ctx["antenna"]]
    print(f"저장할 대역 폴더: {spec['folder']} ({ctx['antenna']} 안테나) <- VNA {f0:.6g} ~ {f1:.6g} GHz. 대역이 맞는지 확인하세요")
    if spec["freq_ghz"] is not None:
        lo, hi = spec["freq_ghz"]
        if f1 < lo or f0 > hi:
            raise Abort(f"VNA 주파수가 {ctx['antenna']} 안테나 대역 {lo:g} ~ {hi:g} GHz 와 겹치지 않습니다")
        if f0 < lo or f1 > hi:
            print(f"[알림] VNA 주파수가 {ctx['antenna']} 안테나 대역 {lo:g} ~ {hi:g} GHz 밖까지 갑니다")


def check_vna_same(ctx: dict):
    """대상을 준비하는 동안 앞 패널에서 설정이 바뀌지 않았는지 다시 연결해 확인한다."""
    old = ctx["vinfo"]
    ctx["vna"].close()
    try:
        new = ctx["vna"].open()
    except vna.VnaError as ex:
        raise Abort(f"{vna.NAME}: {ex}")
    changed = [k for k in ("params", "n_freq", "if_bw_hz", "power_dbm", "sweep_count") if old.get(k) != new.get(k)]
    if "n_freq" not in changed and any(old["freq_hz"] != new["freq_hz"]):
        changed.append("freq_hz")
    if changed:
        raise Abort(f"{vna.NAME} 측정 설정이 시작할 때와 다릅니다 ({', '.join(changed)})")


def choose_existing(ctx: dict):
    """이미 끝난 점을 건너뛸지 다시 잴지 묻고, 남겨 둘 데이터와 주파수가 같은지 확인한다."""
    plan, freq = ctx["plan"], ctx["vinfo"]["freq_hz"]
    done = [p for p in plan if df.is_done(p["dir"])]
    if done:
        print(f"\n이미 데이터가 있는 점이 {len(done)} 개 있습니다 (예: {done[0]['dir']}).")
        lack = [p for p in done if df.lacks(p["dir"], ctx["rows"])]
        if lack:
            print(f"[알림] 그중 {len(lack)} 개에는 이번에 읽는 {', '.join(df.lacks(lack[0]['dir'], ctx['rows']))} 이 없습니다 "
                  "(s 를 고르면 없는 채로 둡니다)")
        ans = answer("s = 그 점은 건너뜀 (이어 하기), overwrite = 모두 다시 잼 (첫 저장 때 예전 점은 모두 "
                     "안 끝난 점이 됨), 그 외 = 취소: ")
        if ans == "s":
            for p in done:
                p["skip"] = True
            if len(done) == len(plan):
                raise Cancel("모든 점이 이미 있습니다")
        elif ans == "overwrite":
            ctx["redo"], ctx["redo_n"] = [p["dir"] for p in done], len(done)
        else:
            raise Cancel("기존 데이터를 그대로 두었습니다")
    band = db.ANTENNAS[ctx["antenna"]]["folder"]
    for p in build_plan(ctx["root"], ctx["sample"], band, df.TARGETS, ctx["angles"]):     # 보정에 함께 쓰는 다른 대상도
        if df.is_done(p["dir"]) and p["dir"] not in ctx["redo"] and not df.same_freq(p["dir"], freq):
            again = ("overwrite 로 다시 재거나" if p["target"] in ctx["targets"] else
                     f"측정 대상에 {p['target']} 도 넣고 overwrite 로 함께 다시 재거나")
            raise Cancel(f"남겨 둘 데이터와 VNA 주파수가 다릅니다 ({p['dir']}). "
                         f"VNA 를 그 데이터와 같게 맞추거나, {again}, 다른 시편 이름을 쓰세요")


def servo_on_all(ctx: dict):
    """서보 ON 뒤 0도(필요한 축)와 M1·M2 자리를 정한다."""
    state, confirmed = ctx["state"], ctx["confirmed"]
    if ctx["focus"] == "set":           # 쓰지 않기로 한 기록은 서보를 켜기 전에 지운다. 켠 뒤에 멈추면 다음 실행이
        state.antenna = None            # 옛 기록을 맞는 것으로 보기 때문
    for a in ctx["rezero"] + ([SAMPLE_AXIS] if ctx["home"] else []):
        state.axes.pop(a, None)
    if ctx["focus"] == "keep":
        for a in LINEAR:
            state.track(a, confirmed[a], confirmed[a])
    state.save()
    for a in ctx["axes"]:
        if not mc.servo_on(BOARD_ID[a]):
            raise Abort(f"{a}: 서보 ON 실패")
    for a in ctx["axes"]:
        act = read(a)["act"]
        if a in confirmed:
            if abs(act - confirmed[a]) > SERVO_JUMP_PULSE:
                raise Abort(f"{a}: 자세를 확인한 뒤 {act - confirmed[a]:+d} pulse 움직였습니다. 다시 실행해 확인하세요")
            if a in ctx["rezero"]:      # 0도는 사용자가 확인한 때의 위치. 서보를 켤 때 튄 만큼은 첫 이동이 바로잡는다
                state.axes[a] = {"zero": confirmed[a], "lo": min(act, confirmed[a]), "hi": max(act, confirmed[a])}
            else:
                state.track(a, act, act)
        # M1·M2 가 이미 맞춰져 있으면(ready) 기록한 자리가 기준이다. 나머지 축은 첫 이동 때 다시 정해진다
        ctx["hold"][a] = state.axes[a]["lo"] if a in LINEAR and ctx["focus"] == "ready" else act
    state.save()


def ask_inputs(focus_only: bool) -> dict:
    print("안테나 목록:")
    db.print_table()
    q = {"antenna": ask("안테나", ANTENNA, parse_antenna)}
    if focus_only:
        return q
    q["root"] = ask("저장 위치 (전체 경로, 없으면 만듦)", SAVE_ROOT, parse_root)
    q["sample"] = ask("시편 이름 (예: SAMPLE1)", SAMPLE, df.check_name)
    print("측정 대상: " + ", ".join(f"{t} = {text}" for t, text in df.TARGETS.items()))
    q["targets"] = ask("측정 대상 (쉼표로 여러 개, 적은 순서대로)", TARGETS, parse_targets)
    q["angles"] = ask_angles()
    q["plan"] = build_plan(q["root"], q["sample"], db.ANTENNAS[q["antenna"]]["folder"], q["targets"], q["angles"])
    return q


def print_plan(q: dict):
    print("\n==================== 계획 ====================")
    spec = db.ANTENNAS[q["antenna"]]
    print(f"안테나: {q['antenna']} ({spec['model']}), 대역 폴더 {spec['folder']}")
    print(f"대상: {' -> '.join(q['targets'])}, 대상마다 TE -> TM, 각도 {', '.join(f'{d:g}' for d in q['angles'])} 도")
    print(f"점: {len(q['plan'])} 개. 멈춘 뒤 {SETTLE_S:g} 초 대기 -> 위치 확인 -> "
          + (f"{vna.NAME} 스윕 -> 저장" if USE_VNA else "측정 없음 (USE_VNA = False: 이동만 하고 파일을 만들지 않음)"))
    print(f"폴더: {q['plan'][0]['dir']}\n   ~  {q['plan'][-1]['dir']}")


# ------------------------- 실행 -------------------------
def note_positions(ctx: dict, connected: list):
    """이동하다 멈췄으면 넓게 적어 둔 위치 범위를 멈춘 자리로 좁힌다 (넓은 채로 두면 전원을 껐다 켠 뒤의 위치도 맞아 보임).
    이동 중이 아니었던 축(lo = hi)은 그대로 둔다. 밀린 자리를 있어야 할 자리로 적지 않기 위해서다."""
    state = ctx["state"]
    for a in connected:
        r, s = state.axes.get(a), mc.read_all(BOARD_ID[a])
        if r and s and r["lo"] != r["hi"] and state.near(a, s["act"]):
            state.track(a, s["act"], s["act"])
    try:
        state.save()
    except Abort as ex:
        print(f"  [경고] {ex}")


def abort(ctx: dict, connected: list, message: str):
    with mc.hold_ctrl_c():          # 정지·기록 닫기가 Ctrl+C 를 또 눌러도 끊기지 않게
        print(f"\n[중단] {message} -> {', '.join(connected) or '연결한 축 없음'}, 감속 정지")
        mc.stop_all({a: BOARD_ID[a] for a in connected}, reraise=False)
        if ctx["hold"]:                 # 서보를 켠 뒤
            note_positions(ctx, connected)
        if ctx["log"] is not None:
            ctx["log"].close("aborted", message)
        print(f"이번 실행에서 끝낸 점: {ctx['done']} 개. 축은 지금 위치에 둡니다."
              + ("" if ctx["log"] is None else " 원인을 해결한 뒤 다시 실행해서 s 를 고르면 끝낸 점은 건너뜁니다."
                 if not ctx["redo"]
                 else " 예전 데이터는 그대로입니다." if len(ctx["redo"]) == ctx["redo_n"]
                 else f" 예전 점 {ctx['redo_n'] - len(ctx['redo'])} 개의 끝남 표시를 이미 지웠습니다. "
                      "다시 실행해서 s 가 아니라 overwrite 를 고르세요."))


def new_ctx(**values) -> dict:
    """실행 하나의 상태. values 로 준 것 말고는 아직 정해지지 않은 값이다."""
    return {"antenna": None, "travel": {}, "offset": {}, "state": State(), "hold": {}, "focus": None, "home": False, "rezero": [],
            "confirmed": {}, "redo": [], "redo_n": 0, "vna": None, "vinfo": None, "rows": None, "log": None, "done": 0, **values}


def run_safely(ctx: dict, work):
    """ctx["axes"] 를 연결해 사전 확인하고 work(ctx, status) 를 부른다. Cancel (이동 전에 그만둠) 말고 어떻게 끊기든
    연결한 축을 모두 감속 정지하고, 마지막에 연결을 닫는다."""
    connected = []
    try:
        for a in ctx["axes"]:
            if not mc.connect(BOARD_ID[a], mc.AXES[a]):
                raise Abort(f"{a}: 연결 실패")
            connected.append(a)
        print("\n--- 사전 확인 (이동 없음) ---")
        work(ctx, {a: precheck(a) for a in ctx["axes"]})
    except Cancel as ex:
        print(f"취소되었습니다. {ex}")
    except Abort as ex:
        abort(ctx, connected, str(ex))
    except KeyboardInterrupt:
        abort(ctx, connected, "Ctrl+C")
    except EOFError:
        abort(ctx, connected, "입력이 끊김")
    except BaseException as ex:
        abort(ctx, connected, f"오류: {ex!r}")
        raise
    finally:
        with mc.hold_ctrl_c():
            if ctx["vna"] is not None:
                ctx["vna"].close()
            mc.close_axes(connected)


def run_measure(ctx: dict, status: dict):
    """확인 -> 초점 설정 -> 측정. run_safely 가 부른다."""
    antenna, axes, focus_only = ctx["antenna"], ctx["axes"], ctx["focus_only"]
    if SAMPLE_AXIS in axes:
        decide_zero(ctx, status)
    decide_focus(ctx, status)
    if USE_VNA and not focus_only:
        open_vna(ctx)
        choose_existing(ctx)

    turn = ("M5 원점 검색 -> " if ctx["home"] else "") + ("M5·M3·M4 0도" if SAMPLE_AXIS in axes else "회전축은 움직이지 않음")
    print("\nM1·M2: " + {"set": f"{antenna} 초점 위치로 맞춥니다 (먼 쪽 리미트까지 후퇴 -> {turn} -> 장착 확인 -> 접근)",
                         "ready": f"이미 {antenna} 초점에 맞춰져 있어 움직이지 않습니다",
                         "keep": f"지금 자리를 {antenna} 초점 위치로 씁니다 (사용자 확인)"}[ctx["focus"]])
    if ctx["focus"] == "set":
        note_pressed(status)
    print("!! 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요. 멈출 때는 Ctrl+C !!")
    if not yes("진행하려면 y 를 입력하세요 (그 외 = 취소): "):
        raise Cancel("움직이지 않았습니다")

    if ctx["vna"] is not None:
        ctx["log"] = RunLog(ctx)
    servo_on_all(ctx)
    if ctx["log"] is not None:
        print(f"기록 파일: {ctx['log'].path}")
    if ctx["focus"] == "set":
        set_focus(ctx)
    if ctx["log"] is not None:          # M5 의 0도는 초점 설정에서 정해질 수 있다
        ctx["log"].meta["settings"]["zero_pulse"] = {a: ctx["state"].axes[a]["zero"] for a in ROTARY}
        ctx["log"].save()
    if not focus_only:
        scan(ctx)
        if ctx["log"] is not None:
            ctx["log"].close("done")
        print(f"\n=== 완료: {ctx['done']} 점 ===")


def session(focus_only: bool):
    print("=== FSM " + ("안테나 초점 설정" if focus_only else "통합 측정") + " ===")
    q = ask_inputs(focus_only)
    antenna, axes = q["antenna"], tuple(mc.AXES)
    if focus_only and missing_rotary():
        axes = LINEAR
        print("M3~M5 의 값이 비어 있어 M1·M2 만 연결합니다. 혼 방향과 시편 각도는 직접 확인해야 합니다.")
    elif focus_only:
        print("다섯 축을 모두 연결합니다. M1·M2 가 뒤로 물러난 뒤 M5 와 M3·M4 는 0도로 돌아갑니다.")
    if not focus_only:
        print_plan(q)
        too_long = max(df.longest_file(p["dir"]) for p in q["plan"])
        if USE_VNA and too_long > df.MAX_PATH:
            print(f"[중단] 저장 경로가 너무 깁니다 ({too_long} 자, 한도 {df.MAX_PATH}). 더 짧은 저장 위치를 쓰세요")
            return
    problems = [f"빈 값: {m}" for m in missing_values(antenna, axes)]
    if not problems:
        problems = check_settings(antenna, axes, 0.0 if focus_only else q["angles"][-1])
    if USE_VNA and not focus_only:
        problems += [f"{vna.NAME}: {e}" for e in vna.check_settings()]
    if problems:
        print(f"\n{'[알림]' if DRY_RUN else '[중단]'} 움직이기 전에 정해야 할 것:")
        for m in problems:
            print("  - " + m)
        if any("ANGLE_SIGN" in m for m in problems):
            print(f"    + 각도: {ANGLE_PLUS}\n    {ANGLE_SIGN_HELP}")
    if DRY_RUN:
        print("\n[DRY_RUN] 연결·이동 없이 끝냅니다.")
    if problems or DRY_RUN:
        return
    for p in q.get("plan", ()):
        p["skip"] = False

    travel = focus_travel_mm(antenna)
    run_safely(new_ctx(**q, axes=axes, focus_only=focus_only, travel=travel, offset=focus_offset(travel)), run_measure)


def main(argv):
    if argv not in ([], ["focus"]):
        print("사용법: python 02_fsm_measure.py [focus]")
        return
    try:
        session(focus_only=bool(argv))
    except Cancel as ex:
        print(f"취소되었습니다. {ex}")
    except (KeyboardInterrupt, EOFError):
        print("\n취소되었습니다. 움직이지 않았습니다.")


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    finally:
        try:
            input("\nEnter 키를 누르면 종료합니다...")
        except (EOFError, KeyboardInterrupt):
            pass
