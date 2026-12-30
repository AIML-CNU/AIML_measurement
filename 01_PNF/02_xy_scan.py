# -*- coding: utf-8 -*-
#####################################################################
# 02_xy_scan.py : z 고정 xy 정사각형 격자 스캔
#
# 범위: 좌표는 드라이브 원점 검색으로 잡은 위치 카운터(pulse)이고, 각 축의 -LIMIT 정지 위치가 좌표 0 이다.
#       잰 범위는 RANGE_FILE(scan_range.json)에 남긴다. 실행할 때 아래가 모두 맞으면 그 기록을 그대로 쓴다
#       (y 입력 전에 보고, y 입력 뒤 움직이기 전에 한 번 더 본다).
#         - 세 축 모두 원점 완료(ORIGINRETOK)가 켜져 있다 (드라이브 전원을 껐다 켜면 꺼진다).
#         - 세 축 RAM 원점 검색 파라미터 #14~#18 이 이 파일의 값과 같다 (다른 설정으로 원점 검색을 했으면 다름).
#         - 세 축 #25 회전 방향이 기준값이다.
#         - 기록이 있고, 지금 위치가 기록 범위 안이다 (RANGE_TOL_MM).
#         - FORCE_RANGE 가 False 다 (GUI 로 원점 검색을 했거나 #25 를 바꿨으면 True 로 한 번 실행).
#       하나라도 아니면 범위 탐색을 한다 (기록을 먼저 지움, 도중에 멈추면 다음에 처음부터):
#         1. z: 원점 검색 (CCW = AUT 에서 먼 쪽) -> SLOW 로 -LIMIT -> Z_SAFE_MM.
#         2. x·y 동시: 원점 검색 (x CCW, y CW. 원점 센서가 가까운 끝 쪽)
#            -> SLOW 로 가까운 리미트 (x -LIMIT, y +LIMIT)
#            -> FAST 위치 이동으로 반대쪽 리미트 SLOW_ZONE_MM 앞까지 (거리 = 행정 제원 - SLOW_ZONE_MM)
#            -> SLOW 로 반대쪽 리미트 (x +LIMIT, y -LIMIT). 잰 행정은 화면에 제원과 함께 나온다.
#         원점 검색은 드라이브 기능(Method 0, 원점 센서)이고 파라미터 #14~#18 은 실행마다 RAM 에만 쓴다
#         (#19 오프셋·#21 센서 논리는 0 인지 확인만). 리미트 위에서 시작한 축은 먼저 BACKOFF_MM 벗어난다.
#         원점 검색이 검색 방향 리미트에서 멈춘 축(원점 센서와 리미트 사이에서 시작)은 BACKOFF_MM 물러나
#         못 찾은 축만 한 번 더 찾는다 (축마다 한 번). 검색 반대쪽으로 ORG_BACK_MM 넘게 가면 감속 정지하고 중단한다.
# 격자: 크기는 00_motion_common_pnf.STROKE_PULSE_REF(행정 제원)로 정하고(실행마다 같은 점 수), 중심은 이번 범위의 중점이다.
#       STEP_MM 간격으로 놓을 수 있는 가장 큰 정사각형 (양 끝 리미트에서 MARGIN_MM 안쪽).
#       잰 행정이 제원보다 짧아 격자가 리미트 MARGIN_MM 안쪽에 들지 않으면 스캔 전에 중단한다.
# 순서: 사전 확인 -> 범위 기록 확인 -> VNA 연결·측정 설정 읽기(USE_VNA) -> y 입력 -> 범위 기록 다시 확인
#       -> y 축 #25 회전 방향이 기준값과 다르면 RAM 에만 기준값을 씀 (전원을 켜면 ROM 값 0 이라 매번 씀) -> 서보 ON
#       -> 범위 (기록 사용이면 z 를 Z_SAFE_MM 으로, 아니면 범위 탐색) -> x·y 동시에 첫 점 -> z 를 Z_POS_MM
#       -> 점마다 [이동 -> SETTLE_S 대기 -> 위치 확인 -> 측정(measure_at_point) -> 기록]
#       -> 끝나면 z 를 먼저 Z_SAFE_MM 으로 물린 뒤 x·y 를 동시에 PARK_MM 으로.
#       경로는 왼쪽 아래 점에서 x 방향으로 한 줄씩 지그재그(ㄹ). 점 사이는 한 번에 한 축만 움직인다.
#       z 는 x·y 와 같이 움직이지 않고, x·y 가 스캔 밖에서 움직일 때는 Z_SAFE_MM 에 있다.
# 측정: measure_at_point() 가 VNA 스윕 1 회를 하고 끝날 때까지 기다린다. 모터가 멈추고 위치 확인이
#       끝난 뒤에만 스윕하고, 스윕이 끝나야 다음 이동을 한다.
# VNA: 아래 vna = import_module("00_zna_common") 의 모듈이 맡는다 (지금은 R&S ZNA, 설정은 00_zna_common.py 맨 위).
#       이 파일은 그 모듈의 NAME, VnaError, check_settings(), Vna().open()/sweep()/close(), print_info() 만 쓴다.
#       다른 VNA 를 쓰려면 같은 이름을 갖춘 모듈을 만들고 그 한 줄의 모듈 이름만 바꾼다.
# 좌표: 각 축 CCW 끝(-LIMIT 정지 위치)에서 잰 mm. x 0 = 왼쪽, y 0 = 아래, z 0 = AUT 에서 가장 먼 끝(클수록 AUT 쪽).
#       기록의 x_mm·y_mm 는 격자 중심 기준 mm 다.
# 정지: Ctrl+C·리미트·알람·위치 오차·통신 실패·VNA 오류 -> 세 축 감속 정지(FAS_MoveStop) 후 그 자리에 둔다.
#       리미트에서는 드라이브 #12 대로 E-Stop 으로 멈춘다 (그래서 리미트에 닿을 수 있는 이동은 3 mm/s 이하).
#       스윕 중에는 모터가 멈춰 있다. 그때의 Ctrl+C 가 언제 먹는지는 VNA 모듈 맨 위에 적혀 있다.
#       VS Code 정지 버튼 대신 Ctrl+C 를 쓴다. 상태 읽기가 잠깐(COMM_RETRY_S) 실패한 것은 다시 읽고 계속한다.
# 이어 하기: 중단될 때 출력된 기록 이름을 RESUME_FILE 에 넣고 다시 실행하면, 끝낸 점 다음부터 같은 파일에 이어 저장한다.
#       끝낸 점은 기록 파일에서 찾는다 (csv 에 있고 측정 데이터가 비어 있지 않은 점). 격자·z·VNA 측정 설정이
#       앞 기록과 다르거나 이미 끝난 스캔이면 움직이기 전에 거부한다. 격자 중심이 POS_TOL_MM 넘게 달라졌으면 첫 점으로 가기 전에 중단한다.
# 기록: scan_logs\scan_날짜_시각.csv (점마다 한 줄) + 같은 이름 .json (설정·격자·범위·VNA 설정·결과, 실행마다의 내용은 runs)
#       + USE_VNA 이면 _sdata.npy (복소 S, [점 번호 k, S-파라미터, 주파수]) 와 _freq_hz.npy (주파수)
#####################################################################

import sys
import os
import csv
import json
import time
import shutil
import datetime
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON_DIR = os.path.join(os.path.dirname(HERE), "00_Common")     # 00_motion_common_pnf.py, 00_zna_common.py 가 있는 공용 폴더
for _p in (COMMON_DIR, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

# 파일 이름이 숫자로 시작하면 import 문을 못 써서 import_module 로 부른다
mc = import_module("00_motion_common_pnf")
S, LIMIT_MASK, ALARM_MASK, PULSE_PER_MM = mc.S, mc.LIMIT_MASK, mc.ALARM_MASK, mc.PULSE_PER_MM
BOARD_ID, mm2p = mc.BOARD_ID, mc.mm_to_pulse
vna = import_module("00_zna_common")    # VNA 모듈. 다른 VNA 는 같은 이름을 갖춘 모듈로 이 이름만 바꾼다


# ========================= [스캔 설정] =========================
STEP_MM = 3.7               # 격자 간격 (x·y 같음). Ka-band 40 GHz 의 λ/2 = 3.747 mm 이하
MARGIN_MM = 10.0            # 리미트에서 띄우는 최소 거리 (mm)

Z_POS_MM = 50.0             # 스캔할 때 z 위치 (사용자 지정 값, 클수록 AUT 에 가까움)
Z_SAFE_MM = 25.0            # x·y 가 스캔 밖에서 움직일 때와 끝난 뒤의 z 위치 (z 원점 센서 구간 약 6~20 mm 의 바깥)
PARK_MM = {"x": 25.0, "y": 10.0}    # 끝나면 x·y 를 둘 위치. x 는 원점 센서 구간(약 5~20 mm) 바깥, y 는 아래쪽

STEP_SPEED_MM_S = 5.0       # 점 사이 이동 속도
SETTLE_S = 0.5              # 점에 멈춘 뒤 측정까지 기다리는 시간 (초)
POS_TOL_MM = 0.05           # 측정 직전 위치 오차 허용값. 넘으면 중단

FORCE_RANGE = False         # True = 범위 기록이 맞아도 범위 탐색을 다시 함 (GUI 로 원점 검색을 했을 때 등)
USE_VNA = True              # True = 점마다 VNA 측정 (주소·채널은 VNA 모듈 맨 위). 모든 S-파라미터를 저장. False = 이동만
DRY_RUN = False             # True = 연결·이동 없이 격자와 예상 시간만 출력
RESUME_FILE = ""            # "" = 새 스캔. 중단된 스캔을 이어 하려면 그 기록 이름 (예: "scan_20270105_093000")
# ============================================================

# 속도 mm/s, 가감속 ms, 거리 mm. 리미트에 닿을 수 있는 이동(원점 검색·리미트 탐색)은 3 mm/s 이하 (CLAUDE.md)
ACCDEC_MS = 100                             # 점 사이·z·리미트 탐색 이동의 가감속
TRAVEL_MM_S, TRAVEL_ACCDEC_MS = 20.0, 300   # x·y 가 첫 점·대기 위치로 갈 때 (동시)
Z_SPEED_MM_S = 5.0                          # z 이동
SLOW_MM_S = 2.0                             # 리미트 탐색 (리미트에서 E-Stop 으로 멈춤)
ORG_MM_S, ORG_SEARCH_MM_S, ORG_ACCDEC_MS = 3.0, 0.5, 50    # 원점 검색 (#14, #15, #16)
ORG_DIR = {"x": mc.CCW, "y": mc.CW, "z": mc.CCW}           # 원점 검색 방향 (#18) = 원점 센서가 가까운 끝 쪽
FAST_MM_S, FAST_ACCDEC_MS = 20.0, 300       # 범위 탐색 고속 구간 (위치 이동이라 목표 앞에서 감속)
SLOW_ZONE_MM = 20.0                         # 고속 구간이 반대쪽 리미트 앞에 남기는 거리 (행정 제원 기준, 20 이상)
SEARCH_EXTRA_MM = 10.0                      # 리미트 탐색 상한 = 남은 거리 + 이 값. 넘으면 감속 정지 (센서 고장 대비)
BACKOFF_MM = 25.0                           # 원점 검색 전 리미트 위에 있거나 원점 검색이 리미트에서 멈춘 축이
                                            # 물러나는 거리 (원점 센서 구간 약 5~21 mm 바깥까지)
ORG_BACK_MM = 30.0                          # 원점 검색이 검색 반대쪽으로 갈 수 있는 거리 상한 (원점 센서 구간 폭 약 15 mm)
RANGE_TOL_MM = 1.0                          # 지금 위치가 범위 기록 밖으로 이만큼 넘으면 기록을 쓰지 않음
MAX_SLOW_MM_S = 3.0                         # 리미트에 닿을 수 있는 이동의 속도 상한
LAMBDA_HALF_MM = 3.747                      # 40 GHz λ/2. 간격이 이보다 크면 경고
AXES = ("x", "y", "z")
RANGE_FILE = os.path.join(HERE, "scan_range.json")
LOG_DIR = os.path.join(HERE, "scan_logs")
DISK_RESERVE_BYTES = 1_000_000_000   # 측정 데이터 파일 말고도 남겨 둘 디스크 공간 (1 GB)
RESUME_KEYS = ("STEP_MM", "MARGIN_MM", "Z_POS_MM", "USE_VNA")      # 이어 할 때 앞 기록과 같아야 하는 설정
VNA_SAME_KEYS = ("channel", "params", "n_freq", "if_bw_hz", "power_dbm", "sweep_count")    # 이어 할 때 같아야 하는 VNA 설정
LOG_HEADER = ["k", "ix", "iy", "x_mm", "y_mm", "x_err_um", "y_err_um", "z_err_um", "meas_s", "t_s"]


class ScanAbort(Exception):
    pass


def mm(p) -> str:
    return f"{p / PULSE_PER_MM:.3f}"


def um(p) -> float:
    return p * 1000.0 / PULSE_PER_MM


def fmt_dur(sec: float) -> str:
    h, rem = divmod(int(round(sec)), 3600)
    m, s = divmod(rem, 60)
    return f"{h}시간 {m}분" if h else f"{m}분 {s}초" if m else f"{s}초"


# ------------------------- 준비 (이동 없음) -------------------------
def check_settings() -> list:
    e = []
    for name, v, lo, hi in (("STEP_MM", STEP_MM, 0.001, 100), ("MARGIN_MM", MARGIN_MM, 5, 50),
                            ("STEP_SPEED_MM_S", STEP_SPEED_MM_S, 0.1, 20), ("TRAVEL_MM_S", TRAVEL_MM_S, 0.1, 20),
                            ("FAST_MM_S", FAST_MM_S, 0.1, 20), ("Z_SPEED_MM_S", Z_SPEED_MM_S, 0.1, 5),
                            ("SLOW_MM_S", SLOW_MM_S, 0.1, MAX_SLOW_MM_S), ("ORG_MM_S", ORG_MM_S, 0.1, MAX_SLOW_MM_S),
                            ("SLOW_ZONE_MM", SLOW_ZONE_MM, 20, 100), ("SETTLE_S", SETTLE_S, 0, 10),
                            ("POS_TOL_MM", POS_TOL_MM, 0.001, 0.5),
                            *((f"PARK_MM['{a}']", PARK_MM[a], MARGIN_MM, 50) for a in ("x", "y"))):
        if not lo <= v <= hi:
            e.append(f"{name} 는 {lo:g} ~ {hi:g}")
    if not isinstance(RESUME_FILE, str):
        e.append('RESUME_FILE 은 "" 또는 기록 이름 문자열')
    return e


def spec_frames() -> dict:
    """범위를 재기 전 (계획 미리 보기·DRY_RUN): 기준 위치 없음, 행정 = 제원."""
    return {a: {"ccw": None, "stroke": mc.STROKE_PULSE_REF[a]} for a in AXES}


def build_plan(frames: dict):
    """정사각형 격자와 지그재그 경로. 점 수는 행정 제원으로, 중심은 frames 의 행정 중점으로 정한다. (plan, errors)"""
    step, margin = mm2p(STEP_MM), mm2p(MARGIN_MM)
    half = min(mc.STROKE_PULSE_REF[a] // 2 - margin for a in ("x", "y"))    # 중점에서 양쪽으로 갈 수 있는 거리
    n_int = 2 * half // step if half > 0 else 0                            # 한 변의 간격 수
    if n_int < 1:
        return None, [f"간격 {STEP_MM:g} mm 로는 격자를 만들 수 없습니다 (가능한 한 변 {mm(max(2 * half, 0))} mm)"]
    side = n_int * step
    center = {a: frames[a]["stroke"] // 2 for a in ("x", "y")}
    pts = {a: [center[a] - side // 2 + i * step for i in range(n_int + 1)] for a in ("x", "y")}

    errors = [f"{a} 잰 행정 {mm(frames[a]['stroke'])} mm 로는 격자(한 변 {mm(side)} mm)가 리미트 {MARGIN_MM:g} mm 안쪽에 "
              f"들지 않습니다 (00_motion_common_pnf.STROKE_PULSE_REF 제원 {mm(mc.STROKE_PULSE_REF[a])} mm 를 확인하세요)"
              for a in ("x", "y") if pts[a][0] < margin or pts[a][-1] > frames[a]["stroke"] - margin]
    z_lo, z_hi = margin, frames["z"]["stroke"] - margin
    for name, v in (("Z_POS_MM", Z_POS_MM), ("Z_SAFE_MM", Z_SAFE_MM)):
        if not z_lo <= mm2p(v) <= z_hi:
            errors.append(f"{name} 가 z 허용 범위 {mm(z_lo)} ~ {mm(z_hi)} mm 밖입니다")

    path = []
    for iy, y in enumerate(pts["y"]):
        cols = range(n_int + 1) if iy % 2 == 0 else range(n_int, -1, -1)
        for ix in cols:
            path.append({"k": len(path), "ix": ix, "iy": iy, "u": {"x": pts["x"][ix], "y": y}})
    plan = {"center": center, "side": side, "n": n_int + 1, "pts": pts, "path": path, "z_u": mm2p(Z_POS_MM)}
    return (None if errors else plan), errors


def move_time_per_point() -> float:
    """점 하나의 이동·대기·확인 예상 시간 (초, 측정 제외)."""
    return STEP_MM / STEP_SPEED_MM_S + ACCDEC_MS / 1000 + SETTLE_S + 0.05


def print_summary(plan: dict, start_k: int):
    c, n = plan["center"], plan["n"]
    print("=== xy 정사각형 격자 스캔 (z 고정) ===")
    print(f"격자: {n} x {n} = {n * n} 점, 간격 {mm(mm2p(STEP_MM))} mm, 한 변 {mm(plan['side'])} mm, "
          f"중심 = 리미트 사이 중점 (제원으로 x {mm(c['x'])}, y {mm(c['y'])} mm)")
    print(f"z: x·y 가 스캔 밖에서 움직일 때 {Z_SAFE_MM:g} mm, 스캔 {Z_POS_MM:g} mm. "
          f"끝나면 z {Z_SAFE_MM:g}, x {PARK_MM['x']:g}, y {PARK_MM['y']:g} mm 에 대기 (CCW 끝에서)")
    meas = f"{vna.NAME} 스윕" if USE_VNA else "측정 없음 (USE_VNA = False)"
    print(f"점마다: 이동 {STEP_SPEED_MM_S:g} mm/s -> {SETTLE_S:g} 초 대기 -> 위치 확인(±{POS_TOL_MM:g} mm) -> {meas}")
    left = len(plan["path"]) - start_k
    print(f"예상 시간: 약 {fmt_dur(left * move_time_per_point())} ({start_k} 번 점부터 {left} 점, "
          f"측정·범위 탐색 시간 제외)")
    if STEP_MM > LAMBDA_HALF_MM:
        print(f"[경고] 간격 {STEP_MM:g} mm 가 40 GHz λ/2({LAMBDA_HALF_MM} mm)보다 큽니다.")


# ------------------------- 확인 (이동 없음) -------------------------
def precheck(a: str) -> bool:
    """문제가 있으면 이유를 출력하고 False. 위치는 범위를 확인하기 전이라 보지 않는다."""
    bd = BOARD_ID[a]
    if not mc.check_resolution(bd):
        return False
    if not mc.motion_dir_ok(a):
        return False
    s = mc.read_all(bd)
    if s is None:
        print(f"[중단] {a}: 상태 읽기 실패")
        return False
    st = s["st"]
    problem = (
        "+LIMIT 과 -LIMIT 이 동시에 켜져 있습니다. 배선·센서를 확인하세요" if st & LIMIT_MASK == LIMIT_MASK else
        f"알람이 켜져 있습니다 ({mc.flag_text(st & ALARM_MASK)})" if st & ALARM_MASK else None)
    if problem:
        print(f"[중단] {a}: {problem}")
        return False
    print(f"  {a}: 확인 완료 (지금 {s['act']:+d} pulse, 켜진 리미트: {mc.limit_text(st)}, "
          f"원점 완료 {'켜짐' if st & S.FFLAG_ORIGINRETOK else '꺼짐'})")
    return True


def org_params(a: str) -> dict:
    """a 축 원점 검색 파라미터 {번호: 값} (#14~#18)."""
    return mc.origin_params(ORG_DIR[a], ORG_MM_S, ORG_SEARCH_MM_S, ORG_ACCDEC_MS)


def load_range():
    """범위 기록을 쓸 수 있으면 (frames, 측정 시각), 아니면 (None, 이유). frames = {축: {ccw, stroke}} (pulse)."""
    if FORCE_RANGE:
        return None, "FORCE_RANGE = True"
    try:
        with open(RANGE_FILE, encoding="utf-8") as f:
            rec = json.load(f)
        frames = {a: {"ccw": int(rec["minus_pulse"][a]), "stroke": int(rec["stroke_pulse"][a])} for a in AXES}
    except FileNotFoundError:
        return None, "범위 기록 없음"
    except (OSError, ValueError, KeyError, TypeError) as ex:
        return None, f"범위 기록을 읽지 못함 ({ex!r})"
    tol = mm2p(RANGE_TOL_MM)
    for a in AXES:
        s = mc.read_all_retry(BOARD_ID[a])
        if s is None:
            return None, f"{a} 상태 읽기 실패"
        if not s["st"] & S.FFLAG_ORIGINRETOK:
            return None, f"{a} 원점 완료가 꺼져 있음 (드라이브 전원을 껐다 켰음)"
        if mc.read_param(BOARD_ID[a], mc.SERVO2_MOTIONDIR) != mc.EXPECTED_MOTIONDIR[a]:
            return None, f"{a} #25 회전 방향이 기준값과 다름 (범위를 잰 좌표와 맞지 않음)"
        for no, v in org_params(a).items():
            if mc.read_param(BOARD_ID[a], no) != v:
                return None, f"{a} RAM 원점 검색 파라미터 #{no} 가 02 값({v})과 다름 (다른 설정으로 원점 검색을 했을 수 있음)"
        f = frames[a]
        if not f["ccw"] - tol <= s["act"] <= f["ccw"] + f["stroke"] + tol:
            return None, f"{a} 지금 위치 {s['act']:+d} pulse 가 기록 범위 밖"
    return frames, rec.get("measured_at", "?")


# ------------------------- 이동 -------------------------
def group(title: str, specs: dict, quiet: bool = False) -> dict:
    try:
        return mc.run_group(title, specs, quiet)
    except mc.MotionAbort as ex:
        raise ScanAbort(str(ex))


def move(ctx: dict, u: dict, speed: float, accdec_ms: int, label: str, quiet: bool = False):
    """u = {축: CCW 끝에서 잰 pulse} 로 위치 이동 (여러 축이면 동시에). 목표는 리미트에서 MARGIN_MM 안쪽."""
    margin, specs = mm2p(MARGIN_MM), {}
    for a, v in u.items():
        f = ctx["frames"][a]
        if not margin <= v <= f["stroke"] - margin:
            raise ScanAbort(f"{label}: {a} 목표 {mm(v)} mm 가 허용 범위 밖")
        s = mc.read_all_retry(BOARD_ID[a])
        if s is None:
            raise ScanAbort(f"{label}: {a} 상태 읽기 실패")
        specs[a] = mc.abs_spec(s["act"], f["ccw"] + v, speed, accdec_ms, accdec_ms)
    group(label, specs, quiet)


def origin_search(axes):
    """axes 를 동시에 원점 검색한다 (드라이브 Method 0, 파라미터는 RAM 에만 씀). 검색 방향 리미트에서 멈춘 축은
    BACKOFF_MM 물러나고, 원점을 못 찾은 축만 다시 찾는다 (리미트에서 멈춰 다시 찾는 것은 축마다 한 번)."""
    for a in axes:
        if not mc.set_origin_params(BOARD_ID[a], org_params(a)):
            raise ScanAbort(f"{a} 원점 검색 파라미터 쓰기 실패")
    todo, retried = list(axes), set()
    try:
        mc.back_off_limits(todo, BACKOFF_MM, SLOW_MM_S, ACCDEC_MS)
        while todo:
            specs = {a: mc.org_spec(ORG_DIR[a], ORG_MM_S, mc.STROKE_PULSE_REF[a] + mm2p(SEARCH_EXTRA_MM),
                                    mm2p(ORG_BACK_MM)) for a in todo}
            try:
                mc.run_group(f"{'·'.join(todo)}: 원점 검색 {ORG_MM_S:g} mm/s" + (" (다시)" if retried else ""), specs)
                return
            except mc.MotionAbort as ex:
                if not ex.bad or any(ex.results[a]["reason"] != "org_limit" or a in retried for a in ex.bad):
                    raise
                print(f"  {', '.join(ex.bad)}: 원점 센서와 리미트 사이에서 시작함 -> {BACKOFF_MM:g} mm 물러나 다시 찾음")
                todo = [a for a in todo if ex.results[a]["reason"] != "origin"]
                retried.update(ex.bad)
                mc.back_off_limits(todo, BACKOFF_MM, SLOW_MM_S, ACCDEC_MS)    # 리미트에서 멈춘 축은 모두
    except mc.MotionAbort as ex:
        raise ScanAbort(f"원점 검색: {ex}")


def save_range(frames: dict):
    rec = {"measured_at": datetime.datetime.now().isoformat(timespec="seconds"),
           "minus_pulse": {a: frames[a]["ccw"] for a in AXES},
           "stroke_pulse": {a: frames[a]["stroke"] for a in AXES},
           "note": "02_xy_scan 범위 탐색. 드라이브 원점 검색 좌표의 pulse. minus = -LIMIT 정지 위치 (좌표 0), "
                   "x·y 행정 = 잰 값, z 행정 = 제원. 원점 완료가 꺼지면(전원을 껐다 켬) 쓰지 않는다"}
    with open(RANGE_FILE, "w", encoding="utf-8") as f:
        json.dump(rec, f, ensure_ascii=False, indent=2)


def find_range(ctx: dict):
    """원점 검색과 리미트 탐색으로 범위를 잡아 ctx["frames"] 와 RANGE_FILE 에 둔다.
    끝나면 z 는 Z_SAFE_MM, x 는 +LIMIT, y 는 -LIMIT 에 있다."""
    if os.path.exists(RANGE_FILE):
        os.remove(RANGE_FILE)               # 도중에 멈추면 다음 실행에서 처음부터 다시 탐색하도록
    ref, extra, zone = mc.STROKE_PULSE_REF, mm2p(SEARCH_EXTRA_MM), mm2p(SLOW_ZONE_MM)
    NEG, POS, CW, CCW = S.FFLAG_HWNEGALMT, S.FFLAG_HWPOSILMT, mc.CW, mc.CCW
    print(f"\n##### 범위 탐색 (원점 검색 {ORG_MM_S:g}, 리미트 {SLOW_MM_S:g}, 고속 {FAST_MM_S:g} mm/s) #####")

    origin_search(("z",))                   # z 먼저: CCW = AUT 에서 멀어지는 쪽
    r = group(f"z: CCW {SLOW_MM_S:g} mm/s 로 -LIMIT 까지", {"z": mc.vel_spec(CCW, SLOW_MM_S, NEG, ref["z"] + extra, ACCDEC_MS)})
    ctx["frames"] = frames = {"z": {"ccw": r["z"]["end"]["act"], "stroke": ref["z"]}}
    move(ctx, {"z": mm2p(Z_SAFE_MM)}, Z_SPEED_MM_S, ACCDEC_MS, f"z: {Z_SAFE_MM:g} mm 로")

    origin_search(("x", "y"))
    r = group(f"x·y: {SLOW_MM_S:g} mm/s 로 가까운 리미트까지 (x -LIMIT, y +LIMIT, 동시)",
              {"x": mc.vel_spec(CCW, SLOW_MM_S, NEG, ref["x"] + extra, ACCDEC_MS),
               "y": mc.vel_spec(CW, SLOW_MM_S, POS, ref["y"] + extra, ACCDEC_MS)})
    near = {a: r[a]["end"]["act"] for a in ("x", "y")}
    group(f"x·y: {FAST_MM_S:g} mm/s 로 반대쪽 리미트 {SLOW_ZONE_MM:g} mm 앞까지 (동시)",
          {"x": mc.abs_spec(near["x"], near["x"] + ref["x"] - zone, FAST_MM_S, FAST_ACCDEC_MS, FAST_ACCDEC_MS),
           "y": mc.abs_spec(near["y"], near["y"] - ref["y"] + zone, FAST_MM_S, FAST_ACCDEC_MS, FAST_ACCDEC_MS)})
    r = group(f"x·y: {SLOW_MM_S:g} mm/s 로 반대쪽 리미트까지 (x +LIMIT, y -LIMIT, 동시)",
              {"x": mc.vel_spec(CW, SLOW_MM_S, POS, zone + extra, ACCDEC_MS),
               "y": mc.vel_spec(CCW, SLOW_MM_S, NEG, zone + extra, ACCDEC_MS)})
    far = {a: r[a]["end"]["act"] for a in ("x", "y")}
    frames["x"] = {"ccw": near["x"], "stroke": far["x"] - near["x"]}
    frames["y"] = {"ccw": far["y"], "stroke": near["y"] - far["y"]}
    save_range(frames)
    print("\n범위 (리미트 사이 행정, 제원과 차이): " + ", ".join(
        f"{a} {mm(frames[a]['stroke'])} mm ({(frames[a]['stroke'] - ref[a]) / PULSE_PER_MM:+.3f})" for a in ("x", "y")))
    print(f"범위 기록: {RANGE_FILE}")


def prepare(ctx: dict):
    """범위 기록 다시 확인 -> #25 회전 방향 맞춤 (y, RAM 에만) -> 서보 ON
    -> 범위 (기록 사용이면 z 를 Z_SAFE_MM 으로, 아니면 범위 탐색) -> 이번 범위로 격자 계획.
    y 입력을 기다리는 동안 상태가 바뀌었을 수 있어 범위 기록을 한 번 더 확인한다."""
    if ctx["frames"] is not None:
        ctx["frames"], note = load_range()
        if ctx["frames"] is None:
            print(f"  범위 기록을 더는 쓸 수 없습니다 ({note}) -> 범위 탐색")
    for a in AXES:
        if not mc.motion_dir_ok(a, write=True):
            raise ScanAbort(f"{a} #25 회전 방향 확인 실패")
    for a in AXES:
        if not mc.clear_error_if_any(BOARD_ID[a]) or not mc.servo_on(BOARD_ID[a]):
            raise ScanAbort(f"{a} 서보 ON 실패")
    if ctx["frames"] is None:
        find_range(ctx)
    else:
        move(ctx, {"z": mm2p(Z_SAFE_MM)}, Z_SPEED_MM_S, ACCDEC_MS, f"z: {Z_SAFE_MM:g} mm 로 (x·y 이동 전)")
    plan, errors = build_plan(ctx["frames"])
    if errors:
        raise ScanAbort("; ".join(errors))
    ctx["plan"] = plan
    print(f"격자 중심 (CCW 끝에서): x {mm(plan['center']['x'])}, y {mm(plan['center']['y'])} mm")


def park(ctx: dict):
    """z 를 먼저 Z_SAFE_MM 으로 물린 뒤 x·y 를 동시에 PARK_MM 으로."""
    move(ctx, {"z": mm2p(Z_SAFE_MM)}, Z_SPEED_MM_S, ACCDEC_MS, f"z 대기 위치로: {Z_SAFE_MM:g} mm")
    move(ctx, {a: mm2p(PARK_MM[a]) for a in ("x", "y")}, TRAVEL_MM_S, TRAVEL_ACCDEC_MS,
         f"x·y 대기 위치로: x {PARK_MM['x']:g}, y {PARK_MM['y']:g} mm (동시)")


def check_point(ctx: dict, targets: dict) -> dict:
    """세 축 상태와 위치 오차를 확인한다. targets = {축: CCW 끝에서 pulse}. {축: 오차 pulse}"""
    tol, err = mm2p(POS_TOL_MM), {}
    for a in AXES:
        s = mc.read_all_retry(BOARD_ID[a])
        if s is None:
            raise ScanAbort(f"{a} 상태 읽기 실패")
        st = s["st"]
        if st & (LIMIT_MASK | ALARM_MASK | S.FFLAG_ERRORALL | S.FFLAG_EMGSTOP) or not st & S.FFLAG_SERVOON:
            raise ScanAbort(f"{a} 이상 상태 ({mc.flag_text(st)})")
        err[a] = s["act"] - ctx["frames"][a]["ccw"] - targets[a]
        if abs(err[a]) > tol:
            raise ScanAbort(f"{a} 위치 오차 {err[a]:+d} pulse (허용 ±{tol})")
    return err


def measure_at_point(ctx: dict, p: dict):
    """VNA 스윕 1 회 -> 복소 배열 [S-파라미터, 주파수]. VNA 를 쓰지 않으면 None.
    모터가 멈추고 위치 확인이 끝난 뒤 불린다. 스윕이 끝날 때까지 돌아오지 않으므로
    다음 이동은 스윕이 끝난 뒤에 시작된다."""
    v = ctx.get("vna")
    if v is None:
        return None
    try:
        return v.sweep()
    except vna.VnaError as ex:
        raise ScanAbort(f"점 {p['k']}: {vna.NAME} 측정 실패 ({ex})")


# ------------------------- 기록 -------------------------
def sdata_bytes(plan: dict, vinfo: dict) -> int:
    """_sdata.npy 크기 (complex128 = 16 byte)."""
    return len(plan["path"]) * len(vinfo["params"]) * vinfo["n_freq"] * 16


def csv_ends(csv_path: str) -> list:
    """csv 에 0 번 점부터 빠짐없이 적힌 데까지. ends[n] = 점 n 개까지의 파일 크기 (byte). 덜 적힌 줄부터는 세지 않는다."""
    with open(csv_path, "rb") as f:
        lines = f.read().splitlines(keepends=True)
    ends = [len(lines[0])]
    for k, line in enumerate(lines[1:]):
        cells = line.decode("ascii", "replace").split(",")
        if not line.endswith(b"\n") or len(cells) != len(LOG_HEADER) or cells[0] != str(k):
            break
        ends.append(ends[-1] + len(line))
    return ends


def load_resume(plan: dict) -> dict:
    """RESUME_FILE 기록을 읽어 이어 할 점을 찾는다 (파일은 바꾸지 않음). 이어 할 수 없으면 ScanAbort.
    {base: 확장자 없는 경로, meta: json 내용, start_k: 이어 할 점, csv_size: 끝낸 점까지의 csv 크기}"""
    name = os.path.splitext(os.path.basename(RESUME_FILE))[0]
    base = os.path.join(LOG_DIR, name)
    try:
        with open(base + ".json", encoding="utf-8") as f:
            meta = json.load(f)
        if meta["status"] == "done":
            raise ScanAbort(f"{name} 은 이미 끝난 스캔입니다. 새로 스캔하려면 RESUME_FILE = \"\" 로 두세요")
        diff = [f"{k} {meta['settings'][k]!r} -> {globals()[k]!r}" for k in RESUME_KEYS if meta["settings"][k] != globals()[k]]
        if diff or meta["grid_n"] != plan["n"]:
            raise ScanAbort(f"{name} 과 설정이 다릅니다 ({', '.join(diff) or '격자 점 수'}). 앞 기록과 같게 맞추세요")
        ends = csv_ends(base + ".csv")
        n = len(ends) - 1
        if USE_VNA:
            import numpy as np
            v = meta["vna"]
            data = np.load(os.path.join(LOG_DIR, v["data_file"]), mmap_mode="r")
            if list(data.shape) != v["data_shape"]:
                raise ValueError(f"측정 데이터 모양 {data.shape}")
            # 측정 데이터는 줄 끝마다 디스크에 쓰므로, 전원이 나갔을 때 비어 있을 수 있는 것은 마지막 한 줄이다
            n = next((k for k in range(max(0, n - plan["n"]), n) if np.isnan(data[k]).any()), n)
            del data
    except (OSError, ValueError, LookupError, TypeError) as ex:
        raise ScanAbort(f"RESUME_FILE 의 기록을 읽지 못했습니다: {base} ({ex!r})")
    if not 0 < n < len(plan["path"]):
        raise ScanAbort(f"{name} 에 " + ("끝낸 점이 없습니다. RESUME_FILE = \"\" 로 두고 새로 스캔하세요" if n == 0 else
                                       "모든 점이 이미 있습니다"))
    return {"base": base, "meta": meta, "start_k": n, "csv_size": ends[n]}


def vna_changes(old: dict, info: dict) -> list:
    """앞 기록(json 의 vna)과 지금 VNA 측정 설정이 다른 항목."""
    import numpy as np
    changed = [k for k in VNA_SAME_KEYS if old.get(k) != info.get(k)]
    if not np.array_equal(np.load(os.path.join(LOG_DIR, old["freq_file"])), info["freq_hz"]):
        changed.append("freq_hz")
    return changed


class ScanLog:
    """csv (점마다 한 줄) + json (설정·결과) + VNA 를 쓰면 _sdata.npy·_freq_hz.npy.
    resume(load_resume 의 결과)을 주면 새로 만들지 않고 그 파일들에 이어 쓴다."""

    def __init__(self, plan: dict, vinfo=None, frames=None, resume=None):
        self.sdata = None
        run = {"start_k": resume["start_k"] if resume else 0,
               "started_at": datetime.datetime.now().isoformat(timespec="seconds"), "status": "running",
               "settings": {k: globals()[k] for k in ("STEP_MM", "MARGIN_MM", "Z_POS_MM", "Z_SAFE_MM", "STEP_SPEED_MM_S",
                                                        "SETTLE_S", "POS_TOL_MM", "USE_VNA")}}
        if frames is not None:
            run["reference"] = {
                "ccw_end_pulse": {a: frames[a]["ccw"] for a in AXES},
                "stroke_pulse": {a: frames[a]["stroke"] for a in AXES},
                "note": "ccw_end_pulse = -LIMIT 정지 위치 (좌표 0, 드라이브 원점 검색 좌표의 pulse). "
                        "x·y 행정 = 범위 탐색으로 잰 값, z 행정 = 00_motion_common_pnf.STROKE_PULSE_REF"}
        if resume:
            self._reopen(resume, vinfo)
        else:
            self._create(plan, vinfo, run)
        self.meta["runs"].append(run)
        self.meta["status"] = "running"
        self.save_meta()
        self.w = csv.writer(self.f)
        if not resume:
            self.w.writerow(LOG_HEADER)

    def _reopen(self, resume: dict, vinfo):
        base, self.meta = resume["base"], resume["meta"]
        self.json_path = base + ".json"
        last = self.meta["runs"][-1]
        if last["status"] == "running":         # 파이썬이 강제로 끝나 기록을 닫지 못함
            last.update(status="aborted", message="기록을 닫지 못하고 끝남", last_done_k=resume["start_k"] - 1)
        self.meta["last_done_k"] = resume["start_k"] - 1
        if vinfo is not None:
            import numpy as np
            self.sdata = np.load(os.path.join(LOG_DIR, self.meta["vna"]["data_file"]), mmap_mode="r+")
        os.truncate(base + ".csv", resume["csv_size"])      # 덜 적힌 마지막 줄이 있으면 잘라 낸다
        self.f = open(base + ".csv", "a", newline="", encoding="utf-8")
        print(f"이어 쓰는 기록 파일: {base}.csv ({resume['start_k']} 번 점부터)")

    def _create(self, plan: dict, vinfo, run: dict):
        os.makedirs(LOG_DIR, exist_ok=True)
        base = os.path.join(LOG_DIR, "scan_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        while os.path.exists(base + ".csv"):
            base += "_"
        self.json_path = base + ".json"
        self.meta = {
            "started_at": run["started_at"], "status": "running", "settings": run["settings"],
            "center_mm_from_ccw_end": {a: plan["center"][a] / PULSE_PER_MM for a in ("x", "y")},
            "grid_n": plan["n"], "side_mm": plan["side"] / PULSE_PER_MM, "n_points": len(plan["path"]),
            "last_done_k": None, "runs": [],
        }
        if vinfo is not None:
            import numpy as np
            shape = (len(plan["path"]), len(vinfo["params"]), vinfo["n_freq"])
            data_path, freq_path = base + "_sdata.npy", base + "_freq_hz.npy"
            np.save(freq_path, vinfo["freq_hz"])
            self.sdata = np.lib.format.open_memmap(data_path, mode="w+", dtype=np.complex128, shape=shape)
            self.sdata[:] = complex(float("nan"), float("nan"))     # 측정하지 않은 점은 NaN 으로 남는다
            self.sdata.flush()
            self.meta["vna"] = dict(
                {k: v for k, v in vinfo.items() if k != "freq_hz"},
                model=vna.NAME, module=vna.__name__,
                data_file=os.path.basename(data_path), freq_file=os.path.basename(freq_path), data_shape=list(shape),
                data_layout="sdata[k, i, freq] = 복소 S (실수 + 허수j). k = csv 의 점 번호, "
                            "i = params 의 순서 (S-파라미터), freq = freq_file. 측정하지 않은 점은 NaN")
            print(f"측정 데이터: {data_path} ({sdata_bytes(plan, vinfo) / 1e6:.0f} MB)")
        self.f = open(base + ".csv", "w", newline="", encoding="utf-8-sig")
        print(f"기록 파일: {base}.csv")

    def save_meta(self):
        with open(self.json_path, "w", encoding="utf-8") as f:
            json.dump(self.meta, f, ensure_ascii=False, indent=2)

    def point(self, p: dict, center: dict, err: dict, meas_s: float, t_s: float, data=None):
        if data is not None:
            self.sdata[p["k"]] = data
        self.w.writerow([p["k"], p["ix"], p["iy"], mm(p["u"]["x"] - center["x"]), mm(p["u"]["y"] - center["y"]),
                         *(f"{um(err[a]):.1f}" for a in AXES), f"{meas_s:.3f}", f"{t_s:.3f}"])
        self.f.flush()
        self.meta["last_done_k"] = p["k"]

    def flush(self):
        """측정 데이터를 디스크에 쓴다 (줄 끝마다)."""
        if self.sdata is not None:
            self.sdata.flush()

    def close(self, status: str, message: str = ""):
        self.f.close()
        if self.sdata is not None:
            self.sdata.flush()
            self.sdata = None
        end = {"status": status, "message": message, "ended_at": datetime.datetime.now().isoformat(timespec="seconds")}
        self.meta.update(end)
        self.meta["runs"][-1].update(end, last_done_k=self.meta["last_done_k"])
        self.save_meta()


# ------------------------- 스캔 이동 (02 와 99_xy_scan_test 가 함께 쓴다) -------------------------
def go_to_first(ctx: dict, first: dict):
    """스캔 시작 자리로: x·y 를 동시에 첫 점으로, 그다음 z 를 Z_POS_MM 으로."""
    move(ctx, first["u"], TRAVEL_MM_S, TRAVEL_ACCDEC_MS, f"x·y 첫 점({first['k']} 번)으로 (동시)")
    move(ctx, {"z": ctx["plan"]["z_u"]}, Z_SPEED_MM_S, ACCDEC_MS, f"z 스캔 위치로: {Z_POS_MM:g} mm")


def visit_points(ctx: dict, path: list):
    """path 의 점마다 [바뀐 축만 x, y 순서로 한 축씩 이동 -> SETTLE_S 대기 -> 위치 확인] 하고 (점, 오차)를 하나씩 낸다.
    첫 점에는 go_to_first 로 이미 가 있어야 한다. 부르는 쪽이 그 점의 일(측정·기록·출력)을 끝내고
    다음 점을 달라고 할 때까지 움직이지 않는다."""
    here = dict(path[0]["u"])
    for p in path:
        for a in ("x", "y"):
            if p["u"][a] != here[a]:
                move(ctx, {a: p["u"][a]}, STEP_SPEED_MM_S, ACCDEC_MS, f"점 {p['k']}: {a} 이동", quiet=True)
                here[a] = p["u"][a]
        time.sleep(SETTLE_S)
        yield p, check_point(ctx, {"x": p["u"]["x"], "y": p["u"]["y"], "z": ctx["plan"]["z_u"]})


# ------------------------- 실행 -------------------------
def check_resume_center(plan: dict, old_mm: dict):
    """이어 할 때 격자 중심이 앞 기록과 POS_TOL_MM 안에서 같은지 본다 (범위 탐색을 다시 했으면 조금 달라질 수 있음)."""
    diff = {a: plan["center"][a] / PULSE_PER_MM - old_mm[a] for a in ("x", "y")}
    text = ", ".join(f"{a} {d * 1000:+.1f}" for a, d in diff.items())
    if any(abs(d) > POS_TOL_MM for d in diff.values()):
        raise ScanAbort(f"격자 중심이 앞 기록과 {text} µm 다릅니다 (허용 ±{POS_TOL_MM * 1000:g}). 이어 할 수 없습니다")
    print(f"격자 중심이 앞 기록과 같은지 확인: 차이 {text} µm")


def run(ctx: dict):
    prepare(ctx)
    plan, resume = ctx["plan"], ctx["resume"]
    path = plan["path"]
    start_k = resume["start_k"] if resume else 0
    if resume:
        check_resume_center(plan, resume["meta"]["center_mm_from_ccw_end"])
    go_to_first(ctx, path[start_k])

    log = ctx["log"] = ScanLog(plan, ctx.get("vinfo"), ctx["frames"], resume)
    ctx["record"] = os.path.splitext(os.path.basename(log.json_path))[0]
    n = len(path)
    print(f"\n=== 스캔 시작: 점 {start_k} ~ {n - 1} (멈추려면 Ctrl+C) ===")
    t0 = time.monotonic()
    for p, err in visit_points(ctx, path[start_k:]):
        t_m = time.monotonic()
        data = measure_at_point(ctx, p)
        meas_s = time.monotonic() - t_m
        log.point(p, plan["center"], err, meas_s, time.monotonic() - t0, data)
        ctx["done_k"] = p["k"]
        if p["ix"] == (plan["n"] - 1 if p["iy"] % 2 == 0 else 0):      # 줄 끝
            log.flush()
            done = p["k"] - start_k + 1
            el = time.monotonic() - t0
            print(f"  줄 {p['iy'] + 1}/{plan['n']} 끝 (점 {p['k']}). 경과 {fmt_dur(el)}, "
                  f"남은 시간 약 {fmt_dur(el / done * (n - 1 - p['k']))}, "
                  f"오차 x {um(err['x']):+.1f} y {um(err['y']):+.1f} z {um(err['z']):+.1f} µm"
                  + (f", 측정 {meas_s:.2f} s" if data is not None else ""))
    log.close("done", f"{n - start_k} 점, {fmt_dur(time.monotonic() - t0)}")
    ctx["log"] = None
    print(f"\n=== 스캔 완료: {n - start_k} 점, {fmt_dur(time.monotonic() - t0)} ===")
    park(ctx)


def abort(ctx: dict, connected: list, message: str):
    with mc.hold_ctrl_c():          # 정지·기록 닫기가 Ctrl+C 를 또 눌러도 끊기지 않게
        print(f"\n[중단] {message} -> 세 축 감속 정지")
        mc.stop_all({a: BOARD_ID[a] for a in connected}, reraise=False)
        if ctx.get("log"):
            ctx["log"].close("aborted", message)
        done, last = ctx["done_k"], len(ctx["plan"]["path"]) - 1
        if done is None:
            print("끝낸 점은 없습니다.")
        elif done < last:
            print(f"마지막으로 끝낸 점: {done} 번. 이어 하려면 RESUME_FILE = \"{ctx['record']}\" 로 실행하세요 "
                  "(같은 파일에 이어 저장합니다).")
        print("축은 지금 위치에 둡니다. z 가 AUT 쪽에 있을 수 있습니다 "
              f"(다시 실행하면 z 부터 {Z_SAFE_MM:g} mm 로 물립니다. 전원을 껐다 켰으면 범위 탐색부터 합니다).")


def open_vna(ctx: dict) -> bool:
    """VNA 연결·측정 설정 읽기 (모터 이동 없음). 측정 데이터 파일이 들어갈 디스크 공간도 확인한다."""
    print(f"\n--- {vna.NAME} 연결·측정 설정 읽기 (이동 없음) ---")
    ctx["vna"] = vna.Vna()
    try:
        info = ctx["vinfo"] = ctx["vna"].open()
    except vna.VnaError as ex:
        print(f"[중단] {vna.NAME}: {ex}")
        return False
    vna.print_info(info)
    plan, resume = ctx["plan"], ctx["resume"]
    if resume:
        changed = vna_changes(resume["meta"]["vna"], info)
        if changed:
            print(f"[중단] {vna.NAME} 측정 설정이 앞 기록과 다릅니다 ({', '.join(changed)}). 앞 기록과 같게 맞추세요")
            return False
    need = 0 if resume else sdata_bytes(plan, info)          # 이어 할 때는 파일이 이미 있다
    free = shutil.disk_usage(HERE).free
    if need + DISK_RESERVE_BYTES > free:
        print(f"[중단] 측정 데이터 파일 {need / 1e6:.0f} MB 를 쓸 디스크 공간이 모자랍니다 (남은 공간 {free / 1e6:.0f} MB)")
        return False
    left = len(plan["path"]) - (resume["start_k"] if resume else 0)
    per = move_time_per_point() + info["sweep_time_s"] * info["sweep_count"]
    print(f"  측정 데이터 파일: {sdata_bytes(plan, info) / 1e6:.0f} MB")
    print(f"  측정 포함 예상 시간: 약 {fmt_dur(left * per)} (스윕 시간 포함, 데이터 전송 시간 제외)")
    return True


def check_range(ctx: dict):
    """범위 기록을 쓸지 정해 ctx["frames"] 에 둔다 (None = 범위 탐색). 이동 없음."""
    frames, note = load_range()
    ctx["frames"] = frames
    if frames is None:
        print(f"  범위 탐색을 합니다 ({note}). 원점 검색(최대 {ORG_MM_S:g} mm/s)과 리미트 탐색으로 몇 분 걸립니다 "
              "(y 원점 검색이 가장 김). x·y 가 리미트 끝까지 갑니다.")
    else:
        print(f"  범위 기록 사용 ({note} 측정): " + ", ".join(f"{a} 행정 {mm(frames[a]['stroke'])} mm" for a in AXES))


def session():
    errors = check_settings()
    plan, e2 = build_plan(spec_frames()) if not errors else (None, [])
    if errors or e2:
        print("[중단] 설정 문제:")
        for e in errors + e2:
            print("  - " + e)
        return
    resume = None
    if RESUME_FILE:
        try:
            resume = load_resume(plan)
        except ScanAbort as ex:
            print(f"[중단] {ex}")
            return
        print(f"이어 하기: {os.path.basename(resume['base'])} 의 {resume['start_k']} 번 점부터 같은 파일에 저장")
    print_summary(plan, resume["start_k"] if resume else 0)
    v_problems = vna.check_settings() if USE_VNA else []
    if DRY_RUN:
        for e in v_problems:
            print(f"[알림] {vna.NAME}: {e}")
        print("\n[DRY_RUN] 연결·이동 없이 끝냅니다.")
        return
    if v_problems:
        print(f"[중단] {vna.NAME} 설정 문제 ({vna.__name__}.py 맨 위를 고치거나, 이동만 하려면 USE_VNA = False):")
        for e in v_problems:
            print("  - " + e)
        return

    ctx = {"frames": None, "plan": plan, "log": None, "vna": None, "vinfo": None, "resume": resume,
           "done_k": resume["start_k"] - 1 if resume else None,                     # 마지막으로 끝낸 점
           "record": os.path.basename(resume["base"]) if resume else None}          # 기록 이름 (이어 할 때 넣는 값)
    connected = []
    try:
        for a in AXES:
            if not mc.connect(BOARD_ID[a], mc.AXES[a]):
                return
            connected.append(a)
        print("\n--- 사전 확인 (이동 없음) ---")
        if not all(precheck(a) for a in AXES):
            return
        check_range(ctx)
        if USE_VNA and not open_vna(ctx):
            return
        print("\n!! 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요. 멈출 때는 Ctrl+C !!")
        if input("진행하려면 y 를 입력하세요 (그 외 = 취소): ").strip().lower() != "y":
            print("취소되었습니다.")
            return
        run(ctx)
    except ScanAbort as ex:
        abort(ctx, connected, str(ex))
    except KeyboardInterrupt:
        abort(ctx, connected, "Ctrl+C")
    except BaseException as ex:
        abort(ctx, connected, f"오류: {ex!r}")
        raise
    finally:
        if ctx["vna"] is not None:
            ctx["vna"].close()
        for a in connected:
            mc.FAS_Close(BOARD_ID[a])


def main():
    try:
        session()
    finally:
        try:
            input("Enter 키를 누르면 종료합니다...")
        except (EOFError, KeyboardInterrupt):
            pass


if __name__ == "__main__":
    main()
