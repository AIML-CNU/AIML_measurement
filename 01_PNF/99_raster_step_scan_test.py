# -*- coding: utf-8 -*-
# 99_raster_step_scan_test.py : 측정(VNA) 없이 스캐너만 움직여 보는 xy 스캔 이동 시험. 스캔 기록 파일은 만들지 않는다.
# 동작 방식은 02_raster_step_scan.py 와 같고 점 수와 면적만 다르다. 점마다 위치 오차와 걸린 시간을 화면에 보여 준다.
# 02_raster_step_scan.py 를 불러오지 않고 이 파일과 00_Common\00_motion_common_pnf.py 만으로 실행된다.
# 실행: ..\.venv\Scripts\python.exe 99_raster_step_scan_test.py (모터가 움직임). 멈출 때는 Ctrl+C.

import sys
import os
import math
import time
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON_DIR = os.path.join(os.path.dirname(HERE), "00_Common")     # 00_motion_common_pnf.py 가 있는 공용 폴더
for _p in (COMMON_DIR, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

mc = import_module("00_motion_common_pnf")    # 파일 이름이 숫자로 시작하면 import 문을 못 써서 이렇게 부른다
S, LIMIT_MASK, ALARM_MASK, PULSE_PER_MM = mc.S, mc.LIMIT_MASK, mc.ALARM_MASK, mc.PULSE_PER_MM
BOARD_ID, mm2p = mc.BOARD_ID, mc.mm_to_pulse


# ========================= [시험 설정] =========================
TEST_N = 5                  # 작은 격자 한 변의 점 수 (5 x 5 = 25 점)
TEST_STEP_MM = 30           # 작은 격자 간격 (mm). None = STEP_MM (실제 스캔과 같은 이동 거리)
DRY_RUN = False             # True = 연결·이동 없이 계획과 예상 시간만 출력
# ============================================================

# ============ [스캔 설정] 02_raster_step_scan.py 와 같은 값으로 둔다 (다르면 tests\test_99.py 가 알려 준다) ============
STEP_MM = 3.7               # 실제 스캔의 격자 간격 (x·y 같음)
MARGIN_MM = 10.0            # 리미트에서 띄우는 최소 거리 (mm)
Z_POS_MM = 50.0             # 스캔할 때 z 위치 (사용자 지정 값, 클수록 AUT 에 가까움)
Z_SAFE_MM = 25.0            # x·y 가 격자 밖에서 움직일 때의 z 위치 (z 원점 센서 구간 약 6~20 mm 의 바깥)
PARK_MM = 3.0               # 끝난 뒤 세 축이 원점 센서 자리(위치 0)에서 축 가운데 쪽으로 이만큼 나와 대기.
                            # 센서 자리에 딱 맞춰 세우면 다음 원점 검색이 실패할 수 있어 조금 비켜 둔다

STEP_SPEED_MM_S = 5.0       # 점 사이 이동 속도
SETTLE_S = 0.5              # 점에 멈춘 뒤 위치 확인까지 기다리는 시간 (초)
POS_TOL_MM = 0.05           # 위치 오차 허용값. 넘으면 중단

# 속도 mm/s, 가감속 ms, 거리 mm. 리미트에 닿을 수 있는 이동(원점 검색·리미트 탐색)은 3 mm/s 이하 (CLAUDE.md)
ACCDEC_MS = 100                             # 점 사이·z·리미트 탐색 이동의 가감속
TRAVEL_MM_S, TRAVEL_ACCDEC_MS = 20.0, 300   # x·y 가 첫 점·대기 위치로 갈 때 (동시)
Z_SPEED_MM_S = 5.0                          # z 이동
SLOW_MM_S = 2.0                             # 리미트 탐색 (리미트에서 E-Stop 으로 멈춤)
FAST_MM_S, FAST_ACCDEC_MS = 20.0, 300       # 범위 탐색 고속 구간 (위치 이동이라 목표 앞에서 감속)
SLOW_ZONE_MM = 20.0                         # 고속 구간이 반대쪽 리미트 앞에 남기는 거리 (행정 제원 기준, 20 이상)
SEARCH_EXTRA_MM = 10.0                      # 탐색 상한 여유: 원점 검색·가까운 리미트는 행정 제원 + 이 값,
                                            # 반대쪽 리미트는 SLOW_ZONE_MM + 이 값. 넘으면 감속 정지 (센서 고장 대비)
# ============================================================

MAX_TEST_N = 21
MAX_SLOW_MM_S = 3.0                         # 리미트에 닿을 수 있는 이동의 속도 상한
AXES = ("x", "y", "z")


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
                            ("SLOW_MM_S", SLOW_MM_S, 0.1, MAX_SLOW_MM_S),
                            ("00_motion_common_pnf.ORG_MM_S", mc.ORG_MM_S, 0.1, MAX_SLOW_MM_S),
                            ("SLOW_ZONE_MM", SLOW_ZONE_MM, 20, 100), ("SETTLE_S", SETTLE_S, 0, 10),
                            ("POS_TOL_MM", POS_TOL_MM, 0.001, 0.5),
                            ("PARK_MM", PARK_MM, 1, 10)):
        if not lo <= v <= hi:
            e.append(f"{name} 는 {lo:g} ~ {hi:g}")
    if not (isinstance(TEST_N, int) and 2 <= TEST_N <= MAX_TEST_N):
        e.append(f"TEST_N 은 2 ~ {MAX_TEST_N} 정수")
    if TEST_STEP_MM is not None and not mm2p(TEST_STEP_MM) >= 1:
        e.append("TEST_STEP_MM 은 None 또는 0 보다 큰 mm")
    return e


def spec_frames() -> dict:
    """범위를 재기 전 (계획 미리 보기·DRY_RUN): 기준 위치 없음, 행정 = 제원."""
    return {a: {"ccw": None, "stroke": mc.STROKE_PULSE_REF[a]} for a in AXES}


def build_test(frames: dict):
    """x·y 범위의 중점에 놓은 TEST_N x TEST_N 격자와 지그재그 경로. (test, errors)"""
    step, margin = mm2p(STEP_MM if TEST_STEP_MM is None else TEST_STEP_MM), mm2p(MARGIN_MM)
    side = (TEST_N - 1) * step
    pts = {a: [frames[a]["stroke"] // 2 - side // 2 + i * step for i in range(TEST_N)] for a in ("x", "y")}
    errors = [f"작은 격자 한 변 {mm(side)} mm 가 {a} 행정 {mm(frames[a]['stroke'])} mm 의 리미트 {MARGIN_MM:g} mm 안쪽에 "
              f"들지 않습니다 (TEST_N·TEST_STEP_MM 을 줄이세요)"
              for a in ("x", "y") if pts[a][0] < margin or pts[a][-1] > frames[a]["stroke"] - margin]
    z_lo, z_hi = margin, frames["z"]["stroke"] - margin
    for name, v in (("Z_POS_MM", Z_POS_MM), ("Z_SAFE_MM", Z_SAFE_MM)):
        if not z_lo <= mm2p(v) <= z_hi:
            errors.append(f"{name} 가 z 허용 범위 {mm(z_lo)} ~ {mm(z_hi)} mm 밖입니다")
    path = []
    for iy, y in enumerate(pts["y"]):
        cols = range(TEST_N) if iy % 2 == 0 else range(TEST_N - 1, -1, -1)
        for ix in cols:
            path.append({"k": len(path), "ix": ix, "iy": iy, "u": {"x": pts["x"][ix], "y": y}})
    test = {"path": path, "step": step, "side": side, "z_u": mm2p(Z_POS_MM)}
    return (None if errors else test), errors


def point_s(dist: int) -> float:
    """한 점의 이동·대기·위치 확인 예상 시간 (초)."""
    return dist / PULSE_PER_MM / STEP_SPEED_MM_S + ACCDEC_MS / 1000 + SETTLE_S + 0.05


def full_scan_points() -> int:
    """실제 스캔(STEP_MM 간격으로 놓을 수 있는 가장 큰 정사각형)의 점 수."""
    half = min(mc.STROKE_PULSE_REF[a] // 2 - mm2p(MARGIN_MM) for a in ("x", "y"))
    return (2 * half // mm2p(STEP_MM) + 1) ** 2


def print_plan(test: dict):
    print("=== 99 이동 시험: 02_raster_step_scan 과 같은 동작, VNA 없음, 스캔 기록 파일 없음 ===")
    print(f"설정: 점 사이 {STEP_SPEED_MM_S:g} mm/s, 첫 점·대기 {TRAVEL_MM_S:g} mm/s (x·y 동시), "
          f"z {Z_SPEED_MM_S:g} mm/s, 대기 {SETTLE_S:g} s, 허용 오차 ±{POS_TOL_MM:g} mm")
    print(f"작은 격자: {TEST_N} x {TEST_N} = {len(test['path'])} 점, 간격 {mm(test['step'])} mm, "
          f"한 변 {mm(test['side'])} mm, 중심 = 리미트 사이 중점")
    print(f"z: x·y 가 격자 밖에서 움직일 때 {Z_SAFE_MM:g} mm, 작은 격자 {Z_POS_MM:g} mm (AUT 쪽). "
          f"끝나면 원점 센서 자리에서 {PARK_MM:g} mm 안쪽에 대기 (z 먼저, 그다음 x·y)")
    t = (len(test["path"]) - 1) * point_s(test["step"])
    print(f"예상 시간: 작은 격자 약 {fmt_dur(t)} (범위 탐색, 첫 점·대기 위치로 가는 이동은 빼고)")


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
    print(f"  {a}: 확인 완료 (지금 {s['act']:+d} pulse, 켜진 리미트: {mc.limit_text(st)})")
    return True


# ------------------------- 이동 -------------------------
def motion(fn, *args, **kw):
    """00_motion_common_pnf 의 이동 함수를 부른다. 이상이면 감속 정지 뒤 ScanAbort."""
    try:
        return fn(*args, **kw)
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
    motion(mc.run_group, label, specs, quiet)


def find_range(ctx: dict):
    """원점 검색과 리미트 탐색으로 범위를 잡아 ctx["frames"] 에 둔다.
    끝나면 z 는 Z_SAFE_MM, x 는 +LIMIT, y 는 -LIMIT 에 있다."""
    print(f"\n##### 범위 탐색 (원점 검색 {mc.ORG_MM_S:g}, 리미트 {SLOW_MM_S:g}, 고속 {FAST_MM_S:g} mm/s) #####")

    motion(mc.origin_search, ("z",), SLOW_MM_S, SEARCH_EXTRA_MM, ACCDEC_MS)     # z 먼저: AUT 에서 멀어지는 쪽
    d, lim, _sign = mc.near_end("z")
    r = motion(mc.run_group, f"z: {mc.dir_name(d)} {SLOW_MM_S:g} mm/s 로 {mc.limit_text(lim)} 까지",
               {"z": mc.vel_spec(d, SLOW_MM_S, lim, mc.STROKE_PULSE_REF["z"] + mm2p(SEARCH_EXTRA_MM), ACCDEC_MS)})
    ctx["frames"] = frames = {"z": {"ccw": r["z"]["end"]["act"], "stroke": mc.STROKE_PULSE_REF["z"]}}
    move(ctx, {"z": mm2p(Z_SAFE_MM)}, Z_SPEED_MM_S, ACCDEC_MS, f"z: {Z_SAFE_MM:g} mm 로")

    motion(mc.origin_search, ("x", "y"), SLOW_MM_S, SEARCH_EXTRA_MM, ACCDEC_MS)
    found = motion(mc.find_limits, ("x", "y"), SLOW_MM_S, FAST_MM_S, SLOW_ZONE_MM, SEARCH_EXTRA_MM, ACCDEC_MS,
                   FAST_ACCDEC_MS, FAST_ACCDEC_MS)
    for a, (near, _fast, far) in found.items():
        lo, hi = sorted((near["end"]["act"], far["end"]["act"]))
        frames[a] = {"ccw": lo, "stroke": hi - lo}
    print("\n범위 (리미트 사이 행정, 제원과 차이): " + ", ".join(
        f"{a} {mm(frames[a]['stroke'])} mm ({(frames[a]['stroke'] - mc.STROKE_PULSE_REF[a]) / PULSE_PER_MM:+.3f})"
        for a in ("x", "y")))


def prepare(ctx: dict):
    """#25 회전 방향 맞춤 (y, RAM 에만) -> 서보 ON -> 범위 탐색 -> 이번 범위로 작은 격자 계획."""
    for a in AXES:
        if not mc.motion_dir_ok(a, write=True):
            raise ScanAbort(f"{a} #25 회전 방향 확인 실패")
    for a in AXES:
        if not mc.clear_error_if_any(BOARD_ID[a]) or not mc.servo_on(BOARD_ID[a]):
            raise ScanAbort(f"{a} 서보 ON 실패")
    find_range(ctx)
    test, errors = build_test(ctx["frames"])
    if errors:
        raise ScanAbort("; ".join(errors))
    ctx["test"] = test


def go_to_first(ctx: dict):
    """작은 격자 시작 자리로: x·y 를 동시에 첫 점으로, 그다음 z 를 Z_POS_MM 으로."""
    test = ctx["test"]
    move(ctx, test["path"][0]["u"], TRAVEL_MM_S, TRAVEL_ACCDEC_MS, "x·y 첫 점(0 번)으로 (동시)")
    move(ctx, {"z": test["z_u"]}, Z_SPEED_MM_S, ACCDEC_MS, f"z 스캔 위치로: {Z_POS_MM:g} mm")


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


def visit_points(ctx: dict):
    """점마다 [바뀐 축만 x, y 순서로 한 축씩 이동 -> SETTLE_S 대기 -> 위치 확인] 하고 (점, 오차)를 하나씩 낸다."""
    test = ctx["test"]
    here = dict(test["path"][0]["u"])
    for p in test["path"]:
        for a in ("x", "y"):
            if p["u"][a] != here[a]:
                move(ctx, {a: p["u"][a]}, STEP_SPEED_MM_S, ACCDEC_MS, f"점 {p['k']}: {a} 이동", quiet=True)
                here[a] = p["u"][a]
        time.sleep(SETTLE_S)
        yield p, check_point(ctx, {"x": p["u"]["x"], "y": p["u"]["y"], "z": test["z_u"]})


def park(ctx: dict):
    """원점 센서 자리(위치 0)에서 축 가운데 쪽으로 PARK_MM 인 곳으로. z 를 먼저 물린 뒤 x·y 를 동시에 옮긴다.
    드라이브가 리미트에서 되돌아 원점을 센서의 끝 쪽 경계에 잡았으면 리미트에 가까우므로 MARGIN_MM 안쪽까지만 간다
    (원점 센서가 가까운 끝만. 반대쪽 끝에 가까운 목표는 좌표가 틀린 것이라 move 가 거부한다)."""
    margin, u = mm2p(MARGIN_MM), {}
    for a in AXES:
        f = ctx["frames"][a]
        v = -f["ccw"] - mc.near_end(a)[2] * mm2p(PARK_MM)
        u[a] = max(v, margin) if mc.near_end(a)[2] < 0 else min(v, f["stroke"] - margin)
    move(ctx, {"z": u["z"]}, Z_SPEED_MM_S, ACCDEC_MS, f"z 대기 위치로: 원점 센서 자리에서 {PARK_MM:g} mm 안쪽")
    move(ctx, {a: u[a] for a in ("x", "y")}, TRAVEL_MM_S, TRAVEL_ACCDEC_MS,
         f"x·y 대기 위치로: 원점 센서 자리에서 {PARK_MM:g} mm 안쪽 (동시)")
    print("y 는 위쪽에 있습니다. 드라이브 전원을 끄면 내려올 수 있으니 브레이크가 잡는지 확인하기 전에는 끄지 마세요.")


# ------------------------- 실행 -------------------------
def err_text(err: dict) -> str:
    return " ".join(f"{a} {um(err[a]):+6.1f}" for a in AXES) + " µm"


def run(ctx: dict, results: list):
    """범위 -> 첫 점 -> 작은 격자 -> 대기 위치. 점마다 결과를 results 에 모은다."""
    prepare(ctx)
    print(f"\n=== 작은 격자 {TEST_N} x {TEST_N} (간격 {mm(ctx['test']['step'])} mm, {STEP_SPEED_MM_S:g} mm/s) ===")
    go_to_first(ctx)
    print("  점 (ix,iy)   위치 오차 (Actual - 목표)            이동+대기+확인")
    t0 = time.monotonic()
    for p, err in visit_points(ctx):
        dt = time.monotonic() - t0
        results.append((p, err, dt))
        print(f"  {p['k']:>3} ({p['ix']},{p['iy']})   {err_text(err)}   {dt:.2f} s")
        t0 = time.monotonic()
    print("\n=== 대기 위치로 ===")
    park(ctx)


def print_report(ctx: dict, results: list, finished: bool):
    if not results:
        return
    print("\n=== 결과 ===" if finished else "\n=== 지금까지 결과 (위치 확인을 마친 점만) ===")
    if finished:
        print(f"위치 확인: 작은 격자 {len(results)} 점 모두 허용 오차 ±{POS_TOL_MM * 1000:.0f} µm 안")
    print("  축   최대|오차|    평균     RMS   (µm, 위치 확인 시점의 Actual - 목표)")
    for a in AXES:
        v = [um(e[a]) for _, e, _ in results]
        print(f"  {a}   {max(abs(x) for x in v):9.1f} {sum(v) / len(v):+8.1f} {math.sqrt(sum(x * x for x in v) / len(v)):7.1f}")
    moved = [dt for p, _, dt in results if p["k"] > 0]      # 0 번 점은 이동 없이 확인만 함
    if moved:
        mean, calc = sum(moved) / len(moved), point_s(ctx["test"]["step"])
        print(f"점당 시간 (이동한 {len(moved)} 점): 평균 {mean:.2f} s, 최대 {max(moved):.2f} s (계산 {calc:.2f} s)")
        if TEST_STEP_MM is None and finished:
            n = full_scan_points()
            print(f"02 전체 스캔 {n} 점의 이동 시간 환산: 약 {fmt_dur(n * mean)} (계산 약 {fmt_dur(n * calc)}, 측정 시간 제외)")


def abort(connected: list, message: str):
    with mc.hold_ctrl_c():          # 정지가 Ctrl+C 를 또 눌러도 끊기지 않게
        mc.stop_all({a: BOARD_ID[a] for a in connected}, reraise=False)      # 정지 먼저, 출력은 그 뒤
        print(f"\n[중단] {message} -> 세 축에 정지 명령을 보냄")
        print("축은 지금 위치에 둡니다. z 가 AUT 쪽에 있을 수 있습니다 "
              "(다시 실행하면 z 원점 검색, 곧 AUT 에서 멀어지는 이동부터 합니다).")


def session():
    errors = check_settings()
    test, e2 = build_test(spec_frames()) if not errors else (None, [])
    if errors or e2:
        print("[중단] 설정 문제:")
        for e in errors + e2:
            print("  - " + e)
        return
    print_plan(test)
    if DRY_RUN:
        print("\n[DRY_RUN] 연결·이동 없이 끝냅니다.")
        return

    ctx = {"frames": None, "test": test}
    results, connected = [], []
    try:
        for a in AXES:
            if not mc.connect(BOARD_ID[a], mc.AXES[a]):
                return
            connected.append(a)
        print("\n--- 사전 확인 (이동 없음) ---")
        if not all(precheck(a) for a in AXES):
            return
        print(f"  범위 탐색부터 합니다. 원점 검색(최대 {mc.ORG_MM_S:g} mm/s)과 리미트 탐색으로 몇 분 걸리고, x·y 가 리미트 끝까지 갑니다.")
        print("\n!! 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요. 멈출 때는 Ctrl+C !!")
        print(f"!! z 가 Z_POS_MM {Z_POS_MM:g} mm (AUT 쪽)까지 갑니다. AUT 와의 거리를 먼저 확인하세요 !!")
        if input("진행하려면 y 를 입력하세요 (그 외 = 취소): ").strip().lower() != "y":
            print("취소되었습니다.")
            return
        run(ctx, results)
        print_report(ctx, results, True)
        print("\n=== 이동 시험 완료 ===")
    except ScanAbort as ex:
        abort(connected, str(ex))
        print_report(ctx, results, False)
    except KeyboardInterrupt:
        abort(connected, "Ctrl+C")
        print_report(ctx, results, False)
    except BaseException as ex:
        abort(connected, f"오류: {ex!r}")
        raise
    finally:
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
