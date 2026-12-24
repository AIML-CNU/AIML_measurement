# -*- coding: utf-8 -*-
#####################################################################
# 99_xy_scan_test.py : 02_xy_scan 의 이동 시험 (VNA 없음, 스캔 기록 파일 없음)
#
# 02_xy_scan.py 의 이동 코드(사전 확인 precheck, 범위 check_range·prepare, 이동 move, 위치 확인 check_point,
# 대기 park)를 그대로 불러 VNA 없이 이동만 짧게 해 보고, 점마다 위치 오차와 걸린 시간을 화면에 보여 줍니다.
# 속도·가감속·SETTLE_S·POS_TOL_MM·MARGIN_MM·Z_SAFE_MM·Z_POS_MM·STEP_MM·PARK_MM·범위 탐색 설정은 02 의 값을
# 그대로 씁니다 (02 를 고치면 이 시험도 따라갑니다). 범위 기록(02 의 scan_range.json)도 02 와 같이 쓰고 남깁니다.
#
# [순서]
#   0. 사전 확인 (이동 없음): 02 와 같음 (연결, #0, #25, 리미트, 알람, 범위 기록을 쓸 수 있는지). y 입력.
#   1. #25 회전 방향 맞춤(y 만, RAM 에만) -> 서보 ON -> 범위 (02 와 같음): 기록을 쓸 수 있으면 z 만 Z_SAFE_MM 으로, 아니면 범위 탐색
#      (원점 검색 -> 리미트 탐색, 끝나면 z 는 Z_SAFE_MM).
#   2. 작은 격자: 02 격자 중심(이번 범위의 중점)에 TEST_N x TEST_N 격자를 TEST_STEP_MM 간격
#      (None 이면 02 의 STEP_MM). 첫 점까지는 x·y 동시 (02 의 TRAVEL 속도), 그다음 02 와 같은 속도·지그재그.
#      점마다 이동 -> SETTLE_S 대기 -> 위치 확인(±POS_TOL_MM). 점 사이는 한 번에 한 축만.
#   3. 대기: z 를 먼저 Z_SAFE_MM 으로, 그다음 x·y 를 동시에 PARK_MM 으로 (02 와 같음).
#   4. 결과: 축별 위치 오차(최대·평균·RMS), 점당 시간(실측 / 02 계산).
#      TEST_STEP_MM = None 이고 끝까지 돌았을 때만 02 전체 스캔의 이동 시간 환산도 낸다.
# [z] USE_SCAN_Z = False (기본): 작은 격자 동안 z 를 Z_SAFE_MM(AUT 에서 먼 쪽)에 두고 x·y 만 시험한다.
#     True: 작은 격자 동안 실제 스캔처럼 z 를 Z_POS_MM 에 둔다. z 는 x·y 와 같이 움직이지 않는다.
# [정지] Ctrl+C·리미트·알람·위치 오차·통신 실패 -> 세 축 감속 정지(FAS_MoveStop) 후 그 자리에 둔다.
#        VS Code 정지 버튼 대신 터미널에서 Ctrl+C 를 쓴다.
# [실행] ..\..\.venv\Scripts\python.exe 99_xy_scan_test.py   (모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요)
#####################################################################

import sys
import os
import math
import time
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

scan = import_module("02_xy_scan")      # 02 의 설정과 이동 함수를 그대로 쓴다
mc = scan.mc
AXES, BOARD_ID = scan.AXES, scan.BOARD_ID


# ========================= [시험 설정] =========================
TEST_N = 5                  # 작은 격자 한 변의 점 수 (5 x 5 = 25 점)
TEST_STEP_MM = 30           # 작은 격자 간격 (mm). None = 02 의 STEP_MM (실제 스캔과 같은 이동 거리)
USE_SCAN_Z = False          # False = z 는 Z_SAFE_MM 에 둠. True = 작은 격자 동안 02 의 Z_POS_MM (AUT 쪽)
DRY_RUN = False             # True = 연결·이동 없이 계획과 예상 시간만 출력
# ============================================================

MAX_TEST_N = 21


def step_pulse() -> int:
    return mc.mm_to_pulse(scan.STEP_MM if TEST_STEP_MM is None else TEST_STEP_MM)


def point_s(dist: int) -> float:
    """작은 격자 한 점: 이동 + SETTLE_S 대기 + 위치 확인 (초). 02 의 move_time_per_point 와 같은 셈."""
    return dist / mc.PULSE_PER_MM / scan.STEP_SPEED_MM_S + scan.ACCDEC_MS / 1000 + scan.SETTLE_S + 0.05


# ------------------------- 준비 (이동 없음) -------------------------
def check_settings() -> list:
    e = scan.check_settings()
    if not (isinstance(TEST_N, int) and 2 <= TEST_N <= MAX_TEST_N):
        e.append(f"TEST_N 은 2 ~ {MAX_TEST_N} 정수")
    if TEST_STEP_MM is not None and not mc.mm_to_pulse(TEST_STEP_MM) >= 1:
        e.append("TEST_STEP_MM 은 None 또는 0 보다 큰 mm")
    return e


def build_test(plan: dict):
    """02 의 격자(plan) 중심에 작은 격자 경로를 만든다. (test, errors)"""
    step = step_pulse()
    side = (TEST_N - 1) * step
    if side > plan["side"]:
        return None, [f"작은 격자 한 변 {scan.mm(side)} mm 가 02 스캔 영역 한 변 {scan.mm(plan['side'])} mm 보다 큽니다 "
                      f"(TEST_N·TEST_STEP_MM 을 줄이세요)"]
    pts = {a: [plan["center"][a] - side // 2 + i * step for i in range(TEST_N)] for a in ("x", "y")}
    path = []
    for iy, y in enumerate(pts["y"]):
        cols = range(TEST_N) if iy % 2 == 0 else range(TEST_N - 1, -1, -1)
        for ix in cols:
            path.append({"k": len(path), "ix": ix, "iy": iy, "u": {"x": pts["x"][ix], "y": y}})
    return {"path": path, "step": step, "side": side}, []


def print_plan(test: dict):
    print("=== 99 이동 시험: 02_xy_scan 의 이동 코드, VNA 없음, 스캔 기록 파일 없음 ===")
    print(f"02 설정: 점 사이 {scan.STEP_SPEED_MM_S:g} mm/s, 첫 점·대기 {scan.TRAVEL_MM_S:g} mm/s (x·y 동시), "
          f"z {scan.Z_SPEED_MM_S:g} mm/s, 대기 {scan.SETTLE_S:g} s, 허용 오차 ±{scan.POS_TOL_MM:g} mm")
    print(f"작은 격자: {TEST_N} x {TEST_N} = {len(test['path'])} 점, 간격 {scan.mm(test['step'])} mm, "
          f"한 변 {scan.mm(test['side'])} mm, 중심 = 02 격자 중심 (이번 범위의 중점)")
    z = f"작은 격자 동안 Z_POS_MM {scan.Z_POS_MM:g} mm (AUT 쪽)" if USE_SCAN_Z else "Z_SAFE_MM 에 둠 (USE_SCAN_Z = False)"
    print(f"z: {z}. 끝나면 z {scan.Z_SAFE_MM:g}, x {scan.PARK_MM['x']:g}, y {scan.PARK_MM['y']:g} mm 에 대기")
    t = (len(test["path"]) - 1) * point_s(test["step"])
    print(f"예상 시간: 작은 격자 약 {scan.fmt_dur(t)} (범위 탐색, 첫 점·대기 위치로 가는 이동은 빼고)")


# ------------------------- 실행 -------------------------
def visit(ctx: dict, here: dict, u: dict, label: str, z_target: int):
    """바뀐 축만 x -> y 순서로 한 축씩 이동하고 SETTLE_S 대기 후 위치를 확인한다 (02 의 점 사이 이동과 같음).
    (오차 dict, 걸린 초)"""
    t0 = time.monotonic()
    for a in ("x", "y"):
        if here[a] != u[a]:
            scan.move(ctx, {a: u[a]}, scan.STEP_SPEED_MM_S, scan.ACCDEC_MS, f"{label}: {a} 이동", quiet=True)
            here[a] = u[a]
    time.sleep(scan.SETTLE_S)
    err = scan.check_point(ctx, {"x": u["x"], "y": u["y"], "z": z_target})
    return err, time.monotonic() - t0


def err_text(err: dict) -> str:
    return " ".join(f"{a} {scan.um(err[a]):+6.1f}" for a in AXES) + " µm"


def run(ctx: dict, results: list):
    scan.prepare(ctx)
    test = ctx["test"] = build_test(ctx["plan"])[0]
    path = test["path"]
    print(f"\n=== 작은 격자 {TEST_N} x {TEST_N} (간격 {scan.mm(test['step'])} mm, {scan.STEP_SPEED_MM_S:g} mm/s) ===")
    scan.move(ctx, path[0]["u"], scan.TRAVEL_MM_S, scan.TRAVEL_ACCDEC_MS, "작은 격자 첫 점으로 (x·y 동시)")
    z_t = mc.mm_to_pulse(scan.Z_SAFE_MM)
    if USE_SCAN_Z:
        z_t = ctx["plan"]["z_u"]
        scan.move(ctx, {"z": z_t}, scan.Z_SPEED_MM_S, scan.ACCDEC_MS, f"z 스캔 위치로: {scan.Z_POS_MM:g} mm")
    print("  점 (ix,iy)   위치 오차 (Actual - 목표)            이동+대기+확인")
    here = dict(path[0]["u"])
    for p in path:
        err, dt = visit(ctx, here, p["u"], f"점 {p['k']}", z_t)
        results.append((p, err, dt))
        print(f"  {p['k']:>3} ({p['ix']},{p['iy']})   {err_text(err)}   {dt:.2f} s")
    print("\n=== 대기 위치로 ===")
    scan.park(ctx)


def print_report(ctx: dict, results: list, finished: bool):
    if not results:
        return
    print("\n=== 결과 ===" if finished else "\n=== 지금까지 결과 (위치 확인을 마친 점만) ===")
    if finished:
        print(f"위치 확인: 작은 격자 {len(results)} 점 모두 허용 오차 ±{scan.POS_TOL_MM * 1000:.0f} µm 안")
    print("  축   최대|오차|    평균     RMS   (µm, 위치 확인 시점의 Actual - 목표)")
    for a in AXES:
        v = [scan.um(e[a]) for _, e, _ in results]
        print(f"  {a}   {max(abs(x) for x in v):9.1f} {sum(v) / len(v):+8.1f} {math.sqrt(sum(x * x for x in v) / len(v)):7.1f}")
    moved = [dt for p, _, dt in results if p["k"] > 0]      # 0 번 점은 이동 없이 확인만 함
    if moved:
        mean = sum(moved) / len(moved)
        print(f"점당 시간 (이동한 {len(moved)} 점): 평균 {mean:.2f} s, 최대 {max(moved):.2f} s "
              f"(02 계산 {point_s(ctx['test']['step']):.2f} s)")
        if TEST_STEP_MM is None and finished:
            n = len(ctx["plan"]["path"])
            print(f"02 전체 스캔 {n} 점의 이동 시간 환산: 약 {scan.fmt_dur(n * mean)} "
                  f"(02 계산 약 {scan.fmt_dur(n * scan.move_time_per_point())}, 측정 시간 제외)")


def abort(connected: list, message: str):
    with mc.hold_ctrl_c():          # 정지가 Ctrl+C 를 또 눌러도 끊기지 않게
        print(f"\n[중단] {message} -> 세 축 감속 정지")
        mc.stop_all({a: BOARD_ID[a] for a in connected}, reraise=False)
        print("축은 지금 위치에 둡니다." + (" z 가 AUT 쪽(Z_POS_MM)에 있을 수 있습니다." if USE_SCAN_Z else "")
              + f" 다시 실행하면 z 부터 {scan.Z_SAFE_MM:g} mm 로 물립니다 (전원을 껐다 켰으면 범위 탐색부터).")


def session():
    errors = check_settings()
    plan, e2 = scan.build_plan(scan.spec_frames()) if not errors else (None, [])
    test, e3 = build_test(plan) if plan else (None, [])
    if errors or e2 or e3:
        print("[중단] 설정 문제:")
        for e in errors + e2 + e3:
            print("  - " + e)
        return
    print_plan(test)
    if DRY_RUN:
        print("\n[DRY_RUN] 연결·이동 없이 끝냅니다.")
        return

    ctx = {"frames": None, "plan": plan, "test": test}
    results, connected = [], []
    try:
        for a in AXES:
            if not mc.connect(BOARD_ID[a], mc.AXES[a]):
                return
            connected.append(a)
        print("\n--- 사전 확인 (이동 없음) ---")
        if not all(scan.precheck(a) for a in AXES):
            return
        scan.check_range(ctx)
        print("\n!! 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요. 멈출 때는 Ctrl+C !!")
        if USE_SCAN_Z:
            print(f"!! z 가 Z_POS_MM {scan.Z_POS_MM:g} mm (AUT 쪽)까지 갑니다. AUT 와의 거리를 먼저 확인하세요 !!")
        if input("진행하려면 y 를 입력하세요 (그 외 = 취소): ").strip().lower() != "y":
            print("취소되었습니다.")
            return
        run(ctx, results)
        print_report(ctx, results, True)
        print("\n=== 이동 시험 완료 ===")
    except scan.ScanAbort as ex:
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
