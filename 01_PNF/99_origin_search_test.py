# -*- coding: utf-8 -*-
#####################################################################
# 99_origin_search_test.py : 드라이브 원점 검색(FAS_MoveOriginSingleAxis) 입회 시험 (한 축만, VNA 없음)
#
# 02 의 범위 탐색이 쓰는 원점 검색이 시작 위치에 따라 실제 드라이브에서 어떻게 끝나는지 본다.
# 원점 검색 설정(Method 0 원점 센서, 방향, 3 mm/s, 찾기 0.5 mm/s, 50 ms)은 02 와 같고 RAM 에만 쓴다.
# "가까운 끝" = 원점 검색 방향의 리미트 (x·z -LIMIT, y +LIMIT). 원점 센서는 그 끝에서 약 5~21 mm 에 있다.
# [순서] 사전 확인(02 와 같음) -> y 입력 -> 02 의 범위 기록을 지움 -> #25 회전 방향 맞춤(y 만, RAM 에만) -> 서보 ON
#   -> 가까운 끝까지 2 mm/s (위치 기준을 잡음)
#   -> START_MM 마다: 가까운 끝에서 그만큼 안쪽으로 이동 -> 원점 검색 -> 결과·상태 플래그 출력
#      -> (리미트에서 멈췄으면 BACK_MM 벗어남) -> 가까운 끝까지 2 mm/s 로 가서 원점과 끝 사이 거리를 잰다
#   원점 검색이 검색 반대쪽으로 02 의 ORG_BACK_MM(30 mm) 넘게 가면 감속 정지하고 중단한다.
#   -> START_MM 첫 값 위치에서 끝. 마지막에 위치마다 결과 표.
# START_MM 기본: 40 (센서 바깥, 02 의 보통 경우), 12 (센서 구간 안), 3 (끝과 센서 사이 -> 리미트에 닿을 것으로 예상).
# 이 시험의 원점 검색은 위치 카운터를 다시 정하므로 02 의 범위 기록(scan_range.json)을 지운다 (다음 02·99 는 범위 탐색부터).
# 고른 축만 연결하고 움직인다. z 는 가까운 끝이 AUT 에서 먼 쪽이라 먼 끝에서 START_MM 최대값 안쪽에서만 움직인다.
# x·y 를 시험할 때 z 는 움직이지 않으니 프로브가 AUT 에 가까우면 먼저 물린다.
# [정지] Ctrl+C·알람·통신 실패·그 밖의 오류 -> 감속 정지(FAS_MoveStop) 후 그 자리에 둔다.
# [실행] ..\.venv\Scripts\python.exe 99_origin_search_test.py   (모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요)
#####################################################################

import sys
import os
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

scan = import_module("02_xy_scan")      # 원점 검색·리미트 탐색 설정과 사전 확인은 02 의 것을 쓴다
mc = scan.mc
S, BOARD_ID, mm2p = scan.S, scan.BOARD_ID, scan.mm2p


# ========================= [시험 설정] =========================
AXIS = "y"                  # 시험할 축 (x, y, z 중 하나)
START_MM = [40.0, 12.0, 3.0]    # 원점 검색 시작 위치 (가까운 끝에서 안쪽으로 mm)
DRY_RUN = False             # True = 연결·이동 없이 계획만 출력
# ============================================================

MOVE_MM_S = 5.0             # 시작 위치로 갈 때 (목표는 리미트에서 START_MM 안쪽)
BACK_MM = 3.0               # 리미트 위에 있을 때 벗어나는 거리


def near_end(a: str):
    """가까운 끝 쪽 (방향, 리미트 비트, 카운터 부호)."""
    d = scan.ORG_DIR[a]
    return (d, S.FFLAG_HWPOSILMT, 1) if d == mc.CW else (d, S.FFLAG_HWNEGALMT, -1)


def check_settings() -> list:
    e = scan.check_settings()
    if AXIS not in scan.AXES:
        e.append("AXIS 는 x, y, z 중 하나")
    elif not START_MM or not all(2.0 <= v <= 60.0 for v in START_MM):
        e.append("START_MM 은 2 ~ 60 mm")
    return e


def print_plan():
    d, lim, _ = near_end(AXIS)
    print(f"=== 99 원점 검색 시험: {AXIS} 축, 가까운 끝 = {mc.limit_text(lim)} ===")
    print(f"원점 검색: Method 0, {mc.dir_name(d)}, {scan.ORG_MM_S:g} mm/s, 찾기 {scan.ORG_SEARCH_MM_S:g} mm/s, "
          f"{scan.ORG_ACCDEC_MS} ms (02 와 같음, RAM 에만 씀). 리미트 탐색 {scan.SLOW_MM_S:g} mm/s")
    print(f"시작 위치 (가까운 끝에서 mm): {', '.join(f'{v:g}' for v in START_MM)}")
    if AXIS == "z":
        print(f"z 는 AUT 에서 먼 끝에서 {max(START_MM):g} mm 안쪽에서만 움직입니다.")
    else:
        print(f"{AXIS} 가 {mc.limit_text(lim)} 끝까지 갑니다. z 는 움직이지 않습니다.")


def end_pos(a: str) -> int:
    """가까운 끝까지 SLOW 로 가서 멈춘 위치 (pulse)."""
    d, lim, _ = near_end(a)
    cap = mc.STROKE_PULSE_REF[a] + mm2p(scan.SEARCH_EXTRA_MM)
    r = mc.run_group(f"{a}: {scan.SLOW_MM_S:g} mm/s 로 가까운 끝까지",
                     {a: mc.vel_spec(d, scan.SLOW_MM_S, lim, cap, scan.ACCDEC_MS)})
    return r[a]["end"]["act"]


def go(a: str, target: int, title: str):
    s = mc.read_all(BOARD_ID[a])
    if s is None:
        raise mc.MotionAbort(f"{a}: 상태 읽기 실패")
    mc.run_group(title, {a: mc.abs_spec(s["act"], target, MOVE_MM_S, scan.ACCDEC_MS, scan.ACCDEC_MS)})


def origin_once(a: str) -> str:
    """원점 검색 1 회. 결과 이름 (origin / org_limit / org_fail)."""
    spec = mc.org_spec(scan.ORG_DIR[a], scan.ORG_MM_S, mc.STROKE_PULSE_REF[a] + mm2p(scan.SEARCH_EXTRA_MM),
                       mm2p(scan.ORG_BACK_MM))
    try:
        x = mc.run_group(f"{a}: 원점 검색", {a: spec})[a]
    except mc.MotionAbort as ex:
        x = ex.results.get(a)
        if x is None or x["reason"] not in ("org_limit", "org_fail"):
            raise
    if x["end"] is not None:
        print(f"      상태 플래그 (원점 검색 끝): {mc.flag_text(x['end']['st'])}")
    return x["reason"]


def run(a: str, rows: list):
    bd = BOARD_ID[a]
    if not mc.motion_dir_ok(a, write=True):
        raise mc.MotionAbort(f"{a} #25 회전 방향 확인 실패")
    if not mc.clear_error_if_any(bd) or not mc.servo_on(bd):
        raise mc.MotionAbort(f"{a} 서보 ON 실패")
    if not mc.set_origin_params(bd, scan.org_params(a)):
        raise mc.MotionAbort(f"{a} 원점 검색 파라미터 쓰기 실패")
    _d, _lim, sign = near_end(a)
    mc.back_off_limits((a,), BACK_MM, scan.SLOW_MM_S, scan.ACCDEC_MS)
    end = end_pos(a)
    for v in START_MM:
        go(a, end - sign * mm2p(v), f"{a}: 가까운 끝에서 {v:g} mm 로")
        reason = origin_once(a)
        if reason != "origin":
            mc.back_off_limits((a,), BACK_MM, scan.SLOW_MM_S, scan.ACCDEC_MS)
        end = end_pos(a)                    # 원점 검색이 위치 카운터를 다시 정하므로 끝 위치도 다시 잰다
        dist = abs(end) if reason == "origin" else None     # 원점 = 0 pulse (#20)
        rows.append((v, reason, dist))
        print(f"  -> {v:g} mm 에서 시작: {mc.REASON_TEXT[reason]}"
              + (f", 원점과 끝 사이 {scan.mm(dist)} mm" if dist is not None else ""))
    go(a, end - sign * mm2p(START_MM[0]), f"{a}: 가까운 끝에서 {START_MM[0]:g} mm 로 (끝)")


def print_rows(rows: list):
    if not rows:
        return
    print("\n=== 결과 ===\n  시작 (끝에서 mm)   결과                              원점-끝 (mm)")
    for v, reason, dist in rows:
        print(f"  {v:>10g}         {mc.REASON_TEXT[reason]:<32} {scan.mm(dist) if dist is not None else '-':>10}")
    d = [x for _v, _r, x in rows if x is not None]
    if len(d) > 1:
        print(f"원점-끝 거리 차이 (최대 - 최소): {(max(d) - min(d)) * 1000 / mc.PULSE_PER_MM:.1f} µm")


def abort(connected: list, message: str):
    with mc.hold_ctrl_c():          # 정지가 Ctrl+C 를 또 눌러도 끊기지 않게
        print(f"\n[중단] {message} -> 감속 정지")
        mc.stop_all({x: BOARD_ID[x] for x in connected}, reraise=False)


def session():
    errors = check_settings()
    if errors:
        print("[중단] 설정 문제:\n" + "\n".join("  - " + e for e in errors))
        return
    print_plan()
    if DRY_RUN:
        print("\n[DRY_RUN] 연결·이동 없이 끝냅니다.")
        return
    a, rows, connected = AXIS, [], []
    try:
        if not mc.connect(BOARD_ID[a], mc.AXES[a]):
            return
        connected.append(a)
        print("\n--- 사전 확인 (이동 없음) ---")
        if not scan.precheck(a):
            return
        print("\n!! 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요. 멈출 때는 Ctrl+C !!")
        if input("진행하려면 y 를 입력하세요 (그 외 = 취소): ").strip().lower() != "y":
            print("취소되었습니다.")
            return
        if os.path.exists(scan.RANGE_FILE):
            os.remove(scan.RANGE_FILE)
            print(f"02 의 범위 기록을 지웠습니다 ({scan.RANGE_FILE}). 다음 02·99 실행은 범위 탐색부터 합니다.")
        run(a, rows)
        print_rows(rows)
        print("\n=== 원점 검색 시험 완료 ===")
    except mc.MotionAbort as ex:
        abort(connected, str(ex))
        print_rows(rows)
    except KeyboardInterrupt:
        abort(connected, "Ctrl+C")
        print_rows(rows)
    except BaseException as ex:
        abort(connected, f"오류: {ex!r}")
        raise
    finally:
        for x in connected:
            mc.FAS_Close(BOARD_ID[x])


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
