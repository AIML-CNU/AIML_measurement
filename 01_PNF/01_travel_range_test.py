# -*- coding: utf-8 -*-
# 01_travel_range_test.py : x·y·z 세 축의 가동 범위(리미트 ~ 리미트 길이)를 동시에 재는 코드. VNA·안테나 없이 실행한다.
# 원점 검색 -> 원점 센서가 가까운 리미트까지 저속 -> 실측해 둔 길이로 반대쪽 리미트 앞까지 고속 -> 저속으로 반대쪽 리미트
# -> 결과 출력·axis_limits.json 저장 -> 원점 센서 자리로 돌아와 끝난다.
# 실행: python 01_travel_range_test.py (세 축) 또는 python 01_travel_range_test.py x y (고른 축만). 멈출 때는 Ctrl+C.

import sys
import os
import json
import datetime
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON_DIR = os.path.join(os.path.dirname(HERE), "00_Common")     # 00_motion_common_pnf.py 가 있는 공용 폴더
for _p in (COMMON_DIR, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

mc = import_module("00_motion_common_pnf")    # 파일 이름이 숫자로 시작하면 import 문을 못 써서 이렇게 부른다
CW, CCW, S, LIMIT_MASK = mc.CW, mc.CCW, mc.S, mc.LIMIT_MASK
BOARD_ID = mc.BOARD_ID
LIMITS_FILE = os.path.join(HERE, "axis_limits.json")     # 측정 결과 기록 (축마다 최근 1 회)


# ========================= [설정] =========================
SLOW_MM_S = 2.0                 # 리미트에 닿을 수 있는 이동의 속도 (실제 mm/s). 리미트에서는 E-Stop 으로 멈춤
FAST_MM_S = 20.0                # 고속 구간 속도 (실제 mm/s)
SLOW_ZONE_MM = 20.0             # 고속 구간 뒤 반대쪽 리미트까지 저속으로 갈 거리 (행정 제원 기준).
                                #   고속 구간 = STROKE_PULSE_REF - 이 값 (x 461.9, y 467.6, z 277.0 mm)
PARK_MM = 3.0                   # 끝난 뒤 원점 센서 자리(위치 0)에서 축 가운데 쪽으로 이만큼 나와 대기.
                                #   센서 자리에 딱 맞춰 세우면 다음 원점 검색이 실패할 수 있어 조금 비켜 둠
SEARCH_EXTRA_MM = 30.0          # 탐색 상한 여유: 원점 검색·가까운 리미트는 (전체 길이 + 이 값), 반대쪽 저속은 (남은 길이 + 이 값)
                                #   까지 가도 끝나지 않으면 감속 정지하고 끝냄 (센서 고장 대비)
SLOW_ACCDEC_MS = 100            # 저속 이동의 가감속 시간 (ms). 이동마다 Ex 옵션으로 보냄 (드라이브 #3·#4 는 그대로)
FAST_ACCEL_MS = 300             # 고속 구간 가속 시간 (ms)
FAST_DECEL_MS = 300             # 고속 구간 감속 시간 (ms). 20 mm/s 에서 감속 거리 약 3 mm

# 설정 실수를 막는 상한 (보통 바꾸지 않음)
MAX_SLOW_MM_S = 3.0             # SLOW 상한 (리미트 접촉 속도. CLAUDE.md 규칙)
MAX_FAST_MM_S = 50.0            # FAST 상한
MIN_SLOW_ZONE_MM = 10.0         # SLOW_ZONE_MM 의 하한
MAX_SLOW_ZONE_MM = 100.0        # SLOW_ZONE_MM 의 상한

AXIS_ORDER = ("x", "y", "z")
# ============================================================

ACTIVE = []                     # 이번 실행에서 움직이는 축 (stop_all 이 씀)


class Abort(Exception):
    """측정을 멈춰야 하는 상황. 세 축은 이미 감속 정지한 뒤에 올린다."""


# ------------------------- 단위 (세 축 공통 mc.PULSE_PER_MM) -------------------------
p2mm = mc.pulse_to_mm           # pulse -> mm
mm2p = mc.mm_to_pulse           # mm -> pulse


def fast_leg(axis: str) -> int:
    """고속 구간 길이 (pulse) = 행정 제원 - SLOW_ZONE_MM."""
    return mc.STROKE_PULSE_REF[axis] - mm2p(SLOW_ZONE_MM)


def check_settings() -> list:
    e = []
    if not (0 < SLOW_MM_S <= MAX_SLOW_MM_S):
        e.append(f"SLOW_MM_S 는 0 초과 {MAX_SLOW_MM_S:g} 이하")
    if not (0 < mc.ORG_MM_S <= MAX_SLOW_MM_S):
        e.append(f"00_motion_common_pnf.ORG_MM_S 는 0 초과 {MAX_SLOW_MM_S:g} 이하")
    if not (0 < FAST_MM_S <= MAX_FAST_MM_S):
        e.append(f"FAST_MM_S 는 0 초과 {MAX_FAST_MM_S:g} 이하")
    if not (MIN_SLOW_ZONE_MM <= SLOW_ZONE_MM <= MAX_SLOW_ZONE_MM):
        e.append(f"SLOW_ZONE_MM 는 {MIN_SLOW_ZONE_MM:g} ~ {MAX_SLOW_ZONE_MM:g} mm")
    for a in AXIS_ORDER:
        if fast_leg(a) <= 0:
            e.append(f"{a}: 행정 제원({p2mm(mc.STROKE_PULSE_REF[a]):.1f} mm)이 SLOW_ZONE_MM 보다 짧습니다")
    if not (1.0 <= PARK_MM <= 10.0):
        e.append("PARK_MM 는 1 ~ 10 mm")
    if not (10.0 <= SEARCH_EXTRA_MM <= 100.0):
        e.append("SEARCH_EXTRA_MM 는 10 ~ 100 mm")
    return e


# ------------------------- 정지 -------------------------
def stop_all():
    """움직이는 축(ACTIVE) 모두 감속 정지 (00_motion_common_pnf.stop_all: 정지를 먼저 모두 보내고 함께 확인,
    STOP_TIMEOUT 안에 멈추지 않는 축만 FAS_EmergencyStop, 처리 중 Ctrl+C 로 끊기지 않음)."""
    mc.stop_all({a: BOARD_ID[a] for a in ACTIVE}, reraise=False)


def abort(message):
    """정지 명령을 먼저 보내고 나서 출력한다. 그 사이 Ctrl+C 를 또 눌러도 끊기지 않는다."""
    with mc.hold_ctrl_c():
        stop_all()
        print(f"\n{message} " + (f"{', '.join(ACTIVE)} 에 정지 명령을 보냈습니다. 축은 지금 위치에 둡니다." if ACTIVE else "이동 명령을 보내기 전입니다."))


# ------------------------- 여러 축 동시 이동 -------------------------
def motion(fn, *args):
    """00_motion_common_pnf 의 이동 함수를 부른다. 한 축이라도 이상이면 감속 정지 뒤 Abort."""
    try:
        return fn(*args)
    except mc.MotionAbort as ex:
        msg = str(ex)
        if fn is mc.find_limits and any(ex.results[a]["reason"] == "limit" and ex.results[a]["sp"]["kind"] == "abs" for a in ex.bad if a in ex.results):
            msg += " (실제 행정이 제원 STROKE_PULSE_REF 보다 짧거나 리미트 위치가 바뀌었을 수 있음)"
        raise Abort(msg)


# ------------------------- 결과 -------------------------
def overtravel(trip, stop_act, sign):
    """리미트가 켜진 뒤 정지까지 더 간 거리 (lo, hi) pulse. sign = 이동 방향의 좌표 부호."""
    if not trip or trip.get("on") is None:
        return None
    lo = max(0, (stop_act - trip["on"]) * sign)
    hi = max(0, (stop_act - trip["off"]) * sign)
    return lo, max(lo, hi)


def origin_edges(legs, minus_end):
    """원점 센서가 바뀐 위치를 -끝(CCW 끝)에서 잰 mm 범위로. legs = [(이름, 방향, mm/s, 결과)]"""
    out = []
    for name, direction, speed, x in legs:
        for on, act, prev in x["edges"]:
            lo, hi = sorted((p2mm(act - minus_end), p2mm(prev - minus_end)))
            out.append({"state": "ON" if on else "OFF", "mm": round(p2mm(act - minus_end), 3),
                        "range_mm": [round(lo, 3), round(hi, 3)], "dir": mc.dir_name(direction),
                        "speed_mm_s": speed, "move": name})
    return out


def load_limits() -> dict:
    try:
        with open(LIMITS_FILE, encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_limits(entries: dict):
    data = load_limits()
    data.update(entries)
    tmp = LIMITS_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, LIMITS_FILE)
    print(f"\n저장: {LIMITS_FILE} ({', '.join(entries)})")


def build_results(axes, found, stamp):
    """found = mc.find_limits 의 결과 {축: (가까운 리미트, 고속, 반대쪽 리미트)}."""
    prev = load_limits()
    entries = {}
    print("\n==================== 결과 ====================")
    print(f"pulse 가 측정값이고, mm 는 {mc.PULSE_PER_MM} pulse/mm (리드 {mc.LEAD_MM:g} mm)로 바꾼 값입니다.")
    for a in axes:
        near, fast, far = found[a]
        near_dir = mc.near_end(a)[0]
        far_dir = CCW if near_dir == CW else CW
        plus, minus = (near, far) if near_dir == CW else (far, near)      # + 끝 = CW 끝
        plus_end, minus_end = plus["end"]["act"], minus["end"]["act"]
        stroke = plus_end - minus_end
        if stroke <= 0:
            raise Abort(f"{a}: +끝({plus_end:+d})이 -끝({minus_end:+d})보다 크지 않습니다. 결과를 저장하지 않습니다")
        cw_trip, ccw_trip = plus["trip"], minus["trip"]
        cw_ot = overtravel(cw_trip, plus_end, +1)
        ccw_ot = overtravel(ccw_trip, minus_end, -1)
        e_prev = prev.get(a) if isinstance(prev.get(a), dict) else {}
        prev_stroke = e_prev.get("stroke_pulse") if isinstance(e_prev.get("stroke_pulse"), int) else None
        diff = stroke - prev_stroke if prev_stroke is not None else None

        print(f"\n[{a}] ({mc.ip_text(mc.AXES[a])})")
        print(f"  +끝 (+LIMIT 정지) : {plus_end:+d} pulse")
        print(f"  -끝 (-LIMIT 정지) : {minus_end:+d} pulse")
        print(f"  길이              : {stroke} pulse = {p2mm(stroke):.3f} mm "
              f"(환산 {mc.PULSE_PER_MM:.2f} pulse/mm)")
        print(f"  원점 (위치 0)     : -끝에서 {p2mm(-minus_end):.3f} mm, +끝에서 {p2mm(plus_end):.3f} mm")
        d_ref = stroke - mc.STROKE_PULSE_REF[a]
        print(f"  제원과 차이      : {d_ref:+d} pulse ({p2mm(d_ref):+.3f} mm, "
              f"00_motion_common_pnf.STROKE_PULSE_REF {mc.STROKE_PULSE_REF[a]} pulse)")
        if diff is not None:
            print(f"  이전 기록과 차이  : {diff:+d} pulse ({p2mm(diff):+.3f} mm, 이전 {prev_stroke} pulse, "
                  f"{e_prev.get('measured_at')})")
        trip_est = None
        if cw_trip and ccw_trip:
            c_mid = (cw_trip["off"] + cw_trip["on"]) / 2
            m_mid = (ccw_trip["off"] + ccw_trip["on"]) / 2
            pm = (abs(cw_trip["on"] - cw_trip["off"]) + abs(ccw_trip["on"] - ccw_trip["off"])) / 2
            trip_est = {"est": round(p2mm(c_mid - m_mid), 3), "pm": round(p2mm(pm), 3)}
            print(f"  스위치가 켜진 지점 사이: {trip_est['est']:.3f} ± {trip_est['pm']:.3f} mm")
        for name, ot in (("+LIMIT", cw_ot), ("-LIMIT", ccw_ot)):
            if ot is not None:
                print(f"  {name} 켜진 뒤 정지까지: {p2mm(ot[0]):.3f} ~ {p2mm(ot[1]):.3f} mm")

        legs = [("2", near_dir, SLOW_MM_S, near), ("3", far_dir, FAST_MM_S, fast), ("4", far_dir, SLOW_MM_S, far)]    # 계획의 단계 번호
        edges = origin_edges(legs, minus_end)
        for ed in edges:
            print(f"  원점 센서 {ed['state']:3s}: -끝에서 {ed['range_mm'][0]:.3f} ~ {ed['range_mm'][1]:.3f} mm "
                  f"({ed['dir']} {ed['speed_mm_s']:g} mm/s, {ed['move']} 단계)")

        entries[a] = {
            "measured_at": stamp,
            "ip": mc.ip_text(mc.AXES[a]),
            "ccw_end_pulse": minus_end,
            "cw_end_pulse": plus_end,
            "stroke_pulse": stroke,
            "stroke_mm": round(p2mm(stroke), 3),
            "pulse_per_mm": mc.PULSE_PER_MM,
            "mm_basis": f"{mc.PULSE_PER_REV} pulse/rev ÷ 리드 {mc.LEAD_MM:g} mm",
            "cw_counter_sign": "+",
            "ccw_limit": "-LIMIT",
            "cw_limit": "+LIMIT",
            "coordinate_frame": "origin",
            "note": "좌표는 원점 검색 기준 (0 = 원점 센서 자리)",
            "method": (f"01 동시 (원점 검색, 원점 센서가 가까운 끝 먼저, 저속 {SLOW_MM_S:g} / 고속 {FAST_MM_S:g} mm/s, "
                       f"고속 {p2mm(fast_leg(a)):.1f} mm, 저속 구간 {SLOW_ZONE_MM:g} mm)"),
            "ccw_limit_trip_pulse": ccw_trip and {"off": ccw_trip["off"], "on": ccw_trip["on"]},
            "cw_limit_trip_pulse": cw_trip and {"off": cw_trip["off"], "on": cw_trip["on"]},
            "overtravel_mm": {"ccw": ccw_ot and [round(p2mm(v), 3) for v in ccw_ot],
                              "cw": cw_ot and [round(p2mm(v), 3) for v in cw_ot]},
            "stroke_between_trips_mm": trip_est,
            "origin_sensor_mm_from_ccw_end": edges,
        }
    return entries


# ------------------------- 사전 확인 -------------------------
def parse_axes(argv) -> list:
    if not argv or (len(argv) == 1 and argv[0].lower() in ("all", "xyz", "전체")):
        return list(AXIS_ORDER)
    axes = []
    for t in argv:
        r = mc.resolve_axis(t)
        if r is None:
            raise SystemExit(f"[중단] 알 수 없는 축: {t} (x / y / z 또는 IP 끝자리 2 / 3 / 4)")
        if r[0] not in axes:
            axes.append(r[0])
    return [a for a in AXIS_ORDER if a in axes]


def precheck(axis: str) -> dict:
    """이동 없이 상태를 읽고 검사한다. 문제가 있으면 Abort."""
    bd = BOARD_ID[axis]
    if not mc.check_resolution(bd):
        raise Abort(f"{axis}: #0 분해능 확인 실패")
    if not mc.motion_dir_ok(axis):
        raise Abort(f"{axis}: #25 회전 방향 확인 실패")
    s = mc.read_all(bd)
    if s is None:
        raise Abort(f"{axis}: 상태 읽기 실패")
    lim = s["st"] & LIMIT_MASK
    if lim == LIMIT_MASK:
        raise Abort(f"{axis}: +LIMIT 과 -LIMIT 이 동시에 켜져 있습니다. 배선·센서를 확인하세요")
    return {"s": s, "on_limit": bool(lim), "alarm": bool(s["st"] & S.FFLAG_ERRORALL)}


def print_plan(axes, pre):
    print("\n==================== 계획 ====================")
    print(f"고른 축 동시: 1) 원점 검색 {mc.ORG_MM_S:g} mm/s -> 2) 원점 센서가 가까운 리미트까지 저속 {SLOW_MM_S:g} mm/s "
          f"-> 3) 반대쪽으로 고속 {FAST_MM_S:g} mm/s (행정 제원 - {SLOW_ZONE_MM:g} mm) "
          f"-> 4) 반대쪽 리미트까지 저속 {SLOW_MM_S:g} mm/s -> 5) 원점 센서 자리에서 {PARK_MM:g} mm 안쪽에 대기")
    print(f"mm 환산: {mc.PULSE_PER_MM} pulse/mm (리드 {mc.LEAD_MM:g} mm, 세 축 공통)")
    worst = 0.0
    for a in axes:
        p, ref, leg = pre[a], p2mm(mc.STROKE_PULSE_REF[a]), p2mm(fast_leg(a))
        near_dir, near_lim, _sign = mc.near_end(a)
        # 원점 검색 (행정 전체일 때) + 가까운 리미트 (원점 센서는 끝에서 약 21 mm 안) + 고속 왕복 + 반대쪽 저속
        worst = max(worst, ref / mc.ORG_MM_S + 21 / SLOW_MM_S + 2 * leg / FAST_MM_S + SLOW_ZONE_MM / SLOW_MM_S)
        state = []
        if p["on_limit"]:
            state.append(f"리미트 위 -> 먼저 {mc.ORG_BACKOFF_MM:g} mm 벗어남")
        if p["alarm"]:
            state.append(f"알람 켜짐 ({mc.flag_text(p['s']['st'])}) -> 시작 때 알람 리셋")
        print(f"\n  {a} ({mc.ip_text(mc.AXES[a])}): 지금 {p['s']['act']:+d} pulse, 켜진 리미트 {mc.limit_text(p['s']['st'])}")
        print(f"     원점 검색 방향 {mc.dir_name(near_dir)}, 가까운 리미트 {mc.limit_text(near_lim)} | "
              f"행정 제원 {ref:.1f} mm | 고속 구간 {leg:.1f} mm")
        if state:
            print("     " + " / ".join(state))
    print(f"\n  최대 예상 시간: 약 {worst / 60:.1f} 분 (원점 센서에서 가장 먼 끝에서 시작할 때)")
    print("\n[경고] 고른 축이 동시에 양쪽 리미트까지 움직입니다. 하드웨어 E-STOP 을 손에 두세요.")
    if "z" in axes:
        print("[경고] 3 단계부터 z 가 AUT 쪽 끝(+LIMIT)까지 가고, 그동안 x·y 도 움직입니다.")
        print("       AUT 를 떼었거나, z 가 AUT 쪽 끝에 있어도 x·y 이동 범위 어디에서도 부딪히지 않는지 확인하세요.")
    print(f"[경고] 실제 행정이 제원보다 {SLOW_ZONE_MM:g} mm 넘게 짧으면 고속({FAST_MM_S:g} mm/s)으로 반대쪽 리미트에 닿습니다 (E-Stop).")
    print("       멈출 때는 Ctrl+C (고른 축 감속 정지).")


# ------------------------- 실행 -------------------------
def measure(axes, pre):
    # 회전 방향 #25 맞춤 (y, RAM 에만), 알람 리셋 (확인 뒤에만), 서보 ON
    for a in axes:
        if not mc.motion_dir_ok(a, write=True):
            raise Abort(f"{a}: #25 회전 방향 확인 실패")
    for a in axes:
        if pre[a]["alarm"] and not mc.clear_error_if_any(BOARD_ID[a]):
            raise Abort(f"{a}: 알람 리셋 실패")
    for a in axes:
        if not mc.servo_on(BOARD_ID[a]):
            raise Abort(f"{a}: 서보 ON 실패")
    print(f"서보 ON 확인: {', '.join(axes)}")

    # 1. 원점 검색
    motion(mc.origin_search, axes, SLOW_MM_S, SEARCH_EXTRA_MM, SLOW_ACCDEC_MS)

    # 2 ~ 4. 가까운 리미트 (저속) -> 반대쪽 (고속) -> 반대쪽 리미트 (저속)
    found = motion(mc.find_limits, axes, SLOW_MM_S, FAST_MM_S, SLOW_ZONE_MM, SEARCH_EXTRA_MM,
                   SLOW_ACCDEC_MS, FAST_ACCEL_MS, FAST_DECEL_MS)
    save_limits(build_results(axes, found, datetime.datetime.now().isoformat(timespec="seconds")))

    # 5. 원점 센서 자리 (위치 0) 에서 축 가운데 쪽으로 PARK_MM
    specs = {a: mc.abs_spec(found[a][2]["end"]["act"], -mc.near_end(a)[2] * mm2p(PARK_MM),
                            FAST_MM_S, FAST_ACCEL_MS, FAST_DECEL_MS) for a in axes}
    try:
        motion(mc.run_group, f"{'·'.join(axes)}: 원점 센서 자리에서 {PARK_MM:g} mm 안쪽으로 (동시)", specs)
    except Abort as ex:
        print(f"\n[경고] 원점 센서 자리로 가지 못했습니다: {ex}. 측정 결과는 이미 저장했습니다.")
        return
    print("\n완료. 원점 센서 자리 근처에 있습니다 (x 왼쪽, y 위쪽, z 는 AUT 에서 먼 쪽).")
    if "y" in axes:
        print("y 는 위쪽에 있습니다. 드라이브 전원을 끄면 내려올 수 있으니 브레이크가 잡는지 확인하기 전에는 끄지 마세요.")


def main():
    axes = parse_axes(sys.argv[1:])
    print("=" * 62)
    print(f" 01 리미트 ~ 리미트 길이 측정 (동시): {', '.join(axes)}")
    print("=" * 62)
    errs = check_settings()
    if errs:
        print("[중단] 설정 문제:")
        for e in errs:
            print("  - " + e)
        return

    connected = []
    try:
        for a in axes:
            print(f"{a}: ", end="")
            if not mc.connect(BOARD_ID[a], mc.AXES[a]):
                print("[중단] 연결 실패. 움직이지 않습니다.")
                return
            connected.append(a)
        pre = {}
        for a in axes:
            pre[a] = precheck(a)
        print_plan(axes, pre)
        ans = input("\n진행하려면 y 또는 yes 를 입력하세요 (그 밖에는 취소): ")
        if ans.strip().lower() not in ("y", "yes"):
            print("취소했습니다. 움직이지 않았습니다.")
            return
        ACTIVE[:] = axes
        measure(axes, pre)
    except Abort as ex:
        print(f"\n[중단] {ex}")
        print("axis_limits.json 은 바꾸지 않았습니다. 축은 지금 위치에 둡니다.")
    except KeyboardInterrupt:
        abort("[Ctrl+C]")
    except BaseException as ex:
        abort(f"[예외] {ex!r}:")
        raise
    finally:
        for a in connected:
            try:
                mc.FAS_Close(BOARD_ID[a])
            except Exception as ex:      # noqa: BLE001
                print(f"  [경고] {a}: 연결 종료 중 오류 {ex}")
        ACTIVE.clear()


if __name__ == "__main__":
    main()
