# -*- coding: utf-8 -*-
#####################################################################
# 01_travel_range_test.py : 세 축 리미트 ~ 리미트 길이 동시 측정
#
# x·y·z 세 축의 리미트 ~ 리미트 길이를 동시에 잽니다. 확인은 처음에 y(yes) 한 번뿐입니다.
# 이동·정지 함수와 mm 환산은 00_Common\00_motion_common_pnf.py 에 있습니다.
#
# [순서]
#   0. 사전 확인 (이동 없음): 연결, #0 = 8, #25 회전 방향 = 기준값, 두 리미트가 동시에 켜져 있지 않음.
#      축별 계획(거리·속도·최대 시간)을 보여 주고 y / yes 를 한 번 받습니다. 그 뒤는 끝까지 자동입니다.
#      y 의 #25 가 기준값과 다르면 확인 뒤 서보 ON 전에 RAM 에만 기준값을 씁니다 (mc.motion_dir_ok).
#   1. + 방향(CW): 세 축이 동시에 SLOW 속도로 +LIMIT 까지 갑니다.
#      시작할 때 +LIMIT 위에 있던 축은 먼저 - 방향으로 BACKOFF_MM 벗어난 뒤 다시 다가갑니다.
#   2. - 방향(CCW) 고속: +LIMIT 에서 멈춘 위치부터 FAST 속도로 위치 이동 (드라이브가 감속해 멈춤).
#      고속 구간 길이 = 축별 행정 제원(00_motion_common_pnf.STROKE_PULSE_REF) - SLOW_ZONE_MM.
#   3. - 방향 저속: 나머지(약 SLOW_ZONE_MM)를 SLOW 속도로 -LIMIT 까지.
#   4. 결과: 두 끝 위치, 길이(pulse 와 mm), 리미트가 켜진 범위, 원점 센서 경계
#      -> 화면, axis_limits.json (이 파일의 기록. 다른 코드는 읽지 않음)
#      길이가 제원(00_motion_common_pnf.STROKE_PULSE_REF)과 얼마나 다른지도 보여 줍니다. 많이 다르면 제원을 고칩니다.
#   5. 대기: 세 축 모두 -LIMIT 에서 PARK_MM 안쪽으로 SLOW 속도로 벗어납니다 (z 는 AUT 에서 먼 끝 근처).
#   한 축이라도 이상(예상과 다른 리미트, 리미트 없음, 알람, 통신 실패, 시간 초과)이 생기면
#   세 축을 모두 감속 정지하고 끝냅니다. 이때 axis_limits.json 은 바꾸지 않습니다.
#
# [mm 환산]  00_motion_common_pnf.PULSE_PER_MM = 2000 (10000 pulse/rev ÷ 리드 5 mm, 세 축 공통)
#   결과는 pulse 가 측정값이고, mm 는 이 환산으로 바꾼 값입니다.
#
# [정지 방식]
#   - 리미트에서는 드라이브 설정(#12 = 0, E-Stop)대로 멈춥니다. 그래서 리미트에 닿을 수 있는 이동은 SLOW(2 mm/s)입니다.
#   - 고속 구간은 위치 이동이라 목표 앞에서 감속해 멈춥니다. 남는 SLOW_ZONE_MM(20 mm)은 저속으로 갑니다.
#   - 그 밖의 정지(이상, Ctrl+C)는 FAS_MoveStop(감속 정지)입니다.
#     FAS_EmergencyStop 은 감속 정지가 STOP_TIMEOUT 안에 확인되지 않을 때만 씁니다.
#
# [실행]
#   python 01_travel_range_test.py            (세 축 동시)
#   python 01_travel_range_test.py x y       (고른 축만 동시에. 축 이름 x / y / z 또는 IP 끝자리)
#   멈출 때는 터미널에서 Ctrl+C (세 축 감속 정지). VS Code 디버그 정지 버튼은 감속 정지를 못 보낼 수 있습니다.
#
# ##################  경고 (반드시 읽어주세요)  ####################
# - 세 축이 동시에 양쪽 리미트까지 움직입니다. 하드웨어 E-STOP 을 손에 두고 실행하세요.
# - z 의 + 방향(CW)은 프로브를 AUT 쪽으로 보냅니다. 1 단계에서 z 는 AUT 쪽 끝(+LIMIT)까지 가고,
#   그동안 x·y 도 움직입니다. AUT 를 떼었거나, z 가 AUT 쪽 끝에 있어도 x·y 이동 범위 어디에서도
#   부딪히지 않는지 먼저 확인하세요. ("z 를 먼저 후퇴" 규칙의 예외로, 사용자가 정한 순서입니다.)
# - 고속 구간 길이는 행정 제원(STROKE_PULSE_REF)에서 정합니다. 리미트 위치를 옮겼거나 행정이 SLOW_ZONE_MM 넘게
#   짧아졌으면 고속(20 mm/s)으로 -LIMIT 에 닿습니다 (E-Stop). 그런 경우 STROKE_PULSE_REF 를 먼저 고치세요.
#####################################################################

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
SLOW_ZONE_MM = 20.0             # 고속 구간 뒤 -LIMIT 까지 저속으로 갈 거리 (행정 제원 기준).
                                #   고속 구간 = STROKE_PULSE_REF - 이 값 (x 461.9, y 467.6, z 277.0 mm)
BACKOFF_MM = 5.0                # 시작할 때 +LIMIT 위에 있던 축이 먼저 벗어나는 거리
PARK_MM = 5.0                   # 끝난 뒤 -LIMIT 에서 이만큼 안쪽으로 나와 대기
SEARCH_EXTRA_MM = 30.0          # 탐색 상한 여유: + 방향은 (전체 길이 + 이 값), - 방향 저속은 (남은 길이 + 이 값)
                                #   까지 가도 리미트가 없으면 감속 정지하고 끝냄 (리미트 고장 대비)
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

PLUS = S.FFLAG_HWPOSILMT        # +LIMIT = CW 끝 (세 축 모두)
MINUS = S.FFLAG_HWNEGALMT       # -LIMIT = CCW 끝

ACTIVE = []                     # 이번 실행에서 움직이는 축 (stop_all 이 씀)


class Abort(Exception):
    """측정을 멈춰야 하는 상황. 세 축은 이미 감속 정지한 뒤에 올린다."""


# ------------------------- 단위 (세 축 공통 mc.PULSE_PER_MM) -------------------------
p2mm = mc.pulse_to_mm           # pulse -> mm
mm2p = mc.mm_to_pulse           # mm -> pulse


def pps(mm_s: float) -> int:
    return max(1, int(round(mm_s * mc.PULSE_PER_MM)))


def fast_leg(axis: str) -> int:
    """고속 구간 길이 (pulse) = 행정 제원 - SLOW_ZONE_MM."""
    return mc.STROKE_PULSE_REF[axis] - mm2p(SLOW_ZONE_MM)


def check_settings() -> list:
    e = []
    if not (0 < SLOW_MM_S <= MAX_SLOW_MM_S):
        e.append(f"SLOW_MM_S 는 0 초과 {MAX_SLOW_MM_S:g} 이하")
    if not (0 < FAST_MM_S <= MAX_FAST_MM_S):
        e.append(f"FAST_MM_S 는 0 초과 {MAX_FAST_MM_S:g} 이하")
    if not (MIN_SLOW_ZONE_MM <= SLOW_ZONE_MM <= MAX_SLOW_ZONE_MM):
        e.append(f"SLOW_ZONE_MM 는 {MIN_SLOW_ZONE_MM:g} ~ {MAX_SLOW_ZONE_MM:g} mm")
    for a in AXIS_ORDER:
        if fast_leg(a) <= 0:
            e.append(f"{a}: 행정 제원({p2mm(mc.STROKE_PULSE_REF[a]):.1f} mm)이 SLOW_ZONE_MM 보다 짧습니다")
    for name, v in (("BACKOFF_MM", BACKOFF_MM), ("PARK_MM", PARK_MM)):
        if not (1.0 <= v <= 50.0):
            e.append(f"{name} 는 1 ~ 50 mm")
    if not (10.0 <= SEARCH_EXTRA_MM <= 100.0):
        e.append("SEARCH_EXTRA_MM 는 10 ~ 100 mm")
    return e


# ------------------------- 정지 -------------------------
def stop_all():
    """움직이는 축(ACTIVE) 모두 감속 정지 (00_motion_common_pnf.stop_all: 정지를 먼저 모두 보내고 함께 확인,
    STOP_TIMEOUT 안에 멈추지 않는 축만 FAS_EmergencyStop, 처리 중 Ctrl+C 로 끊기지 않음)."""
    mc.stop_all({a: BOARD_ID[a] for a in ACTIVE}, reraise=False)


# ------------------------- 여러 축 동시 이동 -------------------------
def run_phase(title: str, specs: dict) -> dict:
    """00_motion_common_pnf.run_group 으로 여러 축을 동시에 움직인다. 한 축이라도 이상이면 감속 정지 뒤 Abort."""
    try:
        return mc.run_group(title, specs)
    except mc.MotionAbort as ex:
        msg = str(ex)
        if any(ex.results[a]["reason"] == "limit" and ex.results[a]["sp"]["kind"] == "abs" for a in ex.bad):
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


def build_results(axes, r1, r2, r3, frames_ok, stamp):
    prev = load_limits()
    entries = {}
    print("\n==================== 결과 ====================")
    print(f"pulse 가 측정값이고, mm 는 {mc.PULSE_PER_MM} pulse/mm (리드 {mc.LEAD_MM:g} mm)로 바꾼 값입니다.")
    for a in axes:
        plus_end = r1[a]["end"]["act"]
        minus_end = r3[a]["end"]["act"]
        stroke = plus_end - minus_end
        cw_trip, ccw_trip = r1[a]["trip"], r3[a]["trip"]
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

        legs = [("1", CW, SLOW_MM_S, r1[a]), ("2", CCW, FAST_MM_S, r2[a]), ("3", CCW, SLOW_MM_S, r3[a])]
        edges = origin_edges(legs, minus_end)
        for ed in edges:
            print(f"  원점 센서 {ed['state']:3s}: -끝에서 {ed['range_mm'][0]:.3f} ~ {ed['range_mm'][1]:.3f} mm "
                  f"({ed['dir']} {ed['speed_mm_s']:g} mm/s, 구간 {ed['move']})")

        frame = "origin" if frames_ok[a] else "power_on"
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
            "coordinate_frame": frame,
            "note": ("좌표는 전원을 켠 뒤 기준이라 전원을 끄면 무효. 길이(stroke_pulse)만 유효"
                     if frame == "power_on" else "원점 복귀 완료 상태에서 잼"),
            "method": (f"01 세 축 동시 (+끝 먼저, 저속 {SLOW_MM_S:g} / 고속 {FAST_MM_S:g} mm/s, "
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
    return {"s": s, "on_plus": bool(lim & PLUS), "on_minus": bool(lim & MINUS),
            "alarm": bool(s["st"] & S.FFLAG_ERRORALL),
            "origin_ok": bool(s["st"] & S.FFLAG_ORIGINRETOK)}


def print_plan(axes, pre):
    print("\n==================== 계획 ====================")
    print(f"세 축 동시: 1) + 방향 저속 {SLOW_MM_S:g} mm/s 로 +LIMIT 까지 -> 2) - 방향 고속 {FAST_MM_S:g} mm/s 로 "
          f"(행정 제원 - {SLOW_ZONE_MM:g} mm) -> 3) - 방향 저속 {SLOW_MM_S:g} mm/s 로 -LIMIT 까지 "
          f"-> 4) -LIMIT 에서 {PARK_MM:g} mm 안쪽에 대기")
    print(f"mm 환산: {mc.PULSE_PER_MM} pulse/mm (리드 {mc.LEAD_MM:g} mm, 세 축 공통)")
    worst = 0.0
    for a in axes:
        p = pre[a]
        ref = mc.STROKE_PULSE_REF[a]
        slow_p, fast_p = pps(SLOW_MM_S), pps(FAST_MM_S)
        leg = fast_leg(a)
        t1 = (ref + mm2p(SEARCH_EXTRA_MM)) / slow_p
        t = t1 + leg / fast_p + (ref - leg) / slow_p + mm2p(PARK_MM) / slow_p
        if p["on_plus"]:
            t += 2 * mm2p(BACKOFF_MM) / slow_p
        worst = max(worst, t)
        state = []
        if p["on_plus"]:
            state.append(f"+LIMIT 위 -> 먼저 - 방향 {BACKOFF_MM:g} mm 벗어남")
        if p["on_minus"]:
            state.append("-LIMIT 위 (+ 방향으로 출발하므로 그대로 진행)")
        if p["alarm"]:
            state.append(f"알람 켜짐 ({mc.flag_text(p['s']['st'])}) -> 시작 때 알람 리셋")
        print(f"\n  {a} ({mc.ip_text(mc.AXES[a])}): 지금 {p['s']['act']:+d} pulse, "
              f"켜진 리미트 {mc.limit_text(p['s']['st'])}, 원점 완료 {'켜짐' if p['origin_ok'] else '꺼짐'}")
        print(f"     행정 제원 {p2mm(ref):.1f} mm | 저속 {slow_p} pps | 고속 {fast_p} pps | "
              f"고속 구간 {p2mm(leg):.1f} mm ({leg} pulse)")
        if state:
            print("     " + " / ".join(state))
    print(f"\n  최대 예상 시간: 약 {worst / 60:.1f} 분 (+ 방향이 행정 전체일 때)")
    print("\n[경고] 세 축이 동시에 양쪽 리미트까지 움직입니다. 하드웨어 E-STOP 을 손에 두세요.")
    if "z" in axes:
        print("[경고] 1 단계에서 z 가 AUT 쪽 끝(+LIMIT)까지 가고, 그동안 x·y 도 움직입니다.")
        print("       AUT 를 떼었거나, z 가 AUT 쪽 끝에 있어도 x·y 이동 범위 어디에서도 부딪히지 않는지 확인하세요.")
    print(f"[경고] 실제 행정이 제원보다 {SLOW_ZONE_MM:g} mm 넘게 짧으면 고속({FAST_MM_S:g} mm/s)으로 -LIMIT 에 닿습니다 (E-Stop).")
    print("       멈출 때는 Ctrl+C (세 축 감속 정지).")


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

    # 0. +LIMIT 위에서 시작한 축은 먼저 벗어남
    back = [a for a in axes if pre[a]["on_plus"]]
    if back:
        specs = {}
        for a in back:
            s = mc.read_all(BOARD_ID[a])
            if s is None:
                raise Abort(f"{a}: 상태 읽기 실패")
            specs[a] = mc.abs_spec(s["act"], s["act"] - mm2p(BACKOFF_MM), SLOW_MM_S, SLOW_ACCDEC_MS, SLOW_ACCDEC_MS)
        r0 = run_phase(f"0. +LIMIT 에서 - 방향으로 {BACKOFF_MM:g} mm 벗어남", specs)
        for a in back:
            if r0[a]["end"]["st"] & PLUS:
                raise Abort(f"{a}: {BACKOFF_MM:g} mm 벗어났는데도 +LIMIT 이 켜져 있습니다")

    # 1. + 방향 저속으로 +LIMIT 까지
    starts = {}
    specs = {}
    for a in axes:
        s = mc.read_all(BOARD_ID[a])
        if s is None:
            raise Abort(f"{a}: 상태 읽기 실패")
        starts[a] = s["act"]
        cap = mc.STROKE_PULSE_REF[a] + mm2p(SEARCH_EXTRA_MM)
        specs[a] = mc.vel_spec(CW, SLOW_MM_S, PLUS, cap, SLOW_ACCDEC_MS)
    r1 = run_phase(f"1. + 방향(CW) {SLOW_MM_S:g} mm/s 로 +LIMIT 까지 (동시)", specs)
    for a in axes:
        moved = r1[a]["end"]["act"] - starts[a]
        if abs(moved) >= mm2p(mc.SIGN_MIN_MM) and moved < 0:
            raise Abort(f"{a}: CW 로 갔는데 위치 카운터가 줄었습니다 ({moved:+d} pulse). 방향 설정을 확인하세요")

    # 2. - 방향 고속 위치 이동
    specs = {}
    for a in axes:
        plus_end = r1[a]["end"]["act"]
        specs[a] = mc.abs_spec(plus_end, plus_end - fast_leg(a), FAST_MM_S, FAST_ACCEL_MS, FAST_DECEL_MS)
    r2 = run_phase(f"2. - 방향(CCW) {FAST_MM_S:g} mm/s 로 (행정 제원 - {SLOW_ZONE_MM:g} mm) (동시)", specs)

    # 3. - 방향 저속으로 -LIMIT 까지
    specs = {}
    for a in axes:
        cap = mc.STROKE_PULSE_REF[a] - fast_leg(a) + mm2p(SEARCH_EXTRA_MM)
        specs[a] = mc.vel_spec(CCW, SLOW_MM_S, MINUS, cap, SLOW_ACCDEC_MS)
    r3 = run_phase(f"3. - 방향(CCW) {SLOW_MM_S:g} mm/s 로 -LIMIT 까지 (동시)", specs)
    for a in axes:
        if r1[a]["end"]["act"] <= r3[a]["end"]["act"]:
            raise Abort(f"{a}: +끝({r1[a]['end']['act']:+d})이 -끝({r3[a]['end']['act']:+d})보다 크지 않습니다. "
                        "결과를 저장하지 않습니다")

    # 4. 결과
    frames_ok = {}
    for a in axes:
        s = mc.read_all(BOARD_ID[a])
        frames_ok[a] = bool(pre[a]["origin_ok"] and s is not None and s["st"] & S.FFLAG_ORIGINRETOK)
    stamp = datetime.datetime.now().isoformat(timespec="seconds")
    save_limits(build_results(axes, r1, r2, r3, frames_ok, stamp))

    # 5. 대기: -LIMIT 에서 PARK_MM 안쪽
    specs = {a: mc.abs_spec(r3[a]["end"]["act"], r3[a]["end"]["act"] + mm2p(PARK_MM),
                            SLOW_MM_S, SLOW_ACCDEC_MS, SLOW_ACCDEC_MS) for a in axes}
    try:
        run_phase(f"5. 대기: -LIMIT 에서 {PARK_MM:g} mm 안쪽으로 (동시)", specs)
    except Abort as ex:
        print(f"\n[경고] 대기 위치로 가지 못했습니다: {ex}. 측정 결과는 이미 저장했습니다.")
        return
    print("\n완료. 세 축 모두 -LIMIT 에서 조금 나온 곳에 있습니다 (z 는 AUT 에서 먼 끝 근처).")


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
        print("axis_limits.json 은 바꾸지 않았습니다 (4 단계 전에 멈춘 경우). 축은 지금 위치에 둡니다.")
    except KeyboardInterrupt:
        print("\n[Ctrl+C] 세 축 감속 정지")
        stop_all()
    except BaseException:
        print("\n[예외] 세 축 감속 정지")
        stop_all()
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
