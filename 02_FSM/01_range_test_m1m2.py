# -*- coding: utf-8 -*-
#####################################################################
# 01_range_test_m1m2.py : M1·M2 (좌우 리니어) 리미트 ~ 리미트 길이 측정
#
# M1·M2 의 리미트 ~ 리미트 길이를 동시에 잽니다 (PNF 01_travel_range_test 와 같은 방식).
# 확인은 처음에 y(yes) 한 번뿐입니다. 이동·정지 함수와 단위 환산은 00_Common\00_motion_common_fsm.py 에 있습니다.
#
# [순서]
#   0. 사전 확인 (이동 없음): 연결, 환산값(PULSE_PER_UNIT)·#0·#25 확인(check_drive), 두 리미트가 동시에 켜져 있지 않음.
#      축별 계획(거리·속도·최대 시간)을 보여 주고 y / yes 를 한 번 받습니다. 그 뒤는 끝까지 자동입니다.
#   1. + 방향(CW): 고른 축이 동시에 SLOW 속도로 +LIMIT 까지 갑니다 (시작 위치를 모르므로 저속, 최대 PLUS_SEARCH_MM).
#      시작할 때 +LIMIT 위에 있던 축은 먼저 - 방향으로 BACKOFF_MM 벗어난 뒤 다시 다가갑니다.
#   2. - 방향(CCW) 고속: +LIMIT 에서 멈춘 위치부터 FAST 속도로 FAST_LEG_MM(550 mm) 위치 이동.
#      위치 이동이라 드라이브가 목표 앞에서 감속해 정확히 FAST_LEG_MM 지점에 멈춥니다 (급정지 아님).
#      행정 제원(00_motion_common_fsm.STROKE_PULSE_REF, M1 571.5 / M2 571.4 mm)보다 약 21 mm 짧습니다.
#      제원이 있는 축은 FAST_LEG_MM 이 (제원 - MIN_SLOW_ZONE_MM) 보다 길면 사전 확인에서 멈춥니다.
#   3. - 방향 저속: 그 뒤를 SLOW 속도로 -LIMIT 까지 (최대 MINUS_SEARCH_MM).
#   4. 결과: 두 끝 위치, 길이(pulse 와 mm), 리미트가 켜진 범위, 원점 센서 경계
#      -> 화면, axis_limits.json (이 파일의 기록, 축마다 최근 1 회)
#   5. 대기: -LIMIT 에서 PARK_MM 안쪽으로 SLOW 속도로 벗어납니다.
#   한 축이라도 이상(예상과 다른 리미트, 리미트 없음, 알람, 통신 실패, 시간 초과)이 생기면
#   고른 축을 모두 감속 정지하고 끝냅니다. 이때 axis_limits.json 은 바꾸지 않습니다.
#
# [정지 방식]
#   - 리미트에서는 드라이브 설정(#12 = 0, E-Stop)대로 멈춥니다. 그래서 리미트에 닿을 수 있는 이동은 SLOW(2 mm/s)입니다.
#   - 고속 구간은 위치 이동이라 목표 앞에서 감속해 멈추고, 도착(INPOSITION, 목표 ±50 pulse)을 확인한 뒤 저속 구간을 시작합니다.
#   - 그 밖의 정지(이상, Ctrl+C)는 FAS_MoveStop(감속 정지)입니다.
#
# [실행]  (02_FSM 폴더에서)
#   ..\.venv\Scripts\python.exe 01_range_test_m1m2.py           (M1·M2 동시)
#   ..\.venv\Scripts\python.exe 01_range_test_m1m2.py M1        (한 축만)
#   멈출 때는 터미널에서 Ctrl+C (감속 정지). VS Code 디버그 정지 버튼은 감속 정지를 못 보낼 수 있습니다.
#
# ##################  경고 (반드시 읽어주세요)  ####################
# - 혼이 양쪽 끝까지 움직입니다. 하드웨어 E-STOP 을 손에 두고 실행하세요.
# - + 방향이 시편 쪽입니다. 1 단계에서 두 혼이 시편 쪽 끝까지 함께 다가갑니다. 중앙 스테이지의 시편·홀더를 치우고,
#   두 혼이 레일 끝까지 가도 서로나 구조물에 부딪히지 않는지 먼저 확인하세요. 혼 회전(M3·M4)·시편 회전(M5) 위치도 확인하세요.
# - 고속 구간은 FAST_LEG_MM(550 mm)로 고정입니다. 실제 행정이 이것보다 짧으면 고속으로 -LIMIT 에 닿습니다 (E-Stop).
# - -LIMIT 이 동작하지 않으면 3 단계에서 MINUS_SEARCH_MM 까지 저속으로 갑니다 (+LIMIT 에서 최대 600 mm).
#####################################################################

import sys
import os
import json
import datetime
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON_DIR = os.path.join(os.path.dirname(HERE), "00_Common")     # 00_motion_common_fsm.py 가 있는 공용 폴더
for _p in (COMMON_DIR, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

mc = import_module("00_motion_common_fsm")    # 파일 이름이 숫자로 시작하면 import 문을 못 써서 이렇게 부른다
CW, CCW, S, LIMIT_MASK = mc.CW, mc.CCW, mc.S, mc.LIMIT_MASK
BOARD_ID = mc.BOARD_ID
LIMITS_FILE = os.path.join(HERE, "axis_limits.json")     # 측정 결과 기록 (축마다 최근 1 회)


# ========================= [설정] =========================
FAST_LEG_MM = 550.0             # +LIMIT 에 닿은 뒤 고속으로 갈 거리 (사용자 지정. 행정 제원 약 571.4 mm 보다 약 21 mm 짧음)
PLUS_SEARCH_MM = 650.0          # 1 단계: 이만큼 가도 +LIMIT 이 없으면 감속 정지
MINUS_SEARCH_MM = 50.0          # 3 단계: 고속 구간 뒤 이만큼 더 가도 -LIMIT 이 없으면 감속 정지
                                #   (+LIMIT 에서 최대 600 mm = 행정 제원 + 약 29 mm)
SLOW_MM_S = 2.0                 # 리미트에 닿을 수 있는 이동의 속도 (mm/s). 리미트에서는 E-Stop 으로 멈춤
FAST_MM_S = 20.0                # 고속 구간 속도 (mm/s)
BACKOFF_MM = 5.0                # 시작할 때 +LIMIT 위에 있던 축이 먼저 벗어나는 거리
PARK_MM = 5.0                   # 끝난 뒤 -LIMIT 에서 이만큼 안쪽으로 나와 대기
SLOW_ACCDEC_MS = 100            # 저속 이동의 가감속 시간 (ms). 이동마다 Ex 옵션으로 보냄 (드라이브 #3·#4 는 그대로)
FAST_ACCEL_MS = 300             # 고속 구간 가속 시간 (ms)
FAST_DECEL_MS = 300             # 고속 구간 감속 시간 (ms). 20 mm/s 에서 감속 거리 약 3 mm

# 설정 실수를 막는 상한 (보통 바꾸지 않음)
MAX_FAST_MM_S = 50.0            # FAST 상한
MIN_SLOW_ZONE_MM = 10.0         # 행정 제원(STROKE_PULSE_REF)이 있으면 고속 구간은 제원 - 이 값 이하만 받음

AXIS_ORDER = ("M1", "M2")       # 이 코드가 다루는 축 (리니어)
# ============================================================

PLUS = S.FFLAG_HWPOSILMT        # +LIMIT = CW 끝
MINUS = S.FFLAG_HWNEGALMT       # -LIMIT = CCW 끝

ACTIVE = []                     # 이번 실행에서 움직이는 축 (stop_all 이 씀)


class Abort(Exception):
    """측정을 멈춰야 하는 상황. 축들은 이미 감속 정지한 뒤에 올린다."""


# ------------------------- 단위 (축마다 mc.PULSE_PER_UNIT, pulse/mm) -------------------------
def mm2p(axis: str, mm: float) -> int:
    return mc.to_pulse(axis, mm)


def p2mm(axis: str, pulse) -> float:
    return mc.to_unit(axis, pulse)


def check_settings() -> list:
    e = []
    if not (0 < SLOW_MM_S <= min(mc.LIMIT_SPEED_MAX[a] for a in AXIS_ORDER)):
        e.append(f"SLOW_MM_S 는 0 초과, 00_motion_common_fsm.LIMIT_SPEED_MAX 이하")
    if not (0 < FAST_MM_S <= MAX_FAST_MM_S):
        e.append(f"FAST_MM_S 는 0 초과 {MAX_FAST_MM_S:g} 이하")
    if not (0 < FAST_LEG_MM < PLUS_SEARCH_MM):
        e.append("FAST_LEG_MM 는 0 초과, PLUS_SEARCH_MM 미만")
    if not (10.0 <= MINUS_SEARCH_MM <= 100.0):
        e.append("MINUS_SEARCH_MM 는 10 ~ 100 mm")
    for name, v in (("BACKOFF_MM", BACKOFF_MM), ("PARK_MM", PARK_MM)):
        if not (1.0 <= v <= 50.0):
            e.append(f"{name} 는 1 ~ 50 mm")
    for a in AXIS_ORDER:
        if mc.UNIT[a] != "mm":
            e.append(f"{a} 는 리니어 축이 아닙니다 (단위 {mc.UNIT[a]})")
            continue
        ref = mc.STROKE_PULSE_REF.get(a)
        if ref is not None and mc.has_scale(a):
            ref_mm = p2mm(a, ref)
            if FAST_LEG_MM > ref_mm - MIN_SLOW_ZONE_MM:
                e.append(f"{a}: FAST_LEG_MM {FAST_LEG_MM:g} mm 가 행정 제원 {ref_mm:.1f} mm - "
                         f"{MIN_SLOW_ZONE_MM:g} mm 보다 깁니다 (고속으로 -LIMIT 에 닿을 수 있음)")
            if FAST_LEG_MM + MINUS_SEARCH_MM < ref_mm:
                e.append(f"{a}: FAST_LEG_MM + MINUS_SEARCH_MM 가 행정 제원 {ref_mm:.1f} mm 보다 짧아 -LIMIT 까지 못 갑니다")
    return e


# ------------------------- 정지 -------------------------
def stop_all():
    """움직이는 축(ACTIVE) 모두 감속 정지 (00_motion_common_fsm.stop_all)."""
    mc.stop_all({a: BOARD_ID[a] for a in ACTIVE}, reraise=False)


# ------------------------- 여러 축 동시 이동 -------------------------
def run_phase(title: str, specs: dict) -> dict:
    """00_motion_common_fsm.run_group 으로 여러 축을 동시에 움직인다. 한 축이라도 이상이면 감속 정지 뒤 Abort."""
    try:
        return mc.run_group(title, specs)
    except mc.MotionAbort as ex:
        msg = str(ex)
        if any(ex.results[a]["reason"] == "limit" and ex.results[a]["sp"]["kind"] == "abs" for a in ex.bad):
            msg += " (실제 행정이 FAST_LEG_MM 보다 짧거나 환산값이 실제와 다를 수 있음)"
        raise Abort(msg)


# ------------------------- 결과 -------------------------
def overtravel(trip, stop_act, sign):
    """리미트가 켜진 뒤 정지까지 더 간 거리 (lo, hi) pulse. sign = 이동 방향의 좌표 부호."""
    if not trip or trip.get("on") is None:
        return None
    lo = max(0, (stop_act - trip["on"]) * sign)
    hi = max(0, (stop_act - trip["off"]) * sign)
    return lo, max(lo, hi)


def origin_edges(axis, legs, minus_end):
    """원점 센서가 바뀐 위치를 -끝(CCW 끝)에서 잰 mm 범위로. legs = [(이름, 방향, mm/s, 결과)]"""
    out = []
    for name, direction, speed, x in legs:
        for on, act, prev in x["edges"]:
            lo, hi = sorted((p2mm(axis, act - minus_end), p2mm(axis, prev - minus_end)))
            out.append({"state": "ON" if on else "OFF", "mm": round(p2mm(axis, act - minus_end), 3),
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
    print("pulse 가 측정값이고, mm 는 00_motion_common_fsm.PULSE_PER_UNIT 으로 바꾼 값입니다.")
    for a in axes:
        plus_end = r1[a]["end"]["act"]
        minus_end = r3[a]["end"]["act"]
        stroke = plus_end - minus_end
        cw_trip, ccw_trip = r1[a]["trip"], r3[a]["trip"]
        cw_ot = overtravel(cw_trip, plus_end, +1)
        ccw_ot = overtravel(ccw_trip, minus_end, -1)
        fast_end = r2[a]["end"]["act"]
        e_prev = prev.get(a) if isinstance(prev.get(a), dict) else {}
        prev_stroke = e_prev.get("stroke_pulse") if isinstance(e_prev.get("stroke_pulse"), int) else None
        diff = stroke - prev_stroke if prev_stroke is not None else None

        print(f"\n[{a}] {mc.ROLE[a]} ({mc.ip_text(mc.AXES[a])})")
        print(f"  +끝 (+LIMIT 정지) : {plus_end:+d} pulse")
        print(f"  -끝 (-LIMIT 정지) : {minus_end:+d} pulse")
        print(f"  길이              : {stroke} pulse = {p2mm(a, stroke):.3f} mm "
              f"(환산 {mc.scale(a):g} pulse/mm)")
        print(f"  고속 구간 끝      : {fast_end:+d} pulse (+끝에서 {p2mm(a, plus_end - fast_end):.3f} mm, "
              f"-끝까지 저속 {p2mm(a, fast_end - minus_end):.3f} mm)")
        if mc.STROKE_PULSE_REF.get(a) is not None:
            d_ref = stroke - mc.STROKE_PULSE_REF[a]
            print(f"  제원과 차이      : {d_ref:+d} pulse ({p2mm(a, d_ref):+.3f} mm, "
                  f"00_motion_common_fsm.STROKE_PULSE_REF {mc.STROKE_PULSE_REF[a]} pulse)")
        if diff is not None:
            print(f"  이전 기록과 차이  : {diff:+d} pulse ({p2mm(a, diff):+.3f} mm, 이전 {prev_stroke} pulse, "
                  f"{e_prev.get('measured_at')})")
        trip_est = None
        if cw_trip and ccw_trip:
            c_mid = (cw_trip["off"] + cw_trip["on"]) / 2
            m_mid = (ccw_trip["off"] + ccw_trip["on"]) / 2
            pm = (abs(cw_trip["on"] - cw_trip["off"]) + abs(ccw_trip["on"] - ccw_trip["off"])) / 2
            trip_est = {"est": round(p2mm(a, c_mid - m_mid), 3), "pm": round(p2mm(a, pm), 3)}
            print(f"  스위치가 켜진 지점 사이: {trip_est['est']:.3f} ± {trip_est['pm']:.3f} mm")
        for name, ot in (("+LIMIT", cw_ot), ("-LIMIT", ccw_ot)):
            if ot is not None:
                print(f"  {name} 켜진 뒤 정지까지: {p2mm(a, ot[0]):.3f} ~ {p2mm(a, ot[1]):.3f} mm")

        legs = [("1", CW, SLOW_MM_S, r1[a]), ("2", CCW, FAST_MM_S, r2[a]), ("3", CCW, SLOW_MM_S, r3[a])]
        edges = origin_edges(a, legs, minus_end)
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
            "stroke_mm": round(p2mm(a, stroke), 3),
            "pulse_per_mm": mc.scale(a),
            "cw_counter_sign": "+",
            "ccw_limit": "-LIMIT",
            "cw_limit": "+LIMIT",
            "coordinate_frame": frame,
            "note": ("좌표는 전원을 켠 뒤 기준이라 전원을 끄면 무효. 길이(stroke_pulse)만 유효"
                     if frame == "power_on" else "원점 복귀 완료 상태에서 잼"),
            "method": (f"01 동시 (+끝 먼저, 저속 {SLOW_MM_S:g} / 고속 {FAST_MM_S:g} mm/s, "
                       f"고속 {FAST_LEG_MM:g} mm)"),
            "ccw_limit_trip_pulse": ccw_trip and {"off": ccw_trip["off"], "on": ccw_trip["on"]},
            "cw_limit_trip_pulse": cw_trip and {"off": cw_trip["off"], "on": cw_trip["on"]},
            "overtravel_mm": {"ccw": ccw_ot and [round(p2mm(a, v), 3) for v in ccw_ot],
                              "cw": cw_ot and [round(p2mm(a, v), 3) for v in cw_ot]},
            "stroke_between_trips_mm": trip_est,
            "origin_sensor_mm_from_ccw_end": edges,
        }
    return entries


# ------------------------- 사전 확인 -------------------------
def parse_axes(argv) -> list:
    if not argv:
        return list(AXIS_ORDER)
    axes = []
    for t in argv:
        r = mc.resolve_axis(t)
        if r is None or r[0] not in AXIS_ORDER:
            raise SystemExit(f"[중단] 이 코드가 다루지 않는 축: {t} (M1 / M2 또는 그 IP)")
        if r[0] not in axes:
            axes.append(r[0])
    return [a for a in AXIS_ORDER if a in axes]


def precheck(axis: str) -> dict:
    """이동 없이 상태를 읽고 검사한다. 문제가 있으면 Abort."""
    bd = BOARD_ID[axis]
    if not mc.check_drive(axis):
        raise Abort(f"{axis}: 환산값·#0·#25 확인 실패 (위 메시지 참고)")
    s = mc.read_all(bd)
    if s is None:
        raise Abort(f"{axis}: 상태 읽기 실패")
    lim = s["st"] & LIMIT_MASK
    if lim == LIMIT_MASK:
        raise Abort(f"{axis}: +LIMIT 과 -LIMIT 이 동시에 켜져 있습니다. 배선·센서를 확인하세요")
    return {"s": s, "on_plus": bool(lim & PLUS), "on_minus": bool(lim & MINUS),
            "alarm": bool(s["st"] & S.FFLAG_ERRORALL),
            "origin_ok": bool(s["st"] & S.FFLAG_ORIGINRETOK)}


def estimate_s(pre_a) -> float:
    """최대 예상 시간 (초): + 방향이 탐색 상한 전체일 때."""
    t = PLUS_SEARCH_MM / SLOW_MM_S
    t += FAST_LEG_MM / FAST_MM_S + (FAST_ACCEL_MS + FAST_DECEL_MS) / 2000
    t += MINUS_SEARCH_MM / SLOW_MM_S + PARK_MM / SLOW_MM_S
    if pre_a["on_plus"]:
        t += 2 * BACKOFF_MM / SLOW_MM_S
    return t


def print_plan(axes, pre):
    print("\n==================== 계획 ====================")
    print(f"{', '.join(axes)} 동시: 1) + 방향 저속 {SLOW_MM_S:g} mm/s 로 +LIMIT 까지 -> 2) - 방향 고속 {FAST_MM_S:g} mm/s 로 "
          f"{FAST_LEG_MM:g} mm (감속해서 그 지점에 멈춤) -> 3) - 방향 저속 {SLOW_MM_S:g} mm/s 로 -LIMIT 까지 "
          f"(최대 {MINUS_SEARCH_MM:g} mm) -> 4) -LIMIT 에서 {PARK_MM:g} mm 안쪽에 대기")
    worst = 0.0
    for a in axes:
        p = pre[a]
        worst = max(worst, estimate_s(p))
        state = []
        if p["on_plus"]:
            state.append(f"+LIMIT 위 -> 먼저 - 방향 {BACKOFF_MM:g} mm 벗어남")
        if p["on_minus"]:
            state.append("-LIMIT 위 (+ 방향으로 출발하므로 그대로 진행)")
        if p["alarm"]:
            state.append(f"알람 켜짐 ({mc.flag_text(p['s']['st'])}) -> 시작 때 알람 리셋")
        print(f"\n  {a} {mc.ROLE[a]} ({mc.ip_text(mc.AXES[a])}): 지금 {mc.fmt_pos(a, p['s']['act'])}, "
              f"켜진 리미트 {mc.limit_text(p['s']['st'])}, 원점 완료 {'켜짐' if p['origin_ok'] else '꺼짐'}")
        print(f"     환산 {mc.scale(a):g} pulse/mm | 저속 {mc.pps(a, SLOW_MM_S)} pps | 고속 {mc.pps(a, FAST_MM_S)} pps | "
              f"고속 구간 {FAST_LEG_MM:g} mm ({mm2p(a, FAST_LEG_MM)} pulse)")
        if state:
            print("     " + " / ".join(state))
    print(f"\n  최대 예상 시간: 약 {worst / 60:.1f} 분 (1 단계가 탐색 상한 전체일 때. 고속 구간은 약 "
          f"{FAST_LEG_MM / FAST_MM_S:.0f} 초)")
    print("\n[경고] 혼이 양쪽 리미트까지 움직입니다. 하드웨어 E-STOP 을 손에 두세요.")
    print("[경고] 먼저 + 방향(시편 쪽) 끝까지 다가갑니다. 시편·홀더를 치우고, 두 혼이 끝까지 가도 서로나 구조물에 부딪히지 않는지 확인하세요.")
    print(f"[경고] 실제 행정이 {FAST_LEG_MM:g} mm 보다 짧으면 고속({FAST_MM_S:g} mm/s)으로 -LIMIT 에 닿습니다 (E-Stop).")
    print(f"[경고] 3 단계에서 -LIMIT 이 켜지지 않으면 저속으로 최대 {MINUS_SEARCH_MM:g} mm 더 갑니다 "
          f"(+LIMIT 에서 최대 {FAST_LEG_MM + MINUS_SEARCH_MM:g} mm).")
    print("       멈출 때는 Ctrl+C (감속 정지).")


# ------------------------- 실행 -------------------------
def measure(axes, pre):
    # 알람 리셋 (확인 뒤에만), 서보 ON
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
            specs[a] = mc.abs_spec(a, s["act"], s["act"] - mm2p(a, BACKOFF_MM), SLOW_MM_S,
                                   SLOW_ACCDEC_MS, SLOW_ACCDEC_MS)
        r0 = run_phase(f"0. +LIMIT 에서 - 방향으로 {BACKOFF_MM:g} mm 벗어남", specs)
        for a in back:
            if r0[a]["end"]["st"] & PLUS:
                raise Abort(f"{a}: {BACKOFF_MM:g} mm 벗어났는데도 +LIMIT 이 켜져 있습니다")

    # 1. + 방향 저속으로 +LIMIT 까지
    starts, specs = {}, {}
    for a in axes:
        s = mc.read_all(BOARD_ID[a])
        if s is None:
            raise Abort(f"{a}: 상태 읽기 실패")
        starts[a] = s["act"]
        specs[a] = mc.vel_spec(a, CW, SLOW_MM_S, PLUS, mm2p(a, PLUS_SEARCH_MM), SLOW_ACCDEC_MS)
    r1 = run_phase(f"1. + 방향(CW) {SLOW_MM_S:g} mm/s 로 +LIMIT 까지", specs)
    for a in axes:
        moved = r1[a]["end"]["act"] - starts[a]
        if abs(moved) >= mm2p(a, mc.SIGN_MIN["mm"]) and moved < 0:
            raise Abort(f"{a}: CW 로 갔는데 위치 카운터가 줄었습니다 ({moved:+d} pulse). 방향 설정을 확인하세요")

    # 2. - 방향 고속 위치 이동 (드라이브가 감속해 목표에 멈춤, 도착 확인 뒤 다음 단계)
    specs = {}
    for a in axes:
        plus_end = r1[a]["end"]["act"]
        specs[a] = mc.abs_spec(a, plus_end, plus_end - mm2p(a, FAST_LEG_MM), FAST_MM_S, FAST_ACCEL_MS, FAST_DECEL_MS)
    r2 = run_phase(f"2. - 방향(CCW) {FAST_MM_S:g} mm/s 로 {FAST_LEG_MM:g} mm", specs)

    # 3. - 방향 저속으로 -LIMIT 까지
    specs = {}
    for a in axes:
        specs[a] = mc.vel_spec(a, CCW, SLOW_MM_S, MINUS, mm2p(a, MINUS_SEARCH_MM), SLOW_ACCDEC_MS)
    r3 = run_phase(f"3. - 방향(CCW) {SLOW_MM_S:g} mm/s 로 -LIMIT 까지", specs)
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
    specs = {a: mc.abs_spec(a, r3[a]["end"]["act"], r3[a]["end"]["act"] + mm2p(a, PARK_MM),
                            SLOW_MM_S, SLOW_ACCDEC_MS, SLOW_ACCDEC_MS) for a in axes}
    try:
        run_phase(f"5. 대기: -LIMIT 에서 {PARK_MM:g} mm 안쪽으로", specs)
    except Abort as ex:
        print(f"\n[경고] 대기 위치로 가지 못했습니다: {ex}. 측정 결과는 이미 저장했습니다.")
        return
    print(f"\n완료. {', '.join(axes)} 모두 -LIMIT 에서 {PARK_MM:g} mm 안쪽에 있습니다.")


def main():
    axes = parse_axes(sys.argv[1:])
    print("=" * 62)
    print(f" 01 리니어 리미트 ~ 리미트 길이 측정: {', '.join(axes)}")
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
        pre = {a: precheck(a) for a in axes}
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
        print("\n[Ctrl+C] 감속 정지")
        stop_all()
    except BaseException:
        print("\n[예외] 감속 정지")
        stop_all()
        raise
    finally:
        mc.close_axes(connected)
        ACTIVE.clear()


if __name__ == "__main__":
    try:
        main()
    finally:
        try:
            input("\nEnter 키를 누르면 종료합니다...")
        except (EOFError, KeyboardInterrupt):
            pass
