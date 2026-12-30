# -*- coding: utf-8 -*-
#####################################################################
# 00_rotary_common.py : 회전축 pulse/deg 측정 공용 함수 (FSM 에만 있음)
#
# 01_range_test_m3m4.py 와 01_range_test_m5.py 가 씁니다. 이 파일만 실행하면 아무 일도 하지 않습니다.
# 이동·정지는 00_motion_common_fsm.run_group 을 그대로 씁니다 (이상이 생기면 감속 정지).
#
# [환산값을 모르는 상태에서 움직이는 방법]  (01_range_test_m3m4 만. 01_range_test_m5 는 원점 검색을 쓰고 pulse 로만 움직임)
#   probe  : PROBE_START_PULSE 만 움직이고 사용자가 돌아간 각도를 입력. 2 도(PROBE_OK_DEG) 미만이면 5 배로 늘림.
#            직전 이동이 2 도 미만이었으므로 다음 위치는 시작점에서 10 도를 넘지 않음.
#   refine : 개략값으로 REFINE_DEG 를 돌려 개략값을 다듬음.
#   여기서 구한 개략값은 실행 중 메모리의 PULSE_PER_UNIT 에만 넣고, 끝나면 되돌립니다 (파일은 바꾸지 않음).
#
# [정밀 측정]
#   measure_points : 시작점 기준 여러 각도에 멈춰 입력한 각도로 직선 맞춤 (CW 로 갈 때와 CCW 로 갈 때 따로 -> 백래시)
#   measure_turn   : 같은 방향(CW)으로 돌며 원점 센서가 켜지는 두 지점 사이 pulse = 360 도 (개략값이 필요함. 지금 부르는 코드 없음)
#
# [각도 부호] 사용자가 입력하는 각도는 코드가 안내하는 방향에서 봤을 때 시계 방향이 + 입니다.
#   결과의 cw_is_clockwise 가 "드라이브 CW(+pulse) 가 그 방향에서 봤을 때 시계 방향인가" 입니다 (01_range_test_m5 는 묻지 않아 null).
#####################################################################

import sys
import os
import json
import math
import datetime
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON_DIR = os.path.join(os.path.dirname(HERE), "00_Common")     # 00_motion_common_fsm.py 가 있는 공용 폴더
for _p in (COMMON_DIR, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

mc = import_module("00_motion_common_fsm")
S = mc.S
SCALE_FILE = os.path.join(HERE, "rotary_scale.json")     # 측정 결과 기록 (축마다 최근 1 회)

# ========================= [설정] =========================
PROBE_START_PULSE = 100         # 첫 이동 (10000 pulse/rev 모터가 감속기 없이 직결이어도 3.6 도)
PROBE_FACTOR = 5                # 2 도 미만이면 늘리는 배수
PROBE_OK_DEG = 2.0              # 이만큼 이상 돌았으면 개략값 계산
PROBE_MAX_PULSE = 312500        # 여기까지 가도 2 도 미만이면 중단 (기계 연결 확인)
PROBE_MOVE_S = 2.0              # 개략값 찾기 이동 한 번에 걸리는 시간 (속도를 이것으로 정함)

MOVE_DEG_S = 5.0                # 개략값을 안 뒤의 이동 속도 (deg/s)
EDGE_DEG_S = 0.5                # 원점 센서를 정밀하게 지나갈 때의 속도 (deg/s)
ACCDEC_MS = 300                 # 가감속 시간 (ms). 이동마다 Ex 옵션으로 보냄
MAX_MOTOR_REV_S = 5.0           # 모터 축 속도 상한 (rev/s)
TAKEUP_DEG = 3.0                # 한쪽 방향에서만 다가가도록 먼저 지나쳤다 오는 각도 (백래시 제거)

SEARCH_MAX_DEG = 800.0          # 원점 센서가 두 번 켜질 때까지 도는 상한 (deg, 개략값 기준)
SEARCH_CHUNK_DEG = 30.0         # 원점 센서를 찾을 때 한 번에 도는 각도
CHATTER_DEG = 1.0               # 이보다 가까운 두 번째 켜짐은 같은 지점의 떨림으로 봄
EDGE_REPEAT = 3                 # 정밀 통과 반복 횟수
TURN_TOL = 0.10                 # 두 켜짐 사이가 개략값으로 360 도에서 이 비율 넘게 다르면 결과로 쓰지 않음
RESID_WARN_DEG = 0.5            # 직선 맞춤에서 가장 크게 벗어난 점이 이보다 크면 다시 재라고 알림

MOTOR_PULSE_REV = {             # 모터 1 회전 pulse. 감속비 표시에만 씀 (pulse/deg 측정값에는 영향 없음)
    "M3": 10000, "M4": 10000,   #   #0 = 8, 모터 EzM2-42S-A (엔코더 10000 pulse/rev)
    "M5": 16000,                #   #0 = 16000, 모터 EzM2-28L-D (엔코더 16000 pulse/rev)
}
# ============================================================

ACTIVE = []                     # 이번 실행에서 움직이는 축


class Abort(Exception):
    """측정을 멈춰야 하는 상황. 축은 이미 멈춘 뒤에 올린다."""


# ------------------------- 입력 -------------------------
def ask_yes(prompt: str) -> bool:
    try:
        return input(prompt).strip().lower() in ("y", "yes")
    except EOFError:
        return False


def ask_angle(prompt: str, expect=None, tol: float = 0.0) -> float:
    """각도(deg)를 입력받는다. q 면 Abort. expect 와 tol 넘게 다르면 한 번 더 물어 확인한다."""
    warned = None
    while True:
        try:
            t = input(prompt).strip()
        except EOFError:
            raise Abort("입력이 끊겼습니다")
        if t.lower() in ("q", "quit"):
            raise Abort("사용자가 q 로 끝냈습니다")
        try:
            v = float(t)
        except ValueError:
            v = math.nan
        if not math.isfinite(v) or abs(v) > 360:
            print("    숫자(도)로 입력하세요. 예: 12.3 또는 -12.3 (끝내려면 q)")
            continue
        if expect is not None and abs(v - expect) > tol and v != warned:
            print(f"    예상 {expect:+.1f} 도와 {abs(v - expect):.1f} 도 다릅니다. 부호와 숫자를 확인하고 다시 입력하세요 "
                  "(맞으면 같은 값을 한 번 더).")
            warned = v
            continue
        return v


# ------------------------- 이동 -------------------------
def read(axis: str) -> dict:
    s = mc.read_all(mc.BOARD_ID[axis])
    if s is None:
        raise Abort(f"{axis}: 상태 읽기 실패")
    return s


def run_one(axis: str, title: str, spec: dict) -> dict:
    try:
        return mc.run_group(title, {axis: spec})[axis]
    except mc.MotionAbort as ex:
        raise Abort(str(ex))


def move_raw(axis: str, target: int, title: str) -> dict:
    """환산값 없이 pulse 로 위치 이동 (probe 전용). 약 PROBE_MOVE_S 초에 가는 속도."""
    dist = abs(target - read(axis)["act"])
    p = max(20, int(dist / PROBE_MOVE_S))
    return run_one(axis, title, {"axis": axis, "kind": "abs", "target": int(target), "pps": p, "accel": 200,
                                 "decel": 200, "dist": dist, "timeout": dist / p * 1.5 + mc.TIMEOUT_MARGIN_S})


def goto(axis: str, target: int, title: str, speed: float = MOVE_DEG_S) -> dict:
    """개략값(메모리의 PULSE_PER_UNIT)을 안 뒤의 위치 이동. 모터 속도 상한을 넘지 않게 속도를 낮춘다."""
    speed = min(speed, MAX_MOTOR_REV_S * MOTOR_PULSE_REV[axis] / mc.scale(axis))
    return run_one(axis, title, mc.abs_spec(axis, read(axis)["act"], int(target), speed, ACCDEC_MS, ACCDEC_MS))


# ------------------------- 개략값 -------------------------
def find_rough(axis: str, start: int, refine_deg: float):
    """probe -> refine. (|pulse/deg|, 부호) 를 돌려주고 메모리의 PULSE_PER_UNIT 에 넣는다. 부호 +1 = CW 가 시계 방향."""
    offset = PROBE_START_PULSE
    while True:
        move_raw(axis, start + offset, f"{axis} 개략값 찾기: 시작점에서 +{offset} pulse")
        v = ask_angle("  시작 위치에서 돌아간 각도 (도, 시계 +, 안 보이면 0, 끝내기 q): ")
        if abs(v) >= PROBE_OK_DEG:
            break
        if offset * PROBE_FACTOR > PROBE_MAX_PULSE:
            raise Abort(f"{axis}: {offset} pulse 를 움직여도 {PROBE_OK_DEG:g} 도 미만입니다. 축이 실제로 도는지 확인하세요")
        offset *= PROBE_FACTOR
    sign = 1 if v > 0 else -1
    mc.PULSE_PER_UNIT[axis] = offset / abs(v)
    print(f"  개략값 1: 약 {mc.scale(axis):.1f} pulse/deg")

    target = start + mc.to_pulse(axis, refine_deg)
    goto(axis, target, f"{axis} 개략값 다듬기: 시작점에서 약 {refine_deg:g} 도")
    v = ask_angle("  시작 위치에서 돌아간 각도 (도, 시계 +): ", sign * refine_deg, refine_deg * 0.3)
    if v * sign < refine_deg * 0.3:
        raise Abort(f"{axis}: 입력한 각도({v:+g} 도)가 첫 이동의 방향·크기와 맞지 않습니다. 처음부터 다시 하세요")
    mc.PULSE_PER_UNIT[axis] = (target - start) / abs(v)
    print(f"  개략값 2: 약 {mc.scale(axis):.1f} pulse/deg, "
          f"CW(+pulse) = {'시계' if sign > 0 else '반시계'} 방향")
    return mc.scale(axis), sign


# ------------------------- 정밀 측정 1: 여러 점 직선 맞춤 -------------------------
def fit_lines(groups):
    """groups = [[(pulse, deg), ...], ...]. 기울기는 같고 절편은 그룹마다 다른 직선 맞춤.
    (deg/pulse 기울기, 표준 오차, 그룹별 절편, 가장 큰 잔차)"""
    sxx = sxy = 0.0
    means = []
    for g in groups:
        mx, my = sum(x for x, _ in g) / len(g), sum(y for _, y in g) / len(g)
        means.append((mx, my))
        sxx += sum((x - mx) ** 2 for x, _ in g)
        sxy += sum((x - mx) * (y - my) for x, y in g)
    b = sxy / sxx
    icept = [my - b * mx for mx, my in means]
    res = [y - (b * x + c) for g, c in zip(groups, icept) for x, y in g]
    dof = len(res) - len(groups) - 1
    se = math.sqrt(sum(r * r for r in res) / dof / sxx) if dof > 0 else math.nan
    return b, se, icept, max(abs(r) for r in res)


def measure_points(axis: str, start: int, sign: int, half_deg: float, step_deg: float) -> dict:
    """시작점 기준 -half ~ +half 를 step 간격으로, CW 로 한 번 CCW 로 한 번 멈추며 각도를 입력받는다."""
    n = int(round(half_deg / step_deg))
    angles = [i * step_deg for i in range(-n, n + 1)]
    groups, rows = [], []
    for name, order, d in (("CW", angles, 1), ("CCW", angles[::-1], -1)):
        goto(axis, start + mc.to_pulse(axis, order[0] - d * TAKEUP_DEG), f"{axis} {name} 방향 시작점 앞으로")
        pts = []
        for i, ang in enumerate(order, 1):
            r = goto(axis, start + mc.to_pulse(axis, ang), f"{axis} {name} {i}/{len(order)}")
            v = ask_angle(f"  각도계 값 (도, 시작 위치 0, 시계 +, 예상 {sign * ang:+.1f}): ",
                          sign * ang, max(3.0, abs(ang) * 0.15))
            x = r["end"]["act"] - start
            pts.append((x, v))
            rows.append({"dir": name, "pulse": x, "deg": v})
        groups.append(pts)
    b, se, icept, worst = fit_lines(groups)
    if b * sign <= 0:
        raise Abort(f"{axis}: 입력한 각도가 이동 방향과 맞지 않습니다. 결과를 저장하지 않습니다")
    k = 1 / abs(b)
    back = abs(icept[0] - icept[1])
    print(f"\n  직선에서 가장 크게 벗어난 점: {worst:.2f} 도, CW/CCW 차이(백래시 + 읽기 오차): {back:.2f} 도")
    if worst > RESID_WARN_DEG:
        print(f"  [경고] {RESID_WARN_DEG:g} 도 넘게 벗어난 점이 있습니다. 잘못 읽은 값이 있는지 보고 다시 재는 것이 좋습니다.")
    return {"method": "points", "pulse_per_deg": k, "pm": 2 * se * k * k, "points": rows,
            "max_residual_deg": round(worst, 3), "cw_ccw_offset_deg": round(back, 3),
            "good": worst <= RESID_WARN_DEG}


# ------------------------- 정밀 측정 2: 원점 센서로 한 바퀴 -------------------------
def on_edges(r: dict) -> list:
    """이동 중 원점 센서가 켜진 위치 [(중간값, 반폭)] pulse."""
    return [((act + prev) / 2, abs(act - prev) / 2) for on, act, prev in r["edges"] if on]


def measure_turn(axis: str) -> dict:
    """CW 로 돌며 원점 센서가 켜지는 두 지점을 찾고, 각각 저속으로 다시 지나 pulse 차이를 구한다."""
    here, limit = read(axis)["act"], mc.to_pulse(axis, SEARCH_MAX_DEG)
    chunk, begin, found = mc.to_pulse(axis, SEARCH_CHUNK_DEG), here, []
    while len(found) < 2:
        if here - begin >= limit:
            raise Abort(f"{axis}: 약 {SEARCH_MAX_DEG:g} 도를 돌았는데 원점 센서가 {len(found)} 번만 켜졌습니다")
        here = min(here + chunk, begin + limit)
        for pos, _ in on_edges(goto(axis, here, f"{axis} 원점 센서 찾기 (CW, 찾은 수 {len(found)}/2)")):
            if len(found) < 2 and (not found or pos - found[-1] > mc.to_pulse(axis, CHATTER_DEG)):
                found.append(pos)
                print(f"  원점 센서 켜짐 {len(found)}: {pos:+.0f} pulse")
    turn_deg = mc.to_unit(axis, found[1] - found[0])
    if abs(turn_deg / 360 - 1) > TURN_TOL:
        raise Abort(f"{axis}: 두 켜짐 사이가 개략값으로 {turn_deg:.1f} 도라 한 바퀴(360 도)로 볼 수 없습니다 "
                    "(센서가 모터 쪽에 있거나 센서가 여러 개일 수 있음)")

    means, spread = {}, 0.0
    for idx in (1, 0):                       # 지금 위치에서 가까운 두 번째 지점부터
        vals = []
        for i in range(EDGE_REPEAT):
            goto(axis, found[idx] - mc.to_pulse(axis, TAKEUP_DEG), f"{axis} 켜짐 {idx + 1} 앞으로 ({i + 1}/{EDGE_REPEAT})")
            es = on_edges(goto(axis, found[idx] + mc.to_pulse(axis, 1.0),
                               f"{axis} 켜짐 {idx + 1} 저속 통과 ({i + 1}/{EDGE_REPEAT})", EDGE_DEG_S))
            if not es:
                raise Abort(f"{axis}: 저속으로 지날 때 원점 센서가 켜지지 않았습니다")
            pos, half = es[0]
            vals.append(pos)
            spread = max(spread, half)
        means[idx] = sum(vals) / len(vals)
        spread = max(spread, (max(vals) - min(vals)) / 2)
        print(f"  켜짐 {idx + 1} 정밀: " + ", ".join(f"{v:+.1f}" for v in vals) + " pulse")
    turn = means[1] - means[0]
    print(f"\n  한 바퀴: {turn:.1f} ± {2 * spread:.1f} pulse")
    return {"method": "origin_turn", "pulse_per_deg": turn / 360, "pm": 2 * spread / 360,
            "turn_pulse": round(turn, 1), "good": True}


# ------------------------- 결과 -------------------------
def report(axis: str, r: dict, sign, view: str):
    k, pm, rev = r["pulse_per_deg"], r["pm"], MOTOR_PULSE_REV[axis]
    ratio, ratio_pm = k * 360 / rev, pm * 360 / rev
    n = max(1, round(ratio))
    fits = abs(ratio - n) <= max(ratio_pm, 1e-9) and ratio_pm < 0.5
    print(f"\n==================== {axis} 결과 ====================")
    print(f"  측정값   : {k:.3f} ± {pm:.3f} pulse/deg  (1 pulse = {1 / k:.6f} 도)")
    print(f"  한 바퀴  : {k * 360:.0f} pulse")
    if sign is not None:
        print(f"  방향     : CW(+pulse) = {view} 볼 때 {'시계' if sign > 0 else '반시계'} 방향")
    print(f"  감속비   : {ratio:.3f} ± {ratio_pm:.3f} (모터 1 회전 {rev} pulse 기준)")
    if fits:
        print(f"  감속비가 정수 {n}:1 이라면 {rev * n / 360:.6f} pulse/deg 입니다 (측정 범위 안. 명판·사양서로 확인하세요).")
    else:
        print("  측정 범위 안에서 정수 감속비 하나로 정해지지 않습니다. 명판·사양서의 감속비를 확인하세요.")
    entry = {"measured_at": datetime.datetime.now().isoformat(timespec="seconds"), "ip": mc.ip_text(mc.AXES[axis]),
             "cw_is_clockwise": None if sign is None else sign > 0, "view": view, "motor_pulse_rev": rev,
             "gear_ratio": round(ratio, 4), "gear_ratio_pm": round(ratio_pm, 4), **r}
    entry["pulse_per_deg"], entry["pm"] = round(k, 4), round(pm, 4)
    data = {}
    try:
        with open(SCALE_FILE, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        pass
    data = data if isinstance(data, dict) else {}
    data[axis] = entry
    with open(SCALE_FILE + ".tmp", "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(SCALE_FILE + ".tmp", SCALE_FILE)
    print(f"  저장: {SCALE_FILE} (00_motion_common_fsm.py 의 PULSE_PER_UNIT 은 바꾸지 않음)")


# ------------------------- 실행 틀 -------------------------
def precheck(axis: str) -> dict:
    """이동 없이 #0·#25·리미트를 확인한다 (환산값은 재는 중이라 check_drive 를 쓰지 않음)."""
    bd = mc.BOARD_ID[axis]
    for no, name, expect in ((mc.SERVO2_PULSEPERREVOLUTION, "분해능", mc.EXPECTED_RESOLUTION[axis]),
                             (mc.SERVO2_MOTIONDIR, "회전 방향", mc.EXPECTED_MOTIONDIR[axis])):
        v = mc.read_param(bd, no)
        if v != expect:
            raise Abort(f"{axis}: #{no} {name} = {v} (기준 {expect}). 드라이브 설정을 확인하세요")
    s = read(axis)
    print(f"  지금 {s['act']:+d} pulse, 켜진 리미트 {mc.limit_text(s['st'])}, "
          f"원점 센서 {'켜짐' if s['st'] & S.FFLAG_ORIGINSENSOR else '꺼짐'}")
    if s["st"] & mc.LIMIT_MASK:
        raise Abort(f"{axis}: 리미트가 켜져 있습니다. 리미트에서 벗어난 위치로 옮긴 뒤 다시 실행하세요")
    if s["st"] & mc.RUNNING:
        raise Abort(f"{axis}: 이미 움직이고 있습니다. 다른 프로그램(MainGUIPlusE 등)을 끄고 다시 실행하세요")
    return s


def run(title: str, axes, notes, view: str, refine_deg, measure, back=goto, check=None):
    """축을 하나씩: 확인 -> 서보 ON -> 개략값 -> measure(axis, start, sign) -> 저장 -> 시작 위치로 복귀(back).
    check(axis) = y 를 받기 전에 더 확인할 것 (이동 없음). refine_deg 가 None 이면 개략값을 구하지 않고 도는 방향도 모른다
    (sign = None). back 이 None 이면 되돌아가지 않는다."""
    print("=" * 62 + f"\n {title}: {', '.join(axes)}\n" + "=" * 62)
    saved, connected = dict(mc.PULSE_PER_UNIT), []
    try:
        for axis in axes:
            print(f"\n[{axis}] {mc.ROLE[axis]}: ", end="")
            if not mc.connect(mc.BOARD_ID[axis], mc.AXES[axis]):
                raise Abort(f"{axis}: 연결 실패. 움직이지 않습니다")
            connected.append(axis)
            mc.PULSE_PER_UNIT[axis] = None       # 처음부터 다시 잼 (메모리에서만)
            precheck(axis)
            if check:
                check(axis)
            for line in notes:
                print("  " + line)
            print("  멈출 때는 Ctrl+C (감속 정지), 입력 중에는 q.")
            if not ask_yes(f"\n{axis} 를 움직이려면 y 또는 yes (그 밖에는 이 축을 건너뜀): "):
                print(f"{axis} 를 건너뜁니다. 움직이지 않았습니다.")
                continue
            ACTIVE[:] = [axis]
            if not mc.clear_error_if_any(mc.BOARD_ID[axis]) or not mc.servo_on(mc.BOARD_ID[axis]):
                raise Abort(f"{axis}: 알람 리셋 또는 서보 ON 실패")
            start = read(axis)["act"]
            sign = None if refine_deg is None else find_rough(axis, start, refine_deg)[1]
            report(axis, measure(axis, start, sign), sign, view)
            if back:
                back(axis, start, f"{axis} 시작 위치로 복귀")
            ACTIVE.clear()
        print("\n완료.")
    except Abort as ex:
        print(f"\n[중단] {ex}")
        print("축은 지금 위치에 둡니다. 이미 저장한 축의 결과는 그대로입니다.")
    except KeyboardInterrupt:
        print("\n[Ctrl+C] 감속 정지")
        mc.stop_all({a: mc.BOARD_ID[a] for a in ACTIVE}, reraise=False)
    except BaseException:
        print("\n[예외] 감속 정지")
        mc.stop_all({a: mc.BOARD_ID[a] for a in ACTIVE}, reraise=False)
        raise
    finally:
        mc.PULSE_PER_UNIT.update(saved)
        mc.close_axes(connected)
        ACTIVE.clear()


def parse_axes(argv, allowed) -> list:
    axes = []
    for t in argv:
        r = mc.resolve_axis(t)
        if r is None or r[0] not in allowed:
            raise SystemExit(f"[중단] 이 코드가 다루지 않는 축: {t} ({' / '.join(allowed)} 또는 그 IP)")
        axes.append(r[0])
    return [a for a in allowed if a in axes] or list(allowed)


def wait_enter():
    try:
        input("\nEnter 키를 누르면 종료합니다...")
    except (EOFError, KeyboardInterrupt):
        pass
