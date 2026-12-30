# -*- coding: utf-8 -*-
#####################################################################
# 01_range_test_m5.py : M5 (중앙 시편 회전) 가 한 바퀴 도는 데 필요한 pulse 측정
#
# 드라이브의 원점 검색으로 원점(0)을 찾은 뒤, + 방향(increase)으로 계속 돌다가 다시 원점에 왔을 때의 pulse 를 읽습니다.
# 확인은 처음에 y(yes) 한 번뿐이고 그 뒤는 끝까지 자동입니다. 각도는 입력하지 않습니다.
# 확인·정지·저장 함수는 00_rotary_common.py, 이동·원점 검색 함수는 00_Common\00_motion_common_fsm.py 에 있습니다.
#
# [순서]
#   0. 사전 확인 (이동 없음): 연결, #0·#25, 원점 검색 설정(#14 ~ #21)을 읽어서 확인 -> y 입력
#   1. 원점 센서가 켜져 있으면 + 방향으로 돌아 꺼지는 자리까지 갑니다. 켜진 자리에서 원점 검색을 부르면 드라이브가 반대쪽(-)으로
#      돌아 센서를 벗어나는데, 이 스테이지는 한 바퀴 중 약 353 도에서 센서가 켜져 있어 거의 한 바퀴를 거꾸로 돌기 때문입니다.
#   2. 원점 검색 (FAS_MoveOriginSingleAxis). 드라이브에 들어 있는 설정 그대로 씁니다 (파라미터를 쓰지 않음).
#      + 방향으로 가서 센서가 켜지는 자리를 찾고, 끝나면 드라이브가 위치를 0 으로 바꿉니다. 반대쪽으로 BACK_PULSE 넘게 가면 감속 정지.
#   3. - 방향으로 BACK_PULSE (2.5 도) 만 물러났다가, + 방향으로 SEARCH_PPS 로 계속 돕니다.
#      원점(0)을 지날 때 센서가 바뀌는 경계를 기록하고, 같은 경계가 다시 나오면 감속 정지합니다.
#      센서는 일정한 폭에서 켜져 있으므로, 켜지는 쪽과 꺼지는 쪽을 섞으면 그 폭만큼 틀립니다.
#      그래서 원점에서 본 것과 같은 쪽 경계끼리, 같은 방향으로 지나며 잽니다 (백래시도 빠짐).
#   4. 두 경계 사이 = 한 바퀴(360 도). pulse/deg 와 감속비 출력 -> rotary_scale.json 저장.
#      "CHECK_PULSE 에 CHECK_DEG 도" 와 스테이지 사양(1:180) 중 어느 쪽이 맞는지 함께 출력.
#   5. 시편의 0 도 자리로 가서 끝납니다. 원점은 센서가 켜지는 자리일 뿐이고, 실제 0 도는 거기서
#      00_motion_common_fsm.ZERO_FROM_ORIGIN_PULSE (-80000 pulse, 사용자 확인) 만큼 떨어져 있습니다.
#
# [실행]  (02_FSM 폴더에서)
#   ..\.venv\Scripts\python.exe 01_range_test_m5.py
#
# ##################  경고 (반드시 읽어주세요)  ####################
# - 시편 홀더가 + 방향으로 두 바퀴 남짓까지 돌고 되감지 않습니다 (끝에 0 도로 갈 때만 약 11 도 되돌아감). 센서가 잡히지 않으면 1·2·3 의 회전마다
#   MAX_PULSE (약 1.1 바퀴) 에서 멈춥니다.
#   코드는 혼과 시편 홀더 사이 거리를 확인하지 못합니다 (홀더 치수와 혼까지의 거리를 재지 않음).
#   좌우 혼을 시편에서 멀리 두고, 홀더가 한 바퀴 도는 동안 닿는 것이 없는지 눈으로 확인하세요.
# - 시편은 빼고, 스테이지에 감길 케이블이 없는지 확인하세요. 하드웨어 E-STOP 을 손에 두세요.
#####################################################################

import os
import sys
from importlib import import_module

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
rc = import_module("00_rotary_common")
mc = rc.mc

# ========================= [설정] =========================
SEARCH_PPS = mc.ORG_PPS         # 도는 속도 50000 pps (사용자 지정). 원점 검색 속도 #14 도 이 값을 넘으면 움직이지 않음
MAX_PULSE = mc.ORG_MAX_PULSE    # 회전 한 번에 이만큼 가도 센서를 못 만나면 감속 정지 (3200000, 한 바퀴 2880000 보다 조금 김)
BACK_PULSE = mc.ORG_BACK_PULSE  # 원점을 찾은 뒤 - 방향으로 물러나는 거리 (20000 = 2.5 도). 이 안에서 센서 경계가 나와야 함
CHATTER_PULSE = mc.ORG_CHATTER_PULSE    # 센서가 바뀐 뒤 이 거리(5000) 안에서 또 바뀌면 떨림으로 보고 세지 않음
ACCDEC_MS = mc.ORG_ACCDEC_MS    # 가감속 시간 (300 ms). 이동마다 Ex 옵션으로 보냄 (원점 검색은 드라이브의 #16)
CHECK_PULSE, CHECK_DEG = 80000, 4.0     # 맞는지 확인할 값 (80000 pulse 에 4 도)
SPEC_PULSE_PER_DEG = 8000.0     # 스테이지 사양으로 계산한 값 (16000 pulse/rev x 웜 기어 180 ÷ 360 도)
MATCH = 0.01                    # 측정값이 위 두 값 중 하나와 이 비율 안에서 맞으면 "맞음"
AXIS_ORDER = ("M5",)
FOUND = {}                      # 이번 실행에서 다시 찾은 원점의 위치 {축: pulse}
# ============================================================

NOTES = (
    f"+ 방향으로 원점을 찾고, 계속 + 방향으로 {SEARCH_PPS} pps 로 돌다가 다시 원점을 찾으면 멈춥니다 (두 바퀴 남짓, 되감지 않음).",
    "끝나면 원점에서 -80000 pulse 떨어진 시편 0 도 자리로 갑니다.",
    f"센서를 못 만나면 회전 한 번에 {MAX_PULSE} pulse (약 1.1 바퀴) 까지 가고 멈춥니다.",
    "[경고] 시편을 빼고, 좌우 혼을 멀리 둔 뒤 홀더가 한 바퀴 돌 때 닿는 것과 감길 케이블이 없는지 확인하세요 (코드는 확인하지 못함).",
    "[경고] 하드웨어 E-STOP 을 손에 두세요.",
)


def common(func, axis: str):
    """00_motion_common_fsm 의 함수를 부르고, 거기서 난 중단을 이 코드의 중단으로 바꾼다."""
    try:
        return func(axis)
    except mc.MotionAbort as ex:
        raise rc.Abort(str(ex))


def check(axis: str):
    speed, slow = common(mc.org_speed, axis), mc.read_param(mc.BOARD_ID[axis], mc.SERVO2_ORGSEARCHSPEED)
    print(f"  원점 검색 설정: 속도 #14 = {speed} pps, 정밀 접근 속도 #15 = {slow} pps")
    if speed < SEARCH_PPS:
        print(f"  [알림] #14 가 {SEARCH_PPS} 보다 느려서 원점 검색이 최대 {MAX_PULSE / speed / 60:.0f} 분 걸릴 수 있습니다.")
    if slow > speed:
        print("  [알림] #15 가 #14 보다 빠릅니다. 원점 자리가 조금씩 달라질 수 있지만, 한 바퀴 값은 센서 경계끼리 재므로 영향이 없습니다.")


def abs_move(target: int, start: int, **extra) -> dict:
    """환산값 없이 pulse 로 가는 위치 이동 명령 (SEARCH_PPS)."""
    return mc.abs_pulse_spec("M5", start, target, SEARCH_PPS, ACCDEC_MS, **extra)


def steady_edges(edges, start: int) -> list:
    """떨림을 뺀 센서 경계 [(켜짐인가, 위치, 반폭)]. edges = run_group 이 기록한 (켜짐인가, 바뀐 뒤 위치, 바뀌기 전 위치)."""
    out, last = [], start
    for on, act, prev in edges:
        pos = (act + prev) / 2
        if pos - last > CHATTER_PULSE:
            out.append((on, pos, abs(act - prev) / 2))
        last = pos
    return out


def pick(edges):
    """(원점 경계, 한 바퀴 뒤의 같은 경계). 없으면 None. 원점 경계 = 0 ± BACK_PULSE 안에서 처음 나온 경계."""
    first = next((e for e in edges if abs(e[1]) <= BACK_PULSE), None)
    again = first and next((e for e in edges if e[1] > BACK_PULSE and e[0] == first[0]), None)
    return first, again


def measure(axis: str, _start: int, _sign) -> dict:
    home = common(mc.find_origin, axis)
    rc.run_one(axis, f"{axis} 원점 앞으로 {BACK_PULSE} pulse 물러남", abs_move(-BACK_PULSE, home))
    begin = rc.read(axis)["act"]

    def found(x: dict) -> bool:                  # True 를 돌려주면 감속 정지한다
        first, again = pick(steady_edges(x["edges"], begin))
        return again is not None or (first is None and x["prev_act"] > BACK_PULSE)

    r = rc.run_one(axis, f"{axis} + 방향으로 돌며 다시 원점 찾기", abs_move(MAX_PULSE, begin, until=found))
    edges = steady_edges(r["edges"], begin)
    for on, pos, half in edges:
        print(f"  원점 센서 {'켜짐' if on else '꺼짐'}: {pos:+.0f} pulse (±{half:.0f})")
    first, again = pick(edges)
    if first is None:
        raise rc.Abort(f"{axis}: 원점(0) ± {BACK_PULSE} pulse 안에서 원점 센서가 바뀌지 않았습니다. 센서 배선과 원점 검색 결과를 확인하세요")
    if again is None:
        raise rc.Abort(f"{axis}: 원점에서 {MAX_PULSE} pulse 를 돌았는데 원점을 다시 찾지 못했습니다")

    turn, err = again[1] - first[1], first[2] + again[2]
    k = turn / 360
    print(f"\n  원점 -> 다시 원점: {turn:.0f} ± {err:.0f} pulse  (센서가 {'켜지는' if first[0] else '꺼지는'} 경계 "
          f"{first[1]:+.0f} -> {again[1]:+.0f})")
    print(f"  한 바퀴로 계산하면 {CHECK_PULSE} pulse = {CHECK_PULSE / k:.3f} 도,  {CHECK_DEG:g} 도 = {CHECK_DEG * k:.0f} pulse")
    good = False
    for name, v in ((f"{CHECK_DEG:g} 도에 {CHECK_PULSE} pulse", CHECK_PULSE / CHECK_DEG), ("스테이지 사양 1:180", SPEC_PULSE_PER_DEG)):
        ok = abs(k / v - 1) <= MATCH
        good = good or ok
        print(f"  {'맞음  ' if ok else '안 맞음'} {name} (한 바퀴 {v * 360:.0f} pulse): 측정값이 {100 * (k / v - 1):+.2f} % 다름")
    if good:
        FOUND[axis] = round(turn)                # 원점 검색이 정한 0 에서 한 바퀴 돈 자리
    else:
        print("  [경고] 두 값 어느 쪽과도 맞지 않습니다. 센서가 한 바퀴에 여러 번 바뀌는지 확인하기 전에는 이 값을 쓰지 마세요.")
    return {"method": "origin_turn", "pulse_per_deg": k, "pm": err / 360, "turn_pulse": round(turn, 1),
            "edge": "on" if first[0] else "off", "good": good}


def to_zero(axis: str, _start: int, _title: str):
    """다시 찾은 원점에서 시편의 0 도 자리로 간다. 한 바퀴 값이 맞지 않으면 원점을 믿을 수 없으므로 가지 않는다."""
    if axis not in FOUND:
        print(f"  {axis}: 원점이 확실하지 않아 0 도 자리로 가지 않습니다.")
        return
    target = FOUND.pop(axis) + mc.ZERO_FROM_ORIGIN_PULSE[axis]
    rc.run_one(axis, f"{axis} 시편 0 도 자리로 (원점에서 {mc.ZERO_FROM_ORIGIN_PULSE[axis]:+d} pulse)", abs_move(target, rc.read(axis)["act"]))
    print("  지금 시편 0 도 자리입니다. 눈금이 0 도인지 확인하세요.")


def main():
    FOUND.clear()
    axes = rc.parse_axes(sys.argv[1:], AXIS_ORDER)
    rc.run("01 시편 회전 한 바퀴 pulse 측정", axes, NOTES, "위에서", None, measure, back=to_zero, check=check)


if __name__ == "__main__":
    try:
        main()
    finally:
        rc.wait_enter()
