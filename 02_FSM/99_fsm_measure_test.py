# -*- coding: utf-8 -*-
#####################################################################
# 99_fsm_measure_test.py : 02_fsm_measure 의 이동 시험 (VNA 없음, 측정 파일 없음)
#
# 모터 다섯 개가 제대로 도는지만 봅니다. 안테나, 저장 위치, 시편 이름, 측정 대상은 묻지 않습니다.
# 이동·정지·원점 검색·위치 확인은 02_fsm_measure.py 의 함수를 그대로 불러 쓰고, 속도와 허용 오차도 02 의 값을 씁니다
# (02 를 고치면 이 시험도 따라갑니다). 위치 기록(fsm_state.json)도 02 와 같이 쓰므로 여기서 확인한 0도를 02 가 이어서 씁니다.
#
# 02 와 다른 것은 혼을 초점 위치로 보내지 않는 것입니다. M5 와 M3·M4 는 두 혼이 시편에서 가장 먼 끝에 있을 때만 돕니다.
# 그래서 안테나 제원과 OUTER_DIST_MM, HOLDER_HALF_*_MM, M5 의 ROT_RANGE_DEG 가 비어 있어도 실행됩니다.
#   치수가 다 있으면 02 처럼 M5 가 한 바퀴 돌 간격을 계산하고, 비어 있으면 계산하지 못한다고 알리고 사람이 확인합니다.
#
# [순서]
#   0. 사전 확인 (이동 없음): 연결, #0, #25, 알람, 리미트, 0도 기록. 묻는 것은 y 로 답합니다.
#   1. M1·M2 를 먼 쪽 리미트까지 물림 (02 의 OUTER_MM_S) -> M5 가 돌 자리가 있는지 사람이 확인 (y)
#   2. (M5 의 0도 기록을 쓸 수 없으면) M5 원점 검색 -> 0도 -> 눈금이 0도인지 사람이 확인 (y)
#   3. M3·M4 0도(TE) 에서 M5 를 M5_DEG 각도로, M3·M4 90도(TM) 에서 한 번 더. 자리마다 위치 오차와 이동 시간을 보여 줍니다.
#   4. M5, M3·M4 를 0도로 -> M1·M2 를 시편 쪽으로 HORN_MM 만큼 옮기고 끝냅니다 (먼 쪽 리미트가 꺼지는지도 확인).
#   끝나면 02 는 다음 실행에서 초점을 다시 맞춥니다.
# [정지] Ctrl+C·리미트·알람·위치 오차·통신 실패·그 밖의 오류 -> 다섯 축 감속 정지(FAS_MoveStop) 후 그 자리에 둡니다.
#        VS Code 정지 버튼 대신 터미널에서 Ctrl+C 를 쓰세요.
# [실행] ..\.venv\Scripts\python.exe 99_fsm_measure_test.py   (모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요)
#####################################################################

import sys
import os
import time
from importlib import import_module

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

fsm = import_module("02_fsm_measure")       # 02 의 설정과 이동 함수를 그대로 쓴다
mc, db = fsm.mc, fsm.db
LINEAR, HORNS, SAMPLE_AXIS, ROTARY = fsm.LINEAR, fsm.HORNS, fsm.SAMPLE_AXIS, fsm.ROTARY


# ========================= [시험 설정] =========================
M5_DEG = (0.0, 30.0, 60.0)      # M5 를 돌려 볼 각도 (0 ~ 90 도)
HORN_MM = 20.0                  # 끝에 M1·M2 를 먼 쪽 리미트에서 시편 쪽으로 옮겨 볼 거리 (mm)
# ============================================================

MAX_HORN_MM = 50.0              # HORN_MM 상한. 시편까지의 거리를 코드가 모를 수 있으므로 먼 쪽 끝 근처에서만 움직인다


# ------------------------- 확인 (이동 없음) -------------------------
def dims_known() -> bool:
    """M5 가 한 바퀴 돌 간격을 계산할 치수가 다 있는지."""
    values = (*fsm.OUTER_DIST_MM.values(), fsm.HOLDER_HALF_WIDTH_MM, fsm.HOLDER_HALF_DEPTH_MM)
    return None not in values and any(not db.missing(name) for name in db.ANTENNAS)


def turn_problem():
    """치수가 다 있으면 02 와 같은 계산으로 M5 가 돌 자리가 있는지 본다. 없으면 None 이고 confirm_turn 에서 사람에게 묻는다."""
    return fsm.full_turn_problem() if dims_known() else None


def approach_problem():
    """치수가 다 있으면 끝에 두 혼이 HORN_MM 다가갔을 때 (M5 0도) 렌즈가 시편·홀더에 가까워지는지 본다. 문제 없거나 모르면 None."""
    if dims_known():
        for a in LINEAR:
            gap = fsm.OUTER_DIST_MM[a] - fsm.longest_mm() - HORN_MM - fsm.HOLDER_HALF_DEPTH_MM
            if gap < fsm.CLEARANCE_MM:
                return (f"HORN_MM {HORN_MM:g} mm 다가가면 {a} 렌즈(가장 긴 안테나 기준)와 시편·홀더 사이가 {gap:.1f} mm 로, "
                        f"{fsm.CLEARANCE_MM:g} mm 보다 작습니다")
    return None


def check_settings() -> list:
    e = [f"00_motion_common_fsm.PULSE_PER_UNIT['{a}'] 가 비어 있음" for a in mc.AXES if not mc.has_scale(a)]
    e += [f"00_motion_common_fsm.STROKE_PULSE_REF['{a}'] 가 비어 있음" for a in LINEAR if mc.STROKE_PULSE_REF[a] is None]
    e += fsm.check_motion(mc.AXES)
    horn_deg = max(fsm.POL_DEG.values())
    for a in HORNS:
        if (fsm.ROT_RANGE_DEG[a] or 0) < horn_deg:
            e.append(f"02_fsm_measure.ROT_RANGE_DEG['{a}'] 가 {horn_deg:g} 도 이상이어야 함")
    top = fsm.ROT_RANGE_DEG[SAMPLE_AXIS]        # M5 는 비어 있어도 된다 (돌기 전에 한 바퀴 돌 자리를 사람이 확인)
    if not isinstance(M5_DEG, (tuple, list)) or not M5_DEG:
        e.append("M5_DEG 는 각도를 하나 이상 넣은 목록 (예: (0.0, 30.0, 60.0))")
    elif not all(0 <= d <= (90 if top is None else min(top, 90)) for d in M5_DEG):
        e.append("M5_DEG 는 0 ~ 90 도" + ("" if top is None else f", 02_fsm_measure.ROT_RANGE_DEG['{SAMPLE_AXIS}'] {top:g} 도 이하"))
    if not fsm.BACKOFF_MM <= HORN_MM <= MAX_HORN_MM:
        e.append(f"HORN_MM 는 {fsm.BACKOFF_MM:g} ~ {MAX_HORN_MM:g} mm")
    return e + [p for p in (turn_problem(), approach_problem()) if p]


# ------------------------- 이동 -------------------------
def confirm_turn(ctx: dict, ends: dict):
    """두 혼을 물린 뒤, M5 와 M3·M4 를 돌리기 전에 사람이 확인한다. 리미트가 엉뚱한 자리에서 켜진 것은 지난번과 대조할 기록이
    없으면 코드가 알 수 없다. 확인받은 자리는 다음 실행이 대조하도록 기록한다."""
    state = ctx["state"]
    print("\n[확인] 다음부터 M5 와 M3·M4 가 돕니다. 장비를 보고 확인하세요.")
    print("  - 두 혼이 시편에서 가장 먼 끝에 있어야 합니다. 레일 중간에 멈춰 있으면 중단하세요 (리미트 센서 이상)")
    new = fsm.unmatched_outer(state)
    if new:
        print(f"    [알림] {'·'.join(new)}: 멈춘 자리를 지난번과 대조하지 못했습니다 (이어지는 기록이 없음). 정말 레일 끝인지 꼭 보세요")
    if ctx["home"]:
        print(f"  - M5 는 먼저 원점을 찾느라 + 방향으로 최대 한 바퀴 돕니다 (센서 이상이면 두 바퀴 남짓에서 멈춤, "
              f"{mc.to_unit(SAMPLE_AXIS, mc.ORG_PPS):g} 도/s, 되감지 않음)")
    else:
        now = state.degree(SAMPLE_AXIS, fsm.read(SAMPLE_AXIS)["act"])
        print(f"  - M5 는 먼저 지금 {now:+.1f} 도에서 0도로 돕니다")
    print(f"  - M5 는 0 ~ {max(M5_DEG):g} 도, M3·M4 는 0 ~ {max(fsm.POL_DEG.values()):g} 도를 오갑니다. + 각도: {fsm.ANGLE_PLUS}")
    if dims_known():
        print("  - 혼 장착면 ~ 시편 중심 거리가 " + ", ".join(f"{a} {fsm.OUTER_DIST_MM[a]:g} mm" for a in LINEAR)
              + " 로 보여야 합니다 (OUTER_DIST_MM)")
        print(f"  - 지금 달려 있는 안테나가 {fsm.longest_mm():g} mm 보다 길면 안 됩니다 (간격을 이 길이로 계산함)")
    else:
        print("  - [주의] 치수가 비어 있어 혼과 시편·홀더 사이 간격을 코드가 확인하지 못했습니다. 눈으로 보고 판단하세요")
    print("  - 시편·홀더가 도는 동안 혼·케이블·구조물에 닿지 않아야 하고, M5 에 감길 케이블이 없어야 합니다")
    print(f"  - 끝에 두 혼이 시편 쪽으로 {HORN_MM:g} mm 다가갑니다")
    if not fsm.yes("모두 맞으면 y 를 입력하세요. 모터가 바로 돕니다 (그 외 = 중단): "):
        raise fsm.Abort("M5 가 돌 자리를 확인하지 않음")
    for a in LINEAR:
        state.outer[a] = [fsm.OUTER_LIMIT[a], ends[a]]
    state.save()


def turn_sample(ctx: dict, ends: dict, title: str, deg: float):
    """두 혼이 먼 쪽 리미트에 그대로 서 있을 때만 M5 를 돌린다."""
    fsm.check_outer(ends)
    fsm.rotate(ctx, title, {SAMPLE_AXIS: deg})


def turn_horns(ctx: dict, ends: dict, title: str, deg: float):
    """두 혼이 먼 쪽 리미트에 그대로 서 있을 때만 M3·M4 를 함께 돌린다."""
    fsm.check_outer(ends)
    fsm.rotate(ctx, title, {a: deg for a in HORNS})


def confirm_zero(ctx: dict):
    """원점 검색으로 정한 M5 의 0도가 맞는지 사람이 눈금으로 확인한다. 확인받아야 02 도 이 0도를 쓴다."""
    if not fsm.yes("\nM5 눈금이 0도이고 시편·홀더가 빔에 수직이면 y 를 입력하세요 (그 외 = 중단): "):
        raise fsm.Abort("M5 의 0도를 확인하지 않음. 눈금이 0도가 아니었으면 그 값을 적어 두고 "
                        "00_motion_common_fsm.ZERO_FROM_ORIGIN_PULSE 를 확인하세요 (다음 실행은 원점을 다시 찾습니다)")
    ctx["state"].axes[SAMPLE_AXIS]["checked"] = 1
    ctx["state"].save()


def visit(ctx: dict, ends: dict) -> list:
    """편파(M3·M4)마다 M5 를 M5_DEG 로 돌리고 자리마다 위치 오차와 이동 시간을 보여 준다. 자리마다의 오차 {축: 도} 를 돌려준다."""
    errs, total = [], len(fsm.POL_DEG) * len(M5_DEG)
    for pol, horn_deg in fsm.POL_DEG.items():
        turn_sample(ctx, ends, "M5: 0 도 (편파를 바꾸기 전)", 0.0)
        turn_horns(ctx, ends, f"M3·M4: {pol} 편파 {horn_deg:g} 도 (동시)", horn_deg)
        for deg in M5_DEG:
            t0 = time.monotonic()
            turn_sample(ctx, ends, f"M5: {deg:g} 도 ({pol})", deg)
            move_s = time.monotonic() - t0
            time.sleep(fsm.SETTLE_S)
            err = fsm.check_axes(ctx, ROTARY)
            ctx["done"] += 1
            errs.append(err)
            print(f"  [{ctx['done']}/{total}] {pol} {deg:g} 도: 위치 오차 "
                  + ", ".join(f"{a} {err[a]:+.4f}" for a in ROTARY) + f" 도, 이동 {move_s:.1f} s")
    turn_sample(ctx, ends, "M5: 0 도 (끝)", 0.0)
    turn_horns(ctx, ends, "M3·M4: 0 도 (끝)", 0.0)
    fsm.check_axes(ctx, ROTARY)
    return errs


def move_horns(ctx: dict, ends: dict) -> dict:
    """M1·M2 를 먼 쪽 리미트에서 시편 쪽으로 HORN_MM 만큼 옮기고 위치 오차 {축: mm} 를 돌려준다."""
    fsm.check_outer(ends)
    fsm.leave_outer(ctx, ends)
    fsm.move(ctx, f"M1·M2: 먼 쪽 리미트에서 {HORN_MM:g} mm 자리로 (동시)",
             {a: ends[a] + fsm.inward(a) * mc.to_pulse(a, HORN_MM) for a in LINEAR},
             {a: fsm.FOCUS_MM_S for a in LINEAR}, fsm.LINEAR_ACCDEC_MS)
    return fsm.check_axes(ctx, LINEAR)


def run_test(ctx: dict, status: dict):
    fsm.decide_zero(ctx, status, turn_problem)
    fsm.decide_focus(ctx, status)       # focus_only 라 늘 "set": 02 의 초점 기록을 지워, 다음 02 실행이 초점을 다시 맞춘다
    print("\n순서: M1·M2 를 먼 쪽 리미트까지 후퇴 -> 확인 (y) -> " + ("M5 원점 검색 -> 0도 확인 (y) -> " if ctx["home"] else "")
          + f"M3·M4 0·90도에서 M5 {'·'.join(f'{d:g}' for d in M5_DEG)} 도 -> 모두 0도 -> M1·M2 시편 쪽으로 {HORN_MM:g} mm")
    fsm.note_pressed(status)
    if ctx["state"].antenna is not None:
        print(f"  02 로 맞춰 둔 {ctx['state'].antenna} 안테나 초점은 풀립니다. 다음 02 실행이 초점을 다시 맞춥니다")
    print("!! 모터가 움직입니다. 하드웨어 E-STOP 을 손에 두세요. 멈출 때는 Ctrl+C !!")
    if not fsm.yes("진행하려면 y 를 입력하세요 (그 외 = 취소): "):
        raise fsm.Cancel("움직이지 않았습니다")

    fsm.servo_on_all(ctx)
    ends = fsm.to_outer_limit(ctx["state"])
    confirm_turn(ctx, ends)
    if ctx["home"]:
        fsm.find_sample_zero(ctx, ends)
        turn_sample(ctx, ends, "M5: 0 도", 0.0)
        confirm_zero(ctx)
    errs = visit(ctx, ends)
    linear = move_horns(ctx, ends)

    print(f"\n=== 완료: {len(errs)} 자리, 다섯 축 모두 명령한 위치에 도착 ===")
    print("  가장 큰 위치 오차: " + ", ".join(f"{a} {max(abs(e[a]) for e in errs):.4f} 도" for a in ROTARY)
          + ", " + ", ".join(f"{a} {abs(linear[a]):.4f} mm" for a in LINEAR))
    print("  오차는 드라이브의 위치 값으로 계산합니다. 도는 방향과 실제 각도는 눈금으로 확인하세요.")
    print(f"  M5, M3·M4 는 0도, M1·M2 는 먼 쪽 리미트에서 {HORN_MM:g} mm 자리에 있습니다.")


def main():
    print("=== 99 이동 시험: 02_fsm_measure 와 같은 이동 함수, VNA 없음, 측정 파일 없음 ===")
    problems = check_settings()
    if problems:
        print("[중단] 움직이기 전에 정해야 할 것:")
        for m in problems:
            print("  - " + m)
        return
    fsm.run_safely(fsm.new_ctx(axes=tuple(mc.AXES), focus_only=True), run_test)


if __name__ == "__main__":
    try:
        main()
    finally:
        try:
            input("\nEnter 키를 누르면 종료합니다...")
        except (EOFError, KeyboardInterrupt):
            pass
