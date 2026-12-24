# -*- coding: utf-8 -*-
#####################################################################
# 01_range_test_m5.py : M5 (중앙 시편 회전) 의 pulse/deg 측정
#
# 같은 방향으로 돌며 원점 센서가 켜지는 두 지점 사이(= 한 바퀴)의 pulse 를 재서 pulse 당 회전각을 구합니다.
# 공용 함수와 속도 설정은 00_rotary_common.py 에 있습니다.
#
# [준비] 스테이지 옆에 각도기나 눈금을 두고 시작 위치를 표시합니다. 개략값에는 1 ~ 2 도 정확도면 됩니다.
#        부호는 위에서 내려다봤을 때 시계 방향이 + 입니다.
#
# [순서]
#   1. 개략값: 100 pulse 부터 움직이고 돌아간 각도를 입력. 2 도 미만이면 5 배씩 늘림. 그다음 약 45 도에서 다시 입력.
#   2. 두 바퀴 넘게 연속으로 돌아도 되는지 한 번 더 확인 (y 가 아니면 아래 "여러 점 방식").
#   3. CW 로 돌며 원점 센서가 켜지는 두 지점을 찾음 (5 도/s, 최대 약 800 도).
#      그 사이가 개략값으로 360 도에서 10 % 넘게 다르면 한 바퀴가 아니므로 중단 (센서가 모터 쪽에 있는 경우 등).
#   4. 두 지점을 0.5 도/s 로 3 번씩 다시 지나 정밀하게 잼 -> pulse/deg, 감속비, CW 방향 출력 -> rotary_scale.json 저장.
#   5. 시작 위치로 되돌아옴 (감긴 만큼 풀림).
#   여러 점 방식: 시작 위치 기준 -HALF_DEG ~ +HALF_DEG 에서 각도기 값을 입력 (01_range_test_m3m4 와 같음).
#
# [실행]  (00_Test 폴더에서)
#   ..\..\.venv\Scripts\python.exe 01_range_test_m5.py
#
# ##################  경고 (반드시 읽어주세요)  ####################
# - 시편 홀더가 두 바퀴 넘게 돕니다. 코드는 혼과 시편 홀더 사이 거리를 확인하지 못합니다 (M1·M2 의 어느 끝이 시편 쪽인지
#   아직 모름). 좌우 혼을 시편에서 멀리 두고, 홀더가 한 바퀴 도는 동안 닿는 것이 없는지 눈으로 확인하세요.
# - 시편은 빼고, 스테이지에 감길 케이블이 없는지 확인하세요. 하드웨어 E-STOP 을 손에 두세요.
#####################################################################

import os
import sys
from importlib import import_module

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
rc = import_module("00_rotary_common")

# ========================= [설정] =========================
REFINE_DEG = 45.0               # 개략값을 다듬을 때 도는 각도
HALF_DEG = 90.0                 # 여러 점 방식: 시작 위치에서 양쪽으로 재는 각도
STEP_DEG = 45.0                 # 여러 점 방식: 재는 간격
AXIS_ORDER = ("M5",)
# ============================================================

NOTES = (
    "준비: 스테이지 옆에 각도기·눈금을 두고 지금 위치를 0 도로 표시하세요.",
    "부호: 위에서 내려다봤을 때 시계 방향이 + 입니다.",
    "[경고] 시편을 빼고, 좌우 혼을 멀리 둔 뒤 홀더가 한 바퀴 돌 때 닿는 것이 없는지 확인하세요 (코드는 확인하지 못함).",
    "[경고] 하드웨어 E-STOP 을 손에 두세요.",
)


def measure(axis, start, sign):
    print(f"\n원점 센서 방식은 CW 로 최대 약 {rc.SEARCH_MAX_DEG:g} 도(두 바퀴 넘게) 연속으로 돕니다.")
    if rc.ask_yes("감길 케이블과 닿을 것이 없으면 y (그 밖에는 각도를 입력하는 여러 점 방식): "):
        return rc.measure_turn(axis)
    print(f"여러 점 방식: 시작 위치에서 양쪽으로 약 {HALF_DEG + rc.TAKEUP_DEG:g} 도 돕니다.")
    if not rc.ask_yes("이 범위로 돌아도 되면 y (그 밖에는 중단): "):
        raise rc.Abort("사용자가 정밀 측정을 취소했습니다")
    return rc.measure_points(axis, start, sign, HALF_DEG, STEP_DEG)


def main():
    axes = rc.parse_axes(sys.argv[1:], AXIS_ORDER)
    rc.run("01 시편 회전 pulse/deg 측정", axes, NOTES, "위에서", REFINE_DEG, measure)


if __name__ == "__main__":
    try:
        main()
    finally:
        rc.wait_enter()
