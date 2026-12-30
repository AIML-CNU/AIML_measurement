# -*- coding: utf-8 -*-
#####################################################################
# 01_range_test_m3m4.py : M3·M4 (좌우 혼 회전) 의 pulse/deg 측정
#
# 각도계로 읽은 각도를 입력받아 pulse 당 회전각을 구합니다. 손으로 읽으므로 M3, M4 를 한 축씩 진행합니다.
# 공용 함수와 속도 설정은 00_rotary_common.py 에 있습니다.
#
# [준비] 디지털 각도계(중력식, 0.1 도)를 혼과 함께 도는 부분에 붙이고, 시작 위치에서 0 으로 맞춥니다.
#        부호는 시편 쪽에서 혼 입구를 마주 봤을 때 시계 방향이 + 입니다.
#
# [순서] (축마다)
#   1. 개략값: 100 pulse 부터 움직이고 돌아간 각도를 입력. 2 도 미만이면 5 배씩 늘림. 그다음 약 20 도에서 다시 입력.
#   2. 시작 위치 기준 -HALF_DEG ~ +HALF_DEG 를 STEP_DEG 간격으로 멈추며 각도 입력 (CW 로 한 번, CCW 로 한 번).
#   3. 직선 맞춤으로 pulse/deg, 감속비, CW 방향, CW/CCW 차이 출력 -> rotary_scale.json 저장.
#   4. 시작 위치로 복귀.
#
# [실행]  (02_FSM 폴더에서)
#   ..\.venv\Scripts\python.exe 01_range_test_m3m4.py        (M3 다음 M4)
#   ..\.venv\Scripts\python.exe 01_range_test_m3m4.py M3     (한 축만)
#
# ##################  경고 (반드시 읽어주세요)  ####################
# - 혼이 시작 위치에서 양쪽으로 약 HALF_DEG + 3 도 돕니다. RF 케이블이 그만큼 돌아도 당기지 않는지 확인하세요.
# - M3·M4 스테이지의 제조사 사양에는 리미트 센서가 없습니다 (원점 센서 1 개뿐). 너무 돌아도 저절로 멈추지 않으니
#   케이블을 지켜보고 하드웨어 E-STOP 을 손에 두세요.
#####################################################################

import os
import sys
from importlib import import_module

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
rc = import_module("00_rotary_common")

# ========================= [설정] =========================
HALF_DEG = 45.0                 # 시작 위치에서 양쪽으로 재는 각도
STEP_DEG = 22.5                 # 재는 간격 (45 / 22.5 -> 5 점, CW·CCW 합쳐 10 번 입력)
REFINE_DEG = 20.0               # 개략값을 다듬을 때 도는 각도
AXIS_ORDER = ("M3", "M4")
# ============================================================

NOTES = (
    "준비: 각도계를 혼과 함께 도는 부분에 붙이고 지금 위치에서 0 으로 맞추세요.",
    "부호: 시편 쪽에서 혼 입구를 마주 봤을 때 시계 방향이 + 입니다.",
    f"[경고] 혼이 지금 위치에서 양쪽으로 약 {HALF_DEG + rc.TAKEUP_DEG:g} 도 돕니다. RF 케이블 여유를 확인하고 E-STOP 을 손에 두세요.",
)


def main():
    axes = rc.parse_axes(sys.argv[1:], AXIS_ORDER)
    rc.run("01 혼 회전 pulse/deg 측정", axes, NOTES, "시편 쪽에서 혼을", REFINE_DEG,
           lambda axis, start, sign: rc.measure_points(axis, start, sign, HALF_DEG, STEP_DEG))


if __name__ == "__main__":
    try:
        main()
    finally:
        rc.wait_enter()
