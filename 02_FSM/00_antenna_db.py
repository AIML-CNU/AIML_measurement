# -*- coding: utf-8 -*-
#####################################################################
# 00_antenna_db.py : 스폿 포커싱 렌즈 혼 안테나 제원 모음
#
# 측정 코드(02_fsm_measure.py)는 여기서 안테나를 이름으로 골라 씁니다. 제원은 한 번만 넣으면 됩니다.
# None = 아직 모르는 값. REQUIRED 의 값이 None 인 안테나는 M1·M2 를 움직이지 않습니다 (추측해서 채우지 않음).
# 이 파일만 실행하면 (python 00_antenna_db.py) 표를 출력합니다.
#
# [항목]
#   folder           데이터 폴더의 대역 이름 (이전 측정 데이터와 같은 이름)
#   model            모델 이름
#   freq_ghz         사용 주파수 (시작, 끝) GHz
#   focal_mm         렌즈 앞면 ~ 초점 거리 (mm)                  <- M1·M2 위치 계산에 씀
#   length_mm        혼 장착면 ~ 렌즈 앞면 길이 (mm)             <- M1·M2 위치 계산에 씀
#                    장착면 = 02_fsm_measure.OUTER_DIST_MM 을 잴 때 기준으로 삼은 면과 같은 면
#   lens_diameter_mm 렌즈 지름 (mm)
#   spot_mm          초점에서 빔 지름 (mm)
#   gain_dbi         이득 (dBi)
#   note             그 밖의 메모
#   좌우에 같은 모델을 한 쌍으로 장착하는 것으로 봅니다. 모든 항목은 측정 기록(json)에 함께 남습니다.
#
# [안테나 추가] ANTENNAS 에 같은 항목을 갖춘 줄을 하나 더 넣으면 측정 코드의 선택 목록에 나옵니다.
#####################################################################

ANTENNAS = {
    "X": {
        "folder": "Xband", "model": "SAQ-103039-90-S1",
        "freq_ghz": None, "focal_mm": None, "length_mm": None,
        "lens_diameter_mm": None, "spot_mm": None, "gain_dbi": None, "note": "",
    },
    "Ku": {
        "folder": "Kuband", "model": "LHA-F-WR62",
        "freq_ghz": None, "focal_mm": None, "length_mm": None,
        "lens_diameter_mm": None, "spot_mm": None, "gain_dbi": None, "note": "",
    },
    "K": {
        "folder": "Kband", "model": "LHA-F-WR42",
        "freq_ghz": None, "focal_mm": None, "length_mm": None,
        "lens_diameter_mm": None, "spot_mm": None, "gain_dbi": None, "note": "",
    },
    "Ka": {
        "folder": "Kaband", "model": "SAQ-333039-28-S1",
        "freq_ghz": None, "focal_mm": None, "length_mm": None,
        "lens_diameter_mm": None, "spot_mm": None, "gain_dbi": None, "note": "",
    },
}

REQUIRED = ("focal_mm", "length_mm")     # M1·M2 위치를 정하는 데 꼭 필요한 값


def find(text: str):
    """이름('Ka') 또는 목록 번호('4') -> 이름. 대소문자를 가리지 않는다. 없으면 None."""
    key = text.strip().lower()
    for i, name in enumerate(ANTENNAS, 1):
        if key in (name.lower(), str(i)):
            return name
    return None


def missing(name: str) -> list:
    """M1·M2 위치 계산에 필요한데 비어 있거나 0 이하인 항목 이름."""
    spec = ANTENNAS[name]
    return [k for k in REQUIRED if not (isinstance(spec.get(k), (int, float)) and spec[k] > 0)]


def print_table():
    for i, (name, spec) in enumerate(ANTENNAS.items(), 1):
        values = ", ".join(f"{k} {'빈칸' if spec.get(k) is None else spec[k]}"
                           for k in ("freq_ghz", "focal_mm", "length_mm"))
        print(f"  {i}. {name:3s} {spec['model']:18s} {values}")


if __name__ == "__main__":
    print("=== 안테나 제원 ===")
    print_table()
