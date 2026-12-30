# -*- coding: utf-8 -*-
"""fake_fastech.py : FASTECH 래퍼·DLL 이 없는 곳(클라우드, 리눅스)에서 시험을 돌리기 위한 대체 모듈. 시험 전용.

FASTECH 배포물은 저장소에 없고 Windows 에서만 불러올 수 있다. install() 은 그런 곳에서만 래퍼 모듈 5 개의 자리를
이름과 번호만 있는 빈 모듈로 채운다. 이 PC 처럼 Windows 이고 DLL 이 있으면 아무것도 하지 않고 진짜 래퍼를 쓴다.
함수는 모두 부르면 RuntimeError 를 낸다. 드라이브 동작은 fake_drive.py (PNF), fake_fsm.py (FSM) 가 그 위에 흉내 낸다.

- 두 시스템의 tests 만 불러온다. 제어 코드에서 불러오지 않는다 (시험이 확인한다).
- 제어 코드가 FASTECH 이름을 새로 쓰면 여기에도 넣는다. 진짜 래퍼가 있는 곳에서는 differences() 로 이름과 번호를 대조한다
  (test_motion.py). 상태 비트(FFLAG)는 이름만 맞추고 값은 서로 다른 비트를 차례로 붙인다.
"""
import inspect
import os
import subprocess       # noqa: F401  가짜 msvcrt 를 넣기 전에 먼저 부른다 (subprocess 는 msvcrt 가 있으면 Windows 로 본다)
import sys
import types

FASTECH_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "fastech")
DLL_PATH = os.path.join(FASTECH_DIR, "EziMOTIONPlusE.dll")
ACTIVE = False          # install() 이 대체 모듈을 넣었으면 True

FUNCTIONS = (
    "FAS_Connect", "FAS_ConnectTCP", "FAS_Close", "FAS_IsSlaveExist", "FAS_GetSlaveInfo",
    "FAS_GetParameter", "FAS_SetParameter", "FAS_SaveAllParameters",
    "FAS_GetAllStatus", "FAS_GetAxisStatus", "FAS_GetCommandPos", "FAS_GetActualPos",
    "FAS_ServoAlarmReset", "FAS_ServoEnable", "FAS_MoveStop", "FAS_EmergencyStop",
    "FAS_MoveSingleAxisAbsPosEx", "FAS_MoveVelocityEx", "FAS_MoveOriginSingleAxis",
)
INTERNAL_FUNCTIONS = ("FAS_MoveStop_Original",)
PARAMETERS = {          # 드라이브 파라미터 번호 (#)
    "SERVO2_PULSEPERREVOLUTION": 0, "SERVO2_AXISMAXSPEED": 1, "SERVO2_AXISACCTIME": 3, "SERVO2_AXISDECTIME": 4,
    "SERVO2_HARDLMTSTOPMETHOD": 12, "SERVO2_LIMITSENSORLOGIC": 13, "SERVO2_ORGSPEED": 14, "SERVO2_ORGSEARCHSPEED": 15,
    "SERVO2_ORGACCDECTIME": 16, "SERVO2_ORGMETHOD": 17, "SERVO2_ORGDIR": 18, "SERVO2_ORGOFFSET": 19,
    "SERVO2_ORGPOSITIONSET": 20, "SERVO2_ORGSENSORLOGIC": 21, "SERVO2_MOTIONDIR": 25,
}
FLAGS = (
    "ERRORALL", "HWPOSILMT", "HWNEGALMT", "ERRPOSOVERFLOW", "ERROVERCURRENT", "ERROVERSPEED", "ERRPOSTRACKING",
    "ERROVERLOAD", "ERROVERHEAT", "ERRBACKEMF", "ERRMOTORPOWER", "ERRINPOSITION", "EMGSTOP", "SLOWSTOP",
    "ORIGINRETURNING", "INPOSITION", "SERVOON", "ORIGINSENSOR", "ORIGINRETOK", "MOTIONING", "MOTIONACCEL",
    "MOTIONDECEL", "MOTIONCONST",
)
OPTIONS = {             # 이동 명령 옵션: 클래스 이름 -> 쓰는 값
    "MOTION_OPTION_EX": ("BIT_IGNOREEXSTOP", "BIT_USE_CUSTOMACCEL", "BIT_USE_CUSTOMDECEL",
                         "wCustomAccelTime", "wCustomDecelTime"),
    "VELOCITY_OPTION_EX": ("BIT_IGNOREEXSTOP", "BIT_USE_CUSTOMACCDEC", "wCustomAccDecTime"),
}


def _no_drive(name):
    def f(*args, **kwargs):
        raise RuntimeError(f"FASTECH 래퍼가 없는 대체 모듈입니다. 드라이브에 연결할 수 없습니다: {name}")
    f.__name__ = f.__qualname__ = name
    return f


class _NoDll:
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        raise RuntimeError(f"FASTECH DLL 이 없는 대체 모듈입니다: {name}")


def _option_class(name, fields):
    def __init__(self, **kw):
        unknown = set(kw) - set(fields)
        if unknown:
            raise TypeError(f"{name}: 모르는 옵션 {sorted(unknown)}")
        for f in fields:
            setattr(self, f, kw.get(f, 0))
    return type(name, (), {"__init__": __init__})


def build() -> dict:
    """대체 모듈 5 개 {이름: 모듈}. sys.modules 에는 넣지 않는다."""
    dll = _NoDll()
    internal = {"EziMOTIONPlusE_dll": dll, **{n: _no_drive(n) for n in INTERNAL_FUNCTIONS}}
    status = type("EZISERVO2_AXISSTATUS", (), {"FFLAG_" + n: 1 << i for i, n in enumerate(FLAGS)})
    names = {
        "FAS_EziMOTIONPlusE_Internal": internal,
        "FAS_EziMOTIONPlusE": {**internal, **{n: _no_drive(n) for n in FUNCTIONS}},
        "MOTION_DEFINE": {n: _option_class(n, f) for n, f in OPTIONS.items()},
        "MOTION_EziSERVO2_DEFINE": {"EZISERVO2_AXISSTATUS": status, **PARAMETERS},
        "ReturnCodes_Define": {"FMM_OK": 0},
    }
    mods = {}
    for name, items in names.items():
        mods[name] = types.ModuleType(name, "FASTECH 대체 모듈 (시험 전용)")
        mods[name].__file__ = os.path.join(FASTECH_DIR, name + ".py")      # 시험의 차단 확인이 이 폴더의 모듈을 찾는다
        vars(mods[name]).update(items)
    return mods


def install() -> bool:
    """진짜 래퍼를 쓸 수 없는 곳이면 대체 모듈을 넣는다. 00_motion_common 을 부르기 전에 부른다. 넣었으면 True."""
    global ACTIVE
    if ACTIVE or (os.name == "nt" and os.path.isfile(DLL_PATH)):
        return ACTIVE
    sys.modules.update(build())
    real_isfile = os.path.isfile

    def isfile(path):       # 00_motion_common 의 DLL 확인만 통과시킨다
        return path == DLL_PATH or real_isfile(path)
    os.path.isfile = isfile
    ACTIVE = True
    print("[알림] FASTECH 래퍼가 없어 대체 모듈로 시험합니다. 장비에서 쓰기 전에 래퍼가 있는 PC 에서 시험을 다시 돌리세요.")
    return True


def install_msvcrt():
    """msvcrt 가 없는 곳(Windows 가 아님)에 눌린 키가 없는 것으로 답하는 가짜를 넣는다 (02_fsm_measure 가 씀)."""
    try:
        import msvcrt       # noqa: F401
    except ImportError:
        m = types.ModuleType("msvcrt")
        m.kbhit = lambda: False
        m.getwch = lambda: ""
        sys.modules["msvcrt"] = m


def differences() -> list:
    """대체 모듈의 이름·번호가 지금 불러온 진짜 래퍼와 다른 것 목록. 비어 있어야 한다."""
    bad = []
    for name, fake in build().items():
        real = sys.modules[name]
        for k, v in vars(fake).items():
            if k.startswith("__"):
                continue
            r = getattr(real, k, None)
            if r is None:
                bad.append(f"{name}.{k}: 없음")
            elif isinstance(v, int) and r != v:
                bad.append(f"{name}.{k}: {v} != {r}")
            elif k in OPTIONS:
                bad += [f"{k}({f})" for f in OPTIONS[k] if f not in inspect.signature(r).parameters]
            elif k == "EZISERVO2_AXISSTATUS":
                bad += [f"{k}.{f}" for f in vars(v) if f.startswith("FFLAG_") and not isinstance(getattr(r, f, None), int)]
    return bad
