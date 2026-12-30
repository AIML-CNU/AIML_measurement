# -*- coding: utf-8 -*-
"""fake_fsm.py : FSM 다섯 축 가짜 드라이브와 가짜 VNA (하드웨어 없이 02_fsm_measure 를 시험).

install(mc) 는 00_motion_common_fsm 과 이미 불러온 모든 모듈의 FAS_* 와 DLL 객체를 먼저 막고(부르면 RuntimeError),
필요한 함수만 가짜로 넣는다. 그래서 실제 드라이브에는 아무 명령도 가지 않는다.
시간은 가상 시계다 (sleep 은 기다리지 않고 시계만 진행). 이동은 가감속 없이 정속으로 흉내 낸다.
"""
import builtins
import contextlib
import math
import os
import sys
import time as real_time
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "00_Common", "tests"))
import fake_fastech     # noqa: E402
fake_fastech.install()          # FASTECH 래퍼가 없는 곳(클라우드)에서만 대체 모듈을 넣는다
fake_fastech.install_msvcrt()   # Windows 가 아닌 곳에서만

OK, FAIL = 0, 133
BLOCKED = []            # 막힌 실제 FAS 호출 이름. 비어 있어야 정상


def _blocked(name):
    def f(*a, **k):
        BLOCKED.append(name)
        raise RuntimeError(f"real FAS call blocked: {name}")
    return f


class _BlockedDll:
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        BLOCKED.append("dll." + name)
        raise RuntimeError(f"real DLL call blocked: {name}")


def _block(mod):
    for name, v in list(vars(mod).items()):
        if name.startswith("FAS_") and not isinstance(v, types.ModuleType):
            setattr(mod, name, _blocked(name))
        elif name == "EziMOTIONPlusE_dll":
            setattr(mod, name, _BlockedDll())


class Clock:
    def __init__(self, sim):
        self.sim = sim

    def sleep(self, s):
        self.sim.advance(s)

    def monotonic(self):
        return self.sim.now

    def __getattr__(self, name):
        return getattr(real_time, name)


class Axis:
    def __init__(self, name, lo, hi, resolution):
        self.name, self.lo, self.hi = name, lo, hi     # 리미트가 켜지는 위치 (카운터). None = 리미트 없음
        self.param = {0: resolution, 25: 0}
        self.pos, self.vel, self.target = 0.0, 0.0, None
        self.servo = self.connected = False
        self.alarm = 0
        self.offset = 0             # 멈춰 있을 때 Actual - Command
        self.jump = 0               # 서보를 켤 때 위치가 튀는 양
        self.overrun = False        # True = 리미트에 닿아도 드라이브가 멈추지 않음 (고장)
        self.flip = False           # True = 속도 이동 방향과 리미트 배선이 둘 다 반대
        self.force = 0              # 위치와 관계없이 켜져 있는 리미트 비트 (배선 고장)
        self.base = 0.0             # 기계 위치 - 카운터 (원점 검색이 카운터를 다시 정하면 바뀜)
        self.sensor = None          # 원점 센서: 기계 위치 -> bool
        self.home, self.turn = None, None   # 원점 검색이 끝나는 기계 위치와 한 바퀴 (pulse). home None = 끝나지 않음
        self.coast = 0              # 감속 정지 명령 뒤 더 가는 거리 (pulse)
        self.home_reverse = False   # True = 센서가 꺼진 자리에서도 반대쪽으로 찾음 (고장)
        self.home_ok, self.home_pos = True, 0       # 원점 완료가 켜지는지, 끝난 뒤의 카운터
        self.org = self.org_gap = self.home_done = False    # org = 원점 검색 중, org_gap = 검색 중 MOTIONING 이 꺼져 보임

    def step(self, dt):
        if not self.vel:
            return
        new = self.pos + self.vel * dt
        if self.target is not None and (new - self.target) * math.copysign(1, self.vel) >= 0:
            new, self.vel = float(self.target), 0.0
        if self.hi is not None and new >= self.hi and new > self.pos and not self.overrun:
            new, self.vel = float(self.hi), 0.0
        if self.lo is not None and new <= self.lo and new < self.pos and not self.overrun:
            new, self.vel = float(self.lo), 0.0
        self.pos = new
        if self.org and not self.vel:               # 원점에 도착: 드라이브가 카운터를 다시 정함
            self.base += self.pos - self.home_pos
            self.pos, self.target, self.org, self.home_done = float(self.home_pos), None, False, self.home_ok


class Sim:
    """moves = 받은 이동 명령 목록 {t, axis, kind, from, target, pps}. hooks = [조건(sim) -> bool, 동작(sim)] (한 번씩)."""

    def __init__(self, mc, limits=None, scale=None):
        self.mc, self.S, self.now = mc, mc.S, 0.0
        limits = limits or {}
        self.ax = {a: Axis(a, *limits.get(a, (None, None)), mc.EXPECTED_RESOLUTION[a]) for a in mc.AXES}
        self.by_bd = {bd: self.ax[a] for a, bd in mc.BOARD_ID.items()}
        self.moves, self.stops, self.estops, self.violations, self.hooks = [], [], [], [], []
        self.comm_fail = set()      # 상태 읽기가 실패하는 축
        self.servo_fail = set()     # 서보 ON 이 실패하는 축
        self.stop_fail = set()      # 감속 정지 명령이 실패하는 축
        self.estop_fail = set()     # 첫 비상 정지가 듣지 않는 축

    def advance(self, dt):
        self.now += dt
        for ax in self.ax.values():
            ax.step(dt)
        for h in list(self.hooks):
            if h[0](self):
                self.hooks.remove(h)
                h[1](self)

    def moving(self):
        return [a for a, ax in self.ax.items() if ax.vel]

    def power_cycle(self, axes=None):
        """전원을 껐다 켬 (axes 를 주면 그 드라이브만): 서보 OFF, 카운터 0 (기계 위치는 그대로라 리미트 자리가 옮겨짐)."""
        for ax in (self.ax[a] for a in axes or self.ax):
            d = ax.pos
            ax.base, ax.home_done = ax.base + d, False
            ax.lo, ax.hi = (None if v is None else v - d for v in (ax.lo, ax.hi))
            ax.pos, ax.vel, ax.target, ax.servo = 0.0, 0.0, None, False

    # ---------- 가짜 FAS ----------
    def FAS_ConnectTCP(self, a, b, c, d, bd):
        ax = self.by_bd[bd]
        if self.mc.AXES[ax.name] != [a, b, c, d]:
            self.violations.append(f"{ax.name}: IP 가 다름")
        ax.connected = True
        return 1

    def FAS_Close(self, bd):
        self.by_bd[bd].connected = False

    def _ax(self, bd):
        self.advance(0.0005)
        ax = self.by_bd[bd]
        if not ax.connected:
            self.violations.append(f"{ax.name}: 연결하지 않고 호출")
        return ax

    def FAS_GetParameter(self, bd, no):
        return OK, self._ax(bd).param.get(no, 0)

    def _status(self, ax):
        S, st = self.S, 0
        act = int(round(ax.pos)) + (0 if ax.vel else ax.offset)
        plus, minus = (S.FFLAG_HWNEGALMT, S.FFLAG_HWPOSILMT) if ax.flip else (S.FFLAG_HWPOSILMT, S.FFLAG_HWNEGALMT)
        st |= ax.force
        if ax.hi is not None and ax.pos >= ax.hi:
            st |= plus
        if ax.lo is not None and ax.pos <= ax.lo:
            st |= minus
        st |= S.FFLAG_SERVOON if ax.servo else 0
        st |= S.FFLAG_MOTIONING if ax.vel and not (ax.org and ax.org_gap) else (S.FFLAG_INPOSITION if ax.servo else 0)
        st |= S.FFLAG_ORIGINRETURNING if ax.org else 0
        st |= S.FFLAG_ORIGINRETOK if ax.home_done else 0
        st |= S.FFLAG_ORIGINSENSOR if ax.sensor and ax.sensor(ax.base + ax.pos) else 0
        if ax.alarm:
            st |= S.FFLAG_ERRORALL | ax.alarm
        return st, int(round(ax.pos)), act

    def FAS_GetAllStatus(self, bd):
        ax = self._ax(bd)
        if ax.name in self.comm_fail:
            return (6,) + (None,) * 8
        st, cmd, act = self._status(ax)
        return OK, 0, 0, st, cmd, act, cmd - act, int(ax.vel), 0

    def FAS_GetAxisStatus(self, bd):
        ax = self._ax(bd)
        return (6, None) if ax.name in self.comm_fail else (OK, self._status(ax)[0])

    def FAS_ServoEnable(self, bd, on):
        ax = self._ax(bd)
        if ax.name in self.servo_fail:
            return FAIL
        if on and not ax.servo:
            ax.pos += ax.jump
        ax.servo = bool(on)
        return OK

    def FAS_ServoAlarmReset(self, bd):
        self._ax(bd).alarm = 0
        return OK

    def _start(self, ax, kind, target, pps, sign):
        self.moves.append({"t": self.now, "axis": ax.name, "kind": kind, "from": ax.pos, "target": target, "pps": pps})
        if not ax.servo or ax.alarm:
            return FAIL
        if ax.vel:
            self.violations.append(f"{ax.name}: 움직이는 중에 새 이동")
        ax.target, ax.vel = target, sign * float(pps)
        return OK

    def FAS_MoveSingleAxisAbsPosEx(self, bd, target, pps, opt):
        ax = self._ax(bd)
        return self._start(ax, "abs", target, pps, (target > ax.pos) - (target < ax.pos))

    def FAS_MoveVelocityEx(self, bd, pps, direction, opt):
        ax = self._ax(bd)
        return self._start(ax, "vel", None, pps, 1 if (direction == self.mc.CW) != ax.flip else -1)

    def FAS_MoveOriginSingleAxis(self, bd):
        """#14 속도로 다음 원점까지 가서 카운터를 home_pos 로 바꾼다 (경계 정밀 접근은 흉내 내지 않음).
        장비에서 본 대로 센서가 꺼진 자리에서는 + 쪽, 켜진 자리에서는 - 쪽으로 간다."""
        ax = self._ax(bd)
        mech = ax.base + ax.pos
        sign = -1 if ax.home_reverse or (ax.sensor and ax.sensor(mech)) else 1
        n = 0 if ax.home is None else sign * math.ceil((sign * (mech - ax.home) + 1) / ax.turn)
        target = None if ax.home is None else ax.home + n * ax.turn - ax.base
        rc = self._start(ax, "org", target, ax.param[14], sign)
        self.moves[-1]["sign"] = sign
        ax.org, ax.home_done = rc == OK, False
        return rc

    def FAS_MoveStop(self, bd):
        ax = self._ax(bd)
        self.stops.append(ax.name)
        if ax.name in self.stop_fail:
            return FAIL
        if ax.vel:
            ax.pos += math.copysign(ax.coast, ax.vel)
        ax.vel, ax.org = 0.0, False
        return OK

    def FAS_EmergencyStop(self, bd):
        ax = self._ax(bd)
        self.estops.append(ax.name)
        if ax.name in self.estop_fail:
            self.estop_fail.remove(ax.name)
            return FAIL
        ax.vel, ax.org = 0.0, False
        return OK


def install(mc, limits=None) -> Sim:
    for mod in [mc] + [m for m in list(sys.modules.values()) if isinstance(m, types.ModuleType) and m is not mc]:
        if getattr(mod, "__name__", "") != __name__:
            _block(mod)
    sim = Sim(mc, limits)
    for name in dir(Sim):
        if name.startswith("FAS_"):
            setattr(mc, name, getattr(sim, name))
    mc.time = Clock(sim)
    return sim


class hold_file:
    """다른 프로그램이 파일을 열고 있는 상태. close() 까지 그 파일을 바꾸거나 지우는 것이 PermissionError 로 실패한다.
    Windows 는 실제로 열어 두고, 다른 곳은 열려 있어도 바꿀 수 있으므로 os.replace·os.remove 를 막아 흉내 낸다."""
    REAL = os.name == "nt"

    def __init__(self, path):
        self.f, self.path, self.saved = open(path, "rb"), os.path.abspath(path), None
        if not self.REAL:
            self.saved = os.replace, os.remove
            os.replace, os.remove = map(self._guard, self.saved)

    def _guard(self, func):
        def f(*paths, **kw):
            if self.path in map(os.path.abspath, paths):
                raise PermissionError(13, "다른 프로그램이 쓰는 중 (흉내)", self.path)
            return func(*paths, **kw)
        return f

    def close(self):
        self.f.close()
        if self.saved:
            (os.replace, os.remove), self.saved = self.saved, None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


@contextlib.contextmanager
def answers(items, on_prompt=None):
    """input() 을 대신한다. items 를 차례로 답하고, 항목이 함수면 불러서 돌려준 값을 답한다. 다 쓰면 EOFError."""
    seq, orig, asked = iter(items), builtins.input, []

    def fake(prompt=""):
        asked.append(prompt)
        if on_prompt:
            on_prompt(prompt)
        try:
            a = next(seq)
        except StopIteration:
            raise EOFError from None
        a = a() if callable(a) else a
        print(f"{prompt}{a}")
        return a

    builtins.input = fake
    try:
        yield asked
    finally:
        builtins.input = orig


class FakeVna:
    """00_zna_common 자리. 스윕마다 축이 멈춰 있는지 보고 그때 위치를 sweeps 에 남긴다."""
    NAME = "Fake VNA"

    class VnaError(Exception):
        pass

    def __init__(self, sim, params=("S11", "S12", "S21", "S22"), n=5, fail_at=None):
        self.sim, self.params, self.n, self.fail_at = sim, params, n, fail_at
        self.sweeps, self.data, self.connected = [], [], False
        self.freq = np.linspace(26e9, 27e9, n)

    def check_settings(self):
        return []

    def print_info(self, info):
        print("  fake vna", info["n_freq"])

    def Vna(self):
        return self

    def open(self):
        self.connected = True
        return {"params": list(self.params),
                "n_freq": self.n, "freq_hz": self.freq}

    def sweep(self):
        if self.sim.moving():
            self.sim.violations.append("움직이는 중에 스윕")
        self.sweeps.append({a: ax.pos for a, ax in self.sim.ax.items()})
        self.sim.advance(0.5)
        k = len(self.sweeps)
        if k == self.fail_at:
            raise self.VnaError("fake")
        self.data.append(np.array([[(i + 1) * 0.1 * np.exp(1j * (k + j)) for j in range(self.n)]
                                   for i in range(len(self.params))]))
        return self.data[-1]

    def close(self):
        self.connected = False
