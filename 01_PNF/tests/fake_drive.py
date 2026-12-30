# -*- coding: utf-8 -*-
"""fake_drive.py : FASTECH Ezi-SERVO2 Plus-E 세 축 가짜 드라이브 (하드웨어 없이 모터 코드 시험).

사용:
    mc = importlib.import_module("00_motion_common_pnf")
    sim = fake_drive.install(mc, extra_modules=(...), start_mm={"z": 60}, faults=[...])
    scan = importlib.import_module("02_xy_scan")   # 반드시 install 뒤에
    sim.attach(scan)                               # FAS_* 막기 + 가상 시계
    with fake_drive.answer_input("y", sim.prompts):
        scan.session()

install() 은 먼저 00_motion_common_pnf 과 sys.modules 의 모든 모듈에서 이름이 FAS_ 로 시작하는 것(과
EziMOTIONPlusE_dll)을 RuntimeError("real FAS call blocked: <name>") 를 내는 stub 으로 바꾼 뒤,
흉내 내는 함수만 가짜로 다시 넣는다. 흉내 내지 않은 FAS 함수(예: FAS_SaveAllParameters)는 DLL 에
닿지 않고 바로 실패한다. 파라미터 쓰기(FAS_SetParameter)는 RAM 만 바꾸고, FAS_MoveOriginSingleAxis 는
method 0 원점 복귀를, Sim.power_cycle() 은 드라이브 전원 껐다 켜기를 흉내 낸다.

시간은 가상 시계다 (time.sleep 은 기다리지 않고 시계만 진행). 축 위치는 가상 시각의 함수다.
"""
import builtins
import contextlib
import heapq
import itertools
import json
import math
import os
import random
import sys
import time as _real_time
import types
from collections import Counter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "00_Common", "tests"))
import fake_fastech     # noqa: E402
fake_fastech.install()  # FASTECH 래퍼가 없는 곳(클라우드)에서만 대체 모듈을 넣는다

FAKE_TAG = "_fake_drive_kind"
BLOCKED_CALLS = []          # stub 이 막은 진짜 FAS 호출 (name, args). 비어 있어야 정상
INF = float("inf")
MOVE_FNS = ("FAS_MoveSingleAxisAbsPosEx", "FAS_MoveVelocityEx", "FAS_MoveOriginSingleAxis")
STATUS_FNS = ("FAS_GetAllStatus", "FAS_GetAxisStatus")
DLL_NAMES = ("EziMOTIONPlusE_dll",)

# FASTECH 반환 코드 (ReturnCodes_Define 과 같은 값)
FMM_OK, FMM_NOT_OPEN, FMC_TIMEOUT_ERROR, FMP_RUNFAIL, FMP_SERVOONFAIL1 = 0, 1, 6, 133, 135

FAULT_KINDS = ("alarm", "comm", "pos_error", "limit", "cmd_fail", "interrupt",
               "connect_fail", "stop_ignored", "servo_fail")


# ------------------------------------------------------------------ 막기
def _stub(name):
    def stub(*args, **kwargs):
        BLOCKED_CALLS.append((name, args))
        raise RuntimeError(f"real FAS call blocked: {name}")
    stub.__name__ = stub.__qualname__ = name
    setattr(stub, FAKE_TAG, "stub")
    return stub


class _DllBlocker:
    """EziMOTIONPlusE_dll 자리. 어떤 속성을 꺼내도 실패한다."""
    _fake_drive_kind = "stub"

    def __getattr__(self, item):
        if item.startswith("__"):
            raise AttributeError(item)
        BLOCKED_CALLS.append(("EziMOTIONPlusE_dll." + item, ()))
        raise RuntimeError(f"real FAS call blocked: EziMOTIONPlusE_dll.{item}")

    def __repr__(self):
        return "<blocked EziMOTIONPlusE_dll>"


def block_module(mod) -> int:
    """mod 의 FAS_* (모듈 객체 제외) 를 stub 으로, EziMOTIONPlusE_dll 을 blocker 로 바꾼다. 바꾼 개수."""
    try:
        items = list(vars(mod).items())
    except TypeError:
        return 0
    n = 0
    for name, val in items:
        if name.startswith("FAS_") and not isinstance(val, types.ModuleType):
            setattr(mod, name, _stub(name))
            n += 1
        elif name in DLL_NAMES:
            setattr(mod, name, _DllBlocker())
            n += 1
    return n


def block_everywhere(first=None) -> int:
    """first 를 먼저, 그다음 sys.modules 의 모든 모듈을 막는다 (이 파일 제외)."""
    n = block_module(first) if first is not None else 0
    for mod in list(sys.modules.values()):
        if mod is None or mod is first or getattr(mod, "__name__", None) == __name__:
            continue
        n += block_module(mod)
    return n


def check_blocked(modules) -> list:
    """FAS_* 이름 / EziMOTIONPlusE_dll 중 가짜도 stub 도 아닌 것 ("모듈.이름") 목록. 비어 있어야 안전."""
    bad = []
    for mod in modules:
        for name, val in list(vars(mod).items()):
            if (name.startswith("FAS_") and not isinstance(val, types.ModuleType)) or name in DLL_NAMES:
                if getattr(val, FAKE_TAG, None) not in ("fake", "stub"):
                    bad.append(f"{mod.__name__}.{name}")
    return bad


# ------------------------------------------------------------------ 가상 시계·입력
class FakeClock:
    """time 모듈 대신 넣는 객체. sleep 은 가상 시계만 진행한다."""
    _fake_drive_kind = "fake"

    def __init__(self, sim):
        self._sim = sim

    def sleep(self, secs):
        self._sim._sleep(secs)

    def monotonic(self):
        return self._sim.now

    def perf_counter(self):
        return self._sim.now

    def time(self):
        return self._sim.epoch + self._sim.now

    def monotonic_ns(self):
        return int(self._sim.now * 1e9)

    def perf_counter_ns(self):
        return int(self._sim.now * 1e9)

    def time_ns(self):
        return int((self._sim.epoch + self._sim.now) * 1e9)

    def __getattr__(self, name):          # strftime 등 나머지는 진짜 time
        return getattr(_real_time, name)


@contextlib.contextmanager
def answer_input(answers, record=None):
    """builtins.input 을 바꾼다. answers: 문자열 하나 또는 목록. 다 쓰면 EOFError.
    record 가 list 면 (prompt, answer) 를 쌓는다."""
    seq = iter([answers] if isinstance(answers, str) else list(answers))
    orig = builtins.input

    def fake_input(prompt=""):
        print(prompt, end="")
        try:
            a = next(seq)
        except StopIteration:
            if record is not None:
                record.append((prompt, None))
            raise EOFError("fake input: no more answers")
        print(a)
        if record is not None:
            record.append((prompt, a))
        return a

    builtins.input = fake_input
    try:
        yield
    finally:
        builtins.input = orig


# ------------------------------------------------------------------ 축
class _Axis:
    def __init__(self, sim, name, bd, entry, start_pulse, params, origin_ok, mirrored=False):
        self.sim, self.name, self.bd = sim, name, bd
        self.ip = entry.get("ip")
        self.ccw, self.cw = int(entry["ccw_end_pulse"]), int(entry["cw_end_pulse"])
        # mirrored: 실제 회전이 반대 (카운터 + 가 -LIMIT 센서 쪽). 방향과 리미트 신호의 짝이 안 맞아 드라이브가 멈추지 않는다
        self.mirrored = mirrored
        if mirrored:
            start_pulse = self.ccw + self.cw - start_pulse
        if not self.ccw < self.cw:
            raise ValueError(f"{name}: fake drive assumes ccw_end_pulse < cw_end_pulse (CW = counter +)")
        self.neg_trip, self.pos_trip = self.ccw, self.cw      # -LIMIT: act <= neg_trip, +LIMIT: act >= pos_trip
        zone = [e["mm"] for e in entry.get("origin_sensor_mm_from_ccw_end", []) if "mm" in e]
        ppm = sim.ppm
        self.origin_zone = ((self.ccw + int(round(min(zone) * ppm)), self.ccw + int(round(max(zone) * ppm)))
                            if zone else None)
        if mirrored and zone:
            self.origin_zone = tuple(self.ccw + self.cw - p for p in reversed(self.origin_zone))
        self.origin_ok = origin_ok
        self.org_active = self.org_reversed = False
        self.org_plan = (0, 0)      # 원점 검색 (속도, 가감속 ms): 리미트에서 되돌 때 씀
        self.rom_params = dict(params)
        self.params = dict(params)
        self.pos, self.t = float(start_pulse), 0.0    # Command (프로파일) 위치, 그 시각
        self.pieces = []            # [t0, t1, p0, v0, a] (부호 있는 속도·가속도), 남은 운동 조각
        self.offset = 0             # 멈춰 있을 때 Actual - Command
        self.pending_offset = None
        self.stopped_at = -INF
        self.servo, self.servo_at = False, INF
        self.alarm, self.alarm_resettable = 0, True
        self.emg = self.slowstop = False
        self.inpos_ok = True
        self.connected = self.closed = False
        self.connect_fail = self.servo_fail = False
        self.rec = None             # 진행 중인 운동 기록 (sim.motions 의 dict)
        self.target = None          # 위치 이동 목표 (속도 이동이면 None)
        self.stop_reason = None
        self.n_moves = 0
        self.comm_calls, self.comm_until = None, 0.0
        self.ignore_stops = 0       # >0: 그 횟수만큼 MoveStop 무시, -1: 계속 무시

    # ---------- 좌표 ----------
    def u(self, p):
        """드라이브 위치 -> 실제 -LIMIT 끝(기준 방향의 CCW 끝)에서 잰 pulse."""
        return self.cw - p if self.mirrored else p - self.ccw

    def shift_counter(self, delta):
        """드라이브 카운터 기준을 delta 만큼 옮긴다 (물리 위치 u() 는 그대로)."""
        delta = int(delta)
        self.pos += delta
        if self.target is not None:
            self.target += delta
        self.ccw += delta
        self.cw += delta
        self.neg_trip += delta
        self.pos_trip += delta
        if self.origin_zone is not None:
            self.origin_zone = (self.origin_zone[0] + delta, self.origin_zone[1] + delta)

    # ---------- 운동 ----------
    def vel(self):
        if not self.pieces:
            return 0.0
        t0, _t1, _p0, v0, a = self.pieces[0]
        return v0 + a * (self.t - t0)

    def _peak(self, v):
        if self.rec is not None and abs(v) > self.rec["peak_pps"]:
            self.rec["peak_pps"] = abs(v)

    def _crossed(self, prev, new):
        if self.mirrored:
            return None
        if new < prev and new <= self.neg_trip < prev:
            return self.neg_trip
        if new > prev and prev < self.pos_trip <= new:
            return self.pos_trip
        return None

    def advance(self, t):
        while self.pieces and self.t < t:
            t0, t1, p0, v0, a = self.pieces[0]
            te = t if t < t1 else t1
            tau = te - t0
            p_new = p0 + v0 * tau + 0.5 * a * tau * tau
            thr = self._crossed(self.pos, p_new)
            if thr is not None:                       # 리미트: 그 자리에서 E-Stop (#12 = 0)
                s = 1 if p_new > self.pos else -1
                lo, hi = self.t, te
                for _ in range(60):
                    mid = 0.5 * (lo + hi)
                    tm = mid - t0
                    if (p0 + v0 * tm + 0.5 * a * tm * tm - thr) * s >= 0:
                        hi = mid
                    else:
                        lo = mid
                self._peak(v0 + a * (hi - t0))
                self.pos, self.t = float(thr), hi
                self.sim.fired.append({"t": hi, "kind": "limit_hit", "axis": self.name, "fault": None,
                                       "side": "+" if s > 0 else "-", "pos": thr, "vel": v0 + a * (hi - t0)})
                if self.org_active and self.sim.org_limit_reverse and not self.org_reversed:
                    # 원점 검색이 리미트에 닿으면 되돌아 반대쪽으로 원점 센서를 찾는 드라이브 (실제 동작은 모름)
                    self.org_reversed = True
                    sp, acc = self.org_plan
                    if self.origin_zone is None:
                        self.plan_vel(hi, sp, 1 if s < 0 else 0, acc)
                    else:
                        self.plan_abs(hi, self.origin_zone[0] if s < 0 else self.origin_zone[1], sp, acc, acc)
                    continue
                self._end_motion("limit")
                return
            self._peak(v0 + a * tau)
            self.pos, self.t = p_new, te
            if te >= t1:
                self.pieces.pop(0)
                if not self.pieces:
                    self._end_motion(self.stop_reason or "done")
        if self.t < t:
            self.t = t

    def _end_motion(self, reason):
        was_org = self.org_active
        self.org_active = False
        if reason == "done" and self.target is not None:
            self.pos = float(self.target)
        self.pieces = []
        self.slowstop = False
        self.stopped_at = self.t
        if reason in ("limit", "estop", "power"):
            self.offset = 0                           # CLAUDE.md: 리미트 정지 뒤 Command = Actual
        elif reason in ("done", "movestop"):
            self.offset = self.sim._follow()
        if self.pending_offset is not None:
            self.offset, self.inpos_ok = self.pending_offset
            self.pending_offset = None
        if reason == "limit" and self.sim.limit_sets_emgstop:
            self.emg = True
        origin_set = False
        if was_org and reason == "done":
            pos_set = int(self.params.get(20, 0))
            self.shift_counter(pos_set - int(round(self.pos)))
            self.origin_ok = True
            origin_set = True
        if self.rec is not None:
            to = int(round(self.pos))
            self.rec.update(t1=self.t, end=reason, to=to, to_u=self.u(to))
            if origin_set:
                self.rec["origin_set"] = True
            self.rec = None
        self.target = None
        self.stop_reason = None

    def _abs_pieces(self, t0, p0, target, pps, acc_ms, dec_ms):
        d = target - p0
        if abs(d) < 1e-9:
            return [], t0
        s = 1 if d > 0 else -1
        d = abs(d)
        v = float(pps)
        A = v / (max(acc_ms, 1) / 1000.0)
        D = v / (max(dec_ms, 1) / 1000.0)
        da, dd = v * v / (2 * A), v * v / (2 * D)
        if da + dd <= d:
            vp, tc = v, (d - da - dd) / v
        else:                                          # 삼각형 프로파일
            vp, tc = math.sqrt(2 * d * A * D / (A + D)), 0.0
            da = vp * vp / (2 * A)
        ta, td = vp / A, vp / D
        t1 = t0 + ta
        pieces = [[t0, t1, p0, 0.0, s * A]]
        t2 = t1 + tc
        if tc > 0:
            pieces.append([t1, t2, p0 + s * da, s * vp, 0.0])
        pieces.append([t2, t2 + td, p0 + s * (da + vp * tc), s * vp, -s * D])
        return pieces, t2 + td

    def plan_abs(self, now, target, pps, acc_ms, dec_ms):
        self.pieces, t_end = self._abs_pieces(now, self.pos, float(target), pps, acc_ms, dec_ms)
        self.target = int(target)
        return t_end

    def plan_origin_approach(self, now, edge, s, speed, search_speed, acc_ms):
        v = float(speed)
        D = v / (max(acc_ms, 1) / 1000.0)
        dd = v * v / (2.0 * D)
        p1_stop = float(edge) + s * dd
        p1, t1 = self._abs_pieces(now, self.pos, p1_stop, speed, acc_ms, acc_ms)
        p2, t2 = self._abs_pieces(t1, p1_stop, float(edge), search_speed, acc_ms, acc_ms)
        self.pieces = p1 + p2
        self.target = int(edge)
        return t2

    def plan_vel(self, now, pps, direction, accdec_ms):
        s = 1 if direction else -1                     # FAS_MoveVelocity: CW = 1 = +
        v = float(pps)
        A = v / (max(accdec_ms, 1) / 1000.0)
        ta = v / A
        self.pieces = [[now, now + ta, self.pos, 0.0, s * A],
                       [now + ta, INF, self.pos + s * v * ta / 2, s * v, 0.0]]
        self.target = None
        return INF

    def request_stop(self, decel_ms):
        """FAS_MoveStop: 지금 속도에서 decel_ms 동안 감속해 멈춘다 (더 빨리 멈추는 원래 프로파일이면 그대로)."""
        if not self.pieces:
            return
        if self.rec is not None:
            self.rec["stop_requested"] = True
        _t0, _t1, _p0, _v0, a = self.pieces[0]
        v = self.vel()
        if abs(v) < 1e-9:
            self._end_motion("movestop")
            return
        s = 1 if v > 0 else -1
        D = abs(v) / (max(decel_ms, 1) / 1000.0)
        if a * s < 0 and abs(a) >= D:                  # 이미 더 세게 감속 중
            if self.org_active:
                self.pieces = [self.pieces[0]]
                self.stop_reason = "movestop"
                self.slowstop = True
            return
        if not self.org_active and self.target is not None and v * v / (2 * D) >= abs(self.target - self.pos):
            return                                     # 목표 전에 못 멈춤 -> 원래 프로파일대로 목표에서 멈춤
        self.pieces = [[self.t, self.t + abs(v) / D, self.pos, v, -s * D]]
        self.stop_reason = "movestop"
        self.slowstop = True

    # ---------- 상태 ----------
    def servo_is_on(self, now):
        return self.servo and now >= self.servo_at

    def status(self, now):
        """(axis_status, cmd, act, pos_err, act_vel, in_bits, out_bits)"""
        S, sim = self.sim.S, self.sim
        moving = bool(self.pieces)
        cmd = int(round(self.pos))
        if moving:
            t0, _t1, _p0, v0, a = self.pieces[0]
            v = v0 + a * (self.t - t0)
            act = cmd - int(round(v * sim.lag_s))
        else:
            v, a = 0.0, 0.0
            act = cmd + self.offset
        st = 0
        servo = self.servo_is_on(now)
        if self.alarm:
            st |= S.FFLAG_ERRORALL | self.alarm
        lim_p, lim_n = act >= self.pos_trip, act <= self.neg_trip
        if self.mirrored:
            lim_p, lim_n = lim_n, lim_p
        if lim_p:
            st |= S.FFLAG_HWPOSILMT
        if lim_n:
            st |= S.FFLAG_HWNEGALMT
        if self.emg:
            st |= S.FFLAG_EMGSTOP
        if servo:
            st |= S.FFLAG_SERVOON
        if moving:
            st |= S.FFLAG_MOTIONING
            if self.org_active:
                st |= S.FFLAG_ORIGINRETURNING
            if self.slowstop:
                st |= S.FFLAG_SLOWSTOP
            if a == 0:
                st |= S.FFLAG_MOTIONCONST
            elif (a > 0) == (v >= 0):
                st |= S.FFLAG_MOTIONACCEL
            else:
                st |= S.FFLAG_MOTIONDECEL
        elif servo and not self.alarm and self.inpos_ok and now - self.stopped_at >= sim.inpos_delay_s:
            st |= S.FFLAG_INPOSITION
        org = self.origin_zone is not None and self.origin_zone[0] <= act <= self.origin_zone[1]
        if org:
            st |= S.FFLAG_ORIGINSENSOR
        if self.origin_ok:
            st |= S.FFLAG_ORIGINRETOK
        b = sim.bits
        inp = (b["LIMITP"] if lim_p else 0) | (b["LIMITN"] if lim_n else 0) | (b["ORIGIN"] if org else 0)
        out = ((b["OUT_INPOS"] if st & S.FFLAG_INPOSITION else 0) | (b["OUT_ALARM"] if self.alarm else 0)
               | (b["OUT_MOVING"] if moving else 0))
        return st, cmd, act, cmd - act, int(round(v)), inp, out


# ------------------------------------------------------------------ 시뮬레이터
class Sim:
    """세 축 가짜 드라이브 + 가상 시계 + 호출 기록.

    log      : FAS 호출 기록 dict 목록 {"t", "fn", "axis", "bd", "args", "rc"}.
               이동: args = {target, target_u, pps, accel_ms, decel_ms, from_cmd, from_u, move_no}.
               상태 읽기는 log_status=True 일 때만 (args = {st, act}). counts 에는 항상 센다.
    motions  : 운동 구간 dict 목록 {axis, kind(abs/vel/org), move_no, t0, t1, from, from_u, target, target_u,
               to, to_u, pps, accel_ms, decel_ms, peak_pps, end, stop_requested} (원점 설정 시 origin_set=True).
               end = done / movestop / estop / limit / alarm / servo_off / limit_pressed / power
               (t1 None = 아직 움직임)
    fired    : 일어난 고장 {"t", "kind", "axis", "fault"}
    violations: 연결 전·닫은 뒤 호출, 움직이는 중 새 이동, #1 초과 속도, 미지원 원점 방식(#17!=0),
               #25 가 기준값이 아닌 채로 이동, 서보 ON 에서 #25 쓰기 같은 규칙 위반 문자열
    rejected : 드라이브가 거절한 이동 (서보 OFF·알람)
    power_cycle(): 전원을 껐다 켠다 (운동 즉시 중단, 서보 OFF, 알람·원점 해제, RAM=ROM, 카운터 0).
    """

    def __init__(self, mc, limits_file=None, start_mm=None, faults=None, seed=1, follow_err=3,
                 lag_s=0.0005, call_latency_s=0.001, inpos_delay_s=0.003, servo_on_delay_s=0.05,
                 stop_decel_ms=100, params=None, origin_ok=None, log_status=True, servo_on_jump=None,
                 limit_sets_emgstop=False, shift_pulse=None, org_limit_reverse=False, wrong_dir=()):
        """shift_pulse = {축: pulse}: 드라이브 좌표를 axis_limits.json 보다 이만큼 옮긴다
        (다른 위치에서 전원을 켠 것과 같음. 리미트·원점 센서·시작 위치는 실제 자리 그대로).
        org_limit_reverse: 원점 검색이 검색 방향 리미트에 닿으면 멈추지 않고 되돌아 반대쪽으로 원점 센서를 찾는다
        (센서가 없으면 반대쪽 리미트까지). 기본은 리미트에서 E-Stop 으로 멈추고 원점 미완료.
        wrong_dir = 축 이름들: #25 값과 관계없이 실제 회전이 반대인 드라이브 (카운터 + 가 -LIMIT 센서 쪽이고
        리미트에서 드라이브가 멈추지 않음). 가운데에서 시작하는 시험에만 쓴다."""
        self.mc, self.S = mc, mc.S
        self.ppm = mc.PULSE_PER_MM
        self.now, self.epoch = 0.0, _real_time.time()
        self.clock = FakeClock(self)
        self.rng = random.Random(seed)
        self.follow_err, self.lag_s = int(follow_err), lag_s
        self.call_latency_s, self.inpos_delay_s = call_latency_s, inpos_delay_s
        self.servo_on_delay_s, self.stop_decel_ms = servo_on_delay_s, stop_decel_ms
        self.log_status, self.limit_sets_emgstop = log_status, limit_sets_emgstop
        self.org_limit_reverse = org_limit_reverse
        self.servo_on_jump = dict(servo_on_jump or {})
        self.bits = {
            "LIMITP": getattr(mc, "SERVO2_IN_BITMASK_LIMITP", 1), "LIMITN": getattr(mc, "SERVO2_IN_BITMASK_LIMITN", 2),
            "ORIGIN": getattr(mc, "SERVO2_IN_BITMASK_ORIGIN", 4),
            "OUT_INPOS": getattr(mc, "SERVO2_OUT_BITMASK_INPOSITION", 2),
            "OUT_ALARM": getattr(mc, "SERVO2_OUT_BITMASK_ALARM", 4),
            "OUT_MOVING": getattr(mc, "SERVO2_OUT_BITMASK_MOVING", 8)}
        # 가짜 기계의 리미트·원점 센서 자리 = 01 이 잰 기록 (02·99 는 이 파일을 읽지 않고 제원만 씀)
        self.limits_file = limits_file or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                                       "axis_limits.json")
        with open(self.limits_file, encoding="utf-8") as f:
            data = json.load(f)

        start = {"x": 240.0, "y": 245.0, "z": 25.0}     # CCW 끝에서 mm. x·y 가운데 근처, z 는 02 의 대기 위치
        start.update(start_mm or {})
        params = params or {}
        if origin_ok is None or isinstance(origin_ok, bool):
            origin_ok = {a: origin_ok for a in mc.BOARD_ID}
        self.axes = {}
        shift = dict(shift_pulse or {})
        for name, bd in mc.BOARD_ID.items():
            entry = dict(data[name])
            if name in shift:
                for k in ("ccw_end_pulse", "cw_end_pulse"):
                    entry[k] = int(entry[k]) + int(shift[name])
            p = {0: 8, 1: 500000, 2: 1, 3: 100, 4: 100, 5: 100, 6: 5000, 7: 1, 8: 100,
                 9: 2147483647, 10: -2147483648, 11: 2, 12: 0, 13: 0, 14: 5000, 15: 1000,
                 16: 50, 17: 0, 18: 0, 19: 0, 20: 0, 21: 0, 22: 4, 23: 0, 24: 5000,
                 25: 0, 26: 0, 27: 50, 28: 5000, 29: 200, 30: 10,   # #25: 실제 드라이브처럼 세 축 모두 0 (y 기준값은 1)
                 31: 0, 32: 5}
            p.update(params.get(name, {}))
            ok = origin_ok.get(name)
            if ok is None:
                ok = entry.get("coordinate_frame") == "origin"
            sp = int(entry["ccw_end_pulse"]) + int(round(start[name] * self.ppm))
            self.axes[name] = _Axis(self, name, bd, entry, sp, p, ok, name in wrong_dir)
        self._ax_list = list(self.axes.values())
        self.by_bd = {ax.bd: ax for ax in self._ax_list}

        self.log, self.motions, self.fired = [], [], []
        self.violations, self.rejected = [], []
        self.counts = Counter()
        self.prompts, self.points, self.notes = [], [], {}
        self.session_exc = None
        self._q, self._seq, self._armed = [], itertools.count(), []
        self._by_move = {}
        self._patched = []
        self.faults = [self._norm_fault(f) for f in (faults or ())]
        for f in self.faults:
            self._setup_fault(f)

    # ---------- 고장 ----------
    def _norm_fault(self, f):
        f = dict(f)
        k = f.get("kind")
        if k not in FAULT_KINDS:
            raise ValueError(f"unknown fault kind {k!r} (known: {FAULT_KINDS})")
        if k != "interrupt" and f.get("axis") not in self.axes:
            raise ValueError(f"fault {k}: axis must be one of {list(self.axes)}")
        f.setdefault("move_axis", f.get("axis"))
        f.setdefault("frac", 0.5)
        f.setdefault("where", "any")
        if k == "limit" and "at_mm" in f and f.get("side") not in ("+", "-"):
            raise ValueError("limit fault with at_mm needs side '+' or '-'")
        if k == "cmd_fail" and "at_move" not in f:
            raise ValueError("cmd_fail needs at_move")
        return f

    def _setup_fault(self, f):
        k = f["kind"]
        if k == "connect_fail":
            self.axes[f["axis"]].connect_fail = True
        elif k == "limit" and "at_mm" in f:
            ax = self.axes[f["axis"]]
            p = ax.ccw + int(round(f["at_mm"] * self.ppm))
            if f["side"] == "+":
                ax.pos_trip = p
            else:
                ax.neg_trip = p
        elif "at_time" in f:
            self._schedule(f["at_time"], f)
        elif "at_move" in f:
            if f["move_axis"] not in self.axes:
                raise ValueError(f"fault {k}: at_move needs axis or move_axis")
            self._by_move.setdefault((f["move_axis"], int(f["at_move"])), []).append(f)
        elif k in ("stop_ignored", "servo_fail"):
            self._schedule(0.0, f)
        else:
            raise ValueError(f"fault {k} needs at_time or at_move: {f}")

    def _schedule(self, t, f):
        heapq.heappush(self._q, (t, next(self._seq), f))

    def _fired(self, f, **extra):
        self.fired.append(dict({"t": self.now, "kind": f["kind"], "axis": f.get("axis"), "fault": f}, **extra))

    def _apply(self, f):
        k = f["kind"]
        if k == "interrupt":
            self._armed.append(f)
            return
        ax = self.axes[f["axis"]]
        self._fired(f, moving=bool(ax.pieces))
        if k == "alarm":
            ax.alarm |= getattr(self.S, "FFLAG_" + f.get("bit", "ERROVERCURRENT"))
            ax.alarm_resettable = bool(f.get("resettable", True))
            if ax.pieces:
                ax._end_motion("alarm")
            if f.get("servo_off", True):
                ax.servo, ax.servo_at = False, INF
        elif k == "comm":
            calls = f.get("calls", STATUS_FNS)
            ax.comm_calls = {calls} if isinstance(calls, str) else set(calls)
            dur = f.get("duration_s")
            ax.comm_until = self.now + dur if dur else INF
        elif k == "pos_error":
            if ax.pieces:
                ax.pending_offset = (int(f["pulses"]), bool(f.get("inpos", True)))
            else:
                ax.offset, ax.inpos_ok = int(f["pulses"]), bool(f.get("inpos", True))
        elif k == "limit":                              # at_move: 지금 위치에서, 움직이는 쪽 리미트가 켜짐
            v = ax.vel()
            side = f.get("side") or ("+" if v >= 0 else "-")
            thr = int(round(ax.pos))
            if side == "+":
                ax.pos_trip = thr
            else:
                ax.neg_trip = thr
            ax.pos = float(thr)
            if ax.pieces:
                ax._end_motion("limit")
            else:
                ax.offset = 0
        elif k == "stop_ignored":
            n = int(f.get("count", 0))
            ax.ignore_stops = n if n > 0 else -1
        elif k == "servo_fail":
            ax.servo_fail = True

    def _fire_armed(self, where):
        for f in self._armed:
            if f["where"] in ("any", where):
                self._armed.remove(f)
                self._fired(f, where=where)
                raise KeyboardInterrupt(f"fake Ctrl+C in {where}")

    def _move_faults(self, ax, n):
        return self._by_move.pop((ax.name, n), [])

    def _schedule_move_faults(self, fl, t_cmd, t_end):
        for f in fl:
            if f["kind"] == "cmd_fail":
                continue
            if t_end == INF:
                t_end = t_cmd + 10.0
            if "delay_s" in f or f["kind"] == "pos_error":
                t = t_end + float(f.get("delay_s", 0.0))
            else:
                t = t_cmd + float(f["frac"]) * (t_end - t_cmd)
            self._schedule(t, f)

    # ---------- 시계 ----------
    def _advance_axes(self):
        now = self.now
        for ax in self._ax_list:
            if ax.pieces:
                ax.advance(now)
            else:
                ax.t = now

    def _run_until(self, t_target, where):
        self._fire_armed(where)
        while self._q and self._q[0][0] <= t_target:
            t_ev, _, f = heapq.heappop(self._q)
            if t_ev > self.now:
                self.now = t_ev
            self._advance_axes()
            self._apply(f)
            self._fire_armed(where)
        if t_target > self.now:
            self.now = t_target
        self._advance_axes()

    def _sleep(self, secs):
        if secs < 0:
            raise ValueError("sleep length must be non-negative")
        self.counts[("sleep", None)] += 1
        self._run_until(self.now + secs, "sleep")

    def advance(self, secs):
        """시험 코드에서 가상 시간을 진행시킬 때."""
        self._run_until(self.now + secs, "test")

    def power_cycle(self):
        """드라이브 전원을 껐다 켠다 (기계 위치는 그대로, RAM=ROM, 카운터=0, 원점 미완료, 연결 유지)."""
        self._advance_axes()
        for ax in self._ax_list:
            ax.pending_offset = None
            if ax.pieces:
                ax._end_motion("power")
            ax.servo, ax.servo_at = False, INF
            ax.alarm, ax.alarm_resettable = 0, True
            ax.emg = ax.slowstop = False
            ax.inpos_ok = True
            ax.org_active = False
            ax.origin_ok = False
            ax.params = dict(ax.rom_params)
            cur = int(round(ax.pos)) + ax.offset
            ax.pos = float(cur)
            ax.offset = 0
            ax.shift_counter(-cur)

    def _follow(self):
        return self.rng.randint(-self.follow_err, self.follow_err) if self.follow_err > 0 else 0

    # ---------- 기록 ----------
    def _rec(self, fn, ax, bd, args=None, rc=None, status=False):
        self.counts[(fn, ax.name if ax else bd)] += 1
        if status and not self.log_status:
            return None
        e = {"t": self.now, "fn": fn, "axis": ax.name if ax else None, "bd": bd, "args": args or {}, "rc": rc}
        self.log.append(e)
        return e

    def _enter(self, fn, bd):
        self._run_until(self.now + self.call_latency_s, fn)
        return self.by_bd.get(bd)

    def _check(self, fn, ax, bd):
        if ax is None:
            self.violations.append(f"{self.now:.3f} {fn}: unknown board {bd}")
            return FMM_NOT_OPEN
        if not ax.connected:
            self.violations.append(f"{self.now:.3f} {fn} on {ax.name} while not connected"
                                   + (" (after FAS_Close)" if ax.closed else ""))
            return FMM_NOT_OPEN
        if ax.comm_calls is not None and self.now < ax.comm_until and (
                fn in ax.comm_calls or ("all" in ax.comm_calls and fn != "FAS_Close")):
            return FMC_TIMEOUT_ERROR
        return None

    # ---------- 가짜 FAS 함수 ----------
    def _connect(self, fn, ip, bd):
        self._run_until(self.now + self.call_latency_s, fn)
        ax = self.by_bd.get(bd)
        e = self._rec(fn, ax, bd, {"ip": ".".join(map(str, ip))})
        if ax is None:
            self.violations.append(f"{self.now:.3f} {fn}: unknown board {bd}")
            rc = 0
        elif list(ip) != list(self.mc.AXES[ax.name]):
            self.violations.append(f"{self.now:.3f} {fn}: board {bd} ({ax.name}) with IP {e['args']['ip']}")
            rc = 0
        elif ax.connect_fail:
            rc = 0
        else:
            ax.connected, ax.closed = True, False
            rc = 1
        e["rc"] = rc
        return rc

    def FAS_ConnectTCP(self, a, b, c, d, bd):
        return self._connect("FAS_ConnectTCP", (a, b, c, d), bd)

    def FAS_Connect(self, a, b, c, d, bd):
        return self._connect("FAS_Connect", (a, b, c, d), bd)

    def FAS_Close(self, bd):
        fn = "FAS_Close"
        ax = self._enter(fn, bd)
        self._rec(fn, ax, bd)
        if ax is None or not ax.connected:
            self.violations.append(f"{self.now:.3f} FAS_Close on {ax.name if ax else bd} while not connected")
            return None
        ax.connected, ax.closed = False, True
        return None

    def FAS_IsSlaveExist(self, bd):
        fn = "FAS_IsSlaveExist"
        ax = self._enter(fn, bd)
        self._rec(fn, ax, bd, status=True)
        return 1 if ax is not None and ax.connected else 0

    def FAS_GetParameter(self, bd, no):
        fn = "FAS_GetParameter"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        e = self._rec(fn, ax, bd, {"no": no})
        if rc is not None:
            e["rc"] = rc
            return rc, None
        e["rc"] = FMM_OK
        return FMM_OK, int(ax.params.get(no, 0))

    def FAS_SetParameter(self, bd, no, value):
        fn = "FAS_SetParameter"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        e = self._rec(fn, ax, bd, {"no": no, "value": int(value)})
        if rc is not None:
            e["rc"] = rc
            return rc
        if no == 25 and ax.servo:
            self.violations.append(f"{self.now:.3f} {fn} {ax.name}: #25 written while the servo is on")
        ax.params[no] = int(value)
        e["rc"] = FMM_OK
        return FMM_OK

    def _check_dir(self, fn, ax):
        """회전 방향 #25 가 기준값이 아닌 채로 움직이면 규칙 위반."""
        if ax.params.get(25) != self.mc.EXPECTED_MOTIONDIR[ax.name]:
            self.violations.append(f"{self.now:.3f} {fn} {ax.name}: moved with #25 = {ax.params.get(25)}")

    def FAS_GetAllStatus(self, bd):
        fn = "FAS_GetAllStatus"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        if rc is not None:
            self._rec(fn, ax, bd, rc=rc, status=True)
            return (rc, None, None, None, None, None, None, None, None)
        st, cmd, act, err, vel, inp, out = ax.status(self.now)
        self._rec(fn, ax, bd, {"st": st, "act": act} if self.log_status else None, FMM_OK, status=True)
        return (FMM_OK, inp, out, st, cmd, act, err, vel, 0)

    def FAS_GetAxisStatus(self, bd):
        fn = "FAS_GetAxisStatus"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        if rc is not None:
            self._rec(fn, ax, bd, rc=rc, status=True)
            return rc, None
        st = ax.status(self.now)[0]
        self._rec(fn, ax, bd, {"st": st} if self.log_status else None, FMM_OK, status=True)
        return FMM_OK, st

    def FAS_GetCommandPos(self, bd):
        fn = "FAS_GetCommandPos"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        self._rec(fn, ax, bd, rc=rc or FMM_OK, status=True)
        return (rc, None) if rc is not None else (FMM_OK, ax.status(self.now)[1])

    def FAS_GetActualPos(self, bd):
        fn = "FAS_GetActualPos"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        self._rec(fn, ax, bd, rc=rc or FMM_OK, status=True)
        return (rc, None) if rc is not None else (FMM_OK, ax.status(self.now)[2])

    def FAS_ServoAlarmReset(self, bd):
        fn = "FAS_ServoAlarmReset"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        e = self._rec(fn, ax, bd, {"alarm": ax.alarm if ax else None})
        if rc is not None:
            e["rc"] = rc
            return rc
        if ax.alarm and ax.alarm_resettable:
            ax.alarm = 0
        if not ax.alarm:
            ax.emg = False
        e["rc"] = FMM_OK
        return FMM_OK

    def FAS_ServoEnable(self, bd, on):
        fn = "FAS_ServoEnable"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        e = self._rec(fn, ax, bd, {"on": int(on)})
        if rc is not None:
            e["rc"] = rc
            return rc
        if on:
            if ax.alarm:
                e["rc"] = FMP_SERVOONFAIL1
                return FMP_SERVOONFAIL1
            if not ax.servo and not ax.servo_fail:
                ax.servo, ax.servo_at = True, self.now + self.servo_on_delay_s
                ax.offset += int(self.servo_on_jump.get(ax.name, 0))
        else:
            ax.servo, ax.servo_at = False, INF
            if ax.pieces:
                ax._end_motion("servo_off")
        e["rc"] = FMM_OK
        return FMM_OK

    def FAS_MoveStop(self, bd):
        fn = "FAS_MoveStop"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        e = self._rec(fn, ax, bd, {"moving": bool(ax and ax.pieces), "vel": round(ax.vel()) if ax else None})
        if rc is not None:
            e["rc"] = rc
            return rc
        e["rc"] = FMM_OK
        if ax.ignore_stops:
            if ax.ignore_stops > 0:
                ax.ignore_stops -= 1
            e["args"]["ignored"] = True
            return FMM_OK
        ax.request_stop(self.stop_decel_ms)
        return FMM_OK

    def FAS_EmergencyStop(self, bd):
        fn = "FAS_EmergencyStop"
        ax = self._enter(fn, bd)
        rc = self._check(fn, ax, bd)
        e = self._rec(fn, ax, bd, {"moving": bool(ax and ax.pieces), "vel": round(ax.vel()) if ax else None})
        if rc is not None:
            e["rc"] = rc
            return rc
        ax.emg = True
        if ax.pieces:
            ax._end_motion("estop")
        e["rc"] = FMM_OK
        return FMM_OK

    def _start_motion(self, fn, ax, e, kind, target, pps, acc_ms, dec_ms, direction=None):
        """드라이브가 이동 명령을 받았을 때. 반환: (rc, 예정 끝 시각)."""
        now = self.now
        self._check_dir(fn, ax)
        if pps <= 0:
            return FMP_RUNFAIL, now
        if ax.alarm or not ax.servo_is_on(now):
            self.rejected.append(f"{now:.3f} {fn} {ax.name}: " + ("alarm" if ax.alarm else "servo off"))
            return FMP_RUNFAIL, now
        if ax.pieces:
            self.violations.append(f"{now:.3f} {fn} {ax.name}: new move while still moving")
            return FMP_RUNFAIL, now
        if pps > ax.params.get(1, INF):
            self.violations.append(f"{now:.3f} {fn} {ax.name}: {pps} pps > #1 {ax.params.get(1)}")
            pps = ax.params[1]
        cmd = int(round(ax.pos))
        act = cmd + ax.offset
        if kind == "abs":
            s = (target > ax.pos) - (target < ax.pos)
        else:
            s = 1 if direction else -1
        rec = {"axis": ax.name, "kind": kind, "move_no": ax.n_moves, "t0": now, "t1": None,
               "from": act, "from_u": ax.u(act), "target": target,
               "target_u": ax.u(target) if target is not None else None,
               "to": None, "to_u": None, "pps": pps, "accel_ms": acc_ms, "decel_ms": dec_ms,
               "peak_pps": 0.0, "end": None, "stop_requested": False}
        self.motions.append(rec)
        ax.emg = ax.slowstop = False
        ax.inpos_ok = True
        ax.stop_reason = None
        if s == 0:
            rec.update(t1=now, end="done", to=act, to_u=ax.u(act))
            return FMM_OK, now
        if (s > 0 and act >= ax.pos_trip) or (s < 0 and act <= ax.neg_trip):
            rec.update(t1=now, end="limit_pressed", to=act, to_u=ax.u(act))
            return FMM_OK, now
        ax.rec = rec
        if kind == "abs":
            t_end = ax.plan_abs(now, target, pps, acc_ms, dec_ms)
        else:
            t_end = ax.plan_vel(now, pps, direction, acc_ms)
        return FMM_OK, t_end

    def FAS_MoveSingleAxisAbsPosEx(self, bd, target, pps, opt):
        fn = "FAS_MoveSingleAxisAbsPosEx"
        ax = self._enter(fn, bd)
        acc = opt.wCustomAccelTime if getattr(opt, "BIT_USE_CUSTOMACCEL", 0) else (ax.params.get(3) if ax else None)
        dec = opt.wCustomDecelTime if getattr(opt, "BIT_USE_CUSTOMDECEL", 0) else (ax.params.get(4) if ax else None)
        args = {"target": int(target), "pps": int(pps), "accel_ms": acc, "decel_ms": dec}
        if ax is not None:
            cmd = int(round(ax.pos))
            args.update(target_u=ax.u(int(target)), from_cmd=cmd, from_u=ax.u(cmd + ax.offset))
        e = self._rec(fn, ax, bd, args)
        rc = self._check(fn, ax, bd)
        if rc is not None:
            e["rc"] = rc
            return rc
        ax.n_moves += 1
        args["move_no"] = ax.n_moves
        fl = self._move_faults(ax, ax.n_moves)
        cf = next((f for f in fl if f["kind"] == "cmd_fail"), None)
        if cf is not None:
            self._fired(cf, moving=bool(ax.pieces))
            rc = int(cf.get("rc", FMC_TIMEOUT_ERROR))
            if cf.get("executed"):
                _rc, t_end = self._start_motion(fn, ax, e, "abs", int(target), int(pps), acc, dec)
                self._schedule_move_faults(fl, self.now, t_end)
            e["rc"] = rc
            return rc
        rc, t_end = self._start_motion(fn, ax, e, "abs", int(target), int(pps), acc, dec)
        if rc == FMM_OK:
            self._schedule_move_faults(fl, self.now, t_end)
        e["rc"] = rc
        return rc

    def FAS_MoveVelocityEx(self, bd, pps, direction, opt):
        fn = "FAS_MoveVelocityEx"
        ax = self._enter(fn, bd)
        acc = (opt.wCustomAccDecTime if getattr(opt, "BIT_USE_CUSTOMACCDEC", 0)
               else (ax.params.get(8) if ax else None))
        e = self._rec(fn, ax, bd, {"pps": int(pps), "dir": int(direction), "accel_ms": acc, "decel_ms": acc})
        rc = self._check(fn, ax, bd)
        if rc is not None:
            e["rc"] = rc
            return rc
        ax.n_moves += 1
        e["args"]["move_no"] = ax.n_moves
        fl = self._move_faults(ax, ax.n_moves)
        cf = next((f for f in fl if f["kind"] == "cmd_fail"), None)
        if cf is not None:
            self._fired(cf, moving=bool(ax.pieces))
            rc = int(cf.get("rc", FMC_TIMEOUT_ERROR))
            if cf.get("executed"):
                _rc, t_end = self._start_motion(fn, ax, e, "vel", None, int(pps), acc, acc, direction)
                self._schedule_move_faults(fl, self.now, t_end)
            e["rc"] = rc
            return rc
        rc, t_end = self._start_motion(fn, ax, e, "vel", None, int(pps), acc, acc, direction)
        if rc == FMM_OK:
            self._schedule_move_faults(fl, self.now, t_end)
        e["rc"] = rc
        return rc

    def _start_origin(self, fn, ax):
        """원점 복귀(method 0) 시작. 반환: (rc, 예정 끝 시각)."""
        now = self.now
        self._check_dir(fn, ax)
        method = int(ax.params.get(17, 0))
        if method != 0:
            self.violations.append(f"{now:.3f} {fn} {ax.name}: unsupported origin method #17={method}")
            return FMP_RUNFAIL, now
        speed = int(ax.params.get(14, 5000))
        search = int(ax.params.get(15, 1000))
        acc = int(ax.params.get(16, 50))
        direction = int(ax.params.get(18, 0))
        if speed <= 0 or search <= 0:
            return FMP_RUNFAIL, now
        if ax.alarm or not ax.servo_is_on(now):
            self.rejected.append(f"{now:.3f} {fn} {ax.name}: " + ("alarm" if ax.alarm else "servo off"))
            return FMP_RUNFAIL, now
        if ax.pieces:
            self.violations.append(f"{now:.3f} {fn} {ax.name}: new move while still moving")
            return FMP_RUNFAIL, now
        max_pps = ax.params.get(1, INF)
        if speed > max_pps:
            self.violations.append(f"{now:.3f} {fn} {ax.name}: #14 {speed} pps > #1 {max_pps}")
            speed = max_pps
        if search > max_pps:
            self.violations.append(f"{now:.3f} {fn} {ax.name}: #15 {search} pps > #1 {max_pps}")
            search = max_pps

        s = 1 if direction == 0 else -1                 # #18: 0 = CW(+), 1 = CCW(-)
        cmd = int(round(ax.pos))
        act = cmd + ax.offset
        zone = ax.origin_zone
        if zone is not None:
            lo, hi = zone
            e = hi if s < 0 else lo
            if (s < 0 and act > hi) or (s > 0 and act < lo):
                case = "A"
            elif lo <= act <= hi:
                case = "B"
            else:
                case = "C"
        else:
            e = None
            case = "C"

        target = int(e) if case in ("A", "B") else None
        rec = {"axis": ax.name, "kind": "org", "move_no": ax.n_moves, "t0": now, "t1": None,
               "from": act, "from_u": ax.u(act), "target": target,
               "target_u": ax.u(target) if target is not None else None,
               "to": None, "to_u": None, "pps": speed if case != "B" else search,
               "accel_ms": acc, "decel_ms": acc, "peak_pps": 0.0, "end": None, "stop_requested": False}
        self.motions.append(rec)
        ax.origin_ok = ax.org_reversed = False
        ax.org_plan = (speed, acc)
        ax.emg = ax.slowstop = False
        ax.inpos_ok = True
        ax.stop_reason = None

        if case == "A":
            if (s > 0 and act >= ax.pos_trip) or (s < 0 and act <= ax.neg_trip):
                rec.update(t1=now, end="limit_pressed", to=act, to_u=ax.u(act))
                return FMM_OK, now
            ax.rec = rec
            ax.org_active = True
            return FMM_OK, ax.plan_origin_approach(now, e, s, speed, search, acc)
        if case == "B":
            s_b = (e > ax.pos) - (e < ax.pos)
            if (s_b > 0 and act >= ax.pos_trip) or (s_b < 0 and act <= ax.neg_trip):
                rec.update(t1=now, end="limit_pressed", to=act, to_u=ax.u(act))
                return FMM_OK, now
            ax.rec = rec
            ax.org_active = True
            ax.target = int(e)
            if s_b == 0:
                ax._end_motion("done")
                return FMM_OK, now
            return FMM_OK, ax.plan_abs(now, e, search, acc, acc)
        if (s > 0 and act >= ax.pos_trip) or (s < 0 and act <= ax.neg_trip):
            rec.update(t1=now, end="limit_pressed", to=act, to_u=ax.u(act))
            return FMM_OK, now
        ax.rec = rec
        ax.org_active = True
        return FMM_OK, ax.plan_vel(now, speed, 1 if s > 0 else 0, acc)

    def FAS_MoveOriginSingleAxis(self, bd):
        fn = "FAS_MoveOriginSingleAxis"
        ax = self._enter(fn, bd)
        args = {}
        if ax is not None:
            args = {"pps": int(ax.params.get(14, 5000)), "search_pps": int(ax.params.get(15, 1000)),
                    "accel_ms": int(ax.params.get(16, 50)), "method": int(ax.params.get(17, 0)),
                    "dir": int(ax.params.get(18, 0)), "pos_set": int(ax.params.get(20, 0))}
        e = self._rec(fn, ax, bd, args)
        rc = self._check(fn, ax, bd)
        if rc is not None:
            e["rc"] = rc
            return rc
        ax.n_moves += 1
        e["args"]["move_no"] = ax.n_moves
        fl = self._move_faults(ax, ax.n_moves)
        cf = next((f for f in fl if f["kind"] == "cmd_fail"), None)
        if cf is not None:
            self._fired(cf, moving=bool(ax.pieces))
            rc = int(cf.get("rc", FMC_TIMEOUT_ERROR))
            if cf.get("executed"):
                _rc, t_end = self._start_origin(fn, ax)
                self._schedule_move_faults(fl, self.now, t_end)
            e["rc"] = rc
            return rc
        rc, t_end = self._start_origin(fn, ax)
        if rc == FMM_OK:
            self._schedule_move_faults(fl, self.now, t_end)
        e["rc"] = rc
        return rc

    FAKE_NAMES = ("FAS_Connect", "FAS_ConnectTCP", "FAS_Close", "FAS_IsSlaveExist", "FAS_GetParameter",
                  "FAS_SetParameter", "FAS_GetAllStatus", "FAS_GetAxisStatus", "FAS_GetCommandPos",
                  "FAS_GetActualPos", "FAS_ServoAlarmReset", "FAS_ServoEnable", "FAS_MoveStop",
                  "FAS_EmergencyStop", "FAS_MoveSingleAxisAbsPosEx", "FAS_MoveVelocityEx",
                  "FAS_MoveOriginSingleAxis")

    def fakes(self) -> dict:
        out = {}
        for name in self.FAKE_NAMES:
            impl = getattr(self, name)

            def f(*args, _impl=impl):
                return _impl(*args)
            f.__name__ = f.__qualname__ = name
            setattr(f, FAKE_TAG, "fake")
            out[name] = f
        return out

    # ---------- 모듈 붙이기 ----------
    def _set(self, mod, name, val):
        self._patched.append((mod, name, getattr(mod, name)))
        setattr(mod, name, val)

    def attach(self, mod, set_fakes=False):
        """mod 의 FAS_* 를 막고 (set_fakes 면 흉내 내는 이름은 가짜로), time 을 가상 시계로 바꾼다."""
        had = {n for n in vars(mod) if n.startswith("FAS_")}
        block_module(mod)
        if set_fakes or had:
            for name, f in self.fakes().items():
                if set_fakes or name in had:
                    setattr(mod, name, f)
        t = getattr(mod, "time", None)
        if t is _real_time or isinstance(t, FakeClock):
            self._set(mod, "time", self.clock)
        for name in ("sleep", "monotonic", "perf_counter"):
            if getattr(mod, name, None) is getattr(_real_time, name):
                self._set(mod, name, getattr(self.clock, name))
        return mod

    def detach(self):
        """가상 시계 등 attach 가 바꾼 것을 되돌린다. FAS_* 는 stub/가짜로 그대로 둔다 (진짜로 되돌리지 않음)."""
        for mod, name, old in reversed(self._patched):
            setattr(mod, name, old)
        self._patched.clear()

    # ---------- 시험용 조회 ----------
    def snapshot(self) -> dict:
        self._advance_axes()
        out = {}
        for ax in self._ax_list:
            st, cmd, act, _e, vel, _i, _o = ax.status(self.now)
            out[ax.name] = {"moving": bool(ax.pieces), "cmd": cmd, "act": act, "u": ax.u(act), "vel": vel,
                            "st": st, "servo": ax.servo_is_on(self.now)}
        return out

    def calls(self, fn=None, axis=None, after=None, since=None):
        return [e for e in self.log if (fn is None or e["fn"] == fn or (isinstance(fn, tuple) and e["fn"] in fn))
                and (axis is None or e["axis"] == axis)
                and (after is None or e["t"] > after) and (since is None or e["t"] >= since)]

    def moves(self, axis=None, after=None):
        return self.calls(MOVE_FNS, axis, after)

    def overlaps(self) -> list:
        """서로 다른 축의 운동 구간이 겹친 쌍."""
        out, active = [], []
        for m in sorted(self.motions, key=lambda m: m["t0"]):
            active = [a for a in active if (a["t1"] if a["t1"] is not None else INF) > m["t0"]]
            m_end = m["t1"] if m["t1"] is not None else INF
            if m_end <= m["t0"]:
                continue
            out += [(a, m) for a in active if a["axis"] != m["axis"]]
            active.append(m)
        return out

    def fault_time(self):
        return min((f["t"] for f in self.fired), default=None)

    def total_calls(self) -> int:
        return sum(v for (fn, _a), v in self.counts.items() if fn != "sleep")

    def summary(self) -> str:
        per = Counter()
        for (fn, a), v in self.counts.items():
            per[fn] += v
        lines = [f"virtual time {self.now:.3f} s, motions {len(self.motions)}, overlaps {len(self.overlaps())}, "
                 f"violations {len(self.violations)}, rejected {len(self.rejected)}, blocked {len(BLOCKED_CALLS)}",
                 "calls: " + ", ".join(f"{k}={v}" for k, v in sorted(per.items()))]
        for f in self.fired:
            lines.append(f"fault {f['kind']} {f.get('axis')} at {f['t']:.3f} s")
        return "\n".join(lines)


# ------------------------------------------------------------------ 설치
def install(mc, extra_modules=(), start_mm=None, faults=None, **kw) -> Sim:
    """진짜 FAS_* 를 모두 막은 다음 가짜 드라이브를 mc 에 넣는다.

    1) mc 의 FAS_* 전부와 EziMOTIONPlusE_dll 을 stub 으로 (그다음 sys.modules 의 다른 모듈도).
    2) Sim 을 만들고 mc 에 흉내 내는 FAS 함수를 넣는다
       (연결·상태·서보·정지·위치/속도 이동·원점 복귀(method 0)·파라미터 읽기/RAM 쓰기. FAS_SaveAllParameters 는 stub 유지).
    3) mc 와 extra_modules 의 time 을 가상 시계로.
    4) mc·extra_modules 에 가짜/stub 이 아닌 FAS_* 가 남았으면 RuntimeError.
    kw: limits_file, seed, follow_err, lag_s, call_latency_s, inpos_delay_s, servo_on_delay_s, stop_decel_ms,
        params={축: {번호: 값}} (초기 ROM), origin_ok, log_status, servo_on_jump={축: pulse},
        limit_sets_emgstop, shift_pulse={축: pulse}
    """
    block_everywhere(first=mc)
    sim = Sim(mc, start_mm=start_mm, faults=faults, **kw)
    for name, f in sim.fakes().items():
        setattr(mc, name, f)
    sim.attach(mc)
    for m in extra_modules:
        sim.attach(m)
    bad = check_blocked([mc, *extra_modules])
    if bad:
        raise RuntimeError(f"fake_drive: real FAS names left: {bad}")
    return sim


# ------------------------------------------------------------------ 가짜 VNA (선택)
class FakeVna(types.ModuleType):
    """02 의 vna 모듈 자리에 넣는 가짜 VNA (NAME, VnaError, check_settings, Vna, print_info).
    스윕마다 가상 시계를 sweep_s 만큼 진행하고 sweeps 에 (시작, 끝, 시작 때 축 상태) 를 남긴다.
    fail_at_sweep=n 이면 n 번째 스윕에서 VnaError."""

    def __init__(self, sim, sweep_s=0.05, n_freq=11, params=("S11", "S12", "S21", "S22"), fail_at_sweep=None, problems=(), if_bw_hz=1000.0):
        super().__init__("fake_vna")
        self.NAME = "Fake VNA"
        self.VnaError = type("VnaError", (Exception,), {})
        self._sim, self.sweep_s, self.n_freq, self.params = sim, sweep_s, n_freq, tuple(params)
        self.fail_at_sweep, self.problems, self.if_bw_hz = fail_at_sweep, list(problems), if_bw_hz
        self.sweeps, self.opened, self.closed = [], 0, 0

    def check_settings(self):
        return list(self.problems)

    def Vna(self):
        return _FakeVnaInstr(self)

    def print_info(self, info):
        print(f"  장비: {info['idn']}, S-파라미터 {', '.join(info['params'])}, {info['n_freq']} 점, 스윕 {info['sweep_time_s']} s")


class _FakeVnaInstr:
    def __init__(self, mod):
        self.m = mod
        self.info = None

    def open(self):
        import numpy as np
        m = self.m
        m.opened += 1
        freqs = np.linspace(26.5e9, 40e9, m.n_freq)
        self.info = {"resource": "FAKE", "idn": "Fake,VNA,0,0", "channel": 1,
                     "params": list(m.params), "n_freq": m.n_freq,
                     "freq_start_hz": float(freqs[0]), "freq_stop_hz": float(freqs[-1]), "if_bw_hz": m.if_bw_hz,
                     "power_dbm": -10.0, "sweep_time_s": m.sweep_s, "sweep_count": 1, "timeout_ms": 10000,
                     "display_off": True, "freq_hz": freqs}
        return self.info

    def sweep(self):
        import numpy as np
        m, sim = self.m, self.m._sim
        if self.info is None:
            raise m.VnaError("open() 전에 sweep()")
        n = len(m.sweeps) + 1
        t0, snap = sim.now, sim.snapshot()
        sim._sleep(m.sweep_s)
        m.sweeps.append((t0, sim.now, snap))
        if m.fail_at_sweep == n:
            raise m.VnaError(f"fake sweep error at sweep {n}")
        return np.full((len(m.params), m.n_freq), complex(n, -n), dtype=np.complex128)

    def close(self):
        self.m.closed += 1
