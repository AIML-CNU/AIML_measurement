# -*- coding: utf-8 -*-
# test_stop.py : 정지 처리(Ctrl+C, 오류, 리미트에서 멈추지 않는 축)와 01_travel_range_test 를 가짜 드라이브로 시험한다 (모터에 연결하지 않음).
# 실행 (01_PNF 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_stop.py
import sys, os, io, json, signal, contextlib, importlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_motion as tm
import fake_drive as fd

check, run_session, check_abort, common_ok = tm.check, tm.run_session, tm.check_abort, tm.common_ok
mc = importlib.import_module("00_motion_common_pnf")
fd.install(mc)


# ---------- 1. stop_all 단위 시험 (진짜 신호 SIGINT 포함, 드라이브 없이 함수 바꿔치기) ----------
def unit(kind, reraise):
    calls = []
    saved = {n: getattr(mc, n) for n in ("FAS_MoveStop", "FAS_GetAxisStatus", "FAS_EmergencyStop")}
    state = {"n": 0}

    def move_stop(bd):
        calls.append(("stop", bd))
        return mc.FMM_OK

    def status(bd):
        state["n"] += 1
        if state["n"] == 1:
            if kind == "signal":
                signal.raise_signal(signal.SIGINT)     # 진짜 Ctrl+C 와 같은 신호
            else:
                raise KeyboardInterrupt
        return mc.FMM_OK, 0                            # 멈춤 (MOTIONING 꺼짐)

    mc.FAS_MoveStop, mc.FAS_GetAxisStatus = move_stop, status
    mc.FAS_EmergencyStop = lambda bd: calls.append(("estop", bd)) or mc.FMM_OK
    buf, raised, ret = io.StringIO(), False, None
    try:
        with contextlib.redirect_stdout(buf):
            ret = mc.stop_all({"x": 0, "y": 1, "z": 2}, reraise=reraise)
    except KeyboardInterrupt:
        raised = True
    finally:
        for n, v in saved.items():
            setattr(mc, n, v)
    return calls, raised, ret, buf.getvalue()


for kind in ("signal", "exception"):
    calls, raised, ret, out = unit(kind, reraise=True)
    check(f"stop_all unit ({kind}, reraise): MoveStop to x,y,z first, then KeyboardInterrupt after stopping",
          calls[:3] == [("stop", 0), ("stop", 1), ("stop", 2)] and raised and not any(c[0] == "estop" for c in calls),
          (calls, raised, out))
    calls, raised, ret, out = unit(kind, reraise=False)
    check(f"stop_all unit ({kind}, no reraise): returns True, no exception, note printed",
          ret is True and not raised and "넘어갔습니다" in out and "모터 정지 확인" in out, (calls, raised, ret, out))
check("SIGINT handler restored after stop_all", signal.getsignal(signal.SIGINT) is signal.default_int_handler)
with contextlib.redirect_stdout(io.StringIO()):
    check("stop_all({}) does nothing", mc.stop_all({}) is True)

# ---------- 2. 02·99: 첫 Ctrl+C 로 중단 -> 정지 확인 중 두 번째 Ctrl+C (x 는 감속 정지를 무시) ----------
# 속도 이동(끝을 모름 -> 가짜 드라이브가 10 초로 침) 중 3.0 s, 3.9 s 에 Ctrl+C. 두 번째는 정지 확인(5 초) 중에 들어간다.
# 01·02·99 모두 x 이동 1 = 원점 검색, 2 = -LIMIT 탐색
def double(n):
    return [{"kind": "stop_ignored", "axis": "x"},
            {"kind": "interrupt", "move_axis": "x", "at_move": n, "frac": 0.3},
            {"kind": "interrupt", "move_axis": "x", "at_move": n, "frac": 0.39}]


for mod, ov in (("02_raster_step_scan", {"USE_VNA": False, "STEP_MM": 30.0}), ("99_raster_step_scan_test", {})):
    sim, out = run_session(mod, ov, faults=double(2))
    name = f"{mod} second Ctrl+C during stop"
    check_abort(name, sim, out, "Ctrl+C", stop_attempt_only=True, kind="interrupt")
    tf = tm.fault_time(sim, "interrupt")
    check(f"{name}: both Ctrl+C fired", len(sim.fired) >= 3, sim.summary())
    check(f"{name}: x got FAS_EmergencyStop after STOP_TIMEOUT and stopped",
          bool(sim.calls("FAS_EmergencyStop", "x")) and not [m for m in sim.motions if m["t1"] is None], sim.summary())
    first3 = [e["fn"] + ":" + e["axis"] for e in sim.calls(after=tf) if e["fn"] != "sleep"][:3]
    check(f"{name}: MoveStop sent to x, y, z before any status read", sorted(first3) ==
          ["FAS_MoveStop:x", "FAS_MoveStop:y", "FAS_MoveStop:z"], first3)
    check(f"{name}: note about ignored Ctrl+C printed", "넘어갔습니다" in out, out[-600:])

# ---------- 3. 02: z 가 AUT 쪽으로 가는 중 Ctrl+C -> z 정지가 x·y 확인을 기다리지 않음 ----------
# z 이동: 1 = 원점 검색, 2 = -LIMIT 찾기 (둘 다 AUT 에서 멀어짐), 3 = Z_SAFE, 4 = Z_POS (AUT 쪽으로)
sim, out = run_session("02_raster_step_scan", {"USE_VNA": False, "STEP_MM": 30.0},
                       faults=[{"kind": "interrupt", "move_axis": "z", "at_move": 4, "frac": 0.5}])
check_abort("02 Ctrl+C during z approach", sim, out, "Ctrl+C")
tf = tm.fault_time(sim, "interrupt")
zs = sim.calls("FAS_MoveStop", "z")
first3 = [e["fn"] + ":" + e["axis"] for e in sim.calls(after=tf) if e["fn"] != "sleep"][:3]
check("02 Ctrl+C during z approach: MoveStop to x, y, z are the first three calls (z not delayed by x/y checks)",
      sorted(first3) == ["FAS_MoveStop:x", "FAS_MoveStop:y", "FAS_MoveStop:z"], (first3, [(e["t"] - tf) for e in zs]))
zm = [m for m in sim.motions if m["axis"] == "z" and m["move_no"] == 4]
check("02 Ctrl+C during z approach: the interrupted z move was the Z_SAFE -> Z_POS approach, decelerated",
      zm and zm[0]["target_u"] == mc.mm_to_pulse(50.0) and zm[0]["end"] == "movestop", zm)

# ---------- 4. 01 가동 범위 측정: 원점 검색 -> 가까운 리미트 -> 고속 -> 반대쪽 리미트 -> 원점 센서 자리 ----------
M1 = "01_travel_range_test"
pp = mc.mm_to_pulse
with open(os.path.join(tm.MOD, "axis_limits.json"), encoding="utf-8") as fh:
    REAL = {a: e["cw_end_pulse"] - e["ccw_end_pulse"] for a, e in json.load(fh).items()}     # 가짜 기계의 실제 행정
SIGN = {"x": -1, "y": 1, "z": -1}          # 원점 센서가 가까운 끝: x·z -LIMIT, y +LIMIT


def run01(name, axes="xyz", **kw):
    """01 을 끝까지 돌리고 공통으로 볼 것을 확인한다. (sim, 출력)"""
    sim, out = run_session(M1, {}, entry="main", **kw)
    common_ok(name, sim)
    mots = [m for m in sim.motions if m["t0"] >= sim.t_start]
    check(f"{name}: finished", "\n완료." in out and "[중단]" not in out and "[경고] 원점 센서" not in out, out[-900:])
    for a in axes:
        main = [m for m in mots if m["axis"] == a][-5:]
        near_u, far_u = (0, REAL[a]) if SIGN[a] < 0 else (REAL[a], 0)
        check(f"{name}: {a} moves are origin search, near limit, fast leg, far limit, back to the origin sensor",
              [(m["kind"], m["end"]) for m in main] == [("org", "done"), ("vel", "limit"), ("abs", "done"), ("vel", "limit"),
                                                        ("abs", "done")]
              and bool(main[0].get("origin_set")) and main[1]["to_u"] == near_u and main[3]["to_u"] == far_u,
              [(m["kind"], m["end"], m["to_u"]) for m in main])
        check(f"{name}: {a} speeds: origin <= 3 mm/s, limits 2 mm/s, position moves 20 mm/s; fast leg stops about 20 mm before the limit",
              [m["pps"] for m in main[1:]] == [pp(2), pp(20), pp(2), pp(20)] and main[0]["pps"] <= pp(3)
              and abs(abs(far_u - main[2]["to_u"]) - pp(20)) <= pp(0.1), [(m["pps"], m["to_u"]) for m in main])
        end = sim.snapshot()[a]
        check(f"{name}: {a} ends 3 mm from the origin sensor position toward the middle, stopped",
              abs(sim.axes[a].pos + SIGN[a] * pp(3)) <= 50 and not end["moving"], (sim.axes[a].pos, end))
    with open(sim.limits_file, encoding="utf-8") as fh:
        rec = json.load(fh)
    check(f"{name}: saved stroke equals the real one, coordinates are origin based",
          all(rec[a]["stroke_pulse"] == REAL[a] and rec[a]["coordinate_frame"] == "origin"
              and rec[a]["ccw_end_pulse"] < 0 < rec[a]["cw_end_pulse"] for a in axes),
          {a: (rec[a]["stroke_pulse"], REAL[a]) for a in axes})
    return sim, out


N = "01 first run"
sim, out = run01(N)
mots = sim.motions
check(f"{N}: x, y, z start every step together",
      all(len({m["axis"] for m in mots[i:i + 3]}) == 3 and mots[i + 2]["t0"] - mots[i]["t0"] <= 0.02 for i in range(0, 15, 3))
      and len(mots) == 15, [(m["axis"], round(m["t0"], 2)) for m in mots])
ORG = {(a, no): v for a, d in (("x", 1), ("y", 0), ("z", 1)) for no, v in ((14, 6000), (15, 1000), (16, 50), (17, 0), (18, d))}
sets = {(e["axis"], e["args"]["no"]): e["args"]["value"] for e in sim.calls("FAS_SetParameter")}
check(f"{N}: RAM writes are only y #25 = 1 and the origin search parameters #14~#18; ROM unchanged",
      sets == {("y", 25): 1, **ORG} and all(ax.rom_params[no] == v for ax in sim.axes.values()
                                            for no, v in ((14, 5000), (18, 0), (25, 0))), sets)
sim, out = run01("01 second run from where it stopped", sim=sim)
sim.power_cycle()
sim, out = run01("01 after a power cycle at the same place", sim=sim)
run01("01 starts on the limits near the origin sensors", start_mm={"x": 0.0, "y": REAL["y"] / 2000, "z": 0.0})
run01("01 starts on the far limits", start_mm={"x": REAL["x"] / 2000, "y": 0.0, "z": REAL["z"] / 2000})
sim, out = run01("01 starts between the origin sensors and the near limits", start_mm={"x": 3.0, "y": REAL["y"] / 2000 - 3.0, "z": 3.0})
check("01 starts between the origin sensors and the near limits: backed off 25 mm and searched again", "물러나 다시 찾음" in out)
run01("01 starts inside the origin sensors", start_mm={"x": 12.0, "y": REAL["y"] / 2000 - 12.0, "z": 12.0})
run01("01, drive turns back at the limit by itself", start_mm={"x": 3.0, "y": REAL["y"] / 2000 - 3.0, "z": 3.0}, org_limit_reverse=True)
argv, sys.argv = sys.argv, [M1, "x", "y"]
try:
    sim, out = run01("01 x y only", axes="xy")
finally:
    sys.argv = argv
check("01 x y only: z not touched", not [e for e in sim.calls() if e["axis"] == "z"])

sim, out = run_session(M1, {}, entry="main", limits_edit=lambda d: d["x"].update(cw_end_pulse=d["x"]["cw_end_pulse"] - 60000))
common_ok("01 x stroke 30 mm shorter than the reference", sim)
check("01 x stroke 30 mm shorter than the reference: aborted at the fast leg, all stopped, axis_limits.json not changed",
      "[중단]" in out and "제원 STROKE_PULSE_REF 보다 짧거나" in out and "저장:" not in out
      and not [m for m in sim.motions if m["t1"] is None], out[-700:])


def dead_z_sensor(data):
    data["z"]["origin_sensor_mm_from_ccw_end"] = []


# 드라이브가 -LIMIT 에서 되돌아 센서를 찾는데 z 원점 센서가 고장: z 가 AUT 쪽으로 계속 가기 전에 멈춰야 한다
for mod, entry in ((M1, "main"), ("99_raster_step_scan_test", "session")):
    sim, out = run_session(mod, {}, entry=entry, limits_edit=dead_z_sensor, org_limit_reverse=True)
    z = [m for m in sim.motions if m["axis"] == "z"]
    common_ok(f"{mod}, dead z origin sensor", sim)
    check(f"{mod}, dead z origin sensor on a drive that turns back at the limit: z stopped within "
          f"{mc.ORG_BACK_MM:g} mm (+ 1) past its start, aborted, every axis stopped",
          "[중단]" in out and "검색 반대쪽" in out and len(z) == 1 and z[0]["kind"] == "org" and z[0]["end"] == "movestop"
          and z[0]["to_u"] - z[0]["from_u"] <= pp(mc.ORG_BACK_MM + 1) and not [m for m in sim.motions if m["t1"] is None],
          ([(m["kind"], m["end"], m["from_u"], m["to_u"]) for m in z], out[-500:]))

saved, mc.ORG_MM_S = mc.ORG_MM_S, 5.0
sim, out = run_session(M1, {}, entry="main")
mc.ORG_MM_S = saved
check("01 origin search faster than 3 mm/s: refused before connecting", sim.total_calls() == 0 and "ORG_MM_S" in out, out[-400:])


def counter_reversed():
    """find_limits: 가까운 리미트로 갔는데 카운터가 반대로 바뀐 경우. (올라온 예외, 부른 이동 수)"""
    real, calls = mc.run_group, []

    def fake(title, specs, quiet=False):
        calls.append(title)
        return {a: {"s0": {"act": 0}, "end": {"act": -SIGN[a] * pp(20)}, "reason": "limit"} for a in specs}

    mc.run_group = fake
    try:
        mc.find_limits(("x", "y"), 2.0, 20.0, 20.0, 30.0, 100, 300, 300)
    except mc.MotionAbort as ex:
        return str(ex), len(calls)
    finally:
        mc.run_group = real
    return None, len(calls)


msg, n = counter_reversed()
check("find_limits: position counter moved the wrong way -> abort before the fast leg", bool(msg) and "위치 카운터" in msg and n == 1, (msg, n))

sim, out = run_session("01_travel_range_test", {}, entry="main", answer="n")
common_ok("01 answer n", sim)
check("01 answer n: no parameter write, no servo on, no move", "취소했습니다" in out and not sim.calls("FAS_SetParameter")
      and not sim.calls("FAS_ServoEnable") and not sim.moves(), out[-500:])
sim, out = run_session("01_travel_range_test", {}, entry="main", wrong_dir=("y",))
common_ok("01 y really turns the other way", sim)
ym = [m for m in sim.motions if m["axis"] == "y"]
check("01 y really turns the other way: code decelerated y within 1 mm past -LIMIT, all stopped, no more y move",
      len(ym) == 1 and ym[0]["end"] == "movestop" and -mc.mm_to_pulse(1.0) <= ym[0]["to_u"] <= 0
      and not [m for m in sim.motions if m["t1"] is None] and "예상과 다른 리미트" in out
      and not sim.calls("FAS_EmergencyStop"), ([(m["kind"], m["end"], m["to_u"]) for m in ym], out[-600:]))
sim, out = run_session("01_travel_range_test", {}, entry="main", faults=double(2))
common_ok("01 second Ctrl+C during stop", sim)
tf = tm.fault_time(sim, "interrupt")
check("01 second Ctrl+C during stop: '[Ctrl+C]' printed, x E-stopped, all stopped, Close x y z",
      "[Ctrl+C]" in out and bool(sim.calls("FAS_EmergencyStop", "x"))
      and not [m for m in sim.motions if m["t1"] is None]
      and sorted(e["axis"] for e in sim.calls("FAS_Close")) == ["x", "y", "z"], (sim.summary(), out[-800:]))
mv_after = sim.moves(after=tf)
check("01 second Ctrl+C during stop: no move after Ctrl+C", not mv_after, mv_after[:2])
st = {a: [e for e in sim.calls("FAS_MoveStop", a) if e["t"] >= tf] for a in "xyz"}
check("01 second Ctrl+C during stop: MoveStop to x, y, z", all(st.values()), {a: len(v) for a, v in st.items()})


# ---------- 5. 리미트까지 가는 이동에서 예상한 리미트가 켜졌는데 축이 멈추지 않음 (함수 바꿔치기, 가상 시계) ----------
class Clock:
    """mc.time 자리에 넣는 가상 시계. limit_s 를 넘으면 '끝나지 않음'으로 보고 TimeoutError."""

    def __init__(self, limit_s):
        self.t, self.limit_s = 0.0, limit_s

    def monotonic(self):
        return self.t

    def sleep(self, s):
        self.t += s
        if self.t > self.limit_s:
            raise TimeoutError("run_group did not finish")


def limit_run(stop_ok, estop_works=True, stop_works=True, limit_s=60.0):
    """x 를 +LIMIT 까지 보낸다 (1 초 뒤 리미트가 켜지지만 축은 계속 움직인다).
    stop_ok(n): n 번째 FAS_MoveStop 이 받아들여지는지. (끝난 모양, x 의 결과, [(시각, 명령)], 출력)"""
    lim, clk, sent = mc.S.FFLAG_HWPOSILMT, Clock(limit_s), []
    m = {"moving": False, "t0": 0.0}

    def status():
        return (mc.S.FFLAG_MOTIONING if m["moving"] else 0) | (lim if m["t0"] and clk.t - m["t0"] >= 1.0 else 0)

    def read_all(bd):
        return {"in": 0, "st": status(), "cmd": 0, "act": int(clk.t * 1000), "err": 0, "vel": 0}

    def start(*args):
        m.update(moving=True, t0=clk.t or 1e-9)
        return mc.FMM_OK

    def move_stop(bd):
        sent.append((clk.t, "stop"))
        if not stop_ok(sum(1 for _t, c in sent if c == "stop")):
            return mc.FMM_OK + 1
        m["moving"] = m["moving"] and not stop_works
        return mc.FMM_OK

    def estop(bd):
        sent.append((clk.t, "estop"))
        m["moving"] = m["moving"] and not estop_works
        return mc.FMM_OK

    new = {"time": clk, "read_all": read_all, "FAS_MoveVelocityEx": start, "FAS_MoveStop": move_stop,
           "FAS_EmergencyStop": estop, "FAS_GetAxisStatus": lambda bd: (mc.FMM_OK, status())}
    saved = {n: getattr(mc, n) for n in new}
    buf, res = io.StringIO(), {}
    try:
        for n, v in new.items():
            setattr(mc, n, v)
        with contextlib.redirect_stdout(buf):
            try:
                res = mc.run_group("unit", {"x": mc.vel_spec(mc.CW, 2.0, lim, 10 ** 6, 100)})
                how = "normal"
            except mc.MotionAbort as ex:
                res, how = ex.results, "abort"
            except TimeoutError:
                how = "never finished"
    finally:
        for n, v in saved.items():
            setattr(mc, n, v)
    return how, res.get("x", {}), sent, buf.getvalue()


def estop_time(sent):
    return next((t for t, c in sent if c == "estop"), None)


for name, kw in (("every FAS_MoveStop fails", {"stop_ok": lambda n: False}),
                 ("FAS_MoveStop accepted but ignored", {"stop_ok": lambda n: True, "stop_works": False})):
    how, x, sent, out = limit_run(**kw)
    te = estop_time(sent)
    check(f"limit on but axis keeps moving ({name}): FAS_EmergencyStop within STOP_TIMEOUT + 0.5 s of the limit",
          te is not None and sent[0][1] == "stop" and te - sent[0][0] <= mc.STOP_TIMEOUT + 0.5, (how, te, len(sent)))
    check(f"limit on but axis keeps moving ({name}): ends as an abort with reason 'estop', not a normal arrival",
          how == "abort" and x.get("reason") == "estop" and mc.REASON_TEXT.get("estop", "?") in out, (how, x.get("reason")))
how, x, sent, out = limit_run(lambda n: False, estop_works=False)
check("limit on, neither stop works: abort with reason 'no_stop', hardware E-STOP message printed",
      how == "abort" and x.get("reason") == "no_stop" and "하드웨어 E-STOP 을 누르세요" in out, (how, x.get("reason")))
how, x, sent, out = limit_run(lambda n: n >= 3)
check("limit on, FAS_MoveStop fails twice then works: resent, normal arrival, no FAS_EmergencyStop",
      how == "normal" and x["reason"] == "limit" and [c for _t, c in sent] == ["stop"] * 3, (how, sent[:5]))
how, x, sent, out = limit_run(lambda n: True)
check("limit on, first FAS_MoveStop works: normal arrival, no FAS_EmergencyStop",
      how == "normal" and x["reason"] == "limit" and [c for _t, c in sent] == ["stop"], (how, sent[:5]))


# ---------- 6. 움직이는 중 예상하지 못한 오류: 모든 이동 코드가 감속 정지를 보내고 나서 연결을 닫는다 ----------
def run_with_error(mod, ov, entry):
    """축이 움직이는 것을 50 번 읽은 뒤 상태 읽기가 RuntimeError 를 한 번 낸다."""
    orig, seen = mc.read_all, []

    def bad_read(bd):
        s = orig(bd)
        if s is not None and s["st"] & mc.S.FFLAG_MOTIONING:
            seen.append(bd)
            if len(seen) == 50:
                raise RuntimeError("unexpected error (test)")
        return s

    mc.read_all = bad_read
    try:
        return run_session(mod, ov, entry=entry)
    finally:
        mc.read_all = orig


for mod, ov, entry in (("01_travel_range_test", {}, "main"), ("02_raster_step_scan", {"USE_VNA": False, "STEP_MM": 30.0}, "session"),
                       ("99_raster_step_scan_test", {}, "session")):
    sim, out = run_with_error(mod, ov, entry)
    ends = [(m["axis"], m["end"]) for m in sim.motions]
    check(f"{mod} unexpected error while moving: the error is not hidden, no real FAS reached",
          isinstance(sim.session_exc, RuntimeError) and "unexpected error (test)" in str(sim.session_exc)
          and not fd.BLOCKED_CALLS and not sim.violations, (repr(sim.session_exc), sim.violations[:2]))
    ts = [e["t"] for e in sim.calls("FAS_MoveStop") if e["rc"] == 0 and e["args"]["moving"]]
    tc = min((e["t"] for e in sim.calls("FAS_Close")), default=None)
    check(f"{mod} unexpected error while moving: decelerated by FAS_MoveStop and stopped before FAS_Close",
          bool(ts) and tc is not None and max(ts) < tc and ends and all(e == "movestop" for _a, e in ends)
          and not sim.calls("FAS_EmergencyStop"), (ends, ts, tc))


# ---------- 7. 01·02·99 의 안전 확인: 하나라도 어긋나면 움직이지 않는다 ----------
S02 = {"USE_VNA": False, "STEP_MM": 30.0}
CODES = ((M1, {}, "main"), ("02_raster_step_scan", S02, "session"), ("99_raster_step_scan_test", {}, "session"))


@contextlib.contextmanager
def write_fails(no):
    """FAS_SetParameter 가 #no 에서만 통신 오류를 낸다 (값은 바뀌지 않음)."""
    orig = fd.Sim.FAS_SetParameter

    def set_param(self, bd, n, value):
        return 1 if n == no else orig(self, bd, n, value)       # 1 = FMM_OK 가 아닌 값

    fd.Sim.FAS_SetParameter = set_param
    try:
        yield
    finally:
        fd.Sim.FAS_SetParameter = orig


assert mc.FMM_OK != 1
BOTH = [{"kind": "limit", "axis": "z", "side": "+", "at_mm": 90.0}, {"kind": "limit", "axis": "z", "side": "-", "at_mm": 110.0}]
ALARM = [{"kind": "alarm", "axis": "x", "at_time": 0.0, "resettable": False}]
REFUSE = [  # (이름, y 입력 전에 멈추는지, 출력에 있어야 할 말, 실행 옵션, 쓰기 실패 번호)
    ("#0 is not 8 on y", True, "#0 분해능", {"params": {"y": {0: 4}}}, None),
    ("#25 is not the reference on x", True, "#25", {"params": {"x": {25: 1}}}, None),
    ("both limits on at the start on z", True, "동시에 켜져", {"faults": BOTH, "start_mm": {"z": 100.0}}, None),
    # 01 은 y 입력 뒤 알람을 리셋해 보고, 02·99 는 y 입력 전에 거부한다
    ("alarm on x that cannot be reset", None, "알람", {"faults": ALARM}, None),
    ("servo on fails on y", False, "서보 ON 실패", {"faults": [{"kind": "servo_fail", "axis": "y"}]}, None),
    ("y #25 cannot be written", False, "#25", {}, 25),
    ("origin direction #18 cannot be written", False, "#18", {}, 18),
    ("origin offset #19 is not 0 on z", False, "#19", {"params": {"z": {19: 2000}}}, None),
    ("origin position value #20 is not 0 on z", False, "#20", {"params": {"z": {20: -600000}}}, None),
    ("origin sensor logic #21 is not 0 on z", False, "#21", {"params": {"z": {21: 1}}}, None),
]
for mod, ov, entry in CODES:
    for name, before_y, text, kw, no in REFUSE:
        if before_y is None:
            before_y, text = (False, "알람 리셋 실패") if mod == M1 else (True, "알람이 켜져 있습니다")
        with write_fails(no) if no is not None else contextlib.nullcontext():
            sim, out = run_session(mod, dict(ov), entry=entry, **kw)
        ok = (not sim.moves() and "[중단]" in out and text in out and sim.session_exc is None and not sim.violations
              and sorted(e["axis"] for e in sim.calls("FAS_Close")) == ["x", "y", "z"])
        if before_y:
            ok = ok and not sim.prompts and not sim.calls("FAS_SetParameter") and not sim.calls("FAS_ServoEnable")
        check(f"{mod}, {name}: no move" + (", stopped before asking y" if before_y else ""), ok,
              (len(sim.moves()), len(sim.prompts), repr(sim.session_exc), sim.violations[:2], out[-400:]))

# ---------- 8. 원점 검색: 비상 정지까지 갔거나 두 번째도 리미트면 다시 찾지 않는다. 검색 거리 상한 ----------
for mod, ov, entry in CODES:
    # x 는 센서와 -LIMIT 사이에서 시작해 리미트에서 멈추고, 그때 함께 가던 y 가 감속 정지를 듣지 않는다
    sim, out = run_session(mod, dict(ov), entry=entry, start_mm={"x": 3.0}, faults=[{"kind": "stop_ignored", "axis": "y"}])
    te = min((e["t"] for e in sim.calls("FAS_EmergencyStop", "y")), default=None)
    check(f"{mod}, y needs an emergency stop while x stops at its limit during origin search: aborted, no move after it",
          te is not None and "[중단]" in out and mc.REASON_TEXT["group_estop"] in out and not sim.moves(after=te)
          and not [m for m in sim.motions if m["t1"] is None], (te, sim.moves(after=te or 0)[:2], out[-500:]))
    sim, out = run_session(mod, dict(ov), entry=entry, start_mm={"x": 3.0},
                           limits_edit=lambda d: d["x"].update(origin_sensor_mm_from_ccw_end=[]))
    orgs = [m for m in sim.motions if m["axis"] == "x" and m["kind"] == "org"]
    check(f"{mod}, dead x origin sensor: x searched twice at most, then aborted, every axis stopped",
          len(orgs) == 2 and "[중단]" in out and not [m for m in sim.motions if m["t1"] is None],
          ([(m["kind"], m["end"]) for m in orgs], out[-400:]))


def org_specs(call):
    """원점 검색이 run_group 에 보내는 값만 모은다 (움직이지 않음)."""
    real, got = {n: getattr(mc, n) for n in ("run_group", "back_off_limits", "set_origin_params")}, {}
    mc.run_group = lambda title, specs, quiet=False: got.update(specs)
    mc.back_off_limits, mc.set_origin_params = (lambda *a: []), (lambda *a: True)
    try:
        call()
    finally:
        for n, v in real.items():
            setattr(mc, n, v)
    return got


scan, t99 = importlib.import_module("02_raster_step_scan"), importlib.import_module("99_raster_step_scan_test")
for name, call in (("00_motion_common_pnf", lambda: mc.origin_search(("x", "y", "z"), 2.0, 10.0, 100)),
                   ("02_raster_step_scan", lambda: scan.origin_search(("x", "y", "z")))):
    got = org_specs(call)
    check(f"{name}.origin_search: at most the stroke + 10 mm toward the search side, 30 mm back",
          sorted(got) == ["x", "y", "z"] and all(sp["max_travel"] == mc.STROKE_PULSE_REF[a] + pp(10) and sp["max_back"] == pp(30)
                                                for a, sp in got.items()), got)

# ---------- 9. 정지 명령이 화면 출력보다 먼저 나간다 (출력이 막히거나 그 사이 Ctrl+C 를 또 눌러도 정지가 간다) ----------
ABORT_WORDS = ("[Ctrl+C]", "[예외]", "[중단]", "[이상]", "[실패]", "FAS_EmergencyStop")


def ordered_run(mod_name, ov, entry, press_again, **kw):
    """실행하면서 정지 명령과 중단을 알리는 출력의 순서를 적는다. press_again: 진짜 Ctrl+C 신호를 한 번 넣는다
    ("message" = 그런 출력이 처음 나올 때, "stop" = 알람이 난 뒤 y 에 정지 명령을 보낼 때).
    (sim, 출력, [("move"|"stop"|"estop", 축) 또는 ("print", 글)])"""
    import builtins
    seq, mod, pressed = [], importlib.import_module(mod_name), []

    def press(when):
        if press_again == when and not pressed:
            pressed.append(when)
            signal.raise_signal(signal.SIGINT)

    tags = {"FAS_MoveStop": "stop", "FAS_EmergencyStop": "estop", "FAS_MoveVelocityEx": "move",
            "FAS_MoveSingleAxisAbsPosEx": "move", "FAS_MoveOriginSingleAxis": "move"}
    orig = {n: getattr(fd.Sim, n) for n in tags}
    names = {bd: a for a, bd in mc.BOARD_ID.items()}

    def wrap(name, tag):
        def call(self, bd, *args):
            seq.append((tag, names[bd]))
            rc = orig[name](self, bd, *args)
            if tag == "stop" and names[bd] == "y" and any(e["kind"] == "alarm" for e in self.fired):
                press("stop")
            return rc
        return call

    def spy_print(*args, **k):
        text = " ".join(map(str, args))
        if any(w in text for w in ABORT_WORDS):
            seq.append(("print", text.strip()))
            press("message")
        builtins.print(*args, **k)

    for n, tag in tags.items():
        setattr(fd.Sim, n, wrap(n, tag))
    mod.print = mc.print = spy_print
    try:
        sim, out = run_session(mod_name, dict(ov), entry=entry, **kw)
    finally:
        del mod.print, mc.print
        for n, v in orig.items():
            setattr(fd.Sim, n, v)
    return sim, out, seq


def before_first_print(seq, tag="stop", word=""):
    """word 가 든 첫 중단 출력보다 먼저, 마지막 이동 명령 뒤에 tag 명령을 받은 축."""
    i = next((i for i, (t, v) in enumerate(seq) if t == "print" and word in v), len(seq))
    m = max((k for k, (t, _v) in enumerate(seq[:i]) if t == "move"), default=-1)
    return {v for t, v in seq[m + 1:i] if t == tag}


for mod, ov, entry in CODES:
    # x 이동 2 = 가까운 리미트 탐색, 3 = 고속 구간. 그때 함께 가는 축: 01 은 세 축, 02·99 는 x·y
    group = {"x", "y", "z"} if mod == M1 else {"x", "y"}
    press = [{"kind": "interrupt", "move_axis": "x", "at_move": 3, "frac": 0.5}]
    sim, out, seq = ordered_run(mod, ov, entry, "message", faults=press)
    check(f"{mod}, Ctrl+C in the fast leg and again at the first message: x, y, z were told to stop before any message, "
          f"all stopped, second Ctrl+C does not escape",
          before_first_print(seq) == {"x", "y", "z"} and not [m for m in sim.motions if m["t1"] is None]
          and sim.session_exc is None and sorted(e["axis"] for e in sim.calls("FAS_Close")) == ["x", "y", "z"],
          (seq[-12:], repr(sim.session_exc), [m["axis"] for m in sim.motions if m["t1"] is None]))
    for name, fault in (("alarm on x", {"kind": "alarm", "axis": "x", "at_move": 3}),
                        ("status of x cannot be read", {"kind": "comm", "axis": "x", "at_move": 2}),
                        ("move command to x fails but it moves", {"kind": "cmd_fail", "axis": "x", "at_move": 3, "executed": True})):
        sim, out, seq = ordered_run(mod, ov, entry, None, faults=[fault])
        check(f"{mod}, {name}: every moving axis was told to stop before the first message",
              before_first_print(seq) >= group and any(t == "print" for t, _v in seq)
              and not [m for m in sim.motions if m["t1"] is None], seq[-12:])
    sim, out, seq = ordered_run(mod, ov, entry, None, faults=[{"kind": "stop_ignored", "axis": "x"}] + press)
    check(f"{mod}, x ignores the slow stop: emergency stop sent before its message",
          before_first_print(seq, "estop", "FAS_EmergencyStop") == {"x"} and "FAS_EmergencyStop" in out, seq[-12:])
sim, out, seq = ordered_run(M1, {}, "main", "stop", faults=[{"kind": "alarm", "axis": "x", "at_move": 3}])
check("01 Ctrl+C while the axes are being stopped after an alarm: the alarm is still reported, all stopped",
      "[이상] x" in out and "[Ctrl+C]" in out and not [m for m in sim.motions if m["t1"] is None], (seq[-12:], out[-500:]))

# ---------- 10. 02·99 의 목표·점 확인 함수 (움직이지 않음) ----------
def unit_call(mod, fn, state=None):
    """이동 명령과 상태 읽기를 바꿔 끼우고 fn 을 부른다. (중단 이유 또는 None, 보낸 이동 수)"""
    real, sent = {n: getattr(mc, n) for n in ("run_group", "read_all_retry")}, []
    mc.run_group = lambda title, specs, quiet=False: sent.append(specs)
    mc.read_all_retry = lambda bd: state(bd) if state else {"st": mc.S.FFLAG_SERVOON, "act": 0}
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            fn()
        return None, len(sent)
    except mod.ScanAbort as ex:
        return str(ex), len(sent)
    finally:
        for n, v in real.items():
            setattr(mc, n, v)


FR = {"x": {"ccw": -39329, "stroke": REAL["x"]}, "y": {"ccw": -933245, "stroke": REAL["y"]}, "z": {"ccw": -40555, "stroke": REAL["z"]}}
AT = {a: pp(100) for a in "xyz"}
for mod in (scan, t99):
    n = mod.__name__
    for a, u, want in (("x", pp(9.9), False), ("x", pp(10), True), ("z", REAL["z"] - pp(9.9), False), ("z", REAL["z"] - pp(10), True)):
        why, k = unit_call(mod, lambda: mod.move({"frames": FR}, {a: u}, 5.0, 100, "unit"))
        check(f"{n}.move: {a} target {u / 2000:.1f} mm is {'accepted' if want else 'refused without a move command'}",
              (why is None and k == 1) if want else (bool(why) and "허용 범위 밖" in why and k == 0), (why, k))
    shifted = {**FR, "z": {"ccw": -600000, "stroke": REAL["z"]}}        # 위치 0 이 AUT 쪽 끝보다 더 앞인 좌표
    why, k = unit_call(mod, lambda: mod.park({"frames": shifted}))
    check(f"{n}.park: z position 0 beyond the AUT-side end -> refused, z not sent toward the AUT", bool(why) and k == 0, (why, k))

    def state(off=0, st=mc.S.FFLAG_SERVOON, axis="y"):
        return lambda bd: next({"st": st if a == axis else mc.S.FFLAG_SERVOON, "act": FR[a]["ccw"] + AT[a] + (off if a == axis else 0)}
                               for a in "xyz" if mc.BOARD_ID[a] == bd)

    on = mc.S.FFLAG_SERVOON
    for name, s, want in (("all on target", state(), True), ("y 0.05 mm off", state(100), True), ("y 0.06 mm off", state(-120), False),
                          ("servo off on y", state(st=0), False), ("limit on y", state(st=on | mc.S.FFLAG_HWPOSILMT), False),
                          ("alarm on y", state(st=on | mc.S.FFLAG_ERRORALL), False), ("E-stop on y", state(st=on | mc.S.FFLAG_EMGSTOP), False),
                          ("y status cannot be read", lambda bd: None if bd == mc.BOARD_ID["y"] else state()(bd), False)):
        why, _k = unit_call(mod, lambda: mod.check_point({"frames": FR}, AT), s)
        check(f"{n}.check_point: {name} -> {'passes' if want else 'aborts'}", (why is None) if want else bool(why), why)

sim, out = run_session("99_raster_step_scan_test", {"TEST_N": 21, "TEST_STEP_MM": 23.0},
                       limits_edit=lambda d: d["x"].update(cw_end_pulse=d["x"]["cw_end_pulse"] - 20000))
common_ok("99 grid does not fit the range found", sim)
tl = max((m["t0"] for m in sim.motions if m["kind"] == "vel"), default=0.0)
check("99 grid does not fit the range found (x 10 mm shorter): aborted after the range search, no move to the grid",
      "[중단]" in out and "들지 않습니다" in out and not sim.moves(after=tl + 0.1), out[-500:])

bad = [n for n, ok in tm.results if not ok]
print(f"\n{len(tm.results) - len(bad)}/{len(tm.results)} passed" + (f"; FAILED: {bad}" if bad else ""))
