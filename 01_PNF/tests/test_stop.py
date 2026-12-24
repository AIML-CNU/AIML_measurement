# -*- coding: utf-8 -*-
# 정지 처리 시험: stop_all (모든 축에 정지 먼저, 처리 중 Ctrl+C 로 끊기지 않음). 모터에 연결하지 않음.
# 실행 (01_PNF 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_stop.py
import sys, os, io, signal, contextlib, importlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_motion as tm
import fake_drive as fd

check, run_session, check_abort, common_ok = tm.check, tm.run_session, tm.check_abort, tm.common_ok
mc = importlib.import_module("00_motion_common")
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
# 02·99 의 x 이동 2 = -LIMIT 탐색 (1 은 원점 검색), 01 의 x 이동 1 = + 방향 리미트 탐색
def double(n):
    return [{"kind": "stop_ignored", "axis": "x"},
            {"kind": "interrupt", "move_axis": "x", "at_move": n, "frac": 0.3},
            {"kind": "interrupt", "move_axis": "x", "at_move": n, "frac": 0.39}]


for mod, ov in (("02_xy_scan", {"USE_VNA": False, "STEP_MM": 30.0}), ("99_xy_scan_test", {})):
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
sim, out = run_session("02_xy_scan", {"USE_VNA": False, "STEP_MM": 30.0},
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

# ---------- 4. 01 행정 측정: 정상 + 두 번째 Ctrl+C ----------
sim, out = run_session("01_travel_range_test", {}, entry="main")
common_ok("01 normal run", sim)
check("01 normal run: finished, axis_limits saved (scratch copy)", "완료" in out and "[중단]" not in out, out[-1500:])
check("01 normal run: the only parameter write is y #25 = 1 (RAM)",
      [(e["axis"], e["args"]["no"], e["args"]["value"]) for e in sim.calls("FAS_SetParameter")] == [("y", 25, 1)]
      and sim.axes["y"].rom_params[25] == 0)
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
sim, out = run_session("01_travel_range_test", {}, entry="main", faults=double(1))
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

bad = [n for n, ok in tm.results if not ok]
print(f"\n{len(tm.results) - len(bad)}/{len(tm.results)} passed" + (f"; FAILED: {bad}" if bad else ""))
