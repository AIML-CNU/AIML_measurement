# -*- coding: utf-8 -*-
# 99_xy_scan_test 를 fake_drive 로 시험한다 (모터에 연결하지 않음). test_motion 의 run_session 을 쓴다.
# 실행 (01_PNF 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_99.py
import sys, os, importlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_motion as tm
import fake_drive as fd

check, run_session, check_abort, common_ok = tm.check, tm.run_session, tm.check_abort, tm.common_ok
M = "99_xy_scan_test"

mc = importlib.import_module("00_motion_common_pnf")
fd.install(mc)                                   # 진짜 FAS 를 먼저 막은 뒤 불러온다
t99 = importlib.import_module(M)
scan = t99.scan
frames, plan, cfg = tm.plan_for(scan, {})       # 가짜 기계에서 범위 탐색 뒤의 02 격자
# 시험은 이 설정으로 돈다 (파일 맨 위 설정을 바꿔도 시험 결과가 흔들리지 않게). 파일 설정 그대로는 맨 끝에서 돌린다.
BASE = {"TEST_N": 5, "TEST_STEP_MM": None, "DRY_RUN": False}
FILE_SETTINGS = {k: getattr(t99, k) for k in BASE}
for k, v in BASE.items():
    setattr(t99, k, v)
test, e = t99.build_test(plan)
for k, v in FILE_SETTINGS.items():
    setattr(t99, k, v)
assert not e
pp = mc.mm_to_pulse
SLOW, FAST, TRAVEL, STEP, ZSPD = (pp(v) for v in (scan.SLOW_MM_S, scan.FAST_MM_S, scan.TRAVEL_MM_S,
                                                   scan.STEP_SPEED_MM_S, scan.Z_SPEED_MM_S))
Z_SAFE = pp(scan.Z_SAFE_MM)
PARK = {"x": pp(scan.PARK_MM["x"]), "y": pp(scan.PARK_MM["y"]), "z": Z_SAFE}
STROKE = {a: frames[a]["stroke"] for a in "xyz"}


def grid_lines(out):
    return sum(1 for ln in out.splitlines()
               if ln.strip()[:1].isdigit() and "µm" in ln and ln.rstrip().endswith(" s"))


def run_moves(sim):
    """이번 실행의 이동 명령 (로그)."""
    return [m for m in sim.moves() if m["t"] >= sim.t_start]


def run_mots(sim):
    return [m for m in sim.motions if m["t0"] >= sim.t_start]


def after_search(sim):
    """이번 실행에서 범위 탐색(원점·리미트 탐색) 뒤의 위치 이동. 속도만으로는 못 가른다
    (TRAVEL = FAST = 20 mm/s, STEP = Z_SPEED = 5 mm/s)."""
    mv = run_moves(sim)
    t_s = max((m["t"] for m in mv if tm.kind_of(m) != "abs"), default=-1.0)
    return [m for m in mv if m["t"] > t_s]


def tgt(m):
    return m["axis"], m["args"]["target_u"]


def overlap_bad(sim):
    """겹친 운동 쌍 중 z 가 낀 것, 작은 격자 이동(STEP 속도)이 낀 것. (나쁜 쌍, 전체 쌍 수)"""
    ov = [(a, b) for a, b in sim.overlaps() if a["t0"] >= sim.t_start and b["t0"] >= sim.t_start]
    bad = [(a["axis"], b["axis"], round(a["t0"], 2)) for a, b in ov
           if "z" in (a["axis"], b["axis"]) or STEP in (a["pps"], b["pps"])]
    return bad, len(ov)


def check_search(name, sim):
    """범위 탐색 순서·속도·끝 위치 (fresh sim, 원점 검색이 한 번에 찾는 시작 위치)."""
    mv = run_moves(sim)
    kinds = [(m["axis"], tm.kind_of(m)) for m in mv]
    check(f"{name}: z org, z -LIMIT, z Z_SAFE, x+y org, x -LIMIT + y +LIMIT, fast leg, x +LIMIT + y -LIMIT, "
          f"x+y small grid first point, z Z_POS", kinds[:len(tm.STD_HEAD)] == tm.STD_HEAD, kinds[:len(tm.STD_HEAD)])
    vel = [m for m in run_mots(sim) if m["kind"] == "vel"]
    ends = [(m["axis"], m["to_u"]) for m in vel]
    check(f"{name}: limit searches at SLOW 2 mm/s, each ended at the real limit (z -, x -, y +, x +, y -)",
          all(m["end"] == "limit" and m["pps"] == SLOW for m in vel)
          and ends == [("z", 0), ("x", 0), ("y", STROKE["y"]), ("x", STROKE["x"]), ("y", 0)], ends)
    fl = [m for m in mv[7:9]]
    check(f"{name}: fast leg x+y at 20 mm/s, accel = decel = 300 ms",
          all(m["args"]["pps"] == FAST and m["args"]["accel_ms"] == m["args"]["decel_ms"] == scan.FAST_ACCDEC_MS
              for m in fl), [m["args"] for m in fl])
    check(f"{name}: origin searches set the origin on x, y, z; range record written",
          all(sim.axes[a].origin_ok for a in "xyz") and os.path.exists(sim.range_file))


def check_grid(name, sim):
    """작은 격자 첫 점 -> z 스캔 위치 -> 24 걸음 -> 대기 위치 (02 와 같은 순서)."""
    mv = after_search(sim)
    zi = [i for i, m in enumerate(mv) if m["axis"] == "z" and m["args"]["target_u"] == plan["z_u"]]
    gi = [i for i, m in enumerate(mv) if m["axis"] in "xy" and m["args"]["pps"] == STEP]
    fi = [i for i, m in enumerate(mv) if m["args"]["pps"] == TRAVEL]
    check(f"{name}: z to Z_POS (as in 02) after the small grid first point, before the first grid step; "
          f"AUT warning printed", len(zi) == 1 and fi[1] < zi[0] < gi[0]
          and "AUT 와의 거리를 먼저 확인하세요" in out_of[name], (zi, fi[:2], gi[:1]))
    first = [m for m in mv if m["args"]["pps"] == TRAVEL][:2]
    check(f"{name}: small grid first point reached with x+y together at TRAVEL 20 mm/s, 300 ms",
          [tgt(m) for m in first] == [("x", test["path"][0]["u"]["x"]), ("y", test["path"][0]["u"]["y"])]
          and all(m["args"]["accel_ms"] == scan.TRAVEL_ACCDEC_MS for m in first), [tgt(m) for m in first])
    grid = [m for m in mv if m["axis"] in "xy" and m["args"]["pps"] == STEP]
    pos, steps = dict(test["path"][0]["u"]), []
    for m in grid:
        a, u = tgt(m)
        steps.append(abs(u - pos[a]))
        pos[a] = u
    want = [("x" if p["iy"] == q["iy"] else "y", q["u"]["x" if p["iy"] == q["iy"] else "y"])
            for p, q in zip(test["path"], test["path"][1:])]
    check(f"{name}: 24 grid moves of 3.7 mm (7400 pulse) along the zigzag at STEP 5 mm/s, 100 ms",
          steps == [7400] * 24 and [tgt(m) for m in grid] == want
          and all(m["args"]["accel_ms"] == m["args"]["decel_ms"] == scan.ACCDEC_MS for m in grid), steps)
    zt = [m["args"]["target_u"] for m in run_moves(sim) if m["axis"] == "z" and m["args"].get("pps") == ZSPD]
    want_z = [Z_SAFE, plan["z_u"], Z_SAFE]
    check(f"{name}: z position moves = {[scan.mm(v) for v in want_z]} mm at Z_SPEED 5 mm/s", zt == want_z, zt)
    bad, _n = overlap_bad(sim)
    check(f"{name}: z never moves with x/y, grid steps one axis at a time", not bad, bad[:2])
    margin = pp(scan.MARGIN_MM)
    check(f"{name}: every target outside the range search inside [MARGIN, stroke - MARGIN]",
          all(margin <= m["args"]["target_u"] <= STROKE[m["axis"]] - margin for m in mv))
    tail = [tgt(m) for m in mv[-3:]]
    snap = sim.snapshot()
    zl = [m for m in run_mots(sim) if m["axis"] == "z"][-1]
    check(f"{name}: ends with z to Z_SAFE, then x+y to PARK (z finished first); all three there",
          tail == [("z", PARK["z"]), ("x", PARK["x"]), ("y", PARK["y"])] and zl["t1"] < mv[-2]["t"]
          and all(abs(snap[a]["u"] - PARK[a]) <= 50 and not snap[a]["moving"] for a in "xyz"),
          (tail, {a: snap[a]["u"] for a in "xyz"}))
    check(f"{name}: 25 grid lines printed, FAS_Close x y z",
          grid_lines(out_of[name]) == 25
          and sorted(e["axis"] for e in sim.calls("FAS_Close", since=sim.t_start)) == ["x", "y", "z"])


out_of = {}

# ---------- 1. 전원을 켠 뒤 첫 실행: 범위 탐색 -> 5x5 ----------
N1 = "first run (no record)"
sim, out_of[N1] = run_session(M, dict(BASE))
out = out_of[N1]
common_ok(N1, sim)
check(f"{N1}: finished and report printed, reason '범위 기록 없음'",
      "=== 이동 시험 완료 ===" in out and "=== 결과 ===" in out and "02 전체 스캔 15625 점의 이동 시간 환산" in out
      and "범위 탐색을 합니다 (범위 기록 없음)" in out, out[-1500:])
check_search(N1, sim)
check_grid(N1, sim)
print("---- first run output tail ----")
print("\n".join(out.splitlines()[-14:]))

# ---------- 2. 같은 전원 상태로 다시: 범위 기록 사용 ----------
N2 = "rerun (record used)"
sim, out_of[N2] = run_session(M, dict(BASE), sim=sim)
out = out_of[N2]
common_ok(N2, sim)
mv = run_moves(sim)
check(f"{N2}: '범위 기록 사용', no origin/limit search, no parameter write, first move z to Z_SAFE, finished",
      "범위 기록 사용" in out and all(tm.kind_of(m) == "abs" for m in mv)
      and not sim.calls("FAS_SetParameter", since=sim.t_start)
      and tgt(mv[0]) == ("z", Z_SAFE) and "=== 이동 시험 완료 ===" in out, [tgt(m) for m in mv[:2]])
check_grid(N2, sim)

# ---------- 3. 전원을 껐다 켬: 다시 범위 탐색 ----------
sim.power_cycle()
N3 = "after power cycle"
sim, out_of[N3] = run_session(M, dict(BASE), sim=sim)
out = out_of[N3]
common_ok(N3, sim)
check(f"{N3}: range search again (origin-done flag off), finished",
      "원점 완료가 꺼져 있음" in out and any(tm.kind_of(m) == "org" for m in run_moves(sim))
      and "=== 이동 시험 완료 ===" in out and all(sim.axes[a].origin_ok for a in "xyz"), out[-800:])
check_grid(N3, sim)

# ---------- 4. z 가 AUT 쪽(60 mm)에서 시작, 전원을 다른 위치에서 켬 ----------
N4 = "z starts at 60 mm, coordinates shifted"
sim, out_of[N4] = run_session(M, dict(BASE), start_mm={"z": 60.0},
                              shift_pulse={"x": 55555, "y": -77777, "z": -33333})
out = out_of[N4]
common_ok(N4, sim)
check_search(N4, sim)
mots = run_mots(sim)
first_xy = min(m["t0"] for m in mots if m["axis"] in "xy")
zb = [m for m in mots if m["axis"] == "z" and m["t0"] < first_xy]
check(f"{N4}: z's origin search and -LIMIT search went away from the AUT and finished before any x/y motion; "
      f"z never went past its start",
      zb[0]["kind"] == "org" and all(m["to_u"] < m["from_u"] for m in zb[:2])
      and all(m["t1"] <= first_xy for m in zb) and max(m["to_u"] for m in mots if m["axis"] == "z") <= pp(60.0),
      [(m["kind"], m["from_u"], m["to_u"]) for m in zb])
check(f"{N4}: finished, all grid errors inside POS_TOL", "=== 이동 시험 완료 ===" in out, out[-800:])
check_grid(N4, sim)

# ---------- 5. 02 와 같은 동작인지: 같은 격자를 주면 FAS 호출이 모두 같아야 한다 ----------
SAME_STEP = 30.0
same_n = tm.plan_for(scan, {"STEP_MM": SAME_STEP})[1]["n"]


def commands(sim):
    """이번 실행에서 부른 FAS 함수 전부 (시각, 함수, 축, 인수, 결과). 상태 읽기도 들어 있다."""
    return [(round(e["t"] - sim.t_start, 6), e["fn"], e["axis"], e["args"], e["rc"])
            for e in sim.calls(since=sim.t_start) if e["fn"] != "sleep"]


sim2 = sim9 = None
for case in ("first run (range search)", "rerun (record used)", "after power cycle"):
    if case == "after power cycle":
        sim2.power_cycle()
        sim9.power_cycle()
    sim2, out2 = run_session("02_xy_scan", {"USE_VNA": False, "STEP_MM": SAME_STEP}, sim=sim2)
    sim9, out9 = run_session(M, {**BASE, "TEST_N": same_n, "TEST_STEP_MM": SAME_STEP}, sim=sim9)
    c2, c9 = commands(sim2), commands(sim9)
    diff = next(((i, a, b) for i, (a, b) in enumerate(zip(c2, c9)) if a != b), None)
    check(f"same as 02, {case}: both finished", "=== 스캔 완료" in out2 and "=== 이동 시험 완료 ===" in out9
          and sim2.session_exc is None and sim9.session_exc is None, (out2[-300:], out9[-300:]))
    check(f"same as 02, {case}: every FAS call (time, axis, values) is identical in 99 and in 02 without VNA "
          f"({same_n} x {same_n}, {len(run_moves(sim2))} moves)",
          c2 == c9 and len(run_moves(sim9)) >= same_n * same_n, (len(c2), len(c9), diff))

# ---------- 6. 고장 ----------
# x 이동: 1 원점 검색, 2 -LIMIT, 3 고속 구간, 4 +LIMIT, 5 작은 격자 첫 점, 6 첫 격자 이동
# y 이동: 1 원점 검색, 2 +LIMIT, 3 고속 구간, 4 -LIMIT, 5 첫 점, 6 첫 줄 바꿈
sim, out = run_session(M, dict(BASE), faults=[{"kind": "pos_error", "axis": "x", "at_move": 6, "pulses": 300}])
check_abort("x lands 0.15 mm off at its first grid step", sim, out)
check("pos_error: partial report printed (point 0 checked)", "=== 지금까지 결과" in out, out[-800:])

sim, out = run_session(M, dict(BASE), faults=[{"kind": "interrupt", "move_axis": "x", "at_move": 1, "frac": 0.2}])
check_abort("Ctrl+C while x and y origin-search together", sim, out, "Ctrl+C")
check("Ctrl+C while searching: no report (nothing checked yet), no range record",
      "지금까지 결과" not in out and not os.path.exists(sim.range_file), out[-500:])

sim, out = run_session(M, dict(BASE), faults=[{"kind": "alarm", "axis": "y", "at_move": 6}])
check_abort("alarm on y (first row change)", sim, out, "y 알람 비트가 켜짐")

sim, out = run_session(M, dict(BASE), faults=[{"kind": "limit", "axis": "x", "at_move": 5}])
check_abort("limit on x during the small grid first-point move (x+y together)", sim, out, "x 위치 이동 중")
ym = [m for m in sim.motions if m["axis"] == "y" and m["move_no"] == 5]
check("limit on x during the first-point move: y (moving with x) was decelerated by FAS_MoveStop",
      ym and ym[0]["end"] == "movestop", ym and ym[0]["end"])

# ---------- 7. 취소·DRY_RUN·설정 오류 ----------
sim, out = run_session(M, dict(BASE), answer="n")
common_ok("answer n", sim)
check("answer n: no move, no servo on, no parameter write, Close x y z",
      not sim.moves() and not sim.calls("FAS_ServoEnable") and not sim.calls("FAS_SetParameter")
      and "취소되었습니다" in out and sorted(e["axis"] for e in sim.calls("FAS_Close")) == ["x", "y", "z"])

sim, out = run_session(M, {**BASE, "DRY_RUN": True})
check("DRY_RUN: no FAS call, no input()", sim.total_calls() == 0 and not sim.prompts and "[DRY_RUN]" in out,
      sim.summary())

sim, out = run_session(M, {**BASE, "TEST_N": 30})
check("TEST_N 30: refused before connecting", sim.total_calls() == 0 and "TEST_N 은 2 ~ 21" in out)

# ---------- 8. 99_origin_search_test (원점 검색 입회 시험) ----------
MO = "99_origin_search_test"
sim, out = run_session(M, dict(BASE))                    # 범위 기록을 만들어 둔다
had_record = os.path.exists(sim.range_file)
for ax, n_conn in (("z", 1), ("y", 1), ("x", 1)):
    sim, out = run_session(MO, {"AXIS": ax}, sim=sim)
    name = f"origin search test {ax}"
    common_ok(name, sim)
    mots = run_mots(sim)
    om = [m for m in mots if m["kind"] == "org"]
    other = {m["axis"] for m in mots} - {ax}
    calls_other = {e["axis"] for e in sim.calls(since=sim.t_start) if e["axis"] not in (None, ax)}
    check(f"{name}: finished; starts 40 / 12 mm found the origin, 3 mm stopped at the limit; only {ax} touched",
          "=== 원점 검색 시험 완료 ===" in out and [(m["end"], bool(m.get("origin_set"))) for m in om]
          == [("done", True), ("done", True), ("limit", False)] and not other and not calls_other,
          ([(m["end"], m.get("origin_set")) for m in om], other, calls_other))
    near = scan.ORG_DIR[ax]
    st = STROKE[ax]
    far_u = [m["to_u"] if near == mc.CCW else st - m["to_u"] for m in mots if m["kind"] == "abs"]
    check(f"{name}: every position move stays within 41 mm of the near end; origin searches at <= 3 mm/s",
          max(far_u) <= pp(41.0) and all(m["pps"] <= pp(scan.ORG_MM_S) for m in om), (far_u, [m["pps"] for m in om]))
    dist = [float(x) for x in __import__("re").findall(r"원점과 끝 사이 ([\d.]+) mm", out)]
    check(f"{name}: origin-to-end distance printed twice and equal within 10 µm",
          len(dist) == 2 and abs(dist[0] - dist[1]) <= 0.010 and "원점-끝 거리 차이" in out, dist)
    if ax == "z":
        check(f"{name}: 02 range record deleted at start", had_record and not os.path.exists(sim.range_file)
              and "02 의 범위 기록을 지웠습니다" in out)
sim, out = run_session(M, dict(BASE), sim=sim)
check("99 after the origin search test: range search again (record deleted), finished",
      "범위 기록 없음" in out and "=== 이동 시험 완료 ===" in out, out[-600:])
sim, out = run_session(MO, {"AXIS": "y"})                 # 전원을 켠 직후 (y 의 #25 = 0)
common_ok("origin search test y after power-on", sim)
check("origin search test y after power-on: #25 set to 1 in RAM before servo on, finished",
      [(e["axis"], e["args"]["value"]) for e in sim.calls("FAS_SetParameter") if e["args"]["no"] == 25] == [("y", 1)]
      and "=== 원점 검색 시험 완료 ===" in out, out[-800:])
sim, out = run_session(MO, {"AXIS": "y"}, wrong_dir=("y",))      # #25 를 1 로 써도 실제 회전이 반대인 y
common_ok("origin search test, y really turns the other way", sim)
ym = [m for m in sim.motions if m["axis"] == "y"]
check("origin search test, y really turns the other way: first move decelerated within 1 mm past -LIMIT, no more move",
      len(ym) == 1 and ym[0]["end"] == "movestop" and -pp(1.0) <= ym[0]["to_u"] <= 0
      and "예상과 다른 리미트" in out and not sim.calls("FAS_EmergencyStop"),
      ([(m["kind"], m["end"], m["to_u"]) for m in ym], out[-600:]))
sim, out = run_session(MO, {"DRY_RUN": True})
check("origin search test DRY_RUN: no FAS call", sim.total_calls() == 0 and "[DRY_RUN]" in out)
sim, out = run_session(MO, {"START_MM": [1.0]})
check("origin search test START_MM 1 mm refused before connecting", sim.total_calls() == 0 and "START_MM 은 2 ~ 60" in out)

# ---------- 9. 지금 파일 맨 위에 적힌 설정 그대로 ----------
print(f"[info] 99 file settings: {FILE_SETTINGS}")
if FILE_SETTINGS["DRY_RUN"]:
    print("[info] DRY_RUN = True in the file: skipped the file-settings run")
else:
    sim, out = run_session(M, {})
    common_ok("file settings", sim)
    n = FILE_SETTINGS["TEST_N"]
    grid = [m for m in after_search(sim) if m["axis"] in "xy" and m["args"]["pps"] == STEP]
    bad, _n = overlap_bad(sim)
    check(f"file settings: finished, {n} x {n} points position-checked, z never with x/y, grid one axis at a time",
          "=== 이동 시험 완료 ===" in out and grid_lines(out) == n * n and not bad, out[-1200:])
    check(f"file settings: {n * n - 1} grid moves", len(grid) == n * n - 1, len(grid))
    print("---- file settings output tail ----")
    print("\n".join(out.splitlines()[-12:]))

bad = [n for n, ok in tm.results if not ok]
print(f"\n{len(tm.results) - len(bad)}/{len(tm.results)} passed" + (f"; FAILED: {bad}" if bad else ""))
