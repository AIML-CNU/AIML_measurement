# -*- coding: utf-8 -*-
r"""test_motion.py : fake_drive 로 02_xy_scan 을 하드웨어 없이 시험한다 (모터·VNA 에 연결하지 않음).

실행 (01_PNF 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_motion.py [--full]
  --full 이면 실제 3.7 mm 격자(15625 점)도 가상 시간으로 끝까지 돌린다.

run_session(module_name, overrides, answer="y", faults=None, start_mm=None, sim=None, ...) -> (sim, output_text)
  - 00_motion_common_pnf 을 import -> fake_drive.install (진짜 FAS_* 를 먼저 막음) -> module_name 을 import_module
  - 01_PNF 폴더의 제어 코드 모듈 모두에 FAS 막기·가상 시계를 붙이고, FAS_* 가 가짜/stub 뿐인지 확인한 뒤에만 실행
  - axis_limits.json(가짜 기계 모델, 01 이 씀)은 임시 폴더의 복사본, LOG_DIR 과 02 의 RANGE_FILE 은 임시 폴더 아래
    (프로젝트 폴더에 쓰지 않음)
  - sim 을 주면 그 가짜 드라이브(위치·원점 완료·RAM 파라미터)와 범위 기록(sim.range_file)을 그대로 이어 쓴다
    (드라이브 전원을 끄지 않고 다시 실행한 것과 같음. 고장의 at_move 는 누적 번호). sim.power_cycle() 로 전원을 껐다 켠다.
  - overrides 는 그 모듈의 설정 이름만 (없는 이름이면 AttributeError). 끝나면 모두 되돌린다.
"""
import sys
import os
import io
import re
import csv
import glob
import json
import time
import types
import tempfile
import importlib
import contextlib
import traceback
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
MOD = os.path.dirname(HERE)
COMMON = os.path.join(os.path.dirname(os.path.dirname(HERE)), "00_Common")     # 00_motion_common_pnf, 00_zna_common, fastech
RUNS = os.path.join(tempfile.gettempdir(), "pnf_fake_runs")     # 시험 실행 기록은 임시 폴더에만
for _p in (COMMON, MOD, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import fake_drive as fd     # noqa: E402
from fake_drive import fake_fastech     # noqa: E402

_MISSING = object()
FASTECH_NAMES = {"FAS_EziMOTIONPlusE", "FAS_EziMOTIONPlusE_Internal", "MOTION_DEFINE", "MOTION_EziSERVO2_DEFINE",
                 "ReturnCodes_Define"}


def _in_dir(m, d):
    f = getattr(m, "__file__", None)
    return bool(f) and os.path.normcase(os.path.dirname(os.path.abspath(f))) == os.path.normcase(d)


def project_modules():
    return [m for m in list(sys.modules.values()) if m is not None and (_in_dir(m, MOD) or _in_dir(m, COMMON))]


def fastech_modules():
    """불러온 FASTECH 래퍼 모듈. 하나라도 못 찾으면 차단 확인이 빈 목록을 보고 통과하므로 여기서 멈춘다."""
    found = [m for m in list(sys.modules.values()) if m is not None and _in_dir(m, os.path.join(COMMON, "fastech"))]
    missing = FASTECH_NAMES - {m.__name__ for m in found}
    if missing:
        raise RuntimeError(f"fastech modules not found under {COMMON}: {sorted(missing)}")
    return found


def _spy(sim, mod, orig):
    """measure_at_point 를 감싸 점마다 (점 번호, 가상 시각, 목표, 세 축 상태) 를 sim.points 에 남긴다."""
    def measure_at_point(ctx, p):
        sim.points.append({"k": p["k"], "t": sim.now, "u": dict(p["u"]), "snap": sim.snapshot(),
                           "module": mod.__name__})
        return orig(ctx, p)
    return measure_at_point


def run_session(module_name, overrides=None, answer="y", faults=None, start_mm=None, entry="session",
                vna=None, spy=True, limits_edit=None, sim=None, log_dir=None, **sim_kw):
    """module_name.session() (entry) 을 가짜 드라이브로 실행. (sim, 출력 문자열).
    vna: FakeVna 객체 또는 sim -> 객체 함수 (모듈들의 vna 자리에 넣음). limits_edit: dict 를 고치는 함수.
    sim: 앞 실행의 sim 을 이어 씀 (위 설명). sim_kw: fake_drive.Sim 옵션 (params, origin_ok, log_status, seed, ...).
    log_dir: 기록 폴더 (앞 실행의 기록에 이어 할 때 그 실행의 sim.log_dir). None 이면 새 임시 폴더.
    sim.session_exc: session 이 밖으로 낸 예외 (없으면 None). sim.log_dir: 이번 실행의 기록 폴더.
    sim.range_file: 02 의 범위 기록 자리. sim.runs: 이 sim 으로 실행한 횟수. sim.t_start: 이번 실행 시작 가상 시각."""
    os.makedirs(RUNS, exist_ok=True)
    tmp = tempfile.mkdtemp(prefix="run_", dir=RUNS)
    mc = importlib.import_module("00_motion_common_pnf")
    if sim is None:
        with open(os.path.join(MOD, "axis_limits.json"), encoding="utf-8") as f:
            data = json.load(f)
        if limits_edit:
            limits_edit(data)
        lim = os.path.join(tmp, "axis_limits.json")
        with open(lim, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        sim = fd.install(mc, start_mm=start_mm, faults=faults, limits_file=lim, **sim_kw)   # 진짜 FAS 를 먼저 막음
        sim.range_file, sim.runs = os.path.join(tmp, "scan_range.json"), 0
    else:
        if start_mm or limits_edit or sim_kw:
            raise ValueError("start_mm/limits_edit/sim options cannot be changed on a reused sim")
        for f in faults or ():          # at_move 는 그 축의 누적 이동 번호 (sim.axes[a].n_moves + k)
            f = sim._norm_fault(f)
            sim.faults.append(f)
            sim._setup_fault(f)
        sim.attach(mc)
        sim.advance(1.0)                # 실행 사이 1 초 (앞 실행의 기록과 시각이 겹치지 않게)
        sim.session_exc, sim.points, sim.prompts = None, [], []
        lim = sim.limits_file
    mod = importlib.import_module(module_name)                                          # install 뒤에만
    mods = project_modules()
    for m in mods:
        if m is not mc:
            sim.attach(m)
    bad = fd.check_blocked(mods + fastech_modules())
    if bad:
        sim.detach()
        raise RuntimeError(f"real FAS names not blocked: {bad}")
    sim.tmp, sim.log_dir = tmp, log_dir or os.path.join(tmp, "scan_logs")
    sim.runs += 1
    sim.t_start = sim.now

    patches = []

    def setp(obj, name, val):
        patches.append((obj, name, getattr(obj, name, _MISSING)))
        setattr(obj, name, val)

    for m in mods:
        if hasattr(m, "LIMITS_FILE"):
            setp(m, "LIMITS_FILE", lim)
        if hasattr(m, "LOG_DIR"):
            setp(m, "LOG_DIR", sim.log_dir)
        if hasattr(m, "RANGE_FILE"):
            setp(m, "RANGE_FILE", sim.range_file)
    for k, v in (overrides or {}).items():
        if not hasattr(mod, k):
            raise AttributeError(f"{module_name} has no setting {k}")
        setp(mod, k, v)
    sim.vna = None
    if vna is not None:
        if not isinstance(vna, types.ModuleType):
            vna = vna(sim)
        sim.vna = vna
        for m in mods:
            if isinstance(getattr(m, "vna", None), types.ModuleType):
                setp(m, "vna", vna)
    if spy:
        for m in mods:
            orig = getattr(m, "measure_at_point", None)
            if callable(orig):
                setp(m, "measure_at_point", _spy(sim, m, orig))

    buf = io.StringIO()
    try:
        with fd.answer_input(answer, sim.prompts), contextlib.redirect_stdout(buf):
            try:
                getattr(mod, entry)()
            except BaseException as ex:          # noqa: BLE001 - 시험 결과로 남김
                sim.session_exc = ex
                sim.session_tb = traceback.format_exc()
    finally:
        for obj, name, old in reversed(patches):
            if old is _MISSING:
                delattr(obj, name)
            else:
                setattr(obj, name, old)
        sim.detach()
    return sim, buf.getvalue()


# ====================================================================== 시험
results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print(("PASS " if cond else "FAIL ") + name + ("" if cond or not detail else f"   -> {detail}"))
    return bool(cond)


def real_frames(scan):
    """가짜 기계(axis_limits.json)의 실제 범위: ccw = 0 (CCW 끝에서 잰 좌표), x·y 행정 = 실제, z 행정 = 제원.
    02 가 범위 탐색 뒤 쓰는 frames 와 같은 값 (리미트 정지 위치가 곧 리미트 자리)."""
    with open(os.path.join(MOD, "axis_limits.json"), encoding="utf-8") as f:
        data = json.load(f)
    fr = {a: {"ccw": 0, "stroke": int(data[a]["cw_end_pulse"]) - int(data[a]["ccw_end_pulse"])} for a in "xy"}
    fr["z"] = {"ccw": 0, "stroke": scan.mc.STROKE_PULSE_REF["z"]}
    return fr


CFG_NAMES = ("STEP_MM", "MARGIN_MM", "Z_POS_MM", "Z_SAFE_MM", "PARK_MM", "STEP_SPEED_MM_S", "TRAVEL_MM_S",
             "TRAVEL_ACCDEC_MS", "Z_SPEED_MM_S", "POS_TOL_MM", "ACCDEC_MS", "SETTLE_S", "SLOW_MM_S", "ORG_MM_S",
             "ORG_SEARCH_MM_S", "ORG_ACCDEC_MS", "ORG_DIR", "FAST_MM_S", "FAST_ACCDEC_MS", "SLOW_ZONE_MM",
             "SEARCH_EXTRA_MM", "BACKOFF_MM", "ORG_BACK_MM", "MAX_SLOW_MM_S")


def plan_for(scan, overrides):
    """overrides 를 잠시 적용해 02 가 가짜 기계에서 쓸 frames·plan(범위 탐색 뒤)·설정값을 얻는다 (이동 없음)."""
    saved = {k: getattr(scan, k) for k in overrides}
    try:
        for k, v in overrides.items():
            setattr(scan, k, v)
        frames = real_frames(scan)
        plan, e = scan.build_plan(frames)
        cfg = {k: getattr(scan, k) for k in CFG_NAMES}
        cfg["move_time_per_point"] = scan.move_time_per_point()
    finally:
        for k, v in saved.items():
            setattr(scan, k, v)
    assert not e, e
    return frames, plan, cfg


def read_log(sim):
    csvs = glob.glob(os.path.join(sim.log_dir, "*.csv"))
    if len(csvs) != 1:
        return None, None
    with open(csvs[0], encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    with open(csvs[0][:-4] + ".json", encoding="utf-8") as f:
        meta = json.load(f)
    return rows, meta


def common_ok(name, sim):
    check(f"{name}: no real FAS reached (stubs untouched), no exception out of session",
          not fd.BLOCKED_CALLS and sim.session_exc is None,
          f"blocked={fd.BLOCKED_CALLS[:3]} exc={sim.session_exc!r} {getattr(sim, 'session_tb', '')[-600:]}")
    check(f"{name}: no protocol violations (calls before connect/after close, move while moving, ...)",
          not sim.violations, sim.violations[:3])


def kind_of(e):
    return {"FAS_MoveOriginSingleAxis": "org", "FAS_MoveVelocityEx": "vel"}.get(e["fn"], "abs")


STD_HEAD = [("z", "org"), ("z", "vel"), ("z", "abs"), ("x", "org"), ("y", "org"), ("x", "vel"), ("y", "vel"),
            ("x", "abs"), ("y", "abs"), ("x", "vel"), ("y", "vel"), ("x", "abs"), ("y", "abs"), ("z", "abs")]


def check_clean_run(name, sim, out, frames, plan, cfg, mc, search=True, std=True):
    """이번 실행(sim.t_start 뒤)이 끝까지 정상인지 본다.
    search: 범위 탐색을 했어야 함 (False = 범위 기록을 씀). std: 원점 검색을 한 번에 찾은 보통 순서
    (리미트 벗어나기·다시 찾기 없음)."""
    t0, pp = sim.t_start, mc.mm_to_pulse
    n, tol = len(plan["path"]), pp(cfg["POS_TOL_MM"])
    moves = [e for e in sim.moves() if e["t"] >= t0]
    mots = [m for m in sim.motions if m["t0"] >= t0]
    kinds = [(e["axis"], kind_of(e)) for e in moves]
    z_safe, z_u = pp(cfg["Z_SAFE_MM"]), plan["z_u"]
    park = {"x": pp(cfg["PARK_MM"]["x"]), "y": pp(cfg["PARK_MM"]["y"]), "z": z_safe}
    slow, fast, travel = pp(cfg["SLOW_MM_S"]), pp(cfg["FAST_MM_S"]), pp(cfg["TRAVEL_MM_S"])
    stroke = {a: frames[a]["stroke"] for a in "xyz"}
    ref, zone = mc.STROKE_PULSE_REF, pp(cfg["SLOW_ZONE_MM"])
    fast_t = {"x": ref["x"] - zone, "y": stroke["y"] - ref["y"] + zone}

    common_ok(name, sim)
    check(f"{name}: completed ('스캔 완료', no [중단])", "=== 스캔 완료" in out and "[중단]" not in out, out[-800:])
    pts = sim.points
    check(f"{name}: measure_at_point called once per point, in path order ({n} points)",
          [p["k"] for p in pts] == list(range(n)), f"{len(pts)} points")
    bad = []
    for p in pts:
        tg = {"x": p["u"]["x"], "y": p["u"]["y"], "z": z_u}
        for a in "xyz":
            s = p["snap"][a]
            if s["moving"] or abs(s["u"] - tg[a]) > tol or not s["servo"]:
                bad.append((p["k"], a, s["moving"], s["u"] - tg[a]))
    check(f"{name}: at every point all three axes stopped, servo on, within POS_TOL of the real target "
          f"(measured from the real -LIMIT; grid centred on the real range; z at Z_POS)", not bad, bad[:3])
    rows, meta = read_log(sim)
    check(f"{name}: csv has one row per point, errors within POS_TOL, json status done",
          rows is not None and len(rows) == n and meta["status"] == "done"
          and all(abs(float(r[c])) <= cfg["POS_TOL_MM"] * 1000 for r in rows for c in ("x_err_um", "y_err_um", "z_err_um")),
          f"rows={None if rows is None else len(rows)} status={meta and meta['status']}")
    refp = ((meta or {}).get("runs") or [{}])[-1].get("reference", {}).get("ccw_end_pulse")
    check(f"{name}: json reference = the drive position of each real -LIMIT",
          refp == {a: sim.axes[a].ccw for a in "xyz"}, (refp, {a: sim.axes[a].ccw for a in "xyz"}))

    orgs = [m for m in mots if m["kind"] == "org"]
    vel = [m for m in mots if m["kind"] == "vel"]
    if search:
        sp = sim.calls("FAS_SetParameter", since=t0)
        want = {a: {14: pp(cfg["ORG_MM_S"]), 15: pp(cfg["ORG_SEARCH_MM_S"]), 16: cfg["ORG_ACCDEC_MS"], 17: 0,
                    18: mc.ORGDIR[cfg["ORG_DIR"][a]]} for a in "xyz"}
        got = {a: {e["args"]["no"]: e["args"]["value"] for e in sp if e["axis"] == a} for a in "xyz"}
        dir_w = [(e["axis"], e["args"]["value"]) for e in sp if e["args"]["no"] == 25]
        got["y"].pop(25, None)
        check(f"{name}: origin params #14-#18 written to RAM only (x/z CCW = 1, y CW = 0, 3 / 0.5 mm/s, 50 ms)",
              got == want and all(sim.axes[a].params[k] == v for a in "xyz" for k, v in want[a].items()), got)
        check(f"{name}: #25 written at most once, only y = 1, before any move; ROM values untouched",
              dir_w in ([], [("y", 1)]) and all(e["t"] < moves[0]["t"] for e in sp if e["args"]["no"] == 25)
              and sim.axes["y"].params[25] == 1 and all(sim.axes[a].rom_params[25] == 0 for a in "xyz"), dir_w)
        last = {a: [m for m in orgs if m["axis"] == a][-1:] for a in "xyz"}
        first_xy = min(m["t0"] for m in mots if m["axis"] in "xy")
        check(f"{name}: each axis' last origin search set the origin (ORIGINRETOK on); z searched and reached "
              f"Z_SAFE before any x/y motion",
              all(last[a] and last[a][0].get("origin_set") and sim.axes[a].origin_ok for a in "xyz")
              and all(m["t1"] is not None and m["t1"] <= first_xy for m in mots if m["axis"] == "z" and m["t0"] < first_xy)
              and [m for m in mots if m["axis"] == "z" and m["t0"] < first_xy][-1]["target_u"] == z_safe,
              {a: last[a] and (last[a][0]["end"], last[a][0].get("origin_set")) for a in "xyz"})
        if std:
            check(f"{name}: order = z org, z -LIMIT, z Z_SAFE, x+y org, x -LIMIT + y +LIMIT, fast leg, x +LIMIT + "
                  f"y -LIMIT, x+y first point, z Z_POS", kinds[:len(STD_HEAD)] == STD_HEAD, kinds[:len(STD_HEAD) + 1])
        ends = [(m["axis"], m["to_u"]) for m in vel][-5:]
        check(f"{name}: limit searches at SLOW ({cfg['SLOW_MM_S']} mm/s <= 3), each ended at the real limit "
              f"(z -, x -, y +, x +, y -)",
              all(m["end"] == "limit" and m["pps"] == slow <= pp(3.0) for m in vel)
              and ends == [("z", 0), ("x", 0), ("y", stroke["y"]), ("x", stroke["x"]), ("y", 0)], ends)
        fl = [m for m in mots if m["kind"] == "abs" and m["axis"] in "xy" and m["target_u"] == fast_t[m["axis"]]]
        check(f"{name}: fast leg x to -LIMIT + (spec - {cfg['SLOW_ZONE_MM']:g} mm), y to +LIMIT - (spec - "
              f"{cfg['SLOW_ZONE_MM']:g} mm), {cfg['FAST_MM_S']:g} mm/s, {cfg['FAST_ACCDEC_MS']} ms, both arrived",
              sorted(m["axis"] for m in fl) == ["x", "y"] and all(
                  m["end"] == "done" and m["pps"] == fast and m["accel_ms"] == m["decel_ms"] == cfg["FAST_ACCDEC_MS"]
                  for m in fl), [(m["axis"], m["target_u"], m["end"]) for m in fl])
        with open(sim.range_file, encoding="utf-8") as f:
            rec = json.load(f)
        check(f"{name}: range record = real -LIMIT drive positions and real x/y strokes (z = spec)",
              rec["minus_pulse"] == {a: sim.axes[a].ccw for a in "xyz"} and rec["stroke_pulse"] == stroke, rec)
    else:
        check(f"{name}: record used: no origin search, no limit search, no parameter write; first move z to Z_SAFE",
              "범위 기록 사용" in out and not orgs and not vel and not sim.calls("FAS_SetParameter", since=t0)
              and moves[0]["axis"] == "z" and moves[0]["args"]["target_u"] == z_safe, kinds[:3])
    fast_set = [m for m in mots if m["kind"] == "abs" and m["axis"] in "xy" and m["target_u"] == fast_t[m["axis"]]]

    ov = [(a, b) for a, b in sim.overlaps() if a["t0"] >= t0 and b["t0"] >= t0]
    bad = [(a["axis"], b["axis"], a["t0"]) for a, b in ov
           if "z" in (a["axis"], b["axis"]) or pts[0]["t"] <= max(a["t0"], b["t0"]) <= pts[-1]["t"]]
    pre = [(a, b) for a, b in ov if max(a["t0"], b["t0"]) < pts[0]["t"]]
    check(f"{name}: z never moves with x/y; between points only one axis moves; x+y together before the scan",
          not bad and len(pre) >= (5 if search and std else 1), (bad[:2], len(pre)))

    ok_abs = {("z", pp(cfg["Z_SPEED_MM_S"]), cfg["ACCDEC_MS"]), ("x", slow, cfg["ACCDEC_MS"]), ("y", slow, cfg["ACCDEC_MS"]),
              ("z", slow, cfg["ACCDEC_MS"])}
    ok_abs |= {(a, pp(cfg["STEP_SPEED_MM_S"]), cfg["ACCDEC_MS"]) for a in "xy"}
    ok_abs |= {(a, travel, cfg["TRAVEL_ACCDEC_MS"]) for a in "xy"} | {(a, fast, cfg["FAST_ACCDEC_MS"]) for a in "xy"}
    bad = [m for m in mots if m["kind"] == "abs" and ((m["axis"], m["pps"], m["accel_ms"]) not in ok_abs
                                                      or m["accel_ms"] != m["decel_ms"])]
    bad += [m for m in mots if m["kind"] == "vel" and (m["pps"] != slow or m["accel_ms"] != cfg["ACCDEC_MS"])]
    bad += [m for m in mots if m["kind"] == "org" and m["pps"] > pp(cfg["MAX_SLOW_MM_S"])]
    bad += [m for m in mots if m["peak_pps"] > m["pps"] * (1 + 1e-9)]
    check(f"{name}: speeds/accel = configured values (limit-reaching moves <= 3 mm/s), peak <= commanded",
          not bad, [(m["axis"], m["kind"], m["pps"], m["accel_ms"]) for m in bad[:3]])
    margin = pp(cfg["MARGIN_MM"])
    backs = [m for m in mots if m["kind"] == "abs" and m["pps"] == slow]
    bad = [m for m in mots if m["kind"] == "abs" and m not in backs and m not in fast_set
           and not margin <= m["target_u"] <= stroke[m["axis"]] - margin]
    check(f"{name}: every position target (except limit back-offs and the fast leg) within [MARGIN, stroke - MARGIN]",
          not bad, [(m["axis"], m["target_u"]) for m in bad[:2]])
    zt = [m["target_u"] for m in mots if m["axis"] == "z" and m["kind"] == "abs" and m not in backs]
    check(f"{name}: z position moves = Z_SAFE, Z_POS, Z_SAFE (park)", zt == [z_safe, z_u, z_safe], zt)
    zmot = [m for m in mots if m["axis"] == "z"]
    z_app = [m for m in zmot if m["target_u"] == z_u][0]
    check(f"{name}: z reached Z_POS before the first point, z did not move during the scan",
          z_app["end"] == "done" and pts and z_app["t1"] < pts[0]["t"]
          and not [m for m in zmot if pts[0]["t"] <= m["t0"] <= pts[-1]["t"]])
    tail = [(e["axis"], e["args"]["target_u"]) for e in moves[-3:]]
    snap = sim.snapshot()
    check(f"{name}: after the last point z goes to Z_SAFE first, then x+y to PARK (x 25, y 10 mm); all three end there",
          tail == [("z", park["z"]), ("x", park["x"]), ("y", park["y"])] and moves[-3]["t"] > pts[-1]["t"]
          and zmot[-1]["t1"] < moves[-2]["t"] and all(abs(snap[a]["u"] - park[a]) <= 50 and not snap[a]["moving"]
                                                      for a in "xyz"), (tail, {a: snap[a]["u"] for a in "xyz"}))
    se = sim.calls("FAS_ServoEnable", since=t0)
    check(f"{name}: servo on for every axis before the first move (servo-on command only if it was off)",
          all(sim.axes[a].servo for a in "xyz") and all(e["t"] < moves[0]["t"] for e in se))
    ms = sim.calls("FAS_MoveStop", since=t0)
    check(f"{name}: no E-stop" + ("; FAS_MoveStop only to axes already stopped (extra stop after a limit)" if std else ""),
          not sim.calls("FAS_EmergencyStop", since=t0) and (not std or not any(e["args"]["moving"] for e in ms)),
          [(e["axis"], e["args"]) for e in ms if e["args"]["moving"]][:3])
    cl = sim.calls("FAS_Close", since=t0)
    check(f"{name}: FAS_Close for x, y, z", sorted(e["axis"] for e in cl) == ["x", "y", "z"])
    check(f"{name}: no move rejected by the drive", not sim.rejected, sim.rejected[:2])


def fault_time(sim, kind=None):
    """이번 실행에서 kind 의 고장이 처음 일어난 시각. kind 가 None 이면 리미트에 닿은 것(범위 탐색에서는 정상)을 빼고
    가장 이른 것."""
    t0 = getattr(sim, "t_start", 0.0)
    return min((f["t"] for f in sim.fired if f["t"] >= t0 and (f["kind"] == kind if kind else f["kind"] != "limit_hit")),
               default=None)


def check_abort(name, sim, out, text=None, tf=None, all_stopped=True, stop_attempt_only=False, kind=None):
    """kind: 이 종류의 고장 시각을 기준으로 (없으면 처음 일어난 고장)."""
    tf = fault_time(sim, kind) if tf is None else tf
    if not check(f"{name}: fault happened", tf is not None, sim.summary()):
        return
    common_ok(name, sim)
    check(f"{name}: '[중단]' printed" + (f" with '{text}'" if text else ""),
          "[중단]" in out and (text is None or text in out), out[-1200:])
    after = sim.moves(after=tf)
    check(f"{name}: no move command after the fault", not after, after[:2])
    stops = {a: [e for e in sim.calls("FAS_MoveStop", a) if e["t"] >= tf] for a in "xyz"}
    if not stop_attempt_only:
        stops = {a: [e for e in v if e["rc"] == 0] for a, v in stops.items()}
    check(f"{name}: FAS_MoveStop {'attempted' if stop_attempt_only else 'accepted'} on x, y, z after the fault",
          all(stops.values()), {a: len(v) for a, v in stops.items()})
    cl = sim.calls("FAS_Close", since=getattr(sim, "t_start", 0.0))
    check(f"{name}: FAS_Close for x, y, z", sorted(e["axis"] for e in cl) == ["x", "y", "z"])
    if all_stopped:
        mv = [m for m in sim.motions if m["t1"] is None]
        check(f"{name}: every axis stopped at the end", not mv, mv[:1])


def search_time(sim):
    """이번 실행의 범위 탐색 시간 (첫 원점 검색 시작 ~ 마지막 리미트 탐색 끝, 가상 초)."""
    mots = [m for m in sim.motions if m["t0"] >= sim.t_start]
    org = [m["t0"] for m in mots if m["kind"] == "org"]
    vel = [m["t1"] for m in mots if m["kind"] == "vel"]
    return max(vel) - min(org) if org and vel else None


def resume_name(out):
    """중단 출력이 알려 준 RESUME_FILE 값."""
    m = re.search(r'RESUME_FILE = "(\w+)"', out)
    return m and m.group(1)


def log_name(sim):
    csvs = glob.glob(os.path.join(sim.log_dir, "*.csv"))
    return os.path.basename(csvs[0])[:-4] if len(csvs) == 1 else None


def test_resume(vb, scan, mc):
    """RESUME_FILE: 중단된 스캔을 같은 파일에 이어 저장하는지, 이어 하면 안 되는 것을 움직이기 전에 거부하는지."""
    import numpy as np
    n = len(plan_for(scan, vb)[1]["path"])

    def fvna(**kw):
        return lambda s: fd.FakeVna(s, sweep_s=0.2, **kw)

    def broken(at=10):
        """at 번째 스윕에서 VNA 오류로 중단된 스캔. (sim, 기록 이름, 확장자 없는 경로)"""
        sim, out = run_session("02_xy_scan", vb, vna=fvna(fail_at_sweep=at))
        name = resume_name(out)
        return sim, name, name and os.path.join(sim.log_dir, name)

    def sdata(base):
        return np.array(np.load(base + "_sdata.npy", mmap_mode="r"))

    def check_joined(label, sim, out, start, old):
        rows, meta = read_log(sim)
        common_ok(label, sim)
        check(f"{label}: scan done from point {start}, still one csv, rows 0-{n - 1} once each, in order",
              "=== 스캔 완료" in out and [p["k"] for p in sim.points] == list(range(start, n))
              and rows and [r["k"] for r in rows] == [str(k) for k in range(n)]
              and all(None not in r and None not in r.values() for r in rows),        # 칸 수가 맞는 온전한 줄
              (len(sim.points), rows and len(rows), out[-500:]))
        sd = sdata(os.path.join(sim.log_dir, log_name(sim)))
        check(f"{label}: old data kept, new data written, no hole",
              np.array_equal(sd[:start], old[:start]) and not np.isnan(sd).any() and sd[start, 0, 0] == complex(1, -1))
        runs = meta["runs"]
        check(f"{label}: json = done, two runs (0, {start}), first one closed as aborted",
              meta["status"] == "done" and meta["last_done_k"] == n - 1 and [r["start_k"] for r in runs] == [0, start]
              and [(r["status"], r["last_done_k"]) for r in runs] == [("aborted", start - 1), ("done", n - 1)], runs)

    # 전원을 켜 둔 채 이어 하기 (범위 기록 사용)
    sim, name, base = broken()
    old, log_dir = sdata(base), sim.log_dir
    sim, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(), sim=sim, log_dir=log_dir)
    check_joined("resume with drives still on", sim, out, 9, old)
    # 다 끝난 기록에 RESUME_FILE 이 남아 있으면
    sim2, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(), log_dir=log_dir)
    check("RESUME_FILE left over from a finished scan: refused before connecting",
          "이미 끝난 스캔" in out and sim2.total_calls() == 0 and not sim2.prompts, out[-300:])

    # 두 번 중단되고 전원도 껐다 켠 뒤 (범위 탐색을 다시 함)
    sim, name, base = broken()
    sim, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(fail_at_sweep=6), sim=sim, log_dir=sim.log_dir)
    rows, meta = read_log(sim)
    check("second interruption while resuming: same record name printed, 14 points so far",
          resume_name(out) == name and "끝낸 점: 13 번" in out and len(rows) == 14 and len(meta["runs"]) == 2, out[-300:])
    sim.power_cycle()
    sim, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(), sim=sim, log_dir=sim.log_dir)
    rows, meta = read_log(sim)
    check("resume after a power cycle: range searched again, centre compared, scan done in the same files",
          "범위 탐색" in out and "격자 중심이 앞 기록과 같은지 확인" in out and "=== 스캔 완료" in out
          and [r["k"] for r in rows] == [str(k) for k in range(n)] and not np.isnan(sdata(base)).any()
          and [r["start_k"] for r in meta["runs"]] == [0, 9, 14], out[-500:])

    # 파이썬이 강제로 끝난 기록: json 은 running, csv 마지막 줄은 쓰다 말았고, 그 줄의 측정 데이터 하나가 디스크에 없음
    def kill_like(base, hole=None):
        with open(base + ".json", encoding="utf-8") as f:
            meta = json.load(f)
        meta["status"] = meta["runs"][-1]["status"] = "running"
        meta["last_done_k"] = None
        with open(base + ".json", "w", encoding="utf-8") as f:
            json.dump(meta, f)
        with open(base + ".csv", "ab") as f:
            f.write(b"9,3,1,-30.0")
        if hole is not None:
            d = np.load(base + "_sdata.npy", mmap_mode="r+")
            d[hole, 1, -1] = complex(float("nan"), 0)
            d.flush()
    for label, hole, start in (("killed run with a half-written csv line", None, 9),
                               ("killed run with a hole in the data at point 7", 7, 7)):
        sim, name, base = broken()
        kill_like(base, hole)
        old = sdata(base)
        sim, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(), sim=sim, log_dir=sim.log_dir)
        check_joined(label, sim, out, start, old)

    # 이어 하면 안 되는 경우. 앞 기록은 그대로 남아야 한다
    sim, name, base = broken()
    files = lambda: {p: open(p, "rb").read() for p in sorted(glob.glob(base + "*"))}
    before = files()
    for label, ov, text in (("another STEP_MM", {"STEP_MM": 30.0}, "STEP_MM 60.0 -> 30.0"),
                            ("another Z_POS_MM", {"Z_POS_MM": 60.0}, "Z_POS_MM"),
                            ("USE_VNA off", {"USE_VNA": False}, "USE_VNA"),
                            ("a record that does not exist", {"RESUME_FILE": "scan_19990101_000000"}, "읽지 못했습니다")):
        s2, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name, **ov}, vna=fvna(), log_dir=sim.log_dir)
        check(f"resume with {label}: refused before connecting, files untouched",
              "[중단]" in out and text in out and s2.total_calls() == 0 and not s2.prompts and files() == before, out[-300:])
    for label, kw, text in (("another IFBW", {"if_bw_hz": 100.0}, "if_bw_hz"), ("other frequency points", {"n_freq": 21}, "n_freq"),
                            ("fewer S-parameters", {"params": ("S21",)}, "params")):
        s2, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(**kw), log_dir=sim.log_dir)
        check(f"resume with {label}: refused before the y prompt, no move, files untouched",
              "앞 기록과 다릅니다" in out and text in out and not s2.moves() and not s2.prompts and files() == before, out[-300:])
    with open(base + ".json", encoding="utf-8") as f:
        meta = json.load(f)
    meta["center_mm_from_ccw_end"]["x"] += 0.1
    with open(base + ".json", "w", encoding="utf-8") as f:
        json.dump(meta, f)
    before = files()
    s2, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": name}, vna=fvna(), sim=sim, log_dir=sim.log_dir)
    check("resume with the grid centre 0.1 mm off: aborted before x or y moved, no point, files untouched",
          "격자 중심이 앞 기록과" in out and "[중단]" in out and not s2.points and files() == before
          and not [m for m in s2.moves() if m["t"] >= s2.t_start and m["axis"] in "xy"], out[-400:])
    sim, out = run_session("02_xy_scan", vb, vna=fvna(fail_at_sweep=1))
    check("abort before the first point: no RESUME_FILE hint", "끝낸 점은 없습니다" in out and resume_name(out) is None)
    s2, out = run_session("02_xy_scan", {**vb, "RESUME_FILE": log_name(sim)}, vna=fvna(), log_dir=sim.log_dir)
    check("resume of a record without any point: refused before connecting", "끝낸 점이 없습니다" in out and s2.total_calls() == 0)


def main():
    full = "--full" in sys.argv
    t_real0 = time.perf_counter()

    # ---------------- 1. 자기 점검: 가짜를 넣기 전에는 02/01 을 import 하지 않는다 ----------------
    pre = [n for n in ("02_xy_scan", "01_travel_range_test") if n in sys.modules]
    check("self-check: 02/01 not imported before the fake is installed", not pre, pre)
    mc = importlib.import_module("00_motion_common_pnf")
    n_real = len([n for n in vars(mc) if n.startswith("FAS_")])
    n_min = len(fake_fastech.FUNCTIONS) if fake_fastech.ACTIVE else 201        # 진짜 래퍼는 이름이 200 개가 넘는다
    if not fake_fastech.ACTIVE:         # 진짜 래퍼가 있는 PC 에서만 대조할 수 있다
        diff = fake_fastech.differences()
        check("self-check: fake_fastech names and numbers match the loaded FASTECH wrapper", not diff, diff[:5])
    sim = fd.install(mc)
    scan = importlib.import_module("02_xy_scan")
    tr = importlib.import_module("01_travel_range_test")
    mods = project_modules() + fastech_modules()
    bad = fd.check_blocked(mods)
    kinds = [getattr(getattr(mc, n), fd.FAKE_TAG) for n in vars(mc) if n.startswith("FAS_")]
    check(f"self-check: every FAS_* in {len(mods)} project/fastech modules is a fake or stub "
          f"(mc: {kinds.count('fake')} fake + {kinds.count('stub')} stub of {n_real})",
          not bad and n_real >= n_min and len(kinds) == n_real, bad[:5])
    check(f"self-check: the {len(fd.Sim.FAKE_NAMES)} emulated names are fakes in mc",
          all(getattr(getattr(mc, n), fd.FAKE_TAG) == "fake" for n in fd.Sim.FAKE_NAMES))
    fe = sys.modules.get("FAS_EziMOTIONPlusE")
    fi = sys.modules.get("FAS_EziMOTIONPlusE_Internal")
    check("self-check: wrapper modules and the DLL handle are blocked too",
          fe is not None and fi is not None
          and getattr(fe.FAS_MoveStop, fd.FAKE_TAG) == "stub"
          and getattr(fi.FAS_MoveStop_Original, fd.FAKE_TAG) == "stub"
          and isinstance(fi.EziMOTIONPlusE_dll, fd._DllBlocker) and isinstance(mc.EziMOTIONPlusE_dll, fd._DllBlocker))
    raised = None
    if getattr(mc.FAS_SaveAllParameters, fd.FAKE_TAG, None) == "stub":    # stub 인 것을 확인한 뒤에만 부름
        try:
            mc.FAS_SaveAllParameters(0)
        except RuntimeError as ex:
            raised = str(ex)
    check("self-check: a non-emulated FAS function (FAS_SaveAllParameters = ROM write) raises 'real FAS call blocked'",
          raised == "real FAS call blocked: FAS_SaveAllParameters", raised)
    fd.BLOCKED_CALLS.clear()
    raised = None
    try:
        fi.EziMOTIONPlusE_dll.FAS_MoveStop
    except RuntimeError as ex:
        raised = str(ex)
    check("self-check: DLL handle attribute access is blocked", raised and "blocked" in raised, raised)
    check("self-check: 01/02 call FAS only through mc (no own FAS_* names)",
          not [n for n in vars(tr) if n.startswith("FAS_")] and not [n for n in vars(scan) if n.startswith("FAS_")])
    check("02 does not depend on 01: no LIMITS_FILE in 00/02, preview strokes = 00 STROKE_PULSE_REF",
          not hasattr(mc, "LIMITS_FILE") and not hasattr(scan, "LIMITS_FILE")
          and all(scan.spec_frames()[a]["stroke"] == mc.STROKE_PULSE_REF[a] for a in "xyz"))
    sim.detach()
    fd.BLOCKED_CALLS.clear()

    base = {"USE_VNA": False, "STEP_MM": 30.0}
    frames, plan, cfg = plan_for(scan, base)
    n = len(plan["path"])
    print(f"\n[info] coarse grid: STEP 30 mm -> {plan['n']} x {plan['n']} = {n} points")
    b60 = {"USE_VNA": False, "STEP_MM": 60.0}
    f60, p60, c60 = plan_for(scan, b60)

    # ---------------- 2. 범위 탐색·기록 사용·전원 껐다 켜기 ----------------
    sim, out = run_session("02_xy_scan", base)
    check_clean_run("power-on run (no record): range search", sim, out, frames, plan, cfg, mc)
    check("power-on run: answered 'y' once, '범위 탐색을 합니다 (범위 기록 없음)' printed before it",
          [a for _p, a in sim.prompts] == ["y"] and "범위 탐색을 합니다 (범위 기록 없음)" in out, sim.prompts)
    print("   " + sim.summary().replace("\n", "\n   "))
    t_search = search_time(sim)
    wr = [e for e in sim.calls("FAS_SetParameter") if e["args"]["no"] == 25]
    check("power-on run: y #25 read as 0 -> announced before 'y', RAM set to 1 before servo on",
          len(wr) == 1 and "-> 시작할 때 RAM 에만 1 로 씁니다" in out and "#25 회전 방향 0 -> 1 (RAM 에만 씀)" in out
          and wr[0]["t"] < sim.calls("FAS_ServoEnable")[0]["t"], wr)

    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("rerun without power cycle: record used", sim, out, frames, plan, cfg, mc, search=False)
    sim, out = run_session("02_xy_scan", {**base, "FORCE_RANGE": True}, sim=sim)
    check_clean_run("rerun with FORCE_RANGE: range search again", sim, out, frames, plan, cfg, mc)
    check("FORCE_RANGE: reason printed", "범위 탐색을 합니다 (FORCE_RANGE = True)" in out)
    sim.power_cycle()
    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("after power cycle: range search again", sim, out, frames, plan, cfg, mc)
    check("after power cycle: reason = origin-done flag off, y #25 back to 0 -> written to RAM again",
          "원점 완료가 꺼져 있음" in out and "#25 회전 방향 0 -> 1 (RAM 에만 씀)" in out, out[:1500])
    print(f"[info] range search time (virtual): from x 240, y 245, z 25 mm {t_search:.0f} s; "
          f"from the park position (x 25, y 10, z 25 mm) {search_time(sim):.0f} s")
    check("range search from park takes 2.5 - 5 min (y origin search 3 mm/s dominates)",
          150 < search_time(sim) < 300, search_time(sim))

    with open(sim.range_file, encoding="utf-8") as f:
        rec = json.load(f)
    rec["minus_pulse"]["x"] += mc.mm_to_pulse(50)
    with open(sim.range_file, "w", encoding="utf-8") as f:
        json.dump(rec, f)
    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("record does not match the position: range search", sim, out, frames, plan, cfg, mc)
    check("record mismatch: reason printed", "기록 범위 밖" in out, out[:1500])
    with open(sim.range_file, "w", encoding="utf-8") as f:
        f.write("{broken")
    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("broken record file: range search", sim, out, frames, plan, cfg, mc)
    check("broken record: reason printed", "범위 기록을 읽지 못함" in out, out[:1500])
    sim.axes["x"].params[18] = 0            # 다른 설정(GUI 등)으로 RAM 원점 방향이 바뀜
    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("RAM origin direction of x changed: range search", sim, out, frames, plan, cfg, mc)
    check("RAM origin param mismatch: reason printed", "x RAM 원점 검색 파라미터 #18" in out, out[:1500])
    sim.axes["y"].params[25] = 0            # GUI 등으로 RAM 의 y 회전 방향만 바뀜 (원점 완료는 켜진 채)
    sim.axes["y"].servo = False
    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("RAM #25 of y changed to 0 with the origin still set: record not used", sim, out, frames, plan, cfg, mc)
    check("RAM #25 mismatch: reason printed", "y #25 회전 방향이 기준값과 다름" in out, out[:1500])

    # 범위 탐색 도중에 멈추면 기록이 지워져 다음 실행에서 처음부터 다시 탐색한다
    sim.power_cycle()
    xm = sim.axes["x"].n_moves
    sim, out = run_session("02_xy_scan", base, sim=sim,
                           faults=[{"kind": "interrupt", "move_axis": "x", "at_move": xm + 2, "frac": 0.3}])
    check_abort("Ctrl+C during the x/y limit search (record existed before)", sim, out, "Ctrl+C")
    check("Ctrl+C during the range search: the old record was deleted", not os.path.exists(sim.range_file))
    sim, out = run_session("02_xy_scan", base, sim=sim)
    check_clean_run("next run after the interrupted search: range search again", sim, out, frames, plan, cfg, mc)

    # ---------------- 3. 시작 위치 ----------------
    sim, out = run_session("02_xy_scan", b60, start_mm={"z": 60.0}, shift_pulse={"x": -123457, "y": 98765, "z": 54321})
    check_clean_run("z starts 60 mm (AUT side), drive coordinates shifted", sim, out, f60, p60, c60, mc)
    zo = [m for m in sim.motions if m["axis"] == "z"][0]
    check("z starts 60 mm: z's origin search moved away from the AUT only (to the sensor edge ~20 mm)",
          zo["kind"] == "org" and zo["to_u"] < zo["from_u"] and zo["end"] == "done", zo)
    back_p = mc.mm_to_pulse(c60["BACKOFF_MM"])

    def backs(sim, a):
        return [m for m in sim.motions if m["axis"] == a and m["kind"] == "abs" and m["pps"] == mc.mm_to_pulse(2.0)
                and abs(m["to_u"] - m["from_u"]) == back_p]

    retry = [("z between -LIMIT and its origin sensor (3 mm)", {"z": 3.0}, "z"),
             ("y between its origin sensor and +LIMIT", {"y": 484.5}, "y")]
    for name, start, a in retry:
        sim, out = run_session("02_xy_scan", b60, start_mm=start)
        check_clean_run(name, sim, out, f60, p60, c60, mc, std=False)
        om = [m for m in sim.motions if m["axis"] == a and m["kind"] == "org"]
        check(f"{name}: first origin search stopped at the limit, backed off {c60['BACKOFF_MM']:g} mm, second found it",
              len(om) == 2 and om[0]["end"] == "limit" and om[1].get("origin_set") and len(backs(sim, a)) == 1
              and "물러나 다시 찾음" in out, [(m["end"], m.get("origin_set")) for m in om])
    sim, out = run_session("02_xy_scan", b60, start_mm={"x": 2.0, "y": 485.0})
    check_clean_run("x and y both between their origin sensor and the limit", sim, out, f60, p60, c60, mc, std=False)
    om = {a: [m for m in sim.motions if m["axis"] == a and m["kind"] == "org"] for a in "xy"}
    check("x and y both between sensor and limit: each backed off once and found the origin on its second search",
          all(len(om[a]) >= 2 and om[a][0]["end"] in ("limit", "limit_pressed") and om[a][-1].get("origin_set")
              and len(backs(sim, a)) == 1 for a in "xy"),
          {a: [(m["end"], m.get("origin_set")) for m in om[a]] for a in "xy"})
    sim, out = run_session("02_xy_scan", b60, start_mm={"x": 0.0})
    check_clean_run("x starts on -LIMIT", sim, out, f60, p60, c60, mc, std=False)
    om = [m for m in sim.motions if m["axis"] == "x" and m["kind"] == "org"]
    check(f"x starts on -LIMIT: backed off {c60['BACKOFF_MM']:g} mm (past the sensor) before searching, one search found it",
          len(om) == 1 and om[0].get("origin_set") and len(backs(sim, "x")) == 1
          and backs(sim, "x")[0]["t1"] <= om[0]["t0"] and "다시 찾음" not in out, [(m["end"], m.get("origin_set")) for m in om])
    sim, out = run_session("02_xy_scan", b60, start_mm={"y": 470.0})
    check_clean_run("y starts inside its origin sensor zone", sim, out, f60, p60, c60, mc)
    sim, out = run_session("02_xy_scan", b60, start_mm={"z": 3.0}, org_limit_reverse=True)
    check_clean_run("drive that reverses at the limit during origin search (z starts 3 mm)", sim, out, f60, p60, c60, mc)
    zo = [m for m in sim.motions if m["axis"] == "z" and m["kind"] == "org"]
    check("reversing drive: z's single origin search touched -LIMIT, came back and set the origin",
          len(zo) == 1 and zo[0].get("origin_set") and any(f["kind"] == "limit_hit" and f["axis"] == "z" for f in sim.fired),
          [(m["end"], m.get("origin_set")) for m in zo])

    def dead_z_sensor(data):
        data["z"]["origin_sensor_mm_from_ccw_end"] = []
    sim, out = run_session("02_xy_scan", b60, limits_edit=dead_z_sensor, org_limit_reverse=True)
    zo = [m for m in sim.motions if m["axis"] == "z" and m["kind"] == "org"]
    check_abort("reversing drive, dead z sensor: origin search runs back toward the AUT", sim, out, "검색 반대쪽",
                tf=zo[0]["t1"] if zo and zo[0]["t1"] else None)
    lim_back = mc.mm_to_pulse(25.0 + c60["ORG_BACK_MM"] + 1.0)      # 시작 25 mm + 상한 + 감속 여유
    check(f"reversing drive, dead z sensor: z decelerated within {c60['ORG_BACK_MM']:g} mm (+ decel) past its start "
          f"(stopped at {zo and zo[0]['to_u'] / mc.PULSE_PER_MM:.1f} mm), x and y never moved",
          len(zo) == 1 and zo[0]["end"] == "movestop" and zo[0]["to_u"] <= lim_back
          and not [m for m in sim.motions if m["axis"] in "xy"], zo and (zo[0]["end"], zo[0]["to_u"]))

    # #25 를 1 로 써도 실제 y 회전이 반대로 남는 드라이브: 원점 검색(CW)이 아래로 가고 -LIMIT 에서 드라이브가 안 멈춘다
    sim, out = run_session("02_xy_scan", b60, wrong_dir=("y",))
    yo = [m for m in sim.motions if m["axis"] == "y"]
    check_abort("y really turns the other way although #25 reads 1", sim, out, "예상과 다른 리미트 (-LIMIT, 예상 +LIMIT)",
                tf=yo[0]["t1"] if yo and yo[0]["t1"] else None)
    check(f"y turns the other way: code decelerated y within 1 mm past -LIMIT "
          f"(stopped at {yo and yo[0]['to_u'] / mc.PULSE_PER_MM:.2f} mm), no more y move, no record",
          len(yo) == 1 and yo[0]["end"] == "movestop" and -mc.mm_to_pulse(1.0) <= yo[0]["to_u"] <= 0
          and not os.path.exists(sim.range_file) and not sim.calls("FAS_EmergencyStop"),
          [(m["kind"], m["end"], m["to_u"]) for m in yo])

    # 작은 위치 오차(30 pulse)는 허용값 안이라 끝까지 간다 (음성 대조). 점 5 의 x 오차 = 15 µm
    sim, out = run_session("02_xy_scan", base, faults=[{"kind": "pos_error", "axis": "x", "at_move": 10, "pulses": 30}])
    rows, _meta = read_log(sim)
    check("pos_error 30 pulse (inside tolerance): scan completes, csv point 5 x_err_um = 15.0",
          "=== 스캔 완료" in out and rows and rows[5]["x_err_um"] == "15.0" and not fd.BLOCKED_CALLS,
          rows and rows[5])

    # ---------------- 4. 고장 ----------------
    # x 이동 번호: 1 원점 검색, 2 -LIMIT, 3 고속 구간, 4 +LIMIT, 5 첫 점, 6 = 점 0 -> 1, ..., 10 = 점 4 -> 5 (STEP 30)
    # y: 1 원점 검색, 2 +LIMIT, 3 고속, 4 -LIMIT, 5 첫 점, 6 = 첫 줄 바꿈. z: 1 원점 검색, 2 -LIMIT, 3 Z_SAFE, 4 Z_POS
    x10 = {"axis": "x", "at_move": 10}
    short_mm = frames["x"]["stroke"] / mc.PULSE_PER_MM - 30.0
    cases = [
        ("alarm on x mid-move", [dict(x10, kind="alarm")], "x 알람 비트가 켜짐", {}),
        ("comm loss on x status reads mid-move", [dict(x10, kind="comm")], "통신", {}),
        ("comm loss on x for every call (incl. MoveStop)", [dict(x10, kind="comm", calls="all")], "통신",
         {"stop_attempt_only": True, "all_stopped": False}),
        ("position error 80 pulse at end of x move", [dict(x10, kind="pos_error", pulses=80)],
         "x 멈췄지만 목표 위치와 다름", {}),
        ("z drifts 150 pulse during settle", [{"kind": "pos_error", "axis": "z", "move_axis": "x", "at_move": 10,
                                                "pulses": 150, "delay_s": 0.2}], "z 위치 오차", {}),
        ("x stroke 30 mm shorter than the spec: fast leg reaches +LIMIT",
         [{"kind": "limit", "axis": "x", "side": "+", "at_mm": short_mm}], "위치 이동 중 +LIMIT 에 닿음", {}),
        ("limit trips mid-move on y (row change)", [{"kind": "limit", "axis": "y", "at_move": 6}],
         "리미트 감지로 정지", {}),
        ("move command fails on x", [dict(x10, kind="cmd_fail")], "이동 명령 실패", {}),
        ("move command fails but drive moved anyway", [dict(x10, kind="cmd_fail", executed=True)], "이동 명령 실패", {}),
        ("Ctrl+C inside FAS_GetAllStatus mid-move", [{"kind": "interrupt", "move_axis": "x", "at_move": 10,
                                                        "where": "FAS_GetAllStatus"}], "Ctrl+C", {}),
        ("Ctrl+C during SETTLE sleep", [{"kind": "interrupt", "move_axis": "x", "at_move": 10, "delay_s": 0.25,
                                         "where": "sleep"}], "Ctrl+C", {}),
        ("Ctrl+C while x ignores FAS_MoveStop (E-stop fallback)",
         [{"kind": "stop_ignored", "axis": "x"},
          {"kind": "interrupt", "move_axis": "x", "at_move": 2, "frac": 0.3}], "Ctrl+C", {"kind": "interrupt"}),
        ("Ctrl+C while x and y origin-search together", [{"kind": "interrupt", "move_axis": "y", "at_move": 1,
                                                          "frac": 0.2}], "Ctrl+C", {}),
        ("alarm on y while x and y origin-search", [{"kind": "alarm", "axis": "y", "at_move": 1, "frac": 0.2}],
         "알람", {}),
        ("comm loss on z during its origin search", [{"kind": "comm", "axis": "z", "at_move": 1, "frac": 0.2}],
         "통신", {}),
        ("Ctrl+C during the fast leg", [{"kind": "interrupt", "move_axis": "x", "at_move": 3, "frac": 0.5}],
         "Ctrl+C", {}),
    ]
    for name, faults, text, kw in cases:
        start = {"z": 60.0} if "on z during" in name else None
        sim, out = run_session("02_xy_scan", base, faults=faults, start_mm=start)
        if name.startswith("x stroke"):
            lm = [m for m in sim.motions if m["axis"] == "x" and m["move_no"] == 3]
            kw = {"tf": lm[0]["t1"] if lm and lm[0]["t1"] is not None else None}
        check_abort(name, sim, out, text, **kw)
        ms = {m["move_no"]: m for m in sim.motions if m["axis"] == "x"}
        ms.update({k: {"end": None, "to_u": None, "kind": None} for k in range(1, 30) if k not in ms})
        if name.startswith("alarm on x"):
            check(f"{name}: x motion ended by the alarm, abort printed restart index",
                  ms[10]["end"] == "alarm" and "끝낸 점: 4 번" in out and resume_name(out) == log_name(sim),
                  (ms[10]["end"], out[-300:]))
        elif name.startswith("comm loss on x status"):
            check(f"{name}: x decelerated by FAS_MoveStop; E-stop sent only as unverified last resort",
                  ms[10]["end"] == "movestop" and "FAS_EmergencyStop" in out, ms[10]["end"])
            dt = sim.calls("FAS_MoveStop", "x", after=fault_time(sim))[0]["t"] - fault_time(sim)
            check(f"{name}: read again for COMM_RETRY_S, then FAS_MoveStop ({dt:.2f} s after the fault)",
                  mc.COMM_RETRY_S <= dt <= mc.COMM_RETRY_S + 0.1, dt)
        elif name.startswith("comm loss on x for every"):
            check(f"{name}: code warns to press the hardware E-STOP", "하드웨어 E-STOP 을 누르세요" in out)
        elif name.startswith("x stroke"):
            ym = [m for m in sim.motions if m["axis"] == "y" and m["move_no"] == 3]
            check(f"{name}: x's fast leg ended at the limit (E-stop at 20 mm/s, accepted risk), y decelerated, "
                  f"no record written", ms[3]["end"] == "limit" and ym and ym[0]["end"] == "movestop"
                  and not os.path.exists(sim.range_file), (ms[3]["end"], ym and ym[0]["end"]))
        elif name.startswith("limit trips"):
            ym = [m for m in sim.motions if m["axis"] == "y"]
            check(f"{name}: y move 6 (row change) ended at the limit", len(ym) > 5 and ym[5]["end"] == "limit",
                  [m["end"] for m in ym])
        elif name.startswith("move command fails but"):
            check(f"{name}: the started move was decelerated by FAS_MoveStop", ms[10]["end"] == "movestop", ms[10]["end"])
        elif name.startswith("Ctrl+C inside"):
            check(f"{name}: moving x got FAS_MoveStop first and decelerated (not E-stop)",
                  ms[10]["end"] == "movestop" and sim.calls("FAS_MoveStop", after=fault_time(sim))[0]["axis"] == "x"
                  and not sim.calls("FAS_EmergencyStop"), ms[10]["end"])
        elif name.startswith("Ctrl+C during SETTLE"):
            check(f"{name}: interrupt came from sleep, x had already arrived",
                  [f for f in sim.fired if f["kind"] == "interrupt"][0].get("where") == "sleep"
                  and ms[10]["end"] == "done")
        elif name.startswith("Ctrl+C while x ignores"):
            check(f"{name}: after STOP_TIMEOUT the code used FAS_EmergencyStop and x stopped ('estop')",
                  ms[2]["end"] == "estop" and "FAS_EmergencyStop 호출 (마지막 수단)" in out
                  and 4.9 < sim.calls("FAS_EmergencyStop")[0]["t"] - fault_time(sim, "interrupt") < 5.2,
                  (ms[2]["end"], [e["t"] for e in sim.calls("FAS_EmergencyStop")], fault_time(sim, "interrupt")))
        elif name.startswith("Ctrl+C while x and y"):
            om = [m for m in sim.motions if m["kind"] == "org" and m["axis"] in "xy"]
            check(f"{name}: both origin searches decelerated by FAS_MoveStop (origin not set), z at Z_SAFE not moving",
                  len(om) == 2 and all(m["end"] == "movestop" and not sim.axes[m["axis"]].origin_ok for m in om),
                  [(m["axis"], m["end"]) for m in om])
        elif name.startswith("alarm on y while"):
            xo = [m for m in sim.motions if m["kind"] == "org" and m["axis"] == "x"]
            check(f"{name}: the other searching axis (x) was decelerated by FAS_MoveStop",
                  xo and xo[0]["end"] == "movestop", xo and xo[0]["end"])
        elif name.startswith("comm loss on z"):
            zm = [m for m in sim.motions if m["axis"] == "z"]
            check(f"{name}: z's origin search (moving away from AUT) decelerated, x and y never moved",
                  zm and zm[0]["kind"] == "org" and zm[0]["end"] == "movestop"
                  and not [m for m in sim.motions if m["axis"] in "xy"], [(m["axis"], m["end"]) for m in sim.motions])
            dt = sim.calls("FAS_MoveStop", "z", after=fault_time(sim))[0]["t"] - fault_time(sim)
            check(f"{name}: no waiting for a retry in an origin search ({dt:.3f} s)", dt < 0.05, dt)
        elif name.startswith("Ctrl+C during the fast"):
            fm = [m for m in sim.motions if m["move_no"] == 3 and m["axis"] in "xy"]
            check(f"{name}: both fast moves decelerated by FAS_MoveStop", len(fm) == 2
                  and all(m["end"] == "movestop" for m in fm), [(m["axis"], m["end"]) for m in fm])

    # 잠깐 끊긴 상태 읽기: 점 사이 이동과 멈춘 뒤 확인은 다시 읽고 계속, 리미트 탐색·원점 검색은 바로 정지
    blip = [dict(x10, kind="comm", frac=0.4, duration_s=0.3),                                      # x 이동 중
            {"kind": "comm", "axis": "z", "move_axis": "x", "at_move": 12, "delay_s": 0.45, "duration_s": 0.3}]    # 멈춘 뒤 확인
    sim, out = run_session("02_xy_scan", base, faults=blip)
    f30, p30, c30 = plan_for(scan, base)
    failed = Counter(e["axis"] for e in sim.calls("FAS_GetAllStatus") if e["rc"] != 0)
    check("two short comm failures (0.3 s in a move, 0.3 s at the position check): reads really failed in both, "
          "one notice for the move", failed["x"] > 5 and failed["z"] > 5 and out.count("상태 읽기가 잠깐 실패했다가 돌아옴") == 1,
          (failed, out.count("돌아옴")))
    check_clean_run("two short comm failures", sim, out, f30, p30, c30, mc)
    for what, f in (("x limit search", {"axis": "x", "at_move": 2}), ("x origin search", {"axis": "x", "at_move": 1})):
        sim, out = run_session("02_xy_scan", base, faults=[dict(f, kind="comm", frac=0.3, duration_s=0.1)])
        check_abort(f"short comm failure (0.1 s) during the {what} stops at once", sim, out, "통신")

    def dead_x_sensor(data):
        data["x"]["origin_sensor_mm_from_ccw_end"] = []
    sim, out = run_session("02_xy_scan", base, limits_edit=dead_x_sensor)
    check_abort("x origin sensor dead", sim, out, "원점 검색", tf=max(
        (m["t1"] for m in sim.motions if m["axis"] == "x" and m["kind"] == "org" and m["t1"]), default=None))
    xo = [m for m in sim.motions if m["axis"] == "x" and m["kind"] == "org"]
    check("x origin sensor dead: two origin searches, both stopped at -LIMIT at 3 mm/s, no record, no scan",
          len(xo) == 2 and all(m["end"] == "limit" and m["pps"] <= mc.mm_to_pulse(3.0) for m in xo)
          and not os.path.exists(sim.range_file) and not sim.points, [(m["end"], m["pps"]) for m in xo])

    short15 = frames["x"]["stroke"] / mc.PULSE_PER_MM - 15.0
    sim, out = run_session("02_xy_scan", base, faults=[{"kind": "limit", "axis": "x", "side": "+", "at_mm": short15}])
    check_abort("x stroke 15 mm shorter than the spec: grid does not fit inside the margins", sim, out,
                "STROKE_PULSE_REF", tf=max((m["t1"] for m in sim.motions if m["kind"] == "vel" and m["t1"]), default=None))
    with open(sim.range_file, encoding="utf-8") as f:
        rec = json.load(f)
    check("x stroke 15 mm short: range record saved with the short stroke, no point measured, z never left Z_SAFE",
          abs(rec["stroke_pulse"]["x"] - mc.mm_to_pulse(short15)) <= 2 and not sim.points
          and abs(sim.snapshot()["z"]["u"] - mc.mm_to_pulse(c60["Z_SAFE_MM"])) <= 50, rec["stroke_pulse"])

    # ---------------- 5. 이동 전에 멈추는 경우 ----------------
    def no_motion(name, sim, out, text, closed=("x", "y", "z")):
        common_ok(name, sim)
        check(f"{name}: '{text}' printed, no move / no servo-on / no parameter write",
              text in out and not sim.moves() and not sim.calls("FAS_ServoEnable")
              and not sim.calls("FAS_SetParameter"), out[-500:])
        check(f"{name}: FAS_Close exactly for connected axes {closed}",
              sorted(e["axis"] for e in sim.calls("FAS_Close")) == sorted(closed))

    sim, out = run_session("02_xy_scan", base, answer="n")
    no_motion("answer 'n'", sim, out, "취소되었습니다")
    sim, out = run_session("02_xy_scan", base, faults=[{"kind": "connect_fail", "axis": "y"}])
    no_motion("y connect fails", sim, out, "연결 실패", closed=("x",))
    check("y connect fails: nothing sent to z", not sim.calls(axis="z"))
    sim, out = run_session("02_xy_scan", base, params={"y": {0: 4}})
    no_motion("#0 reads 4 on y", sim, out, "#0 분해능이 4")
    for a in "xz":
        sim, out = run_session("02_xy_scan", base, params={a: {25: 1}})
        no_motion(f"#25 = 1 on {a} (expected 0, only y may be corrected)", sim, out, f"[중단] {a}: #25 회전 방향이 1 입니다")
    sim, out = run_session("02_xy_scan", base, answer="n")      # 연결만 하고 취소 -> 서보를 켠 채로 다시 실행
    sim.axes["y"].servo, sim.axes["y"].servo_at = True, 0.0
    n_close = len(sim.calls("FAS_Close"))
    sim, out = run_session("02_xy_scan", base, sim=sim)
    common_ok("#25 = 0 on y with the servo already on", sim)
    check("#25 = 0 on y with the servo already on: refused, nothing written, no move, closed",
          "서보가 켜져 있어 바꾸지 않습니다" in out and not sim.moves() and not sim.calls("FAS_SetParameter")
          and not sim.prompts and len(sim.calls("FAS_Close")) == n_close + 3, out[-500:])
    sim, out = run_session("02_xy_scan", base, start_mm={"x": 0.0},
                           faults=[{"kind": "limit", "axis": "x", "side": "+", "at_mm": 0.0}])
    no_motion("+LIMIT and -LIMIT both on (x)", sim, out, "+LIMIT 과 -LIMIT 이 동시에")

    sim, out = run_session("02_xy_scan", base, faults=[{"kind": "servo_fail", "axis": "y"}])
    common_ok("servo never turns on (y)", sim)
    check("servo never turns on (y): '[중단] y 서보 ON 실패', no move, MoveStop + Close on x, y, z",
          "[중단] y 서보 ON 실패" in out and not sim.moves()
          and sorted({e["axis"] for e in sim.calls("FAS_MoveStop")}) == ["x", "y", "z"]
          and sorted(e["axis"] for e in sim.calls("FAS_Close")) == ["x", "y", "z"], out[-400:])

    for vna_on in (False, True):
        sim, out = run_session("02_xy_scan", {"USE_VNA": vna_on, "STEP_MM": 30.0, "DRY_RUN": True})
        check(f"DRY_RUN (USE_VNA={vna_on}): no FAS call at all, no input()",
              "[DRY_RUN]" in out and sim.total_calls() == 0 and not sim.log and not sim.prompts
              and sim.session_exc is None and not fd.BLOCKED_CALLS, sim.summary())
    sim, out = run_session("02_xy_scan", {**base, "SLOW_MM_S": 4.0, "SLOW_ZONE_MM": 10.0})
    check("SLOW_MM_S 4 / SLOW_ZONE_MM 10 refused before connecting",
          sim.total_calls() == 0 and "SLOW_MM_S 는 0.1 ~ 3" in out and "SLOW_ZONE_MM 는 20 ~ 100" in out, out[-400:])

    # ---------------- 6. 가짜 VNA ----------------
    vb = {"USE_VNA": True, "STEP_MM": 60.0}
    sim, out = run_session("02_xy_scan", vb, vna=lambda s: fd.FakeVna(s, sweep_s=0.2))
    v = sim.vna
    rows, meta = read_log(sim)
    clash = [(s0, s1) for s0, s1, _snap in v.sweeps for m in sim.motions
             if m["t0"] < s1 and s0 < (m["t1"] if m["t1"] is not None else fd.INF) and m["t1"] != m["t0"]]
    common_ok("fake VNA 60mm", sim)
    check("fake VNA 60mm: one sweep per point, no axis moving during any sweep, VNA opened/closed once",
          "=== 스캔 완료" in out and len(v.sweeps) == len(p60["path"]) and not clash
          and all(not s["moving"] for _a, _b, snap in v.sweeps for s in snap.values())
          and v.opened == 1 and v.closed == 1, (len(v.sweeps), clash[:1]))
    npy = glob.glob(os.path.join(sim.log_dir, "*_sdata.npy"))
    import numpy as np
    sd = np.load(npy[0]) if npy else None
    check("fake VNA 60mm: csv meas_s = 0.200, sdata fully written",
          rows and all(r["meas_s"] == "0.200" for r in rows) and sd is not None and not np.isnan(sd).any()
          and sd[5, 0, 0] == complex(6, -6), rows and rows[0])
    sim, out = run_session("02_xy_scan", vb, vna=lambda s: fd.FakeVna(s, sweep_s=0.2, fail_at_sweep=10))
    tf = sim.vna.sweeps[-1][1]
    check_abort("VNA error at sweep 10", sim, out, "점 9: Fake VNA 측정 실패", tf=tf)
    rows, meta = read_log(sim)
    check("VNA error at sweep 10: csv has points 0-8, json aborted, restart index 9",
          rows and len(rows) == 9 and meta["status"] == "aborted" and "끝낸 점: 8 번" in out
          and resume_name(out) == log_name(sim))
    test_resume(vb, scan, mc)

    # ---------------- 7. 알려진 동작 시연 (PASS/FAIL 개수에 넣지 않음) ----------------
    print("\n[info] behaviour demonstrations (not counted):")
    # A. 감속 정지가 안 먹어 5 초 기다리는 동안 Ctrl+C 를 한 번 더 누르면
    sim, out = run_session("02_xy_scan", base, faults=[
        {"kind": "stop_ignored", "axis": "x"},
        {"kind": "interrupt", "move_axis": "x", "at_move": 2, "frac": 0.3},
        {"kind": "interrupt", "move_axis": "x", "at_move": 2, "frac": 0.39}])
    xm = [m for m in sim.motions if m["axis"] == "x"][1]
    print(f"INFO  second Ctrl+C during abort: session raised {sim.session_exc!r}; x still moving = {xm['t1'] is None}; "
          f"FAS_EmergencyStop sent = {bool(sim.calls('FAS_EmergencyStop'))}; MoveStop to y/z = "
          f"{sorted({e['axis'] for e in sim.calls('FAS_MoveStop')} - {'x'})}; FAS_Close = "
          f"{[e['axis'] for e in sim.calls('FAS_Close')]}")
    # B. z 가 AUT 쪽(Z_POS)으로 가는 중 Ctrl+C (z 이동 4 = Z_SAFE -> Z_POS)
    sim, out = run_session("02_xy_scan", base, faults=[
        {"kind": "interrupt", "move_axis": "z", "at_move": 4, "frac": 0.5}])
    tf = fault_time(sim)
    order = [(e["axis"], round((e["t"] - tf) * 1000, 1)) for e in sim.calls("FAS_MoveStop", since=tf)]
    zm = [m for m in sim.motions if m["axis"] == "z"][3]
    print(f"INFO  Ctrl+C during z approach (toward AUT): MoveStop order/delay ms = {order}; "
          f"z travelled {(zm['to_u'] - zm['from_u']) / mc.PULSE_PER_MM:.3f} mm, stopped {zm['end']}")

    # ---------------- 8. 실제 3.7 mm 격자 (15625 점) 를 가상 시간으로 ----------------
    if full:
        bf = {"USE_VNA": False}
        ff, pf, cf = plan_for(scan, bf)
        t0 = time.perf_counter()
        sim, out = run_session("02_xy_scan", bf, log_status=False)
        real_s = time.perf_counter() - t0
        check_clean_run("full 3.7mm grid", sim, out, ff, pf, cf, mc)
        est = re.search(r"예상 시간: 약 (.+?) \(", out)
        done = re.search(r"=== 스캔 완료: (\d+) 점, (.+?) ===", out)
        pts = sim.points
        scan_s = pts[-1]["t"] - pts[0]["t"]
        per = scan_s / (len(pts) - 1)
        print(f"[info] full grid {pf['n']} x {pf['n']} = {len(pf['path'])} points, real time {real_s:.1f} s")
        print(f"[info] printed estimate: {est and est.group(1)} ({len(pf['path'])} x {cf['move_time_per_point']:.3f} s"
              f" = {len(pf['path']) * cf['move_time_per_point']:.0f} s)")
        print(f"[info] simulated: first->last point {scan_s:.0f} s ({per:.4f} s/point), script printed "
              f"'{done and done.group(2)}', whole session {sim.now:.0f} s virtual")
        sim.notes.update(real_s=real_s, scan_s=scan_s, per=per)

    bad = [n for n, ok in results if not ok]
    print(f"\n{len(results) - len(bad)}/{len(results)} passed" + (f"; FAILED: {bad}" if bad else "")
          + f"   (real time {time.perf_counter() - t_real0:.1f} s)")


if __name__ == "__main__":
    main()
