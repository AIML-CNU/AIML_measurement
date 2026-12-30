# -*- coding: utf-8 -*-
# 가짜 ZNA(pyvisa 세션 수준)로 00_zna_common(RsInstrument 판)·02_xy_scan 의 VNA 부분을 시험한다.
# RsInstrument 는 진짜 코드를 그대로 쓰고, 그 아래 VISA 세션만 가짜로 바꾼다. 모터·ZNA 에 연결하지 않는다.
# 실행 (01_PNF 폴더에서): ..\.venv\Scripts\python.exe -X utf8 tests\test_zna.py
import sys, os, io, json, time, struct, importlib, contextlib, tempfile, threading, _thread

HERE = os.path.dirname(os.path.abspath(__file__))
MOD = os.path.dirname(HERE)
COMMON = os.path.join(os.path.dirname(os.path.dirname(HERE)), "00_Common")     # 00_motion_common_pnf, 00_zna_common
sys.path[:0] = [MOD, COMMON, os.path.join(COMMON, "tests")]
import fake_fastech
fake_fastech.install()      # FASTECH 래퍼가 없는 곳(클라우드)에서만 대체 모듈을 넣는다
import RsInstrument      # .venv 의 것
print("python", sys.executable, "| RsInstrument", RsInstrument.__version__, RsInstrument.__file__)

import numpy as np
import pyvisa
import pyvisa.errors
from pyvisa import constants
import RsInstrument.Internal.VisaSession as VS

vna = importlib.import_module("00_zna_common")

N_F = 11
FREQS = np.linspace(26.5e9, 40e9, N_F)
TRUTH = {f"S{i}{j}": np.exp(1j * np.linspace(0, 3, N_F) * i) * 0.1 * j + 0.01j for i in (1, 2, 3) for j in (1, 2, 3)}
FOUR = ["S11", "S12", "S21", "S22"]
OK_IDN = "Rohde-Schwarz,ZNA43-4Port,1332450064123456,3.30"


class FakeVisalib:
    def __init__(self, dev):
        self.dev = dev

    def read(self, session, count):
        return self.dev.read(count)


class FakeZNA:
    """pyvisa 자원 흉내: write_raw / visalib.read / read_bytes / read_stb / clear / control_ren / close."""
    interface_type = constants.InterfaceType.tcpip
    resource_class = "INSTR"

    def __init__(self, cfg):
        self.cfg = cfg
        self.timeout, self.write_termination, self.read_termination, self.chunk_size, self.send_end = 2000, "", "", 0, True
        self.session, self.visalib = 1, FakeVisalib(self)
        self.out, self.errors, self.esr, self.ese, self.sre = b"", [], 0, 0, 0
        self.opc_pending, self.sweeping, self.sweep_end, self.sweeps = False, False, 0.0, 0
        self.cont, self.fmt, self.bord, self.disp, self.sel = True, "ASC", "NORM", True, None
        self.log, self.closed = [], False

    # --- pyvisa 자원 쪽 ---
    def ignore_warning(self, *a):
        return contextlib.nullcontext()

    def clear(self):
        self.out = b""
        self.log.append("<viClear>")

    def control_ren(self, mode):
        self.log.append("<GTL>")

    def close(self):
        self.log.append("<close>")
        self.closed = True

    def read_stb(self):
        self._tick()
        return (4 if self.errors else 0) | (16 if self.out else 0) | (32 if self.esr & self.ese else 0)

    def write_raw(self, data):
        msg = data.decode().rstrip("\n")
        self.log.append(msg)
        for part in msg.split(";"):
            self._exec(part.strip())

    def read(self, count):
        if not self.out:
            raise pyvisa.errors.VisaIOError(constants.StatusCode.error_timeout)
        chunk, self.out = self.out[:count], self.out[count:]
        st = constants.StatusCode.success_max_count_read if self.out else constants.StatusCode.success_termination_character_read
        return chunk, st

    def read_bytes(self, count, break_on_termchar=False):
        return self.read(count)[0]

    # --- 장비 쪽 ---
    def _tick(self):
        if self.sweeping and time.monotonic() >= self.sweep_end:
            self.sweeping = False
            if self.cfg.get("error_at_sweep") == self.sweeps:
                self.errors.append('-200,"Execution error"')
        if self.opc_pending and not self.sweeping:
            self.esr |= 1
            self.opc_pending = False

    def _say(self, s):
        self.out += (s if isinstance(s, bytes) else s.encode()) + b"\n"

    def _data(self, values):
        if self.fmt == "REAL":
            raw = struct.pack(("<" if self.bord == "SWAP" else ">") + "%dd" % len(values), *values)
            n = str(len(raw))
            self._say(b"#" + str(len(n)).encode() + n.encode() + raw)
        else:
            self._say(",".join(repr(float(v)) for v in values))

    def _exec(self, c):
        cfg, u = self.cfg, c.upper()
        if c in cfg.get("reject", ()):
            self.errors.append('-113,"Undefined header"')
            return
        if u == "*CLS":
            self.errors.clear()
            self.esr = 0
        elif u.startswith("*ESE "):
            self.ese = int(c.split()[1])
        elif u.startswith("*SRE "):
            self.sre = int(c.split()[1])
        elif u == "*ESR?":
            self._say(str(self.esr))
            self.esr = 0
        elif u == "*STB?":
            self._say(str(self.read_stb()))
        elif u == "*OPC":
            self.opc_pending = True
            self._tick()
        elif u == "*OPC?":
            self._say("1")
        elif u == "*IDN?":
            self._say(cfg.get("idn", OK_IDN))
        elif u == "SYST:ERR?":
            self._say(self.errors.pop(0) if self.errors else '0,"No error"')
        elif u.endswith(":PAR:CAT?"):
            self._say(cfg.get("catalog", "'TRC1,S21,TRC2,S11'"))
        elif u in ("INIT:CONT:ALL OFF", "INIT:CONT:ALL ON"):
            self.cont = u.endswith("ON")
        elif u.startswith("CALC1:PAR:SEL "):
            self.sel = c.split(" ", 1)[1]
        elif u == "FORM REAL,64":
            self.fmt = "REAL"
        elif u == "FORM ASC":
            self.fmt = "ASC"
        elif u == "FORM:BORD SWAP":
            self.bord = "SWAP"
        elif u in ("SYST:DISP:UPD OFF", "SYST:DISP:UPD ON"):
            self.disp = u.endswith("ON")
        elif u == "CALC1:DATA:STIM?":
            self._data(FREQS)
        elif u == "SENS1:SWE:TIME?":
            self._say(str(cfg.get("sweep_s", 0.05)))
        elif u == "SENS1:SWE:COUN?":
            self._say("1")
        elif u == "SENS1:BAND?":
            self._say("1000")
        elif u == "SOUR1:POW?":
            self._say("-10")
        elif u == "INIT1:IMM":
            if self.cont:
                self.errors.append('-213,"Init ignored"')
                return
            self.sweeps += 1
            self.sweeping = True
            dur = float("inf") if cfg.get("hang_at_sweep") == self.sweeps else cfg.get("sweep_s", 0.05)
            self.sweep_end = time.monotonic() + dur
        elif u == "CALC1:DATA:CALL:CAT?":
            self._say(cfg.get("sparams", "'S11,S12,S21,S22'"))
        elif u == "CALC1:DATA:CALL? SDAT":      # 목록 순서대로 S-파라미터마다 (실수, 허수) x 주파수
            z = np.concatenate([TRUTH[p] for p in cfg.get("sparams", "'S11,S12,S21,S22'").strip("'").split(",")])
            v = np.empty(2 * z.size)
            v[0::2], v[1::2] = z.real, z.imag
            if cfg.get("short_data"):
                v = v[:-2]
            self._data(v)
        else:
            self.errors.append('-113,"Undefined header"')


class FakeRM:
    VisaManufacturerName = "Fake VISA"
    visalib = "FakeVisaLibrary"
    last = None
    selected = None

    def __init__(self, cfg):
        self.cfg = cfg

    def open_resource(self, resource_name, open_timeout=None, access_mode=None):
        if self.cfg.get("not_found"):
            raise pyvisa.errors.VisaIOError(constants.StatusCode.error_resource_not_found)
        FakeRM.last = FakeZNA(self.cfg)
        return FakeRM.last

    def close(self):
        pass


def use_fake(cfg=None):
    def get_rm(cls, visa_select):
        FakeRM.selected = visa_select
        if (cfg or {}).get("no_dll"):
            raise OSError("Could not open VISA library")
        return FakeRM(cfg or {})
    VS.VisaSession.get_resource_manager = classmethod(get_rm)


results = []


def check(name, cond):
    results.append((name, bool(cond)))
    print(("PASS " if cond else "FAIL ") + name)


def expect_error(label, fn, text, exc=vna.VnaError):
    try:
        fn()
        check(label, False)
    except exc as ex:
        ok = text in str(ex)
        check(label, ok)
        if not ok:
            print("   ->", ex)


# ---------- zna_common ----------
check("placeholder resource is reported", any("ZNA_RESOURCE" in e for e in vna.check_settings()))
vna.ZNA_RESOURCE = "TCPIP::10.0.0.99::hislip0::INSTR"
check("settings ok after filling resource", vna.check_settings() == [])
check("list parse", vna.parse_list("'S11, S12'\n") == ["S11", "S12"] and vna.parse_list("''") == [])
check("all four S-parameters are required", vna.REQUIRED_PARAMS == tuple(FOUR))
for wrong in ("S21", (), ("Trc1",)):
    vna.REQUIRED_PARAMS = wrong
    check(f"REQUIRED_PARAMS = {wrong!r} reported", any("REQUIRED_PARAMS" in e for e in vna.check_settings()))
vna.REQUIRED_PARAMS = tuple(FOUR)

use_fake()
v = vna.Vna()
info = v.open()
dev = FakeRM.last
check("R&S VISA selected", str(FakeRM.selected).strip("'\"").lower() == "rs")
check("open info", info["n_freq"] == N_F and info["params"] == FOUR and info["timeout_ms"] == 10000
      and info["idn"] == OK_IDN and np.allclose(info["freq_hz"], FREQS) and info["sweep_time_s"] == 0.05)
log = dev.log
check("no *RST sent", not any("*RST" in m.upper() for m in log))
check("INIT:CONT:ALL OFF before STIM", log.index("INIT:CONT:ALL OFF") < log.index("CALC1:DATA:STIM?"))
check("STIM read as REAL,64 little endian", log.index("FORM REAL,64") < log.index("CALC1:DATA:STIM?")
      and log.index("FORM:BORD SWAP") < log.index("CALC1:DATA:STIM?"))
check("display off, single sweep", dev.disp is False and dev.cont is False and dev.sel == "'TRC1'")
n0 = len(log)
s = v.sweep()
check("sweep shape", s.shape == (4, N_F) and s.dtype == np.complex128)
check("sweep values of S11, S12, S21, S22 (exact)", all(np.array_equal(s[i], TRUTH[p]) for i, p in enumerate(FOUR)))
new = log[n0:]
check("sweep: INIT1:IMM;*OPC then data", "INIT1:IMM;*OPC" in new
      and new.index("INIT1:IMM;*OPC") < new.index("CALC1:DATA:CALL? SDAT") and sum("DATA:" in m for m in new) == 1)
check("sweep waited for completion", dev.sweeps == 1 and not dev.sweeping)
check("error queue polled after each command", new.count("*STB?") >= 2)
v.close()
check("close restores", dev.cont is True and dev.fmt == "ASC" and dev.disp is True and log[-2:] == ["<GTL>", "<close>"])
v.close()  # 두 번 불러도 됨

# 스윕 시간 측정 (가짜 스윕 0.2 s): 기다림 오버헤드가 작은지
use_fake({"sweep_s": 0.2})
v = vna.Vna(); v.open()
t0 = time.monotonic(); v.sweep(); dt = time.monotonic() - t0
check(f"sweep wait overhead small ({dt:.3f} s for 0.2 s sweep)", 0.2 <= dt < 0.3)
v.close()

for label, order in (("other order", "S21,S11,S22,S12"), ("S21 twice", "S21,S11,S21,S22,S12"),
                     ("3-port calibration", "S11,S12,S13,S21,S22,S23,S31,S32,S33")):
    use_fake({"sparams": f"'{order}'"})
    v = vna.Vna(); info2 = v.open(); s2 = v.sweep()
    check(f"{label}: every S-parameter once, each row holds its own values",
          sorted(info2["params"]) == sorted(set(order.split(","))) and s2.shape == (len(info2["params"]), N_F)
          and all(np.array_equal(s2[i], TRUTH[p]) for i, p in enumerate(info2["params"])))
    v.close()

for label, cfg, text in (
        ("only S21 available", {"sparams": "'S21'"}, "S11, S12, S22 를 읽을 수 없습니다"),
        ("no S-parameter available", {"sparams": "''"}, "없음"),
        ("no trace on the channel", {"catalog": "''"}, "trace 가 없습니다"),
        ("error at open -> VnaError", {"reject": ("SYST:DISP:UPD OFF",)}, "Undefined header"),
        ("non-R&S IDN rejected", {"idn": "Keysight Technologies,N5227B,MY1234,A.10"}, "not supported"),
        ("resource not found", {"not_found": True}, "연결"),
        ("VISA DLL missing", {"no_dll": True}, "연결")):
    use_fake(cfg)
    v = vna.Vna()
    expect_error(label, v.open, text)
    v.close()

use_fake({"short_data": True})
v = vna.Vna(); v.open()
expect_error("short data raises", v.sweep, "예상")
v.close()

use_fake({"error_at_sweep": 2})
v = vna.Vna(); v.open(); v.sweep()
expect_error("instrument error during sweep -> VnaError", v.sweep, "Execution error")
v.close()

use_fake({"hang_at_sweep": 2})
v = vna.Vna(); v.open(); v.sweep()
v.opc_timeout_ms = 300
t0 = time.monotonic()
expect_error("sweep never ends -> timeout VnaError", v.sweep, "스윕")
check("timeout honoured", time.monotonic() - t0 < 1.5)
v.close()
check("close after timeout restores", FakeRM.last.cont is True and FakeRM.last.closed)

# 스윕을 기다리는 중 Ctrl+C 가 바로 먹는지 (가짜 스윕 3 s)
use_fake({"sweep_s": 3.0})
v = vna.Vna(); v.open()
threading.Timer(0.3, _thread.interrupt_main).start()
t0 = time.monotonic()
try:
    v.sweep()
    check("Ctrl+C during sweep wait", False)
except KeyboardInterrupt:
    check(f"Ctrl+C during sweep wait ({time.monotonic() - t0:.2f} s)", time.monotonic() - t0 < 1.0)
v.close()
check("close after Ctrl+C restores", FakeRM.last.cont is True and FakeRM.last.fmt == "ASC" and FakeRM.last.closed)

# ---------- 02_xy_scan ----------
scan = importlib.import_module("02_xy_scan")
check("02 looks for the shared modules in 00_Common", os.path.normcase(scan.COMMON_DIR) == os.path.normcase(COMMON))
check("02 uses the same 00_zna_common / 00_motion_common_pnf objects",
      scan.vna is vna and scan.mc is sys.modules["00_motion_common_pnf"]
      and scan.S is scan.mc.S and scan.BOARD_ID is scan.mc.BOARD_ID and scan.PULSE_PER_MM == 2000)
srcs = [n for n in os.listdir(MOD) if n.endswith(".py")]
check("PNF code uses only the PNF motion module, kept once in 00_Common",
      os.path.normcase(os.path.dirname(os.path.abspath(scan.mc.__file__))) == os.path.normcase(COMMON)
      and len(srcs) >= 4 and not any(n.startswith(("00_motion_common", "00_zna_common")) for n in srcs)
      and not any("00_motion_common_fsm" in open(os.path.join(MOD, n), encoding="utf-8").read() for n in srcs))
codes = [os.path.join(d, n) for d in (MOD, COMMON) for n in os.listdir(d) if n.endswith(".py")]
check("control code never uses the test-only fake_fastech",
      len(codes) >= 7 and not any("fake_fastech" in open(p, encoding="utf-8").read() for p in codes))
tr = importlib.import_module("01_travel_range_test")
check("01 binds 00_motion_common_pnf names",
      tr.mc is scan.mc and tr.CW == 1 and tr.CCW == 0 and tr.S is tr.mc.S and tr.LIMIT_MASK == tr.mc.LIMIT_MASK
      and os.path.basename(tr.LIMITS_FILE) == "axis_limits.json" and not tr.check_settings())
tmp = tempfile.mkdtemp(prefix="pnf_zna_")     # 시험 기록은 임시 폴더에만
scan.LOG_DIR = tmp
scan.mc.connect = lambda *a, **k: (_ for _ in ()).throw(AssertionError("must not connect to drives"))

frames = scan.spec_frames()
plan, errs = scan.build_plan(frames)
check("build_plan 125x125", not errs and plan["n"] == 125)

use_fake()
ctx = {"frames": frames, "plan": plan, "done_k": None, "log": None, "vna": None, "vinfo": None, "resume": None}
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    ok = scan.open_vna(ctx)
check("open_vna ok", ok and "측정 포함 예상 시간" in buf.getvalue() and "R&S ZNA" in buf.getvalue())
print(buf.getvalue())

with contextlib.redirect_stdout(io.StringIO()):
    log = scan.ScanLog(plan, ctx["vinfo"])
for p in plan["path"][:3]:
    d = scan.measure_at_point(ctx, p)
    log.point(p, plan["center"], {"x": 1, "y": -2, "z": 0}, 0.123, 1.0, d)
log.flush()
log.close("done", "test")
base = log.json_path[:-5]
meta = json.load(open(log.json_path, encoding="utf-8"))
sd = np.load(base + "_sdata.npy", mmap_mode="r")
check("sdata shape", sd.shape == (len(plan["path"]), 4, N_F))
check("sdata rows written", np.array_equal(sd[0, 0], TRUTH["S11"]) and np.array_equal(sd[2, 2], TRUTH["S21"]))
check("sdata unmeasured NaN", np.isnan(sd[3]).all())
check("freq file", np.array_equal(np.load(base + "_freq_hz.npy"), FREQS))
check("json vna meta", meta["vna"]["data_shape"] == [len(plan["path"]), 4, N_F] and meta["vna"]["params"] == FOUR and "freq_hz" not in meta["vna"]
      and meta["vna"]["model"] == "R&S ZNA" and meta["vna"]["module"] == "00_zna_common"
      and meta["settings"]["USE_VNA"] is True and meta["status"] == "done")
csv_lines = open(base + ".csv", encoding="utf-8-sig").read().splitlines()
check("csv header/rows", csv_lines[0].split(",")[8] == "meas_s" and len(csv_lines) == 4 and csv_lines[1].split(",")[8] == "0.123")
del sd
ctx["vna"].close()

use_fake({"error_at_sweep": 2})
ctx["vna"] = vna.Vna(); ctx["vinfo"] = ctx["vna"].open(); ctx["vna"].sweep()
expect_error("measure_at_point -> ScanAbort", lambda: scan.measure_at_point(ctx, plan["path"][5]), "점 5", scan.ScanAbort)
ctx["vna"].close()

check("measure_at_point None without VNA", scan.measure_at_point({"vna": None}, plan["path"][0]) is None)

# session(): VNA 주소가 비어 있으면 드라이브에 연결하기 전에 멈춰야 한다
vna.ZNA_RESOURCE = "TCPIP::<ZNA IP>::hislip0::INSTR"
for dry in (True, False):
    scan.DRY_RUN = dry
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        scan.session()
    out = buf.getvalue()
    check(f"session DRY_RUN={dry} stops before drives",
          ("[알림] R&S ZNA" in out) if dry else ("[중단] R&S ZNA 설정" in out and "00_zna_common.py" in out and "ZNA_RESOURCE 에 ZNA 주소" in out))

bad = [n for n, ok in results if not ok]
print(f"\n{len(results) - len(bad)}/{len(results)} passed" + (f"; FAILED: {bad}" if bad else ""))
