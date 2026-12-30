# -*- coding: utf-8 -*-
"""test_fsm_measure.py : 02_fsm_measure 통합 측정, 99_fsm_measure_test, 01_range_test_m5 를 가짜 드라이브로 시험 (모터·VNA 에 연결하지 않음).

실행 (02_FSM 폴더에서): ..\\.venv\\Scripts\\python.exe -X utf8 tests\\test_fsm_measure.py
기계 치수·환산값은 시험용으로 지어낸 값이다 (실제 값 아님). 파일은 임시 폴더에만 쓴다.
"""
import contextlib
import io
import json
import os
import shutil
import struct
import sys
import tempfile
import unittest
from unittest import mock
from importlib import import_module

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FSM_DIR = os.path.dirname(HERE)
COMMON = os.path.join(os.path.dirname(FSM_DIR), "00_Common")        # 00_motion_common_fsm, 00_zna_common, fastech
sys.path[:0] = [HERE, FSM_DIR, COMMON]

import fake_fsm                                     # noqa: E402

mc = import_module("00_motion_common_fsm")
fake_fsm.install(mc)                                # 다른 모듈을 부르기 전에 실제 FAS 를 막는다
fsm = import_module("02_fsm_measure")
db, df = fsm.db, fsm.df

STROKE = {"M1": 571520, "M2": 571369}
SCALE = {"M1": 1000.0, "M2": 1000.0, "M3": 100.0, "M4": 100.0, "M5": 8000.0}
SIGN = {"M3": 1, "M4": -1, "M5": 1}
ZERO = -80000                                       # M5 원점 -> 0도 (pulse)
TRAVEL = 400.0 - (120.0 + 150.0)                    # OUTER_DIST_MM - (length_mm + focal_mm)


def read_bytes(path):
    with open(path, "rb") as f:
        return f.read()


def read_mat(path):
    """1x1 cell 안에 1xN double 이 든 MAT 5 파일 -> (변수 이름, 값). 저장 코드와 따로 만든 읽기."""
    b = read_bytes(path)
    assert b[124:128] == b"\x00\x01IM", "MAT 5 머리말이 아님"

    def element(pos):
        kind, size = struct.unpack_from("<II", b, pos)
        return kind, pos + 8, pos + 8 + size, pos + 8 + size + (-size % 8)

    def matrix(pos):
        kind, p, end, _ = element(pos)
        assert kind == 14, "miMATRIX 가 아님"
        parts = []
        while p < end:
            k, a, z, p2 = element(p)
            parts.append((k, a, z, p))
            p = p2
        cls = b[parts[0][1]]
        dims = struct.unpack_from("<ii", b, parts[1][1])
        return cls, dims, b[parts[2][1]:parts[2][2]].decode(), parts[3]

    cls, dims, name, inner = matrix(128)
    assert (cls, dims) == (1, (1, 1)), "1x1 cell 이 아님"
    cls, dims, _, (kind, a, z, _) = matrix(inner[3])
    v = np.frombuffer(b[a:z], "<f8")
    assert (cls, kind, dims) == (6, 9, (1, v.size)), "1xN double 이 아님"
    return name, v


# 차례로 답할 값. 0도·M1·M2·진행·장착·대상 준비 질문이 나오는 경우별
FIRST = ["y", "y", "y", "y"]        # M3·M4 0도 확인, 진행, M5 한 바퀴 돌 자리 확인, 장착 확인 (그 뒤 대상마다 y)
FOCUS = ["Ka"] + FIRST              # focus 실행. M5 의 0도 기록이 있으면 한 바퀴 질문이 없어 y 가 하나 남는다
AGAIN = ["y", "y"]                  # 기록된 각도 확인, 진행 (초점은 이미 맞음)
KEEP = "맞춘 뒤로 혼이 움직이지 않았으면"       # M1·M2 를 그대로 쓰겠냐는 질문


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="fsm_test_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.root = os.path.join(self.tmp, "data")
        fake_fsm.BLOCKED.clear()
        # M1 은 -LIMIT 이, M2 는 +LIMIT 이 시편에서 먼 쪽인 기계로 흉내 냄
        self.sim = fake_fsm.install(mc, {"M1": (-200000, -200000 + STROKE["M1"]), "M2": (-150000, -150000 + STROKE["M2"])})
        ax = self.sim.ax["M5"]              # 장비에서 본 것: 센서가 한 바퀴 중 352.7 도에서 켜져 있고 원점은 꺼짐 -> 켜짐 경계
        ax.sensor, ax.home, ax.turn = lambda mech: mech / SCALE["M5"] % 360 < 352.7, 0.0, 360 * SCALE["M5"]
        ax.base, ax.coast = 350 * SCALE["M5"], 7500         # 처음에는 실제 0도 (원점에서 -10 도) 에 있음
        ax.param.update({14: 50000, 15: 70000, 16: 50})
        self.vna = fake_fsm.FakeVna(self.sim)
        self.patch(mc, PULSE_PER_UNIT=dict(SCALE), ZERO_FROM_ORIGIN_PULSE={"M5": ZERO})
        self.patch(df, WRITE_RETRY_S=0.1)
        self.patch(fsm, time=mc.time, vna=self.vna, USE_VNA=True, DRY_RUN=False, STATE_FILE=os.path.join(self.tmp, "state.json"),
                   OUTER_LIMIT={"M1": "-", "M2": "+"}, OUTER_DIST_MM={"M1": 400.0, "M2": 400.0},
                   HOLDER_HALF_WIDTH_MM=100.0, HOLDER_HALF_DEPTH_MM=10.0, ANGLE_SIGN=dict(SIGN),
                   ROT_DEG_S={a: 5.0 for a in fsm.ROTARY}, ROT_RANGE_DEG={a: 90.0 for a in fsm.ROTARY})
        specs = {k: dict(v, freq_ghz=None) for k, v in db.ANTENNAS.items()}          # 채워 둔 실제 값과 관계없이 시험
        specs["Ka"].update(focal_mm=150.0, length_mm=120.0)
        specs["K"].update(focal_mm=130.0, length_mm=120.0)
        self.patch(db, ANTENNAS=specs)

    def patch(self, mod, **kw):
        for k, v in kw.items():
            self.addCleanup(setattr, mod, k, getattr(mod, k))
            setattr(mod, k, v)

    def tearDown(self):
        self.assertEqual(fake_fsm.BLOCKED, [])
        self.assertEqual(self.sim.violations, [])
        self.assertEqual(self.sim.moving(), [])
        self.assertFalse(self.vna.connected)

    def run_main(self, items, argv=(), **kw):
        out = io.StringIO()
        with fake_fsm.answers(items, **kw) as asked, contextlib.redirect_stdout(out):
            fsm.main(list(argv))
        self.out, self.asked = out.getvalue(), asked
        return self.out

    def inputs(self, antenna="Ka", targets="FSS", top="30", step="15"):
        return [antenna, self.root, "T1", targets, top, step]

    def asked_keep(self):
        return any(KEEP in p for p in self.asked)

    def travel(self):
        """먼 쪽 리미트에서 시편 쪽으로 나와 있는 거리 (mm)."""
        m1, m2 = self.sim.ax["M1"], self.sim.ax["M2"]
        return round((m1.pos - m1.lo) / 1000, 3), round((m2.hi - m2.pos) / 1000, 3)

    def deg(self, axis, sweep):
        return (sweep[axis] - (ZERO if axis == "M5" else 0)) / SCALE[axis] * SIGN[axis]

    def files(self):
        return sorted(os.path.relpath(os.path.join(d, f), self.root) for d, _, fs in os.walk(self.root) for f in fs)

    def log(self):
        d = os.path.join(self.root, "T1_log")
        with open(os.path.join(d, sorted(os.listdir(d))[-1]), encoding="utf-8") as f:
            return json.load(f)


class TestRun(Base):
    def test_full_sequence(self):
        """초점 설정 -> TE 0·15·30 -> TM 0·15·30, 끝나면 모두 0도."""
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("완료: 6 점", out)
        got = [(round(self.deg("M3", s)), round(self.deg("M4", s)), round(self.deg("M5", s))) for s in self.vna.sweeps]
        self.assertEqual(got, [(0, 0, 0), (0, 0, 15), (0, 0, 30), (90, 90, 0), (90, 90, 15), (90, 90, 30)])
        for s in self.vna.sweeps:                   # 먼 쪽 리미트에서 TRAVEL 만큼 시편 쪽
            self.assertAlmostEqual(s["M1"] - self.sim.ax["M1"].lo, TRAVEL * 1000, delta=1)
            self.assertAlmostEqual(self.sim.ax["M2"].hi - s["M2"], TRAVEL * 1000, delta=1)
        self.assertEqual([self.sim.ax[a].pos for a in fsm.ROTARY], [0, 0, ZERO])
        log = self.log()
        self.assertEqual((log["status"], len(log["points"]), log["antenna"]["name"], log["focus"]["mode"]),
                         ("done", 6, "Ka", "set"))
        self.assertEqual(log["settings"]["zero_pulse"], {"M3": 0, "M4": 0, "M5": ZERO})

    def test_saved_values(self):
        """폴더마다 그 자세에서 스윕한 값이 이전 데이터와 같은 형식으로 들어 있다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        for k, (pol, deg) in enumerate([(p, d) for p in ("TE", "TM") for d in ("0", "15", "30")]):
            d = os.path.join(self.root, "T1" + pol, "Kaband", deg, "FSS")
            name, freq = read_mat(os.path.join(d, "Freq_FSS.mat"))
            self.assertEqual((name, list(freq)), ("freq_data", list(self.vna.freq)))
            for i, sp in enumerate(self.vna.params):
                name, mag = read_mat(os.path.join(d, f"{sp}_MagdB_FSS.mat"))
                name2, phase = read_mat(os.path.join(d, f"{sp}_Phase_FSS.mat"))
                self.assertEqual((name, name2), (f"{sp}_mag_dB_data", f"{sp}_phase_data"))
                np.testing.assert_allclose(10 ** (mag / 20) * np.exp(1j * np.radians(phase)), self.vna.data[k][i])
                self.assertTrue((np.abs(phase) <= 180).all())
                if sp == "S21":
                    for kind, v in (("MagdB", mag), ("Phase", phase)):
                        text = read_bytes(os.path.join(d, f"S21_{kind}_FSS.txt")).decode()
                        np.testing.assert_allclose([float(x) for x in text.split(",")], v)
            self.assertTrue(df.same_freq(d, self.vna.freq))
        self.assertFalse([f for f in self.files() if f.endswith(".tmp")])

    def test_axes_do_not_overlap(self):
        """M5, M3·M4, M1·M2 는 서로 같이 움직이지 않는다."""
        seen = set()
        self.sim.hooks.append((lambda s: seen.add(frozenset(s.moving())) and False, None))
        self.run_main(self.inputs() + FIRST + ["y"])
        self.assertLessEqual({frozenset(g) for g in (("M1", "M2"), ("M3", "M4"), ("M5",))}, seen)
        for g in seen:
            self.assertTrue(any(g <= set(ok) for ok in (("M1", "M2"), ("M3", "M4"), ("M5",))), g)

    def test_limit_moves_are_slow_and_outward(self):
        self.run_main(self.inputs() + FIRST[:3] + ["n"])            # 장착 확인에서 중단: 리미트에 서 있어야 함
        vel = {m["axis"]: m for m in self.sim.moves if m["kind"] == "vel"}
        self.assertEqual(set(vel), {"M1", "M2"})
        self.assertTrue(all(m["pps"] <= 3000 for m in vel.values()))
        self.assertEqual((self.sim.ax["M1"].pos, self.sim.ax["M2"].pos), (self.sim.ax["M1"].lo, self.sim.ax["M2"].hi))
        self.assertEqual(self.sim.estops, [])

    def test_second_run_skips_focus(self):
        self.run_main(self.inputs() + FIRST + ["y"])
        n = len(self.sim.moves)
        out = self.run_main(self.inputs(targets="PEC") + AGAIN + ["y"])
        self.assertIn("이미 Ka 초점에 맞춰져 있어", out)
        self.assertIn("완료: 6 점", out)
        self.assertNotIn("0도를 지금 자세로 정합니다", out)
        self.assertFalse([m for m in self.sim.moves[n:] if m["axis"] in fsm.LINEAR])

    def test_antenna_change_sets_focus_again(self):
        self.run_main(self.inputs() + FIRST + ["y"])
        self.run_main(self.inputs(antenna="K", targets="Air") + AGAIN + ["y", "y"])
        self.assertAlmostEqual(self.sim.ax["M1"].pos - self.sim.ax["M1"].lo, (TRAVEL + 20) * 1000, delta=1)
        self.assertIn(os.path.join("T1TE", "Kband", "0", "Air", "Freq_FSS.mat"), self.files())

    def test_changed_values_set_focus_again(self):
        """환산값, 리미트 방향, 거리를 고치면 맞춰 둔 위치를 쓰지 않는다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        for mod, kw in ((mc, {"PULSE_PER_UNIT": {**SCALE, "M1": 1058.0}}), (fsm, {"OUTER_LIMIT": {"M1": "+", "M2": "-"}}),
                        (fsm, {"OUTER_DIST_MM": {"M1": 401.0, "M2": 400.0}})):
            with self.subTest(kw), mock.patch.multiple(mod, **kw):
                self.assertIn("초점 위치로 맞춥니다", self.run_main(self.inputs(targets="PEC") + ["y", "n"]))

    def test_linear_power_cycle_asks_again(self):
        """M1·M2 드라이브만 꺼졌다 켜졌으면 (M5 의 0도는 살아 있음) 혼이 그대로인지 묻고 그 자리를 쓴다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        self.sim.power_cycle(fsm.LINEAR)
        n = len(self.sim.moves)
        out = self.run_main(self.inputs(targets="PEC") + ["y", "y", "y", "y"])     # 각도, M1·M2 그대로, 진행, 대상
        self.assertIn("완료: 6 점", out)
        self.assertEqual(self.log()["focus"]["mode"], "keep")
        self.assertFalse([m for m in self.sim.moves[n:] if m["axis"] in fsm.LINEAR])

    def test_power_cycle_with_servo_on_elsewhere(self):
        """전원을 켠 뒤 다른 프로그램이 서보를 켜면 카운터 0 이 옛 기록과 같아 보인다 -> 그래도 M1·M2 와 각도를 묻는다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        self.sim.power_cycle(fsm.LINEAR)
        self.run_main(self.inputs(targets="PEC") + ["y", "y", "y", "y"])
        self.sim.power_cycle(fsm.LINEAR)
        for ax in self.sim.ax.values():
            ax.servo = True
        out = self.run_main(self.inputs(targets="Air") + ["y", "", "n"])
        self.assertIn("M3 +0.00 도", out)
        self.assertTrue(self.asked_keep())
        self.assertIn("초점 위치로 맞춥니다", out)

    def test_servo_on_elsewhere_after_focus_day(self):
        """초점을 맞춘 뒤 전원을 껐다 켜고 다른 프로그램이 서보를 켬 (카운터가 71 pulse 튐) -> 그대로 쓸지 묻는다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        for target in ("PEC", "Air"):               # 두 번째는 '그대로 씀' 의 기록(71) 과 튄 위치(71)가 같은 경우
            self.sim.power_cycle(fsm.LINEAR)
            for a in fsm.LINEAR:
                self.sim.ax[a].servo, self.sim.ax[a].pos = True, 71.0
            out = self.run_main(self.inputs(targets=target) + ["y", "y", "y", "y"])
            self.assertTrue(self.asked_keep())
            self.assertIn("완료: 6 점", out)
            self.assertEqual(self.log()["focus"]["mode"], "keep")

    def test_moved_horn_is_not_kept(self):
        """카운터가 기록한 자리도 0 근처도 아니면 서보가 꺼져 있어도 그대로 쓰겠냐고 묻지 않는다."""
        for name in ("서보 ON", "서보 OFF", "전원 재투입 뒤 밀림"):
            with self.subTest(name):
                self.doCleanups()
                self.setUp()
                self.run_main(self.inputs() + FIRST + ["y"])
                if name == "전원 재투입 뒤 밀림":
                    self.sim.power_cycle(fsm.LINEAR)
                self.sim.ax["M1"].servo = name == "서보 ON"
                self.sim.ax["M1"].pos += 3000
                out = self.run_main(self.inputs(targets="PEC") + ["y", "n"])
                self.assertFalse(self.asked_keep())
                self.assertIn("기록한 초점 위치와 다릅니다", out)
                self.assertIn("초점 위치로 맞춥니다", out)

    def test_servo_off_at_focus_asks(self):
        self.run_main(self.inputs() + FIRST + ["y"])
        for a in fsm.LINEAR:
            self.sim.ax[a].servo = False
        self.sim.ax["M1"].pos += 150
        out = self.run_main(self.inputs(targets="PEC") + ["y", "y", "y", "y"])
        self.assertIn("완료: 6 점", out)
        self.assertTrue(self.asked_keep())
        self.assertIn("M1 는 기록한 초점 위치와 +0.150 mm 다릅니다", out)
        self.assertNotIn("M2 는 기록한 초점 위치와", out)

    def test_redefine_zero(self):
        self.run_main(self.inputs() + FIRST + ["y"])
        self.sim.ax["M3"].pos += 40
        out = self.run_main(self.inputs(targets="PEC") + ["z"] + FIRST + ["y"])
        self.assertIn("완료: 6 점", out)
        self.assertEqual(self.log()["settings"]["zero_pulse"]["M3"], 40)
        self.assertEqual(len([m for m in self.sim.moves if m["kind"] == "org"]), 2)      # M5 는 다시 찾음
        self.assertEqual(self.sim.ax["M3"].pos, 40)

    def test_multiple_targets(self):
        out = self.run_main(self.inputs(targets="Air,PEC,FSS", top="0")[:5] + FIRST + ["y", "y", "y"])
        self.assertIn("완료: 6 점", out)
        for t in ("Air", "PEC", "FSS"):
            for pol in ("TE", "TM"):
                self.assertIn(os.path.join("T1" + pol, "Kaband", "0", t, "Freq_FSS.mat"), self.files())

    def test_target_prompt_needs_y(self):
        """잘못 눌린 Enter 나 n 으로는 움직이지 않고 다시 묻는다."""
        n = []
        out = self.run_main(self.inputs() + FIRST + [lambda: n.append(len(self.sim.moves)) or "", "n",
                                                     lambda: n.append(len(self.sim.moves)) or "y"])
        self.assertIn("완료: 6 점", out)
        self.assertEqual(n[0], n[1])

    def test_type_ahead_is_dropped(self):
        keys = ["\r", "y"]
        with mock.patch.object(fsm.msvcrt, "kbhit", lambda: bool(keys)), \
                mock.patch.object(fsm.msvcrt, "getwch", lambda: keys.pop(0)), \
                mock.patch.object(fsm.sys, "stdin", mock.Mock(isatty=lambda: True)), fake_fsm.answers(["n"]):
            self.assertFalse(fsm.yes("?"))
        self.assertEqual(keys, [])

    def test_starts_on_outer_limit(self):
        self.sim.ax["M1"].pos = float(self.sim.ax["M1"].lo)
        self.assertIn("완료: 6 점", self.run_main(self.inputs() + FIRST + ["y"]))

    def test_focus_only(self):
        out = self.run_main(FOCUS, ["focus"])
        self.assertIn("초점 설정 완료", out)
        self.assertFalse(os.path.exists(self.root))
        out = self.run_main(self.inputs() + AGAIN + ["y"])          # 이어서 통합 측정: M1·M2 는 건너뜀
        self.assertIn("이미 Ka 초점에 맞춰져 있어", out)

    def test_focus_only_without_rotary_values(self):
        """M3~M5 를 아직 조사하지 않았으면 M1·M2 만 연결하고 시편 각도를 따로 묻는다."""
        self.patch(mc, PULSE_PER_UNIT={**SCALE, "M5": None})
        out = self.run_main(["Ka", "y", "y", "n"], ["focus"])
        self.assertIn("시편 각도를 확인하지 않음", out)
        self.assertFalse([m for m in self.sim.moves if m["kind"] == "abs"])
        out = self.run_main(FOCUS, ["focus"])
        self.assertIn("초점 설정 완료", out)
        self.assertEqual({m["axis"] for m in self.sim.moves}, {"M1", "M2"})
        self.assertIn("회전축은 움직이지 않음", out)

    def test_motion_only_writes_nothing(self):
        self.patch(fsm, USE_VNA=False)
        self.assertIn("완료: 6 점", self.run_main(self.inputs() + FIRST + ["y"]))
        self.assertFalse(os.path.exists(self.root))

    def test_servo_on_jump_is_corrected(self):
        """서보를 켤 때 튄 만큼은 0도 기준에 들어가지 않는다."""
        self.sim.ax["M3"].jump = 70
        self.assertIn("완료: 6 점", self.run_main(self.inputs() + FIRST + ["y"]))
        self.assertEqual(self.vna.sweeps[0]["M3"], 0)


class TestStop(Base):
    def interrupt_when(self, cond):
        def interrupt(sim):
            raise KeyboardInterrupt
        self.sim.hooks.append((cond, interrupt))

    def test_ctrl_c_while_moving(self):
        self.interrupt_when(lambda s: s.ax["M5"].vel and len(self.vna.sweeps) == 1)
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("[중단] Ctrl+C", out)
        self.assertEqual(set(self.sim.stops), set(mc.AXES))
        self.assertEqual(self.sim.estops, [])
        self.assertEqual(self.log()["status"], "aborted")
        # 중간에 멈췄어도 0도 기준은 남아 있고, s 로 이어 하면 남은 점만 잰다
        out = self.run_main(self.inputs() + ["y", "s", "y", "y"])
        self.assertIn("완료: 5 점", out)
        self.assertEqual(len(self.vna.sweeps), 6)

    def test_abort_during_focus_forces_full_focus(self):
        self.run_main(self.inputs() + FIRST + ["y"])
        self.interrupt_when(lambda s: s.ax["M1"].vel)
        self.assertIn("[중단] Ctrl+C", self.run_main(self.inputs(antenna="K") + AGAIN))
        out = self.run_main(self.inputs(targets="PEC") + AGAIN + ["y", "y"])        # 처음 안테나로 돌아와도 다시 맞춤
        self.assertIn("초점 위치로 맞춥니다", out)
        self.assertIn("완료: 6 점", out)

    def test_horns_retreat_before_rotation(self):
        """M5 가 기울고 M3·M4 가 90도인 채 멈춘 뒤 안테나를 바꾸면: 후퇴 -> M5·M3·M4 0도 -> 장착 확인."""
        self.interrupt_when(lambda s: len(self.vna.sweeps) == 6)
        self.run_main(self.inputs() + FIRST + ["y"])
        self.assertEqual((round(self.deg("M5", {"M5": self.sim.ax["M5"].pos})), self.sim.ax["M3"].pos), (30, 9000))
        n, at_mount = len(self.sim.moves), []

        def look(prompt):
            if "장착이 끝났고" in prompt:
                at_mount.append([self.sim.ax[a].pos for a in fsm.ROTARY])
        self.run_main(self.inputs(antenna="K") + AGAIN + ["n"], on_prompt=look)
        self.assertEqual([m["axis"] for m in self.sim.moves[n:]], ["M1", "M2", "M5", "M3", "M4"])
        self.assertEqual(at_mount, [[0, 0, ZERO]])

    def test_rejected_records_are_dropped_before_servo_on(self):
        """'다시 맞춤' 을 고른 실행이 초점 설정 전에 멈춰도 다음 실행이 옛 초점·0도를 믿지 않는다."""
        for items in (["y", "", "y"], ["z", "y", "y"]):     # M1·M2 를 다시 맞춤 / 0도를 모두 다시 정함 -> 서보 ON 실패
            with self.subTest(items[0]):
                self.doCleanups()
                self.setUp()
                self.run_main(self.inputs() + FIRST + ["y"])
                self.sim.power_cycle(fsm.LINEAR)
                self.run_main(self.inputs(targets="PEC") + ["y", "y", "y", "y"])    # 그대로 씀 -> 기록 위치 0
                self.sim.power_cycle(fsm.LINEAR)
                self.sim.servo_fail.add("M1")
                self.assertIn("M1: 서보 ON 실패", self.run_main(self.inputs(targets="Air") + items))
                self.sim.servo_fail.clear()
                out = self.run_main(self.inputs(targets="Air") + ["y", "n"])
                self.assertFalse(self.asked_keep())         # 이미 버린 초점을 다시 쓰겠냐고 묻지 않음
                self.assertIn("초점 위치로 맞춥니다", out)
                for text in ("0도를 지금 자세로 정합니다", "M5 의 0도는 드라이브 원점 검색으로"):
                    (self.assertIn if items[0] == "z" else self.assertNotIn)(text, out)

    def test_keep_survives_failed_start(self):
        """'그대로 씀' 을 고른 실행이 서보 ON 에서 멈춰도 혼이 그대로면 다음 실행이 다시 그 질문을 한다."""
        for power_off in (True, False):             # False = 서보만 꺼져 카운터가 초점 위치 그대로인 경우
            with self.subTest(power_off=power_off):
                self.doCleanups()
                self.setUp()
                self.run_main(self.inputs() + FIRST + ["y"])
                if power_off:
                    self.sim.power_cycle(fsm.LINEAR)
                for a in fsm.LINEAR:
                    self.sim.ax[a].servo, self.sim.ax[a].jump = False, 71
                self.sim.servo_fail.add("M2")
                self.assertIn("M2: 서보 ON 실패", self.run_main(self.inputs(targets="PEC") + ["y", "y", "y"]))
                self.sim.servo_fail.clear()
                n = len(self.sim.moves)
                out = self.run_main(self.inputs(targets="PEC") + ["y", "y", "y", "y"])
                self.assertTrue(self.asked_keep())
                self.assertIn("완료: 6 점", out)
                self.assertFalse([m for m in self.sim.moves[n:] if m["axis"] in fsm.LINEAR])

    def test_outer_limit_at_other_place(self):
        """카운터가 이어져 있는데 먼 쪽 리미트가 다른 자리에서 켜지면 시편 쪽으로 가지 않는다. 다시 실행해도 같다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        self.interrupt_when(lambda s: s.ax["M1"].vel and s.ax["M1"].pos < -100000)     # 후퇴하다 끊겨도 대조는 이어진다
        self.assertIn("[중단] Ctrl+C", self.run_main(self.inputs(antenna="K") + AGAIN))
        self.sim.ax["M1"].lo += 5000
        for items in (AGAIN + ["y"], ["y", "y", "y"]):
            out = self.run_main(self.inputs(antenna="K") + items)
            self.assertIn("M1: 먼 쪽 리미트가 지난번과 +5.000 mm 다른 자리에서 켜졌습니다", out)
            self.assertEqual(self.travel()[0], 0)
        self.sim.power_cycle()                              # 확인한 뒤 전원을 껐다 켜면 새로 기록한다
        self.assertIn("완료: 6 점", self.run_main(self.inputs(antenna="K") + FIRST + ["y"]))
        self.assertEqual(self.travel(), (TRAVEL + 20, TRAVEL + 20))

    def test_outer_limit_is_compared(self):
        """서보만 꺼졌거나, 카운터 0 이 초점 위치인 날에도 먼 쪽 리미트 자리를 대조한다. 대조하지 못하면 알린다."""
        def power(sim):
            sim.power_cycle()
            self.run_main(FOCUS, ["focus"])         # 카운터 0 = 초점 위치, 리미트 자리는 새로 기록

        def push(sim):
            sim.ax["M1"].pos += 3000
        for name, act, caught in (("서보 OFF", lambda s: setattr(s.ax["M1"], "servo", False), True),
                                  ("전원을 켠 자리가 초점", power, True), ("축이 움직임", push, False)):
            with self.subTest(name):
                self.doCleanups()
                self.setUp()
                self.assertIn("대조하지 못했습니다", self.run_main(FOCUS, ["focus"]))
                act(self.sim)
                self.sim.ax["M1"].lo += 20000
                out = self.run_main(FOCUS, ["focus"])
                if caught:
                    self.assertIn("+20.000 mm 다른 자리에서 켜졌습니다", out)
                    self.assertEqual(self.travel()[0], 0)
                else:
                    self.assertIn("M1: 먼 쪽 리미트 위치를 지난번과 대조하지 못했습니다", out)

    def test_unconfirmed_limit_is_not_recorded(self):
        """거리를 확인받기 전에 멈추면 리미트 위치를 기록하지 않아, 다음 실행이 다시 확인하라고 알린다."""
        for answer in ("n", "y"):
            out = self.run_main(["Ka", "y", "y", "y", answer], ["focus"])
            self.assertIn("M1·M2: 먼 쪽 리미트 위치를 지난번과 대조하지 못했습니다", out)
        self.assertNotIn("대조하지 못했습니다", self.run_main(FOCUS, ["focus"]))

    def test_stopped_retreat_then_power_cycle(self):
        """후퇴하다 멈춘 뒤 전원을 껐다 켜고 축을 옮겨도 리미트 이상으로 잘못 알리지 않는다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        self.interrupt_when(lambda s: s.ax["M1"].vel and s.ax["M1"].pos < -100000)
        self.run_main(self.inputs(antenna="K") + AGAIN)
        self.sim.power_cycle()
        for a in fsm.LINEAR:
            self.sim.ax[a].servo, self.sim.ax[a].pos = True, 3000.0
        self.assertIn("완료: 6 점", self.run_main(self.inputs(antenna="K") + FIRST + ["y"]))
        self.assertEqual(self.travel(), (TRAVEL + 20, TRAVEL + 20))

    def test_fault_at_end_of_approach(self):
        """M1 이 먼저 도착한 뒤 M2 가 가는 동안 M1 에 알람이 나면 초점 설정 완료로 적지 않는다."""
        self.patch(fsm, OUTER_DIST_MM={"M1": 300.0, "M2": 400.0})
        ax = self.sim.ax["M1"]

        def fault(sim):
            ax.alarm, ax.servo = mc.S.FFLAG_ERRPOSTRACKING, False
        self.sim.hooks.append((lambda s: self.travel()[0] == TRAVEL - 100 and self.travel()[1] > 60, fault))
        out = self.run_main(FOCUS, ["focus"])
        self.assertIn("M1: 측정할 수 없는 상태", out)
        self.assertIsNone(fsm.State().antenna)

    def test_unconfirmed_stop_is_not_arrival(self):
        """리미트에서 감속 정지도 비상 정지도 듣지 않으면 정상으로 넘기지 않고 다른 축까지 바로 세운다."""
        def overrun(sim):
            sim.ax["M1"].overrun = True
            sim.stop_fail.add("M1")
            sim.estop_fail.add("M1")
        self.sim.hooks.append((lambda s: s.ax["M1"].pos < -30000, overrun))
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("M1 정지가 확인되지 않음", out)
        self.assertLess(self.sim.ax["M2"].pos, self.sim.ax["M2"].hi)
        self.assertEqual(self.vna.sweeps, [])

    def test_lost_status_after_estop(self):
        """비상 정지 뒤 상태를 읽지 못해도 오류로 끝나지 않고 통신 실패로 멈춘다."""
        def overrun(sim):
            sim.ax["M1"].overrun = True
            sim.stop_fail.add("M1")
            sim.hooks.append((lambda s: "M1" in s.estops, lambda s: s.comm_fail.add("M1")))
        self.sim.hooks.append((lambda s: s.ax["M1"].pos < -30000, overrun))
        self.assertIn("M1 통신(상태 읽기) 실패", self.run_main(self.inputs() + FIRST + ["y"]))

    def test_moved_after_confirmation(self):
        def push():
            self.sim.ax["M3"].pos += 600
            return "y"
        out = self.run_main(self.inputs() + ["y", push])
        self.assertIn("M3: 자세를 확인한 뒤 +600 pulse 움직였습니다", out)
        self.assertEqual(self.sim.moves, [])

    def test_antenna_not_confirmed(self):
        out = self.run_main(self.inputs() + FIRST[:3] + ["n"])
        self.assertIn("안테나 장착을 확인하지 않음", out)
        self.assertEqual(self.vna.sweeps, [])

    def test_false_outer_limit(self):
        """먼 쪽 리미트 신호가 잘못되면 시편 쪽으로 가지 않는다."""
        neg, ax = mc.S.FFLAG_HWNEGALMT, lambda: self.sim.ax["M1"]

        def glitch(sim):
            ax().force = neg
            sim.hooks.append((lambda s: not ax().vel, lambda s: setattr(ax(), "force", 0)))

        def overrun(sim):
            ax().overrun = True
            sim.stop_fail.add("M1")

        def slow_stop(sim):
            overrun(sim)
            sim.hooks.append((lambda s: ax().pos < ax().lo - 2000, lambda s: s.stop_fail.clear()))
        cases = {"glitch": (glitch, "켜졌다가 꺼졌거나"), "stuck": (lambda s: setattr(ax(), "force", neg), "벗어났는데도"),
                 "slow stop": (slow_stop, "바로 멈추지 않았습니다"), "overrun": (overrun, "감속 정지가 듣지 않아 비상 정지함")}
        for name, (act, text) in cases.items():
            with self.subTest(name):
                self.doCleanups()
                self.setUp()
                self.sim.hooks.append((lambda s: ax().vel < 0 and ax().pos < -30000, act))
                out = self.run_main(self.inputs() + FIRST + ["y"])
                self.assertIn(text, out)
                self.assertLessEqual(ax().pos, -20000)              # 시편 쪽으로는 BACKOFF_MM 까지만
                self.assertEqual(self.vna.sweeps, [])
                self.assertEqual(self.sim.estops, ["M1"] if name == "overrun" else [])

    def test_reversed_wiring(self):
        self.sim.ax["M1"].flip = True
        self.assertIn("카운터가 반대로", self.run_main(self.inputs() + FIRST))

    def test_pushed_while_mounting(self):
        def push():
            self.sim.ax["M2"].pos -= 4000
            return "y"
        out = self.run_main(self.inputs() + FIRST[:3] + [push])
        self.assertIn("M2: 먼 쪽 리미트 위치에서 벗어났습니다", out)

    def test_horn_fault_stops_sample_rotation(self):
        """대상을 준비하는 동안 혼이 밀리거나 알람이 나면 M5 를 돌리지 않는다 (0도는 이미 재서 첫 이동이 15도인 경우)."""
        def alarm(ax):
            ax.alarm, ax.servo = mc.S.FFLAG_ERRPOSTRACKING, False

        def push(ax):
            ax.pos += 3000
        for act, text in ((alarm, "M1: 측정할 수 없는 상태"), (push, "M1: 위치 오차 +3.0000 mm")):
            with self.subTest(text):
                self.doCleanups()
                self.setUp()
                self.run_main(self.inputs(top="0")[:5] + FIRST + ["y"])
                n = []

                def fault():
                    act(self.sim.ax["M1"])
                    n.append(len(self.sim.moves))
                    return "y"
                out = self.run_main(self.inputs() + ["y", "s", "y", fault])
                self.assertIn(text, out)
                self.assertEqual(len(self.sim.moves), n[0])
                if act is push:                                     # 밀린 자리를 초점 위치로 적지 않는다
                    self.assertIn("기록한 초점 위치와 다릅니다", self.run_main(self.inputs() + ["y", "s", "n"]))

    def test_sample_too_close_at_current_angle(self):
        """기록된 M5 각도에서 0도로 돌아오는 길도 간섭을 본다."""
        self.interrupt_when(lambda s: len(self.vna.sweeps) == 3)
        self.run_main(self.inputs() + FIRST + ["y"])                                # M5 30 도에서 멈춤
        self.patch(fsm, HOLDER_HALF_WIDTH_MM=300.0)
        n = len(self.sim.moves)
        out = self.run_main(self.inputs(targets="PEC", top="0")[:5] + AGAIN)
        self.assertIn("너무 가깝습니다", out)
        self.assertEqual(len(self.sim.moves), n)

    def test_faults_abort(self):
        S = mc.S
        cases = {
            "alarm": lambda s: setattr(s.ax["M5"], "alarm", S.FFLAG_ERROVERLOAD),
            "comm": lambda s: s.comm_fail.add("M5"),
            "limit": lambda s: setattr(s.ax["M5"], "hi", s.ax["M5"].pos + 1),
        }
        for name, act in cases.items():
            with self.subTest(name):
                self.doCleanups()
                self.setUp()
                self.sim.hooks.append((lambda s: s.ax["M5"].vel and len(self.vna.sweeps) == 1, act))
                out = self.run_main(self.inputs() + FIRST + ["y"])
                self.assertIn("[중단]", out)
                self.assertEqual(len(self.vna.sweeps), 1)
                self.sim.comm_fail.clear()
                self.assertEqual(self.sim.moving(), [])

    def test_position_error_blocks_measurement(self):
        self.sim.hooks.append((lambda s: len(self.vna.sweeps) == 1, lambda s: setattr(s.ax["M3"], "offset", 30)))
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("M3: 위치 오차", out)
        self.assertEqual(len(self.vna.sweeps), 1)

    def test_vna_failure(self):
        self.vna.fail_at = 2
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("측정 실패", out)
        self.assertEqual(len([f for f in self.files() if f.endswith("Freq_FSS.mat")]), 1)

    def test_vna_changed_while_preparing(self):
        def change():
            self.vna.freq = np.linspace(30e9, 40e9, self.vna.n)
            return "y"
        out = self.run_main(self.inputs(targets="Air,PEC", top="0")[:5] + FIRST + ["y", change])
        self.assertIn("측정 설정이 시작할 때와 다릅니다 (freq_hz)", out)
        self.assertEqual(len(self.vna.sweeps), 2)

    def test_open_log_does_not_stop_measurement(self):
        """기록 json 을 다른 프로그램이 열고 있어도 측정은 끝까지 간다."""
        held = []

        def hold(sim):
            d = os.path.join(self.root, "T1_log")
            held.append(fake_fsm.hold_file(os.path.join(d, os.listdir(d)[0])))
        self.sim.hooks.append((lambda s: len(self.vna.sweeps) == 2, hold))
        self.sim.hooks.append((lambda s: len(self.vna.sweeps) == 5, lambda s: held[0].close()))
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("[경고] 기록 파일을 저장하지 못했습니다", out)
        self.assertIn("완료: 6 점", out)
        self.assertEqual((self.log()["status"], len(self.log()["points"])), ("done", 6))

    def test_log_open_to_the_end(self):
        """기록 json 이 끝까지 막혀 있으면 새 이름으로 전체를 남긴다."""
        held = []

        def hold(sim):
            d = os.path.join(self.root, "T1_log")
            held.append(fake_fsm.hold_file(os.path.join(d, os.listdir(d)[0])))
        self.sim.hooks.append((lambda s: len(self.vna.sweeps) == 2, hold))
        out = self.run_main(self.inputs() + FIRST + ["y"])
        held[0].close()
        self.assertIn("새 이름으로 저장합니다", out)
        name = [f for f in self.files() if f.endswith("_2.json")]
        self.assertEqual(len(name), 1)
        with open(os.path.join(self.root, name[0]), encoding="utf-8") as f:
            log = json.load(f)
        self.assertEqual((log["status"], len(log["points"])), ("done", 6))

    def test_state_file_locked(self):
        """위치 기록을 저장하지 못하면 움직이기 전에 정상적으로 멈춘다."""
        held = []
        self.sim.hooks.append((lambda s: len(self.vna.sweeps) == 2, lambda s: held.append(fake_fsm.hold_file(fsm.STATE_FILE))))
        out = self.run_main(self.inputs() + FIRST + ["y"])
        held[0].close()
        self.assertIn("위치 기록을 저장하지 못함", out)
        self.assertEqual(len(self.vna.sweeps), 2)

    def test_bad_save_folder(self):
        """저장 위치를 못 만들면 서보를 켜기 전에 멈춘다."""
        with open(self.root, "w"):
            pass
        self.assertIn("저장 위치를 만들지 못함", self.run_main(self.inputs() + FIRST))
        self.assertFalse(any(ax.servo for ax in self.sim.ax.values()))


class TestRefuse(Base):
    def assert_untouched(self):
        self.assertEqual(self.sim.moves, [])
        self.assertFalse(any(ax.servo for ax in self.sim.ax.values()))

    def test_blank_values_refuse(self):
        self.patch(mc, PULSE_PER_UNIT={**SCALE, "M5": None})
        self.patch(fsm, OUTER_LIMIT={"M1": None, "M2": "+"}, ROT_RANGE_DEG={"M3": None, "M4": 90.0, "M5": 90.0})
        self.patch(db, ANTENNAS={**db.ANTENNAS, "X": dict(db.ANTENNAS["X"], focal_mm=None)})
        out = self.run_main(self.inputs(antenna="X"))
        for text in ("PULSE_PER_UNIT['M5']", "OUTER_LIMIT['M1']", "ANTENNAS['X']['focal_mm']", "ROT_RANGE_DEG['M3']"):
            self.assertIn(text, out)
        self.assert_untouched()

    def test_collision_and_range_refuse(self):
        for kw, text in (({"HOLDER_HALF_WIDTH_MM": 200.0}, "요청 각도를 줄이거나"),
                         ({"OUTER_DIST_MM": {"M1": 200.0, "M2": 400.0}}, "M1: 초점 위치가"),
                         ({"ROT_RANGE_DEG": {"M3": 45.0, "M4": 90.0, "M5": 90.0}}, "M3 는 90 도까지"),
                         ({"ROT_RANGE_DEG": {"M3": 90.0, "M4": 90.0, "M5": 45.0}}, "M5 는 60 도까지"),
                         ({"ROT_DEG_S": {"M3": 5.0, "M4": 5.0, "M5": 500.0}}, "ROT_DEG_S['M5']")):
            with self.subTest(text), mock.patch.multiple(fsm, **kw):
                self.assertIn(text, self.run_main(self.inputs(top="60")))
        self.assert_untouched()

    def test_already_moving(self):
        self.sim.ax["M3"].servo, self.sim.ax["M3"].vel = True, 1.0
        self.assertIn("M3: 이미 움직이고 있습니다", self.run_main(self.inputs()))
        self.sim.ax["M5"].org = True                # 다른 프로그램의 원점 검색 단계 사이: MOTIONING 은 꺼져 있음
        self.assertIn("M5: 이미 움직이고 있습니다", self.run_main(self.inputs()))
        self.assertEqual(self.sim.moves, [])

    def test_cancel(self):
        for items in (["n"], ["y", "n"]):
            self.assertIn("취소되었습니다", self.run_main(self.inputs() + items))
        self.assert_untouched()

    def test_dry_run(self):
        self.patch(fsm, DRY_RUN=True, OUTER_LIMIT={"M1": None, "M2": None})
        out = self.run_main(self.inputs())
        self.assertIn("[DRY_RUN]", out)
        self.assertIn("OUTER_LIMIT['M1']", out)
        self.assert_untouched()

    def test_wrong_band(self):
        self.patch(db, ANTENNAS={**db.ANTENNAS, "Ka": dict(db.ANTENNAS["Ka"], freq_ghz=(30.0, 40.0))})     # VNA 26 ~ 27
        self.assertIn("대역 30 ~ 40 GHz 와 겹치지 않습니다", self.run_main(self.inputs() + ["y"]))
        self.assert_untouched()


class TestExisting(Base):
    def is_done(self):
        return [df.is_done(p["dir"]) for p in fsm.build_plan(self.root, "T1", "Kaband", ["FSS"], [0, 15, 30])]

    def test_kept_unless_overwrite(self):
        self.run_main(self.inputs(top="0")[:5] + FIRST + ["y"])
        path = os.path.join(self.root, "T1TE", "Kaband", "0", "FSS", "S21_Phase_FSS.mat")
        old, n = read_mat(path)[1], len(self.vna.sweeps)
        self.assertIn("기존 데이터를 그대로", self.run_main(self.inputs(top="0")[:5] + ["y", ""]))
        self.assertIn("모든 점이 이미 있습니다", self.run_main(self.inputs(top="0")[:5] + ["y", "s"]))
        self.assertEqual((len(self.vna.sweeps), list(read_mat(path)[1])), (n, list(old)))
        self.run_main(self.inputs(top="0")[:5] + ["y", "overwrite", "y", "y"])
        self.assertEqual(len(self.vna.sweeps), n + 2)
        self.assertNotEqual(list(read_mat(path)[1]), list(old))

    def test_stopped_overwrite_is_resumed(self):
        """다시 재다가 멈추면 아직 안 잰 점은 끝나지 않은 점이 되고, s 로 마저 잰다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        self.vna.fail_at = 9                                        # 다시 재는 세 번째 점에서 실패
        out = self.run_main(self.inputs() + ["y", "overwrite", "y", "y"])
        self.assertIn("s 를 고르면", out)
        self.assertEqual(self.is_done(), [True, True, False, False, False, False])
        out = self.run_main(self.inputs() + ["y", "s", "y", "y"])
        self.assertIn("완료: 4 점", out)
        self.assertEqual(self.is_done(), [True] * 6)

    def test_overwrite_stopped_before_first_sweep(self):
        self.run_main(self.inputs() + FIRST + ["y"])
        out = self.run_main(self.inputs(antenna="Ka") + ["y", "overwrite", "y"])     # 대상 준비 질문에서 입력이 끊김
        self.assertIn("예전 데이터는 그대로입니다", out)
        self.assertEqual(self.is_done(), [True] * 6)

    def test_failed_first_sweep_keeps_old_data(self):
        """다시 재는 첫 스윕이 실패하거나 값이 이상하면 예전 점을 하나도 건드리지 않는다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        self.vna.fail_at = 7
        out = self.run_main(self.inputs() + ["y", "overwrite", "y", "y"])
        self.assertIn("측정 실패", out)
        self.assertIn("예전 데이터는 그대로입니다", out)
        self.assertEqual(self.is_done(), [True] * 6)
        with mock.patch.object(self.vna, "sweep", lambda: np.zeros((4, self.vna.n), complex)):
            out = self.run_main(self.inputs() + ["y", "overwrite", "y", "y"])
        self.assertIn("크기가 0 인 값", out)
        self.assertIn("예전 데이터는 그대로입니다", out)
        self.assertEqual(self.is_done(), [True] * 6)

    def test_locked_old_point(self):
        """예전 점의 표시 하나를 지우지 못하면 모두 되돌린다. 그래서 몇 번을 다시 해도 예전 점과 새 점이 섞이지 않는다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        paths = [os.path.join(p["dir"], df.DONE_FILE) for p in fsm.build_plan(self.root, "T1", "Kaband", ["FSS"], [0, 15, 30])]
        old = [read_bytes(p) for p in paths]
        with fake_fsm.hold_file(paths[2]):
            for _ in range(2):
                out = self.run_main(self.inputs() + ["y", "overwrite", "y", "y"])
                self.assertIn("저장 실패", out)
                self.assertIn("예전 데이터는 그대로입니다", out)
                self.assertEqual([read_bytes(p) for p in paths], old)
        self.assertIn("완료: 6 점", self.run_main(self.inputs() + ["y", "overwrite", "y", "y"]))

    def test_locked_old_point_not_restored(self):
        """되돌리기까지 실패하면 몇 개가 지워졌는지와 overwrite 를 다시 고르라고 알린다."""
        self.run_main(self.inputs() + FIRST + ["y"])
        real = df.write_file

        def write(path, data):
            if os.path.basename(path) == df.DONE_FILE and os.path.join("T1TM", "Kaband", "15") in path:
                raise OSError(28, "disk full")
            real(path, data)
        with fake_fsm.hold_file(os.path.join(self.root, "T1TE", "Kaband", "30", "FSS", df.DONE_FILE)), \
                mock.patch.object(df, "write_file", write):
            out = self.run_main(self.inputs() + ["y", "overwrite", "y", "y"])
        self.assertEqual(self.is_done(), [True, True, True, True, False, False])
        self.assertIn("예전 점 2 개의 끝남 표시를 이미 지웠습니다", out)
        self.assertIn("s 가 아니라 overwrite", out)

    def test_new_frequency_needs_all_targets(self):
        """다른 대상이 예전 주파수로 남으면 거절하고, 함께 다시 재라고 알린다."""
        self.run_main(self.inputs(targets="Air,PEC", top="0")[:5] + FIRST + ["y", "y"])
        self.vna.freq = np.linspace(26e9, 40e9, self.vna.n)
        out = self.run_main(self.inputs(targets="Air", top="0")[:5] + ["y", "overwrite"])
        self.assertIn("측정 대상에 PEC 도 넣고 overwrite", out)
        out = self.run_main(self.inputs(targets="Air,PEC", top="0")[:5] + ["y", "overwrite", "y", "y", "y"])
        self.assertIn("완료: 4 점", out)

    def test_different_frequency_refuses(self):
        self.run_main(self.inputs(targets="Air", top="0")[:5] + FIRST + ["y"])
        self.vna.freq = np.linspace(26e9, 40e9, self.vna.n)
        n = len(self.sim.moves)
        out = self.run_main(self.inputs(targets="PEC", top="0")[:5] + ["y"])         # Air 와 함께 보정에 쓰는 PEC
        self.assertIn("VNA 주파수가 다릅니다", out)
        self.assertEqual(len(self.sim.moves), n)
        out = self.run_main(self.inputs(targets="Air", top="0")[:5] + ["y", "overwrite", "y", "y"])
        self.assertIn("완료: 2 점", out)


class TestPure(unittest.TestCase):
    def test_angles(self):
        self.assertEqual(fsm.angle_list(60, 15), [0, 15, 30, 45, 60])
        self.assertEqual(fsm.angle_list(90, 7.5)[-2:], [82.5, 90])
        self.assertEqual(fsm.angle_list(0.3, 0.1), [0, 0.1, 0.2, 0.3])
        self.assertEqual(fsm.angle_list(0, 1), [0])
        self.assertRaises(ValueError, fsm.angle_list, 60, 25)
        self.assertRaises(ValueError, fsm.angle_list, 10, 15)
        for bad in ("-1", "91", "nan", "inf", "abc", "1.005"):
            self.assertRaises(ValueError, fsm.parse_number(0, 90), bad)

    def test_paths(self):
        self.assertEqual(df.point_dir("R", "SAMPLE1", "TE", "Kaband", 15.0, "FSS"),
                         os.path.join("R", "SAMPLE1TE", "Kaband", "15", "FSS"))
        self.assertEqual(df.angle_text(7.5), "7.5")
        for bad in ("", "a/b", "a:b", "x."):
            self.assertRaises(ValueError, df.check_name, bad)
        self.assertRaises(ValueError, fsm.parse_root, "data")

    def test_traces(self):
        self.assertEqual(df.trace_rows(["s21", "S11"]), {"S21": 0, "S11": 1})
        for bad in (["S11"], ["S21", "S21"], ["S21", "S31"]):
            self.assertRaises(ValueError, df.trace_rows, bad)

    def test_reach(self):
        old = fsm.HOLDER_HALF_WIDTH_MM, fsm.HOLDER_HALF_DEPTH_MM
        try:
            fsm.HOLDER_HALF_WIDTH_MM, fsm.HOLDER_HALF_DEPTH_MM = 30.0, 40.0
            self.assertAlmostEqual(fsm.holder_reach_mm(0), 40)
            self.assertAlmostEqual(fsm.holder_reach_mm(90), 50)         # 대각선이 앞을 지날 때
            self.assertAlmostEqual(fsm.holder_reach_mm(10), max(30 * np.sin(t) + 40 * np.cos(t)
                                                                for t in np.radians(np.linspace(0, 10, 1001))))
        finally:
            fsm.HOLDER_HALF_WIDTH_MM, fsm.HOLDER_HALF_DEPTH_MM = old

    def test_shipped_values_are_blank_or_valid(self):
        """측정 코드와 안테나 DB 에 적힌 값은 비어 있거나 쓸 수 있는 값이다 (채운 뒤에도 통과해야 함)."""
        num = lambda v: v is None or (isinstance(v, (int, float)) and v > 0)
        for spec in db.ANTENNAS.values():
            self.assertTrue(num(spec["focal_mm"]) and num(spec["length_mm"]), spec["model"])
        for table in (fsm.OUTER_DIST_MM, fsm.ROT_RANGE_DEG, fsm.ROT_DEG_S):
            self.assertTrue(all(num(v) for v in table.values()), table)
        self.assertTrue(num(fsm.HOLDER_HALF_WIDTH_MM) and (num(fsm.HOLDER_HALF_DEPTH_MM) or fsm.HOLDER_HALF_DEPTH_MM == 0))
        self.assertLessEqual(set(fsm.OUTER_LIMIT.values()), {None, "+", "-"})
        self.assertLessEqual(set(fsm.ANGLE_SIGN.values()), {None, 1, -1})
        self.assertEqual((mc.ORG_AXES, set(mc.ZERO_FROM_ORIGIN_PULSE)), (("M5",), {fsm.SAMPLE_AXIS}))      # 원점 검색은 M5 만
        self.assertLessEqual(mc.ORG_PPS, 50000)

    def test_failed_write_keeps_old_file(self):
        d = tempfile.mkdtemp(prefix="fsm_test_")
        self.addCleanup(shutil.rmtree, d, True)
        path = os.path.join(d, "a.mat")
        df.write_file(path, b"old")
        with mock.patch.object(df.os, "fsync", side_effect=OSError(28, "disk full")):
            self.assertRaises(OSError, df.write_file, path, b"new")
        self.assertEqual((os.listdir(d), read_bytes(path)), (["a.mat"], b"old"))

    def test_zero_magnitude_is_refused(self):
        self.assertRaises(ValueError, df.point_files, [1e9, 2e9], np.array([[1 + 0j, 0j]]), {"S21": 0})

    def test_common_modules_come_from_the_shared_folder(self):
        """공용 모듈은 00_Common 에 한 벌만 있고, FSM 코드는 FSM 동작 모듈을 (PNF 것이 아니라) 불러온다."""
        for mod, folder in ((mc, COMMON), (fsm.vna, COMMON), (sys.modules["FAS_EziMOTIONPlusE"], os.path.join(COMMON, "fastech"))):
            self.assertEqual(os.path.normcase(os.path.dirname(os.path.abspath(mod.__file__))), os.path.normcase(folder))
        self.assertIs(fsm.mc, mc)
        # 시험이 sys.path 를 미리 채우므로, 실행 파일이 스스로 정한 폴더도 따로 본다
        for mod in (fsm, import_module("00_rotary_common"), import_module("01_range_test_m1m2")):
            self.assertEqual(os.path.normcase(mod.COMMON_DIR), os.path.normcase(COMMON), mod.__name__)
            self.assertIs(mod.mc, mc, mod.__name__)
        names = os.listdir(FSM_DIR)
        self.assertEqual([n for n in names if n.startswith(("00_motion_common_fsm", "00_zna_common", "fastech"))], [])
        codes = [n for n in names if n.endswith(".py")]
        self.assertGreaterEqual(len(codes), 7)
        for n in codes:                             # 시험 전용 대체 모듈은 제어 코드에서 쓰지 않는다
            with open(os.path.join(FSM_DIR, n), encoding="utf-8") as f:
                self.assertNotIn("fake_fastech", f.read(), n)
        for name in codes:
            self.assertNotIn(b"00_motion_common_pnf", read_bytes(os.path.join(FSM_DIR, name)), name)


class TestSampleZero(Base):
    """M5 의 0도를 드라이브 원점 검색으로 정하기. 두 혼이 먼 쪽 리미트에 서 있을 때만 돌고, 끝나면 기계의 실제 0도에 있어야 한다."""

    def fresh(self, start=0.0):
        """새 기계. start = 처음 M5 자세 (실제 0도에서 + pulse 쪽으로 잰 각도)."""
        self.doCleanups()
        self.setUp()
        self.sim.ax["M5"].base = (350.0 + start) * SCALE["M5"]

    def off_zero(self):
        """실제 0도에서 벗어난 pulse."""
        ax, turn = self.sim.ax["M5"], 360 * SCALE["M5"]
        return (ax.base + ax.pos - 350 * SCALE["M5"] + turn / 2) % turn - turn / 2

    def run_watched(self, items, **kw):
        """안테나 장착을 묻기 전까지 M5 가 도는 동안 본 (M1, M2 가 먼 쪽 리미트에 서 있음) 을 self.seen 에 남긴다."""
        self.seen, mounted = set(), []
        m1, m2, m5 = (self.sim.ax[a] for a in ("M1", "M2", "M5"))

        def look(sim):
            if m5.vel and not mounted:
                self.seen.add((m1.pos == m1.lo and not m1.vel, m2.pos == m2.hi and not m2.vel))
        self.sim.hooks[:] = [[lambda s: look(s), None]]
        n = len(self.sim.moves)
        out = self.run_main(items, on_prompt=lambda p: mounted.append(p) if "장착이 끝났고" in p else None, **kw)
        self.sim.hooks.clear()
        self.new = self.sim.moves[n:]
        return out

    def searches(self):
        return [m["sign"] for m in self.new if m["kind"] == "org"]

    def test_zero_is_found_with_horns_retracted(self):
        for start in (0.0, 5.0, 100.0, 200.0, 359.0):
            with self.subTest(start):
                self.fresh(start)
                out = self.run_watched(self.inputs() + FIRST + ["y"])
                self.assertIn("완료: 6 점", out)
                self.assertEqual(self.seen, {(True, True)})
                self.assertEqual(self.searches(), [1])                      # 한 번, + 방향으로만
                self.assertLess(abs(self.off_zero()), 1)
                self.assertEqual([round(self.deg("M5", s)) for s in self.vna.sweeps], [0, 15, 30] * 2)
                self.assertEqual(self.log()["settings"]["zero_pulse"], {"M3": 0, "M4": 0, "M5": ZERO})
                self.assertIn("M5 가 0도", [p for p in self.asked if "장착이 끝났고" in p][0])
                self.assertIn("#14 = 50000 pps, 센서 경계 정밀 접근 #15 = 70000 pps", out)

    def test_full_turn_needs_confirmation(self):
        """혼이 정말 멀리 있는지와 코드가 모르는 긴 안테나가 달려 있는지는 사람만 알 수 있으므로, 확인받기 전에는 돌지 않는다."""
        def push():
            self.sim.ax["M1"].pos += 3000
            return "y"
        for answer, text in (("n", "한 바퀴 돌 자리를 확인하지 않음"), ("", "한 바퀴 돌 자리를 확인하지 않음"),
                             (push, "M1: 먼 쪽 리미트 위치에서 벗어났습니다")):
            with self.subTest(text, answer=answer):
                self.fresh()
                out = self.run_main(self.inputs() + FIRST[:2] + [answer] + ["y", "y"])
                self.assertIn(text, out)
                self.assertFalse([m for m in self.sim.moves if m["axis"] == "M5"])
                for shown in ("M1 400 mm, M2 400 mm 로 보여야", "120 mm 보다 길면", "계산에 넣지 못한 안테나: X, Ku)", "6.25 도/s"):
                    self.assertIn(shown, out)

    def test_unconfirmed_zero_is_not_used(self):
        """장착 확인에서 M5 가 0도라고 확인받지 못했으면 (거절, 입력 끊김, Ctrl+C) 다음 실행이 원점을 다시 찾는다."""
        def press():
            raise KeyboardInterrupt
        for name, last in (("거절", ["n"]), ("입력 끊김", []), ("Ctrl+C", [press])):
            with self.subTest(name):
                self.fresh()
                out = self.run_main(self.inputs() + FIRST[:3] + last)
                self.assertIn("[중단]", out)
                self.assertEqual("ZERO_FROM_ORIGIN_PULSE" in out, name == "거절")
                self.assertIn("완료: 6 점", self.run_watched(self.inputs() + FIRST + ["y"]))
                self.assertEqual((self.seen, self.searches()), ({(True, True)}, [1]))

    def test_record_is_used_while_it_holds(self):
        self.run_watched(self.inputs() + FIRST + ["y"])
        out = self.run_watched(self.inputs(targets="PEC") + AGAIN + ["y"])
        self.assertRegex(out, r"M5 [+-]0\.00 도")
        self.assertEqual(self.searches(), [])
        self.run_watched(self.inputs(antenna="K", targets="Air") + AGAIN + ["y", "y"])      # 안테나를 바꿔도 0도는 그대로
        self.assertEqual(self.searches(), [])
        self.assertNotIn("M5 가 0도", [p for p in self.asked if "장착이 끝났고" in p][0])
        self.assertLess(abs(self.off_zero()), 1)

    def test_lost_record_retracts_horns_and_searches_again(self):
        """0도 기록을 믿을 수 없으면 초점이 맞춰져 있어도 혼을 먼저 물리고 다시 찾는다."""
        def moved(sim):
            sim.ax["M5"].pos += 3000

        def same_counter(sim):                      # 실제로는 10 도 돌아가 있는데 카운터는 기록한 0도와 같음
            sim.power_cycle(["M5"])
            sim.ax["M5"].servo, sim.ax["M5"].pos = True, float(ZERO)
        cases = {"전원을 껐다 켬": lambda s: s.power_cycle(), "서보 OFF": lambda s: setattr(s.ax["M5"], "servo", False),
                 "다른 프로그램이 움직임": moved, "전원을 껐다 켠 뒤 카운터만 같음": same_counter,
                 "0도 거리를 고침": lambda s: self.patch(mc, ZERO_FROM_ORIGIN_PULSE={"M5": ZERO + 800})}
        for name, act in cases.items():
            with self.subTest(name):
                self.fresh()
                self.run_watched(self.inputs() + FIRST + ["y"])
                act(self.sim)
                out = self.run_watched(self.inputs(targets="PEC") + FIRST + ["y"])
                self.assertIn("완료: 6 점", out)
                self.assertFalse(self.asked_keep())
                self.assertEqual((self.seen, self.searches()), ({(True, True)}, [1]))
                self.assertLess(abs(self.off_zero() - (800 if name == "0도 거리를 고침" else 0)), 1)
                self.assertEqual(self.travel(), (TRAVEL, TRAVEL))

    def test_refused_before_anything_moves(self):
        """원점 검색 설정이 다르거나 혼을 물려도 한 바퀴 돌 자리가 없으면 서보도 켜지 않는다."""
        longer = {**db.ANTENNAS, "X": dict(db.ANTENNAS["X"], focal_mm=100.0, length_mm=300.0)}
        cases = (({17: 2}, {}, None, "#17"), ({18: 1}, {}, None, "#18"), ({14: 50001}, {}, None, "#14"),
                 ({}, {"HOLDER_HALF_WIDTH_MM": 300.0}, None, "한 바퀴 돌리면"), ({}, {}, longer, "한 바퀴 돌리면"),
                 ({}, {"HOLDER_HALF_WIDTH_MM": 250.0, "HOLDER_HALF_DEPTH_MM": 110.0}, None, "한 바퀴 돌리면"),    # 대각선 273.1 + 10 > 280
                 ({}, {"OUTER_DIST_MM": {"M1": 500.0, "M2": 390.0}}, longer, "가장 긴 안테나 300 mm 기준 90.0 mm"))    # M2 쪽만 좁음
        for param, values, antennas, text in cases:
            with self.subTest(text, param=param):
                self.fresh()
                self.sim.ax["M5"].param.update(param)
                self.patch(fsm, **values)
                if antennas:
                    self.patch(db, ANTENNAS=antennas)
                out = self.run_main(self.inputs(top="0")[:5] + FIRST + ["y"])
                self.assertIn("[중단]", out)
                self.assertIn(text, out)
                self.assertEqual(self.sim.moves, [])
                self.assertFalse(any(ax.servo for ax in self.sim.ax.values()))

    def test_horn_off_the_limit_blocks_the_search(self):
        real = fsm.to_outer_limit
        cases = (("M1", "안쪽으로 밀림", lambda ax: setattr(ax, "pos", ax.pos + 3000)),
                 ("M2", "안쪽으로 밀림", lambda ax: setattr(ax, "pos", ax.pos - 3000)),
                 ("M1", "리미트가 켜진 채 더 밀림", lambda ax: setattr(ax, "pos", ax.pos - 3000)),
                 ("M1", "리미트만 꺼짐", lambda ax: setattr(ax, "lo", ax.lo - 10)),
                 ("M1", "서보 OFF", lambda ax: setattr(ax, "servo", False)),
                 ("M1", "아직 움직임", lambda ax: vars(ax).update(overrun=True, vel=-1e-6)))
        for axis, name, act in cases:
            with self.subTest(name, axis=axis):
                self.fresh()

                def pushed(state):
                    ends = real(state)
                    act(self.sim.ax[axis])
                    return ends
                with mock.patch.object(fsm, "to_outer_limit", pushed):
                    out = self.run_main(self.inputs() + FIRST + ["y"])
                self.assertIn(f"{axis}: 먼 쪽 리미트 위치에서 벗어났습니다", out)
                self.assertFalse([m for m in self.sim.moves if m["axis"] == "M5"])

    def test_stopped_search_is_not_trusted(self):
        """원점 검색 도중에 멈추면 0도를 기록하지 않고, 다음 실행이 처음부터 다시 찾는다."""
        self.fresh(100.0)

        def press(sim):
            raise KeyboardInterrupt
        for cond in (lambda s: s.ax["M5"].vel and not s.ax["M5"].org, lambda s: s.ax["M5"].org):
            self.sim.hooks[:] = [(cond, press)]
            self.assertIn("[중단] Ctrl+C", self.run_main(self.inputs() + FIRST + ["y"]))
            self.assertLessEqual(set(mc.AXES), set(self.sim.stops))
            self.assertNotIn("M5", fsm.State().axes)
        self.assertEqual(self.sim.estops, [])
        self.assertIn("완료: 6 점", self.run_watched(self.inputs() + FIRST + ["y"]))
        self.assertEqual((self.seen, len(self.searches())), ({(True, True)}, 1))
        self.assertLess(abs(self.off_zero()), 1)

    def test_failed_search_does_not_approach(self):
        self.patch(mc, ORG_MAX_PULSE=300000)
        self.sim.ax["M5"].home = None
        out = self.run_main(self.inputs() + FIRST + ["y"])
        self.assertIn("탐색 상한까지", out)
        self.assertEqual((self.travel(), self.vna.sweeps), ((0, 0), []))
        self.assertNotIn("M5", fsm.State().axes)

    def test_unreadable_status_does_not_search(self):
        with contextlib.redirect_stdout(io.StringIO()):
            mc.connect(mc.BOARD_ID["M5"], mc.AXES["M5"])
        self.sim.ax["M5"].servo = True
        self.sim.comm_fail.add("M5")
        self.assertRaisesRegex(mc.MotionAbort, "상태 읽기 실패", mc.find_origin, "M5")
        self.assertEqual(self.sim.moves, [])

    def test_other_axes_never_search(self):
        """원점 검색은 M5 만 한다 (M3·M4 는 케이블이 감길 수 있음)."""
        for a in ("M1", "M2", "M3", "M4"):
            with contextlib.redirect_stdout(io.StringIO()):
                mc.connect(mc.BOARD_ID[a], mc.AXES[a])
                self.sim.ax[a].servo = True
                self.sim.ax[a].param.update({14: 5000, 15: 5000})       # 속도를 못 읽어서 거부되는 것이 아니도록
                self.assertRaises(mc.MotionAbort, mc.find_origin, a)
        self.assertEqual(self.sim.moves, [])


class TestM5Turn(Base):
    """01_range_test_m5: 센서가 꺼진 자리로 -> 원점 검색 -> + 방향 회전 -> 다시 원점. 어느 회전도 - 방향으로 돌지 않아야 한다.
    기계는 8000 pulse/deg, 센서는 zone(기계 각도) 이 참일 때 켜짐. 기본값은 장비에서 본 것 (한 바퀴 중 352.7 도에서 켜짐)."""
    K = 8000.0

    def setUp(self):
        super().setUp()
        self.m5 = import_module("01_range_test_m5")
        self.patch(mc, PULSE_PER_UNIT={**SCALE, "M5": None})
        self.scale_file = os.path.join(self.tmp, "rotary_scale.json")
        self.patch(self.m5.rc, SCALE_FILE=self.scale_file)

    def machine(self, zone=lambda d: d % 360 < 352.7, home=0.0, turn=360.0, start=342.0, **param):
        """home = 원점 검색이 끝나는 기계 각도 (꺼짐 -> 켜짐 경계), start = 처음 기계 각도 (카운터도 같은 자리로 봄)."""
        ax, k = self.sim.ax["M5"], self.K
        ax.pos, ax.base, ax.home_done = start * k, 0.0, False
        ax.coast = 7500                         # 50000 pps 에서 300 ms 감속
        ax.sensor = lambda mech: zone(mech / k)
        ax.home, ax.turn = None if home is None else home * k, turn * k
        ax.param.update({14: 50000, 15: 70000, 16: 50, 17: 0, 18: 0, 19: 0, 20: 0, 21: 0, 25: 0})
        ax.param.update({int(n[1:]): v for n, v in param.items()})
        self.sim.moves.clear()
        self.sim.stops.clear()
        return ax

    def short_turns(self):
        self.patch(self.m5, MAX_PULSE=300000)
        self.patch(mc, ORG_MAX_PULSE=300000)

    def go(self, answers=("y",)):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf), fake_fsm.answers(answers) as asked, mock.patch.object(sys, "argv", ["x"]):
            self.m5.main()
        self.assertLessEqual(len(asked), 1)                                                             # y 한 번만 묻는다
        self.assertEqual((fake_fsm.BLOCKED, self.sim.violations, self.sim.moving()), ([], [], []))      # 파라미터 쓰기도 BLOCKED 에 걸린다
        self.assertIsNone(mc.PULSE_PER_UNIT["M5"])
        self.assertEqual({m["axis"] for m in self.sim.moves} - {"M5"}, set())
        return buf.getvalue()

    def saved(self):
        if not os.path.exists(self.scale_file):
            return None
        with open(self.scale_file, encoding="utf-8") as f:
            return json.load(f)["M5"]

    def kinds(self):
        """이동 목록: org+ / org- (원점 검색 방향), abs+ / abs- (위치 이동 방향)."""
        return [m["kind"] + ("+" if m.get("sign", 0) > 0 or (m["kind"] == "abs" and m["target"] > m["from"]) else "-") for m in self.sim.moves]

    def test_turn_and_direction(self):
        """센서가 켜진 자리에서 시작해도 꺼진 자리에서 시작해도 + 방향으로만 돌고 (원점 뒤 20000 pulse 물러나는 것과 끝에 0 도로 가는 것만 -),
        한 바퀴를 맞게 재고, 원점에서 -80000 pulse 인 0 도 자리에 선다."""
        narrow = lambda d: d % 360 < 12
        for zone, start, want in ((None, 342.0, ["abs+"]), (None, 1.0, ["abs+"]), (None, 356.0, []), (narrow, 5.0, ["abs+"]), (narrow, 200.0, [])):
            with self.subTest(narrow=zone is narrow, start=start):
                ax = self.machine(start=start, **({"zone": zone} if zone else {}))
                out, r = self.go(), self.saved()
                self.assertEqual(self.kinds(), want + ["org+", "abs-", "abs+", "abs-"])
                back = [m["from"] - m["target"] for m in self.sim.moves if m["kind"] == "abs" and m["target"] < m["from"]]
                self.assertEqual(back[0], 20000)
                self.assertLess(back[1], 90000)
                self.assertEqual({m["pps"] for m in self.sim.moves}, {50000})
                self.assertEqual((r["edge"], r["good"], r["cw_is_clockwise"]), ("on", True, None))
                self.assertLessEqual(abs(r["pulse_per_deg"] - self.K), r["pm"])         # 센서가 꺼진 폭이나 켜진 폭만큼 짧게 재지 않는다
                self.assertLess(r["pm"] / self.K, 0.001)
                self.assertIn("맞음   스테이지 사양", out)
                self.assertLess(abs((ax.base + ax.pos) % (360 * self.K) - (360 * self.K - 80000)), 1000)

    def test_chattering_sensor(self):
        """경계에서 떨리거나 중간에 잠깐 꺼지는 센서를 원점이나 꺼진 구간으로 잘못 보지 않는다."""
        def edges(d):
            x = d % 360
            return x < 352.7 and not ((x < 0.6 or x > 352.1) and int(x / 0.15) % 2)

        def glitch(d):
            x = d % 360
            return x < 352.7 and not 200 <= x < 200.15
        for zone, start in ((edges, 342.0), (glitch, 150.0)):
            with self.subTest(zone.__name__):
                self.machine(zone, start=start)
                self.go()
                self.assertEqual(self.kinds(), ["abs+", "org+", "abs-", "abs+", "abs-"])
                self.assertLess(abs(self.saved()["pulse_per_deg"] / self.K - 1), 0.001)

    def test_several_edges_per_turn_are_flagged(self):
        self.machine(lambda d: d % 90 < 12, turn=90.0, start=20.0)
        out = self.go()
        self.assertIn("두 값 어느 쪽과도 맞지 않습니다", out)
        self.assertIn("0 도 자리로 가지 않습니다", out)
        self.assertFalse(self.saved()["good"])
        self.assertEqual(self.kinds()[-1], "abs+")

    def test_wrong_origin_settings_do_not_move(self):
        for param in ({"p17": 2}, {"p17": 4}, {"p18": 1}, {"p19": 100}, {"p20": 5}, {"p21": 1}, {"p14": 50001}, {"p25": 1},
                      {"p14": 0}, {"p14": None}, {"p15": 0}, {"p15": None}):
            with self.subTest(param):
                self.machine(**param)
                self.assertIn("[중단]", self.go())
                self.assertEqual(self.sim.moves, [])
                self.assertFalse(self.sim.ax["M5"].servo)

    def test_already_searching_does_not_move(self):
        self.machine().org = True                   # 다른 프로그램의 원점 검색 단계 사이
        self.assertIn("M5: 이미 움직이고 있습니다", self.go())
        self.assertEqual(self.sim.moves, [])

    def test_not_yes_does_not_move(self):
        self.machine()
        self.go(["n"])
        self.assertEqual(self.sim.moves, [])

    def test_origin_search_is_not_started_on_the_sensor(self):
        """센서가 꺼진 자리에 서지 못하면 원점 검색을 부르지 않는다 (반대쪽으로 거의 한 바퀴 돌게 됨)."""
        self.short_turns()
        for zone, text in ((lambda d: True, "꺼지지 않았습니다"), (lambda d: d % 360 < 359, "멈추지 못했습니다")):
            self.machine(zone, start=350.0)
            self.assertIn(text, self.go())
            self.assertEqual(self.kinds(), ["abs+"])
            self.assertIsNone(self.saved())

    def test_origin_search_going_backwards_is_stopped(self):
        ax = self.machine(start=200.0, zone=lambda d: d % 360 < 12)
        ax.home_reverse = True
        self.assertIn("반대로 가서 감속 정지", self.go())
        self.assertEqual(self.kinds(), ["org-"])
        self.assertLess(200.0 * self.K - (ax.base + ax.pos), 30000)
        self.assertIsNone(self.saved())

    def test_failed_origin_search_stops(self):
        self.short_turns()
        for why, text in (("never", "탐색 상한까지"), ("no_ok", "켜지지 않음"), ("bad_zero", "0 이어야 함")):
            with self.subTest(why):
                ax = self.machine(start=356.0, home=None if why == "never" else 0.0)
                ax.home_ok, ax.home_pos = why != "no_ok", 5000 if why == "bad_zero" else 0
                self.assertIn(text, self.go())
                self.assertEqual(self.kinds(), ["org+"])
                self.assertIsNone(self.saved())
                self.assertLess(ax.base + ax.pos - 356.0 * self.K, 320000)

    def test_dead_sensor_after_origin_stops(self):
        self.short_turns()
        for home, text in ((356.0, "안에서 원점 센서가 바뀌지 않았습니다"), (0.0, "다시 찾지 못했습니다")):
            self.machine(lambda d: d < 352.7 or d >= 360, home=home, start=354.0)
            self.assertIn(text, self.go())
            self.assertIsNone(self.saved())
            self.assertLessEqual(self.sim.ax["M5"].pos, 300000)

    def test_ctrl_c_during_origin_search_waits_for_the_real_stop(self):
        """원점 검색 단계 사이(MOTIONING 꺼짐, ORIGINRETURNING 켜짐)에 멈춘 것으로 보지 않는다."""
        ax = self.machine(lambda d: d % 360 < 12, start=300.0)
        ax.org_gap = True

        def press(sim):
            sim.stop_fail.add("M5")                 # 첫 감속 정지가 닿지 않음. 멈춘 것으로 보면 다시 보내지 않는다
            sim.hooks.append([lambda s: len(s.stops) >= 3, lambda s: s.stop_fail.clear()])
            raise KeyboardInterrupt
        self.sim.hooks.append([lambda s: ax.org and s.now > 1.0, press])
        self.assertIn("[Ctrl+C]", self.go())
        self.assertGreaterEqual(len(self.sim.stops), 4)
        self.assertEqual((ax.org, ax.vel), (False, 0.0))
        self.assertIsNone(self.saved())

    def test_alarm_or_emergency_stop_is_not_a_result(self):
        for when in ("turning", "stopping", "stop_not_working"):
            with self.subTest(when):
                ax = self.machine(start=356.0)
                hit = (lambda s: ax.home_done and ax.pos > 100000) if when == "turning" else (lambda s: bool(s.stops))
                if when == "stop_not_working":              # 감속 정지가 듣지 않아 비상 정지까지 감
                    self.sim.stop_fail.add("M5")
                else:
                    self.sim.hooks.append([hit, lambda s: setattr(ax, "alarm", mc.S.FFLAG_ERRORALL)])
                self.assertIn("[중단]", self.go())
                self.assertIsNone(self.saved())
                ax.alarm = 0
        self.assertEqual(self.sim.estops, ["M5"])


class TestMoveCheck(Base):
    """99_fsm_measure_test: 다섯 축이 도는지만 보는 코드. 기본은 치수가 모두 빈 상태이고, USE_VNA 가 True 여도 VNA 를 쓰지 않아야 한다."""
    ALL = ["y"] * 4             # M3·M4 0도 확인, 진행, 돌 자리 확인, M5 0도 확인
    NEXT = ["y"] * 3            # 기록된 각도 확인, 진행, 돌 자리 확인
    PROMPTS = ("지금 0도 자세이면 y", "진행하려면 y", "모터가 바로 돕니다", "M5 눈금이 0도이고")
    fresh, off_zero = TestSampleZero.fresh, TestSampleZero.off_zero

    def setUp(self):
        super().setUp()
        self.mt = import_module("99_fsm_measure_test")
        self.known = {k: getattr(fsm, k) for k in ("OUTER_DIST_MM", "HOLDER_HALF_WIDTH_MM", "HOLDER_HALF_DEPTH_MM", "ROT_RANGE_DEG")}
        self.specs, self.spots, clock = db.ANTENNAS, [], fake_fsm.Clock(self.sim)

        def settle(s):                  # 99 가 기다리는 것은 위치 확인 직전뿐이다
            self.spots.append(dict({a: ax.pos for a, ax in self.sim.ax.items()}, moving=self.sim.moving()))
            self.sim.advance(s)
        clock.sleep = settle
        self.patch(self.mt, time=clock, M5_DEG=(0.0, 30.0, 60.0), HORN_MM=20.0)
        self.patch(fsm, OUTER_DIST_MM={"M1": None, "M2": None}, HOLDER_HALF_WIDTH_MM=None, HOLDER_HALF_DEPTH_MM=None,
                   ROT_RANGE_DEG={"M3": 90.0, "M4": 90.0, "M5": None})
        self.patch(db, ANTENNAS={k: dict(v, focal_mm=None, length_mm=None) for k, v in self.specs.items()})

    def fill(self):
        """02 도 돌 수 있게 치수를 모두 넣는다."""
        self.patch(fsm, **self.known)
        self.patch(db, ANTENNAS=self.specs)

    def go(self, items, pushed=False, **kw):
        """99 를 돌리면서 본다. seen = M3~M5 가 도는 동안 (M1, M2 가 먼 쪽 리미트에 서 있음), together = 같은 때 움직인 묶음 수,
        tilt = M3·M4 가 도는 동안 M5 의 위치."""
        self.seen, self.together, self.tilt, out = set(), set(), set(), io.StringIO()
        self.spots.clear()
        m1, m2 = self.sim.ax["M1"], self.sim.ax["M2"]

        def look(sim):
            moving = sim.moving()
            if set(moving) & set(fsm.ROTARY):
                self.seen.add((m1.pos == m1.lo and not m1.vel, m2.pos == m2.hi and not m2.vel))
            if set(moving) & set(fsm.HORNS):
                self.tilt.add(self.sim.ax["M5"].pos)
            self.together.add(len({"M1M2" if a in fsm.LINEAR else "M3M4" if a in fsm.HORNS else a for a in moving}))
        self.sim.hooks.insert(0, (look, None))
        n = len(self.sim.moves)
        with (fake_fsm.answers(items, **kw) as asked, contextlib.redirect_stdout(out),
              mock.patch.object(self.vna, "Vna") as opened):
            self.mt.main()
        self.sim.hooks.pop(0)
        self.out, self.asked, self.new = out.getvalue(), asked, self.sim.moves[n:]
        opened.assert_not_called()
        self.assertFalse(os.path.exists(self.root))
        self.assertEqual(self.sim.moving(), [])
        self.assertLessEqual(self.together, {0, 1})                         # 세 묶음은 같이 움직이지 않는다
        if not pushed:                  # pushed = 도는 도중에 시험이 혼을 밀었음
            self.assertLessEqual(self.seen, {(True, True)})
        return self.out

    def searches(self, n=0):
        return [m["sign"] for m in self.sim.moves[n:] if m["kind"] == "org"]

    def angles(self):
        return [tuple(round(self.deg(a, s), 3) for a in fsm.ROTARY) for s in self.spots]

    def assert_finished(self):
        self.assertIn("=== 완료: 6 자리", self.out)
        self.assertEqual(self.angles(), [(h, h, d) for h in (0, 90) for d in (0, 30, 60)])
        self.assertEqual([s["moving"] for s in self.spots], [[]] * 6)
        self.assertEqual((self.seen, self.tilt), ({(True, True)}, {ZERO}))
        self.assertEqual([self.sim.ax[a].pos for a in fsm.ROTARY], [0, 0, ZERO])
        self.assertEqual(self.travel(), (20, 20))
        self.assertLess(abs(self.off_zero()), 1)

    def test_full_sequence_with_blank_dimensions(self):
        for start in (0.0, 100.0):
            with self.subTest(start):
                self.fresh(start)
                at = []
                self.go(self.ALL, on_prompt=lambda p: at.append(self.off_zero()))
                self.assert_finished()
                self.assertLess(abs(at[-1]), 1)                             # 눈금을 물을 때 실제 0도에 있다
                self.assertEqual(self.searches(), [1])                      # 한 번, + 방향
                self.assertEqual(len(self.asked), 4)                        # 안테나, 저장 위치, 시편은 묻지 않는다
                for text, asked in zip(self.PROMPTS, self.asked):
                    self.assertIn(text, asked)
                self.assertIn("간격을 코드가 확인하지 못했습니다", self.out)
                self.assertEqual(os.listdir(self.tmp), ["state.json"])
                to_limit = [m for m in self.new if m["kind"] == "vel"]
                self.assertEqual(sorted(m["axis"] for m in to_limit), ["M1", "M2"])
                self.assertLessEqual(max(m["pps"] for m in to_limit), 3000)

    def test_every_answer_is_needed(self):
        """y 가 아니거나, 입력이 끊기거나, Ctrl+C 이면 그 뒤로 아무 축도 움직이지 않는다."""
        def press():
            raise KeyboardInterrupt
        for i, text in enumerate(self.PROMPTS):
            for name, last in (("거절", ["n"]), ("Enter", [""]), ("입력 끊김", None), ("Ctrl+C", [press])):
                with self.subTest(text, answer=name):
                    self.fresh()
                    at = []
                    self.go(["y"] * i + (last + self.ALL if last else []), on_prompt=lambda p: at.append(len(self.sim.moves)))
                    self.assertIn(text, self.asked[-1])
                    self.assertEqual((len(self.asked), len(self.sim.moves)), (i + 1, at[-1]))
                    self.assertNotIn("=== 완료", self.out)

    def stop_at(self, n):
        """n 번째 자리에서 Ctrl+C."""
        def press(sim):
            raise KeyboardInterrupt
        self.sim.hooks.append((lambda s: len(self.spots) == n, press))
        self.go(self.ALL)
        self.assertIn("[중단] Ctrl+C", self.out)

    def test_last_angle_is_shown_before_new_zero(self):
        """90도에서 멈추고 전원을 껐다 켜면 카운터는 0 이지만 자세는 90도다. 그대로 0도로 정하면 180도까지 돌므로 마지막 각도를 알린다."""
        self.fill()
        for name, run in (("99", lambda: self.go(["n"])), ("02", lambda: self.run_main(self.inputs() + ["n"]))):
            for n, shown in ((4, True), (1, False)):                        # 4 = TM 0도 (M3·M4 90도), 1 = TE 0도
                with self.subTest(name, spot=n):
                    self.fresh()
                    self.fill()
                    self.stop_at(n)
                    self.sim.power_cycle()
                    moves = len(self.sim.moves)
                    run()
                    self.assertIn("이 자세에서 + 쪽으로 90 도까지", self.out)
                    self.assertEqual("마지막 기록에서" in self.out, shown)
                    for a in fsm.HORNS:
                        self.assertEqual(f"마지막 기록에서 {a} 는 +90.0 도였습니다" in self.out, shown)
                    self.assertEqual(len(self.sim.moves), moves)

    def test_outer_limit_is_compared_next_time(self):
        """확인받은 먼 쪽 리미트 자리를 기록해 두고, 다음 실행에서 다른 자리에서 켜지면 M5 를 돌리기 전에 멈춘다."""
        self.go(self.ALL[:2] + ["n"])
        self.assertIn("M1·M2: 멈춘 자리를 지난번과 대조하지 못했습니다", self.out)
        self.go(self.ALL)                                                   # 확인받지 못한 자리는 기록하지 않았음
        self.assertIn("M1·M2: 멈춘 자리를 지난번과 대조하지 못했습니다", self.out)
        self.go(self.NEXT)
        self.assertNotIn("대조하지 못했습니다", self.out)
        self.assert_finished()
        self.sim.ax["M1"].lo += 5000
        self.go(self.NEXT)
        self.assertIn("M1: 먼 쪽 리미트가 지난번과 +5.000 mm 다른 자리에서", self.out)
        self.assertEqual({m["axis"] for m in self.new}, {"M1", "M2"})

    def test_notices_before_moving(self):
        """움직이기 전에 실제 첫 이동을 알린다: M5 의 지금 각도, 리미트 위에서 시작, 02 의 초점이 풀림."""
        texts = ("지금 +60.0 도에서 0도로", "M1·M2 는 이미 먼 쪽 리미트 위에 있어", "Ka 안테나 초점은 풀립니다")
        self.stop_at(3)                                                     # TE 60도, 두 혼은 먼 쪽 리미트 위
        self.assertEqual([t in self.out for t in texts], [False] * 3)
        self.sim.hooks.clear()
        self.go(self.NEXT)
        self.assertEqual([t in self.out for t in texts], [True, True, False])
        self.fill()
        self.assertIn("초점 설정 완료", self.run_main(FOCUS, ["focus"]))
        self.go(self.NEXT)
        self.assertEqual([t in self.out for t in texts], [False, False, True])

    def test_horn_pushed_while_confirming(self):
        """사람이 확인하는 동안 혼이 밀리면 M5 를 돌리지 않는다."""
        for name, axis, d, before, items in (("원점 검색 전", "M1", 3000, None, ["y", "y"]), ("원점 검색 전", "M2", -3000, None, ["y", "y"]),
                                             ("0도 기록이 있음", "M1", 3000, self.ALL, ["y", "y"]), ("0도 확인", "M1", 3000, None, ["y"] * 3)):
            with self.subTest(name, axis=axis):
                self.fresh()
                n = []

                def push():
                    self.sim.ax[axis].pos += d
                    n.append(len(self.sim.moves))
                    return "y"
                if before:
                    self.go(before)
                self.go(items + [push] + self.ALL)
                self.assertIn(f"{axis}: 먼 쪽 리미트 위치에서 벗어났습니다", self.out)
                self.assertEqual(len(self.sim.moves), n[0])

    def test_horn_pushed_while_running(self):
        """도는 동안 M1 이 밀리면 다음 회전이나 마지막 M1·M2 이동 전에 멈춘다."""
        turning = {"M5 를 재는 사이": lambda s: len(self.spots) == 2,
                   "M3·M4 를 90도로 돌리기 전 M5 회전": lambda s: len(self.spots) == 3 and s.ax["M5"].vel,
                   "M3·M4 를 0도로 돌리기 전 M5 회전": lambda s: len(self.spots) == 6 and s.ax["M5"].vel,
                   "마지막 M3·M4 회전": lambda s: len(self.spots) == 6 and s.ax["M3"].vel and s.ax["M4"].vel}
        for name, cond in turning.items():
            with self.subTest(name):
                self.fresh()
                n = []

                def push(sim):
                    sim.ax["M1"].pos += 3000
                    n.append(len(sim.moves))
                self.sim.hooks.append((cond, push))
                self.go(self.ALL, pushed=True)
                self.assertIn("M1: 먼 쪽 리미트 위치에서 벗어났습니다", self.out)
                self.assertEqual(len(self.sim.moves), n[0])

    def test_position_error_stops(self):
        self.sim.hooks.append((lambda s: len(self.spots) == 1, lambda s: setattr(s.ax["M3"], "offset", 30)))
        self.assertIn("M3: 위치 오차", self.go(self.ALL))
        self.assertEqual(len(self.spots), 1)

    def test_outer_limit_stuck_on(self):
        """끝에 M1·M2 가 시편 쪽으로 갈 때 먼 쪽 리미트가 꺼지지 않으면 5 mm 에서 멈춘다."""
        self.sim.hooks.append((lambda s: len(self.spots) == 6 and s.ax["M1"].vel,
                               lambda s: setattr(s.ax["M1"], "force", mc.S.FFLAG_HWNEGALMT)))
        self.assertIn("M1: 5 mm 벗어났는데도", self.go(self.ALL))
        self.assertEqual(self.travel(), (5, 5))

    def test_confirmed_zero_is_used_by_both(self):
        """여기서 확인받은 0도는 99 와 02 의 다음 실행이 이어 쓴다. 02 는 초점을 다시 맞춘다."""
        self.fill()
        self.go(self.ALL)
        n = len(self.sim.moves)
        self.go(self.NEXT)
        self.assert_finished()
        self.assertEqual(len(self.asked), 3)
        out = self.run_main(self.inputs() + AGAIN + ["y", "y"])
        self.assertIn("초점 위치로 맞춥니다", out)
        self.assertIn("완료: 6 점", out)
        self.assertEqual((self.searches(n), self.travel()), ([], (TRAVEL, TRAVEL)))
        self.assertLess(abs(self.off_zero()), 1)

    def test_unconfirmed_zero_is_searched_again(self):
        def press():
            raise KeyboardInterrupt
        for name, last in (("거절", ["n"]), ("입력 끊김", []), ("Ctrl+C", [press])):
            for code in ("99", "02"):
                with self.subTest(name, next=code):
                    self.fresh()
                    self.fill()
                    self.go(self.ALL[:3] + last)
                    n = len(self.sim.moves)
                    if code == "99":
                        self.go(self.ALL)
                        self.assert_finished()
                    else:
                        self.assertIn("완료: 6 점", self.run_main(self.inputs() + FIRST + ["y"]))
                    self.assertEqual(self.searches(n), [1])
                    self.assertLess(abs(self.off_zero()), 1)

    def test_focus_is_set_again_after_this(self):
        """02 로 맞춘 초점은 99 가 M1·M2 를 움직이는 순간 버린다. 움직이기 전에 그만두면 남는다."""
        def press(sim):
            raise KeyboardInterrupt
        for name, items, kept in (("끝까지", self.NEXT, False), ("후퇴 중 Ctrl+C", self.NEXT, False), ("진행 거절", ["y", "n"], True)):
            with self.subTest(name):
                self.fresh()
                self.fill()
                self.run_main(self.inputs() + FIRST + ["y"])
                shutil.rmtree(self.root)
                if "Ctrl+C" in name:
                    self.sim.hooks.append((lambda s: s.ax["M1"].vel, press))
                self.go(items)
                self.assertEqual("=== 완료" in self.out, name == "끝까지")
                out = self.run_main(self.inputs() + AGAIN + (["y"] if kept else ["y", "y"]))
                self.assertIn("이미 Ka 초점에 맞춰져 있어" if kept else "초점 위치로 맞춥니다", out)
                self.assertIn("완료: 6 점", out)
                self.assertEqual(self.travel(), (TRAVEL, TRAVEL))

    def test_full_turn_room_is_checked_when_known(self):
        self.fill()
        self.go(self.ALL)
        self.assert_finished()
        for text in ("M1 400 mm, M2 400 mm 로 보여야", "120 mm 보다 길면"):
            self.assertIn(text, self.out)
        for name in ("OUTER_DIST_MM", "HOLDER_HALF_WIDTH_MM", "HOLDER_HALF_DEPTH_MM"):     # 하나만 비어도 사람이 확인하는 쪽
            blank = {"M1": 400.0, "M2": None} if name == "OUTER_DIST_MM" else None
            with self.subTest(name), mock.patch.object(fsm, name, blank):
                self.assertEqual((self.mt.dims_known(), self.mt.check_settings()), (False, []))
        with mock.patch.object(db, "ANTENNAS", {k: dict(v, length_mm=None) for k, v in self.specs.items()}):
            self.assertEqual((self.mt.dims_known(), self.mt.check_settings()), (False, []))
        self.assert_refused("한 바퀴 돌리면", fsm, HOLDER_HALF_WIDTH_MM=300.0)
        thick = {"HOLDER_HALF_WIDTH_MM": 30.0, "HOLDER_HALF_DEPTH_MM": 100.0}       # 한 바퀴는 돌 수 있지만 20 mm 다가가면 9 mm 남음
        self.assert_refused("HORN_MM 20 mm 다가가면 M2 렌즈", fsm, OUTER_DIST_MM={"M1": 400.0, "M2": 249.0}, **thick)
        with mock.patch.multiple(fsm, OUTER_DIST_MM={"M1": 400.0, "M2": 250.0}, **thick):
            self.assertEqual(self.mt.check_settings(), [])

    def assert_refused(self, text, mod, **kw):
        """연결하기 전에 거부한다."""
        with mock.patch.multiple(mod, **kw), mock.patch.object(mc, "connect") as connect:
            out = self.go(self.ALL)
        self.assertIn("[중단]", out)
        self.assertIn(text, out)
        connect.assert_not_called()
        self.assertEqual((self.asked, self.new), ([], []))

    def test_bad_settings_are_refused(self):
        """값마다 하나씩만 틀리게 한다. 문제가 하나만 나와야 그 확인이 잡은 것이다."""
        sign, speed, reach = dict(fsm.ANGLE_SIGN), dict(fsm.ROT_DEG_S), dict(fsm.ROT_RANGE_DEG)
        cases = [(fsm, {"ANGLE_SIGN": {**sign, a: None}}, f"ANGLE_SIGN['{a}']") for a in fsm.ROTARY]
        cases += [(fsm, {"ROT_DEG_S": {**speed, a: v}}, f"ROT_DEG_S['{a}']") for a in fsm.ROTARY for v in (None, 500.0)]
        cases += [(fsm, {"ROT_RANGE_DEG": {**reach, a: v}}, f"ROT_RANGE_DEG['{a}']") for a in fsm.HORNS for v in (None, 45.0)]
        cases += [(fsm, {"ROT_RANGE_DEG": {**reach, "M5": 45.0}}, "M5_DEG 는"), (fsm, {"OUTER_LIMIT": {"M1": None, "M2": "+"}}, "OUTER_LIMIT['M1']")]
        cases += [(self.mt, {"M5_DEG": v}, "M5_DEG 는") for v in ((0.0, -1.0), (0.0, 91.0), (), 30.0)]
        cases += [(self.mt, {"HORN_MM": v}, "HORN_MM 는") for v in (4.0, 51.0)]
        cases += [(mc, {"PULSE_PER_UNIT": {**SCALE, a: None}}, f"PULSE_PER_UNIT['{a}']") for a in mc.AXES]
        cases += [(mc, {"STROKE_PULSE_REF": {**mc.STROKE_PULSE_REF, a: None}}, f"STROKE_PULSE_REF['{a}']") for a in fsm.LINEAR]
        for mod, kw, text in cases:
            with self.subTest(str(kw)):
                self.assert_refused(text, mod, **kw)
                self.assertEqual(self.out.count("\n  - "), 1)
        self.assertFalse(any(ax.servo for ax in self.sim.ax.values()))
        for mod, kw in ((self.mt, {"HORN_MM": 5.0}), (self.mt, {"HORN_MM": 50.0}), (self.mt, {"M5_DEG": (90.0,)}),
                        (fsm, {"ROT_RANGE_DEG": {**reach, "M5": 60.0}})):
            with mock.patch.multiple(mod, **kw):
                self.assertEqual(self.mt.check_settings(), [], kw)

    def check_faults(self, axis, cond):
        """cond 인 순간 Ctrl+C, 알람, 통신 실패, 리미트가 나면 다섯 축에 감속 정지를 보내고 더 움직이지 않는다."""
        def press(sim):
            raise KeyboardInterrupt
        faults = {"Ctrl+C": press, "알람": lambda s: setattr(s.ax[axis], "alarm", mc.S.FFLAG_ERROVERLOAD),
                  "통신 실패": lambda s: s.comm_fail.add(axis), "리미트": lambda s: setattr(s.ax[axis], "force", mc.S.FFLAG_HWPOSILMT)}
        for name, act in faults.items():
            with self.subTest(name):
                self.fresh()
                n = []

                def fault(sim):
                    n.append(len(sim.moves))
                    act(sim)
                self.sim.hooks.append((cond, fault))
                self.go(self.ALL)
                self.assertIn("[중단]", self.out)
                self.assertEqual(len(self.sim.moves), n[0])
                self.assertLessEqual(set(mc.AXES), set(self.sim.stops))
                self.assertEqual(set(self.sim.estops), {axis} if name == "통신 실패" else set())      # 멈춤을 읽을 수 없는 축만

    def test_fault_while_retreating(self):
        self.check_faults("M1", lambda s: s.ax["M1"].vel and s.ax["M2"].vel and s.ax["M1"].pos < -30000)

    def test_fault_while_searching(self):
        self.check_faults("M5", lambda s: s.ax["M5"].org)

    def test_fault_while_turning_sample(self):
        self.check_faults("M5", lambda s: s.ax["M5"].vel and len(self.spots) == 1)

    def test_fault_while_turning_horns(self):
        self.check_faults("M4", lambda s: s.ax["M3"].vel and s.ax["M4"].vel and len(self.spots) == 3)

    def test_fault_while_approaching(self):
        self.check_faults("M1", lambda s: s.ax["M1"].vel and s.ax["M2"].vel and len(self.spots) == 6 and self.travel()[0] > 10)


if __name__ == "__main__":
    unittest.main(verbosity=1)
