# -*- coding: utf-8 -*-
#####################################################################
# 00_zna_common.py : R&S ZNA 벡터 네트워크 분석기 모듈 (R&S 공식 RsInstrument, LAN HiSLIP)
#
# (PNF·FSM 공용 모듈. 두 시스템이 같은 ZNA 를 쓰므로 여기를 고치면 양쪽에 함께 적용됩니다)
# 측정 코드는 vna = import_module("00_zna_common") 으로 이 파일을 쓰고, 아래 공통 이름만 부릅니다.
#   NAME, VnaError, check_settings(), Vna().open() / .sweep() / .close(), print_info(info)
#   다른 회사 VNA 를 쓸 때는 같은 이름을 같은 모양으로 갖춘 파일을 만들고 측정 코드의 그 한 줄에서 모듈 이름만 바꿉니다.
#   open()  -> info dict: resource, idn, channel, params ["S11", ...], n_freq, freq_start_hz, freq_stop_hz,
#              if_bw_hz, power_dbm, sweep_time_s, sweep_count, timeout_ms, freq_hz (numpy 배열)
#   sweep() -> numpy complex128 배열 [S-파라미터 (params 순서), 주파수]. 스윕이 끝난 뒤의 값. 문제가 있으면 VnaError
#   close() -> 장비를 앞 패널에서 쓰던 상태로 돌리고 연결을 닫음. 여러 번 불러도 됨
# 이 파일만 실행하면 (python 00_zna_common.py) 모터 없이 ZNA 연결 -> 측정 설정 읽기 -> 스윕 1 회를 시험합니다.
#
# [S-파라미터] 채널에서 읽을 수 있는 S-파라미터를 모두 읽습니다 (고르지 않음).
#   ZNA 가 주는 것: 채널에 trace 로 만들어 둔 S-파라미터. full n-port 교정이 켜져 있으면 trace 가 없어도 교정한 포트의 전부.
#   REQUIRED_PARAMS 중 하나라도 없으면 연결 단계에서 VnaError 를 내어, 빠진 채로 측정하지 않습니다.
# [측정 조건] 주파수·점 수·IFBW·전력·교정·trace 는 ZNA 앞 패널에서 맞춥니다.
#   연결할 때 RsInstrument 가 장치 지우기(viClear)·*CLS·*IDN?·*ESE 1·*SRE 0 을 보냅니다 (상태 보고용, 측정 설정 아님).
#   *RST 를 쓰지 않고(reset=False) 측정 설정을 바꾸지 않습니다. 바꾸는 것은 아래 세 가지이며 close() 에서 되돌립니다.
#     단일 스윕 모드   INIT:CONT:ALL OFF   -> ON
#     데이터 전송 형식 FORM REAL,64         -> FORM ASC
#     원격 중 화면     SYST:DISP:UPD OFF    -> ON   (DISPLAY_OFF = True 일 때. 매뉴얼: 측정이 빨라짐)
# [동기화] INIT<Ch>:IMM 은 ZNA 의 overlapped 명령이라 write_str_with_opc 로 보냅니다. RsInstrument 가
#   "INIT1:IMM;*OPC" 를 보내고 상태 바이트를 짧은 간격으로 읽어 스윕이 끝날 때까지 기다립니다 (기본 방식 StbPolling).
#   기다리는 동안 Ctrl+C 가 바로 먹습니다. 데이터를 읽는 중이면 그 읽기가 끝난 뒤 먹습니다.
# [데이터] CALC<Ch>:DATA:CALL:CAT? 로 S-파라미터 이름 목록을, CALC<Ch>:DATA:CALL? SDAT 로 값을 한 번에 읽습니다.
#   값은 목록 순서대로 S-파라미터마다 (주파수 점 수) x (실수, 허수) 입니다 (trace 화면 형식과 무관).
#   FORM REAL,64 + FORM:BORD SWAP (little endian) 이진 블록 = RsInstrument BinFloatFormat.Double_8bytes.
# [오류] instrument_status_checking = True: 명령마다 RsInstrument 가 *STB? 로 오류 큐를 보고,
#   오류가 있으면 SYST:ERR? 로 읽어 예외를 냅니다. 이 모듈은 그것을 VnaError 로 바꿉니다
#   (측정 코드는 VnaError 를 받으면 그 점을 기록하지 않고 모터를 감속 정지합니다).
# [장비 확인] id_query=True: RsInstrument 가 *IDN? 으로 R&S 장비인지 확인합니다.
#
# 필요한 패키지: RsInstrument (pyvisa 를 함께 설치함), numpy
#   설치: python -m pip install RsInstrument numpy
#####################################################################

import contextlib
import re
import time

try:
    from RsInstrument import RsInstrument, RsInstrException, BinFloatFormat
except ImportError:
    RsInstrument = RsInstrException = BinFloatFormat = None
try:
    import pyvisa
except ImportError:
    pyvisa = None
try:
    import numpy as np
except ImportError:
    np = None


# ========================= [ZNA 설정] =========================
ZNA_RESOURCE = "TCPIP::<ZNA IP>::hislip0::INSTR"   # <ZNA IP> 를 ZNA 의 IP 로 바꾼다 (그대로면 연결하지 않음)
CHANNEL = 1                 # 스윕할 채널 번호
REQUIRED_PARAMS = ("S11", "S12", "S21", "S22")     # 꼭 있어야 하는 S-파라미터. 하나라도 없으면 측정하지 않는다
TIMEOUT_MS = 10000          # VISA 타임아웃 (일반 명령·데이터 읽기, ms)
DISPLAY_OFF = True          # True = 원격 제어 중 ZNA 화면 갱신을 끔
# ============================================================

NAME = "R&S ZNA"
OPTIONS = "SelectVisa='rs'"  # RsInstrument 옵션: R&S VISA 를 씀
CLOSE_TIMEOUT_MS = 3000      # close() 에서 쓰는 VISA 타임아웃


class VnaError(Exception):
    pass


def missing_packages() -> list:
    return [name for name, mod in (("RsInstrument", RsInstrument), ("numpy", np)) if mod is None]


def check_settings() -> list:
    """연결 없이 확인할 수 있는 문제 목록."""
    e = []
    missing = missing_packages()
    if missing:
        e.append(f"파이썬 패키지가 없습니다: {', '.join(missing)} -> python -m pip install {' '.join(missing)}")
    if not isinstance(ZNA_RESOURCE, str) or "<" in ZNA_RESOURCE or "::" not in ZNA_RESOURCE:
        e.append(f"ZNA_RESOURCE 에 ZNA 주소를 넣으세요 (지금: {ZNA_RESOURCE!r})")
    if not (isinstance(CHANNEL, int) and CHANNEL >= 1):
        e.append("CHANNEL 은 1 이상 정수")
    if not (isinstance(REQUIRED_PARAMS, (tuple, list)) and REQUIRED_PARAMS
            and all(isinstance(p, str) and re.fullmatch(r"S\d\d", p) for p in REQUIRED_PARAMS)):
        e.append('REQUIRED_PARAMS 는 S-파라미터 이름 목록 (예: ("S11", "S21"))')
    if not (isinstance(TIMEOUT_MS, int) and TIMEOUT_MS >= 1000):
        e.append("TIMEOUT_MS 는 1000 이상 정수 (ms)")
    return e


@contextlib.contextmanager
def _io(what: str, extra: tuple = ()):
    """RsInstrument·VISA 오류(와 extra)를 VnaError 로 바꾼다."""
    errs = tuple(e for e in (RsInstrException, pyvisa and pyvisa.errors.Error) if e) + extra
    try:
        yield
    except errs as ex:
        raise VnaError(f"{what}: {ex}") from ex


def parse_list(text: str) -> list:
    """목록 응답 "'S11,S12'" -> ["S11", "S12"]. 비어 있으면 []."""
    return [s.strip() for s in text.strip().strip("'\"").split(",") if s.strip()]


class Vna:
    """ZNA 한 대. open() -> sweep() 반복 -> close()."""

    def __init__(self):
        self.instr = None
        self.info = None
        self.catalog = []           # CALC<Ch>:DATA:CALL? 이 돌려주는 S-파라미터 순서
        self.opc_timeout_ms = TIMEOUT_MS

    # ---------- 연결·설정 읽기 ----------
    def open(self) -> dict:
        problems = check_settings()
        if problems:
            raise VnaError("; ".join(problems))
        ch = CHANNEL
        with _io(f"{ZNA_RESOURCE} 연결", (OSError, ValueError)):    # OSError: VISA DLL 을 못 불러옴
            self.instr = RsInstrument(ZNA_RESOURCE, id_query=True, reset=False, options=OPTIONS)
        ins = self.instr
        with _io("측정 설정 읽기"):
            ins.visa_timeout = TIMEOUT_MS
            ins.instrument_status_checking = True
            ins.bin_float_numbers_format = BinFloatFormat.Double_8bytes     # FORM REAL,64 + FORM:BORD SWAP
            idn = ins.idn_string
            traces = parse_list(ins.query_str_stripped(f"CALC{ch}:PAR:CAT?"))     # 이름, 측정값, 이름, 측정값, ...
            if not traces:
                raise VnaError(f"채널 {ch} 에 trace 가 없습니다")
            self.catalog = [p.upper() for p in parse_list(ins.query_str_stripped(f"CALC{ch}:DATA:CALL:CAT?"))]
            params = list(dict.fromkeys(self.catalog))          # 같은 S-파라미터가 두 번 있으면 한 번만 저장
            absent = [p for p in REQUIRED_PARAMS if p not in params]
            if absent:
                raise VnaError(f"채널 {ch} 에서 {', '.join(absent)} 를 읽을 수 없습니다 (읽을 수 있는 것: {', '.join(params) or '없음'}). "
                               "ZNA 앞 패널에서 그 S-파라미터 trace 를 만들거나 두 포트 교정(full 2-port)을 켜세요")
            ins.write_str("INIT:CONT:ALL OFF")                  # 모든 채널 단일 스윕 모드
            ins.write_str(f"CALC{ch}:PAR:SEL '{traces[0]}'")    # STIM? 은 활성 trace 기준
            ins.write_str("FORM REAL,64")
            ins.write_str("FORM:BORD SWAP")
            freqs = np.array(ins.query_bin_or_ascii_float_list(f"CALC{ch}:DATA:STIM?"), dtype=float)
            sweep_s = ins.query_float(f"SENS{ch}:SWE:TIME?")
            count = int(ins.query_float(f"SENS{ch}:SWE:COUN?"))
            ifbw = ins.query_float(f"SENS{ch}:BAND?")
            power = ins.query_float(f"SOUR{ch}:POW?")
            if DISPLAY_OFF:
                ins.write_str("SYST:DISP:UPD OFF")
            errors = ins.query_all_errors()
        if errors:
            raise VnaError(f"ZNA 오류 큐: {'; '.join(errors)}")
        if freqs.size < 1:
            raise VnaError("주파수 점을 읽지 못했습니다")
        self.opc_timeout_ms = max(TIMEOUT_MS, int(sweep_s * count * 2000) + 5000)
        self.info = {
            "resource": ZNA_RESOURCE, "idn": idn, "channel": ch,
            "params": params,
            "n_freq": int(freqs.size), "freq_start_hz": float(freqs[0]), "freq_stop_hz": float(freqs[-1]),
            "if_bw_hz": ifbw, "power_dbm": power, "sweep_time_s": sweep_s, "sweep_count": count,
            "timeout_ms": self.opc_timeout_ms, "display_off": bool(DISPLAY_OFF),
            "freq_hz": freqs,
        }
        return self.info

    # ---------- 측정 ----------
    def sweep(self):
        """스윕 1 회 (끝날 때까지 기다림) -> 데이터 읽기. 복소 배열 [S-파라미터, 주파수] (complex128, info["params"] 순서)."""
        if self.info is None:
            raise VnaError("open() 전에 sweep() 을 불렀습니다")
        ch, n = CHANNEL, self.info["n_freq"]
        m = len(self.catalog)
        with _io("스윕"):
            self.instr.write_str_with_opc(f"INIT{ch}:IMM", self.opc_timeout_ms)
            d = np.asarray(self.instr.query_bin_or_ascii_float_list(f"CALC{ch}:DATA:CALL? SDAT"), dtype=float)
        if d.size != 2 * n * m:
            raise VnaError(f"값 {d.size} 개를 받았습니다 (예상 {2 * n * m} = S-파라미터 {m} 개 x 주파수 {n} 점 x 실수·허수)")
        s = (d[0::2] + 1j * d[1::2]).reshape(m, n)
        return s[[self.catalog.index(p) for p in self.info["params"]]]

    # ---------- 정리 ----------
    def close(self):
        """ZNA 를 앞 패널에서 쓰던 상태(연속 스윕, ASCII, 화면 켬, 로컬)로 돌리고 연결을 닫는다. 여러 번 불러도 된다."""
        ins = self.instr
        self.instr = None
        if ins is None:
            return
        try:
            with contextlib.suppress(Exception):
                ins.visa_timeout = CLOSE_TIMEOUT_MS     # 연결이 끊겼을 때 오래 기다리지 않게
            with contextlib.suppress(Exception):
                ins.clear_status()                      # 끊긴 입출력 정리 (device clear + *CLS)
            for cmd in ("SYST:DISP:UPD ON", "FORM ASC", "INIT:CONT:ALL ON"):
                with contextlib.suppress(Exception):
                    ins.write_str(cmd)
            with contextlib.suppress(Exception):
                ins.go_to_local()                       # 앞 패널 조작을 다시 받도록
        finally:
            with contextlib.suppress(Exception):
                ins.close()


def print_info(info: dict):
    print(f"  장비: {info['idn']}")
    print(f"  주소: {info['resource']}, 채널 {info['channel']}, 저장할 S-파라미터: {', '.join(info['params'])}")
    print(f"  주파수: {info['freq_start_hz'] / 1e9:.6g} ~ {info['freq_stop_hz'] / 1e9:.6g} GHz, {info['n_freq']} 점, "
          f"IFBW {info['if_bw_hz']:g} Hz, 전력 {info['power_dbm']:g} dBm")
    print(f"  스윕 시간: {info['sweep_time_s']:.4g} s x {info['sweep_count']} 회, 완료 대기 한도 {info['timeout_ms']} ms")


def main():
    """모터 없이 ZNA 만 시험: 연결 -> 설정 읽기 -> 스윕 1 회 -> 몇 점 출력 -> 정리."""
    print(f"=== {NAME} 연결 시험 (모터는 쓰지 않음) ===")
    v = Vna()
    try:
        info = v.open()
        print_info(info)
        t0 = time.monotonic()
        s = v.sweep()
        dt = time.monotonic() - t0
        print(f"스윕 1 회 + 데이터 읽기: {dt:.3f} s, 배열 {s.shape} (S-파라미터 x 주파수)")
        f = info["freq_hz"]
        for i, name in enumerate(info["params"]):
            for j in sorted({0, s.shape[1] // 2, s.shape[1] - 1}):
                z = s[i, j]
                db = 20 * np.log10(abs(z)) if z != 0 else float("-inf")
                print(f"  {name} {f[j] / 1e9:.6g} GHz: {db:7.2f} dB, {np.degrees(np.angle(z)):7.2f} deg")
    except VnaError as ex:
        print(f"[중단] {ex}")
    except KeyboardInterrupt:
        print("\n[중단] Ctrl+C")
    finally:
        v.close()


if __name__ == "__main__":
    try:
        main()
    finally:
        try:
            input("Enter 키를 누르면 종료합니다...")
        except (EOFError, KeyboardInterrupt):
            pass
