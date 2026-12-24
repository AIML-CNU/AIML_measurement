# -*- coding: utf-8 -*-
#####################################################################
# 00_data_files.py : FSM 측정 데이터의 폴더 구성과 파일 형식
#
# 이전 측정 데이터와 같은 구성·이름·변수로 저장해서, 그 데이터를 읽던 MATLAB 코드
# (Transmission_GRLCal.m, Reflection_Raw.m, XKuKKa_TransmissionMeasOnly.m)를 그대로 쓸 수 있습니다.
#
# [폴더]  <저장 위치>\<시편><편파>\<대역>\<각도>\<대상>\      예: SAMPLE1TE\Kaband\15\FSS\
#   편파 TE / TM, 각도는 도 단위 숫자 (MATLAB num2str 과 같은 표기: 15, 7.5)
#   대상 Air = 시편 없음, PEC = 금속판, FSS = 시편 (RIS 도 이 폴더. MATLAB 코드가 이 이름으로 읽음)
# [파일]  이름 끝의 _FSS 는 대상과 관계없이 늘 붙습니다 (이전 데이터와 같음)
#   Freq_FSS.mat          freq_data        Hz
#   S21_MagdB_FSS.mat     S21_mag_dB_data  dB       (S11, S12, S22 도 같은 방식. VNA 모듈의 TRACES 에 적은 trace 만 저장)
#   S21_Phase_FSS.mat     S21_phase_data   deg, -180 ~ 180
#   Freq_FSS.txt, S21_MagdB_FSS.txt, S21_Phase_FSS.txt   쉼표로 나눈 한 줄
#   .mat 은 MATLAB 5.0 형식이고 변수마다 1x1 cell 안에 1xN double 이 들어 있습니다.
# [끝난 점] Freq_FSS.mat 을 맨 마지막에 씁니다. 이 파일이 있으면 그 점은 끝까지 저장된 것입니다 (is_done).
#   파일마다 <이름>.tmp 에 다 쓴 뒤 이름을 바꾸므로, 쓰다가 멈춰도 덜 쓴 파일이 제 이름으로 남지 않습니다.
#####################################################################

import contextlib
import os
import re
import struct
import time

import numpy as np

POLS = ("TE", "TM")
TARGETS = {"Air": "시편 없음 (빈 홀더)", "PEC": "금속판", "FSS": "시편 (FSS / RIS)"}
SPARAMS = ("S11", "S12", "S21", "S22")
DONE_FILE = "Freq_FSS.mat"
TMP = ".tmp"
MAX_PATH = 259                  # Windows 경로 길이 한도 (긴 경로 설정이 꺼진 PC)
WRITE_RETRY_S = 3.0             # 동기화 프로그램(Google Drive)이 파일을 잡고 있을 때 다시 해 보는 시간 (초)


# ------------------------- 폴더 -------------------------
def angle_text(deg: float) -> str:
    return f"{deg:g}"


def point_dir(root: str, sample: str, pol: str, band: str, deg: float, target: str) -> str:
    return os.path.join(root, sample + pol, band, angle_text(deg), target)


def is_done(folder: str) -> bool:
    return os.path.isfile(os.path.join(folder, DONE_FILE))


def lacks(folder: str, names) -> list:
    """names (['S11', ...]) 가운데 그 폴더에 파일이 없는 것."""
    return [n for n in names if not all(os.path.isfile(os.path.join(folder, f"{n}_{kind}_FSS.mat"))
                                        for kind in ("MagdB", "Phase"))]


def same_freq(folder: str, freq_hz) -> bool:
    """그 폴더의 Freq_FSS.txt 가 freq_hz 와 같은 주파수 점인지 (1 Hz 까지). 읽지 못하면 False."""
    try:
        with open(os.path.join(folder, "Freq_FSS.txt"), encoding="ascii") as f:
            old = np.array(f.read().split(","), dtype=float)
    except (OSError, ValueError):
        return False
    new = np.asarray(freq_hz, dtype=float).ravel()
    return old.size == new.size and bool(np.all(np.abs(old - new) <= 1.0))


def longest_file(folder: str) -> int:
    """그 폴더에 만들 가장 긴 파일 경로의 글자 수 (쓰는 동안의 .tmp 포함)."""
    return len(os.path.join(folder, "S21_MagdB_FSS.mat" + TMP))


# ------------------------- trace -------------------------
def trace_rows(params) -> dict:
    """VNA trace 의 측정값 이름 목록(['S21', ...]) -> {'S21': 줄 번호}. 저장할 수 없으면 ValueError."""
    rows = {}
    for i, text in enumerate(params):
        name = str(text).strip().upper()
        if name not in SPARAMS:
            raise ValueError(f"저장할 수 없는 trace: {text!r} (S11, S12, S21, S22 만)")
        if name in rows:
            raise ValueError(f"{name} trace 가 두 개입니다")
        rows[name] = i
    if "S21" not in rows:
        raise ValueError("S21 trace 가 없습니다")
    return rows


# ------------------------- 파일 형식 -------------------------
def _element(kind: int, payload: bytes) -> bytes:
    """MAT 5 데이터 요소: 종류, 길이, 내용 (8 바이트 단위로 채움)."""
    return struct.pack("<II", kind, len(payload)) + payload + b"\0" * (-len(payload) % 8)


def _matrix(mx_class: int, name: str, shape, body: bytes) -> bytes:
    MI_INT8, MI_INT32, MI_UINT32, MI_MATRIX = 1, 5, 6, 14
    return _element(MI_MATRIX, _element(MI_UINT32, struct.pack("<II", mx_class, 0))
                    + _element(MI_INT32, struct.pack("<ii", *shape))
                    + _element(MI_INT8, name.encode("ascii")) + body)


def mat_bytes(name: str, values) -> bytes:
    """변수 name = {1xN double} (1x1 cell) 하나가 든 MATLAB 5.0 .mat 파일 내용."""
    MX_CELL, MX_DOUBLE, MI_DOUBLE = 1, 6, 9
    v = np.asarray(values, dtype="<f8").ravel()
    inner = _matrix(MX_DOUBLE, "", (1, v.size), _element(MI_DOUBLE, v.tobytes()))
    text = "MATLAB 5.0 MAT-file, Platform: PCWIN64, Created on: " + time.asctime()
    return (text.encode("ascii").ljust(116) + b"\0" * 8 + struct.pack("<H", 0x0100) + b"IM"
            + _matrix(MX_CELL, name, (1, 1), inner))


def txt_bytes(values) -> bytes:
    """쉼표로 나눈 한 줄 (MATLAB writematrix 와 같은 모양)."""
    return (",".join(f"{v:.15g}" for v in np.asarray(values, dtype=float).ravel()) + "\n").encode("ascii")


def write_file(path: str, data: bytes):
    """파일 하나를 쓴다 (.tmp 에 다 쓴 뒤 이름을 바꿈). 다른 프로그램이 잡고 있으면 WRITE_RETRY_S 동안 다시 해 본다."""
    start, tmp = time.monotonic(), path + TMP
    while True:
        try:
            with open(tmp, "wb") as f:
                f.write(data)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
            return
        except OSError as ex:
            if isinstance(ex, PermissionError) and time.monotonic() - start <= WRITE_RETRY_S:
                time.sleep(0.2)
                continue
            with contextlib.suppress(OSError):
                os.remove(tmp)
            raise


def remove_file(path: str):
    """파일을 지우고 그 내용을 돌려준다 (없던 파일이면 None). 다른 프로그램이 잡고 있으면 WRITE_RETRY_S 동안 다시 해 본다."""
    start = time.monotonic()
    while True:
        try:
            with open(path, "rb") as f:
                data = f.read()
            os.remove(path)
            return data
        except FileNotFoundError:
            return None
        except PermissionError:
            if time.monotonic() - start > WRITE_RETRY_S:
                raise
            time.sleep(0.2)


def point_files(freq_hz, data, rows: dict) -> dict:
    """한 점의 파일 내용 {파일 이름: bytes}. data = 복소 S [trace, 주파수], rows = trace_rows() 결과.
    값이 이상하면(개수 다름, NaN, 크기 0) ValueError. 디스크는 건드리지 않는다."""
    freq = np.asarray(freq_hz, dtype=float).ravel()
    data = np.asarray(data)
    if data.shape != (len(rows), freq.size):
        raise ValueError(f"데이터 모양 {data.shape} 이 trace {len(rows)} x 주파수 {freq.size} 와 다릅니다")
    if not (np.isfinite(freq).all() and np.isfinite(data).all()):
        raise ValueError("데이터에 NaN 또는 Inf 가 있습니다")

    files = {}
    for name in SPARAMS:
        if name not in rows:
            continue
        s = data[rows[name]]
        if not np.abs(s).all():                          # dB 로 -Inf 가 되는 값. 측정되지 않은 trace
            raise ValueError(f"{name} 에 크기가 0 인 값이 있습니다")
        mag_db = 20 * np.log10(np.abs(s))
        phase = np.degrees(np.angle(s))
        files[f"{name}_MagdB_FSS.mat"] = mat_bytes(f"{name}_mag_dB_data", mag_db)
        files[f"{name}_Phase_FSS.mat"] = mat_bytes(f"{name}_phase_data", phase)
        if name == "S21":
            files["S21_MagdB_FSS.txt"] = txt_bytes(mag_db)
            files["S21_Phase_FSS.txt"] = txt_bytes(phase)
    files["Freq_FSS.txt"] = txt_bytes(freq)
    files[DONE_FILE] = mat_bytes("freq_data", freq)
    return files


def write_point(folder: str, files: dict):
    """point_files() 의 결과를 폴더에 쓴다."""
    os.makedirs(folder, exist_ok=True)
    remove_file(os.path.join(folder, DONE_FILE))         # 덮어쓰다 멈추면 끝나지 않은 점으로 남도록
    for name in SPARAMS:                                 # 이번에 재지 않은 S 의 예전 파일이 섞이지 않도록
        for kind in ("MagdB", "Phase"):
            if f"{name}_{kind}_FSS.mat" not in files:
                remove_file(os.path.join(folder, f"{name}_{kind}_FSS.mat"))
    for name in sorted(files, key=lambda n: n == DONE_FILE):        # DONE_FILE 을 맨 마지막에
        write_file(os.path.join(folder, name), files[name])


def check_name(text: str) -> str:
    """폴더 이름으로 쓸 수 있는 시편 이름인지 확인하고 돌려준다. 아니면 ValueError."""
    name = text.strip()
    if not name:
        raise ValueError("시편 이름을 입력하세요")
    if re.search(r'[<>:"/\\|?*\x00-\x1f]', name) or name.endswith("."):
        raise ValueError(r'폴더 이름에 쓸 수 없는 글자가 있습니다 (< > : " / \ | ? * 와 끝의 마침표)')
    return name
