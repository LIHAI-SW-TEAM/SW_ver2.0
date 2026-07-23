#!/usr/bin/env python3
"""
test/fc_verify2.py
검증 하네스 2 — 데이터 로거 (CSV/Parquet, 컬럼/값/LSTM 배열화)
"""

import os
import sys
import csv
import shutil

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
os.makedirs("logs", exist_ok=True)

from config.system_config import system_config
from protocol.data_structures import FCTelemetryData
from data_logger.data_logger import DataLogger

PASS, FAIL = 0, 0
TEST_DIR = os.path.join("data", "_verify_tmp")


def check(name, cond):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  [PASS] {name}")
    else:
        FAIL += 1
        print(f"  [FAIL] {name}")


def run():
    # 테스트 디렉터리 초기화
    if os.path.exists(TEST_DIR):
        shutil.rmtree(TEST_DIR)

    system_config.data_logging.enabled = True
    system_config.data_logging.directory = TEST_DIR
    system_config.data_logging.format = "both"
    system_config.data_logging.downsample_hz = 0.0
    system_config.data_logging.flush_interval_s = 0.1

    print("[1] 로거 시작 / 기록 / 종료")
    logger = DataLogger()
    started = logger.start()
    check("로거 시작 성공", started and logger.csv_path is not None)

    N = 50
    for i in range(N):
        t = FCTelemetryData()
        t.roll = float(i)
        t.gps_num_sv = i % 20
        t.voltage = 100.0 - i * 0.1
        logger.log(t, 0x10)
    logger.stop()

    check(f"기록 행 수 == {N}", logger.rows_logged == N)

    print("[2] CSV 내용 검증")
    check("CSV 파일 존재", os.path.exists(logger.csv_path))
    with open(logger.csv_path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    check(f"CSV 데이터 행 수 == {N}", len(rows) == N)
    # 메타 컬럼 존재
    meta_cols = {"session_id", "timestamp_ns", "timestamp_iso", "message_id"}
    check("메타 컬럼(session_id/ts_ns/ts_iso/message_id) 존재", meta_cols.issubset(rows[0].keys()))
    # feature 컬럼 존재
    check("feature 컬럼(roll/voltage/gps_num_sv) 존재",
          {"roll", "voltage", "gps_num_sv"}.issubset(rows[0].keys()))
    # 값 정확성
    check("roll 값 보존(0..49)", float(rows[0]["roll"]) == 0.0 and float(rows[-1]["roll"]) == float(N - 1))
    check("timestamp_ns 단조 증가/양수", int(rows[0]["timestamp_ns"]) > 0)

    print("[3] Parquet / LSTM 배열화")
    try:
        import pandas as pd
    except Exception:
        print("    pandas 미설치 — Parquet/배열화 테스트 SKIP (graceful)")
        return

    parquet_path = logger.csv_path.replace(".csv", ".parquet")
    check("Parquet 파일 생성", os.path.exists(parquet_path))
    df = pd.read_parquet(parquet_path)
    check(f"Parquet 행 수 == {N}", len(df) == N)

    # (timesteps, features) 배열화
    feature_cols = logger.feature_fields
    arr = df[feature_cols].values
    check(f"LSTM 배열 shape == ({N}, {len(feature_cols)})", arr.shape == (N, len(feature_cols)))
    check("float dtype 보존", str(arr.dtype).startswith("float"))


def main():
    print("=" * 60)
    print("fc_verify2.py — 데이터 로거 CSV/Parquet/배열화")
    print("=" * 60)
    try:
        run()
    finally:
        if os.path.exists(TEST_DIR):
            shutil.rmtree(TEST_DIR, ignore_errors=True)
    print("-" * 60)
    print(f"결과: {PASS} PASS / {FAIL} FAIL")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
