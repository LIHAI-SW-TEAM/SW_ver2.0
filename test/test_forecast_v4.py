#!/usr/bin/env python3
"""
test/test_forecast_v4.py
예측 모델 v4 — 실시간 엔진 재생 검증 (합성 test 분할 비행 · 10 ms)

  1) 모델 구조: 지평 1 s · 2 s, 타깃 5, 신뢰구간, 비행 단위 분할(겹침 없음)
  2) 엔진 재생: test 분할 비행을 실제 엔진(on_telemetry)으로 흘려 예측·구간·잔차 기록 확인
  3) 정확도·구간: 지평 시각의 실측이 [lo, hi] 안에 드는 비율(포함률) — 목표 95 %, 허용 ≥ 85 %
  4) 게이트: Emergency(2)·디스암 구간에서는 예측하지 않음 (예측선 끊김 = forecast_valid 0)
실행:  python3 test/test_forecast_v4.py   (CSV: FLIGHT_CSV_DIR 또는 ../미션추가 프로토콜 적용 및 로그 파일/*_CSV)
"""
import os
import glob
import sys
import csv
import json
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from protocol.data_structures import FCTelemetryData        # noqa: E402
from prediction.forecast_engine import ForecastEngine, ForecastEngineV4   # noqa: E402

PASS = FAIL = 0


def check(label, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1; print(f"  PASS  {label}" + (f"   {detail}" if detail else ""))
    else:
        FAIL += 1; print(f"  FAIL  {label}" + (f"   {detail}" if detail else ""))


def find_csv():
    env = os.environ.get('FLIGHT_CSV_DIR')
    for p in ([env] if env else []) + sorted(glob.glob(os.path.join(ROOT, '..', '미션추가 프로토콜 적용 및 로그 파일', '*_CSV'))):
        if p and os.path.isdir(p):
            return os.path.normpath(p)
    return None
