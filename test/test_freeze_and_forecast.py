#!/usr/bin/env python3
"""
test/test_freeze_and_forecast.py
센서 동결 모니터 + 예측 엔진 검증 (HILS 실비행 로그 재생)

기존 fc_verify*.py 와 같은 방식 — 실제 모듈을 import 해 알려진 데이터를 주입한다.
다만 합성 패킷이 아니라 **HILS 실비행 로그 19개**를 흘려보낸다.

  [1] 동결 모니터 — 문서화된 검출 지연 재현 + 정상 비행 오탐 0
  [2] 예측 엔진   — 미래 타임스탬프 기록 · 단위 변환 · 게이팅 · 예측 정확도
  [3] Grafana 계약 — 대시보드가 실제로 읽을 수 있는 형태인지

실행:
    python3 test/test_freeze_and_forecast.py
"""

import os
import sys
import csv
import json
import math

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from protocol.data_structures import FCTelemetryData
from error_detection.freeze_monitor import FreezeMonitor
from prediction.forecast_engine import ForecastEngine, ACC_G_TO_MS2, \
    ACC_FIELDS, FORECAST_MEASUREMENT, EVAL_MEASUREMENT

PASS = FAIL = 0


def check(label, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {label}" + (f"   {detail}" if detail else ""))
    else:
        FAIL += 1
        print(f"  FAIL  {label}" + (f"   {detail}" if detail else ""))


# ── HILS 데이터 ────────────────────────────────────────────────
COLMAP = {
    'Roll': 'roll', 'Pitch': 'pitch', 'Yaw': 'yaw', 'Altitude': 'altitude',
    'Target_Yaw': 'target_yaw', 'Target_Altitude': 'target_alt',
    'Latitude': 'latitude', 'Longitude': 'longitude',
    'GPS_north_dist': 'gps_north_dist', 'GPS_east_dist': 'gps_east_dist',
    'GPS_down_dist': 'gps_down_dist', 'numSV': 'gps_num_sv',
    'Roll_rate': 'roll_rate', 'Pitch_rate': 'pitch_rate', 'Yaw_rate': 'yaw_rate',
    'acc_x': 'acc_x', 'acc_y': 'acc_y', 'acc_z': 'acc_z',
    'GPS_north_speed': 'gps_north_speed', 'GPS_east_speed': 'gps_east_speed',
    'GPS_down_speed': 'gps_down_speed',
    'Target_Position_X': 'target_x', 'Target_Position_Y': 'target_y',
    'Target_Position_Z': 'target_z',
    'gyro_x': 'gyro_x', 'gyro_y': 'gyro_y', 'gyro_z': 'gyro_z',
    'Motor1': 'mot_1', 'Flight_Mode': 'flight_mode',
}
# HILS 도 실기도 가속도가 m/s² 다 (실기 실측 |acc|=9.824 로 확정).
# 따라서 재생 시 변환하지 않는다 — ACC_G_TO_MS2 는 1.0 이다.
ACC_COLS = ()


def find_hils():
    """HILS 데이터 위치: 환경변수 HILS_DIR > 상위 폴더들."""
    here = os.path.dirname(os.path.abspath(__file__))
    env = os.environ.get('HILS_DIR')
    cands = [env] if env else []
    for rel in ('../../HILS_시뮬레이션', '../HILS_시뮬레이션', '../../AI모델/HILS_시뮬레이션'):
        cands.append(os.path.normpath(os.path.join(here, rel)))
    for p in cands:
        if p and os.path.isdir(os.path.join(p, 'csv')):
            return p
    return None


BASE = find_hils()


def load_labels():
    out = {}
    with open(os.path.join(BASE, 'labels.csv'), newline='', encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            ft = r['fault_time_s']
            out[r['file'].replace('.csv', '')] = {
                'label': r['label'],
                'ft': float(ft) if ft not in ('', 'NaN') else None,
            }
    return out


def rows(name):
    """HILS 행 -> FCTelemetryData 로 채워 yield (t_s, telemetry)."""
    tel = FCTelemetryData()
    with open(os.path.join(BASE, 'csv', name + '.csv'), newline='') as f:
        for row in csv.DictReader(f):
            for hcol, fld in COLMAP.items():
                v = row.get(hcol)
                if v is None:
                    continue
                x = float(v)
                if fld in ACC_COLS:
                    x /= ACC_G_TO_MS2          # m/s² -> g (실제 패킷 단위로)
                setattr(tel, fld, x)
            yield float(row['t_s']), tel
