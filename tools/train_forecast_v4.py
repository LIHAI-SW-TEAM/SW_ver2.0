#!/usr/bin/env python3
"""
tools/train_forecast_v4.py
실시간 예측 모델 v4 학습 — 1 s · 2 s 후 위치·고도·자세 예측 + 신뢰구간

데이터
  합성 비행 로그 CSV(*_CSV 폴더, 10 ms) 중 정상 비행(0x16 비행모드 2=Emergency 가 한 번도 없는 비행) 30회.
  HILS 정상 6비행은 학습·튜닝에 쓰지 않고 '도메인 시험'으로만 쓴다(--hils).

설계 (codex 교차검토 반영)
  · 비행 단위 고정 분할 18 train / 6 validation(보정) / 6 test — 한 비행의 어떤 표본도 두 분할에 들어가지 않는다.
    분할은 비행 길이로 정렬해 번갈아 배정(길이·경로 다양성 균형) → manifest 를 모델 JSON 에 기록.
  · 구간: 아밍 + Auto(1). 예측 대상 시각(t+h)도 Auto 여야 표본으로 쓴다.
  · 입력: 자세(롤·피치, 요는 sin/cos) · 고도 · 위치 · 각속도 · 가속도 · 속도 · 목표(고도·위치·요 sin/cos) · 자이로
          × 지연 [0, 5, 10, 20, 40] 틱(0~400 ms) + 상수항. train 의 평균·표준편차로 표준화.
  · 모델: 지평·타깃별 릿지 회귀(λ 는 validation 에서 선택). 추론은 곱셈·덧셈뿐 — Jetson 에서 numpy 불필요.
  · 신뢰구간: validation 의 signed 잔차 2.5 / 97.5 분위수(분할 conformal). test 에서 비행별 포함률 보고.
  · 기준선: '현재 값 유지'(persistence) 대비 개선율.

실행
    python3 tools/train_forecast_v4.py --csv <합성 비행 CSV 폴더> [--hils <HILS_시뮬레이션>] [--out config/forecast_model.json]
"""
import os
import glob
import sys
import csv
import json
import math
import time
import argparse

try:
    import numpy as np
except ImportError:
    sys.exit("학습에는 numpy 가 필요합니다 (pip3 install numpy). Jetson 추론에는 필요 없습니다.")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# CSV 열 → 텔레메트리 필드
COL = {
    'roll': '0x10 롤 deg', 'pitch': '0x10 피치 deg', 'yaw': '0x10 요 deg',
    'altitude': '0x10 고도 m (NED, 상승=음수)', 'target_yaw': '0x10 목표 요 deg', 'target_alt': '0x10 목표 고도 m (NED)',
    'gps_north_dist': '0x11 북 거리 m', 'gps_east_dist': '0x11 동 거리 m', 'gps_down_dist': '0x11 아래 거리 m',
    'roll_rate': '0x12 롤 변화율 deg/s', 'pitch_rate': '0x12 피치 변화율 deg/s', 'yaw_rate': '0x12 요 변화율 deg/s',
    'acc_x': '0x12 가속도 x m/s²', 'acc_y': '0x12 가속도 y m/s²', 'acc_z': '0x12 가속도 z m/s²',
    'gps_north_speed': '0x13 북 속도 m/s', 'gps_east_speed': '0x13 동 속도 m/s', 'gps_down_speed': '0x13 아래 속도 m/s',
    'target_x': '0x14 목표 X m', 'target_y': '0x14 목표 Y m', 'target_z': '0x14 목표 Z m',
    'gyro_x': '0x14 자이로 x deg/s', 'gyro_y': '0x14 자이로 y deg/s', 'gyro_z': '0x14 자이로 z deg/s',
    'flight_mode': '0x16 비행 모드', 'mot_1': '0x17 모터1 µs',
}
# 입력 피처 — 'sin:yaw' 처럼 변환을 붙일 수 있다(엔진이 같은 규칙으로 계산)
FEATURES = ['roll', 'pitch', 'sin:yaw', 'cos:yaw', 'altitude',
            'gps_north_dist', 'gps_east_dist', 'gps_down_dist',
            'roll_rate', 'pitch_rate', 'yaw_rate', 'acc_x', 'acc_y', 'acc_z',
            'gps_north_speed', 'gps_east_speed', 'gps_down_speed',
            'target_alt', 'sin:target_yaw', 'cos:target_yaw', 'target_x', 'target_y', 'target_z',
            'gyro_x', 'gyro_y', 'gyro_z']
TARGETS = ['gps_north_dist', 'gps_east_dist', 'altitude', 'roll', 'pitch']
UNITS = {'gps_north_dist': 'm', 'gps_east_dist': 'm', 'altitude': 'm', 'roll': 'deg', 'pitch': 'deg'}
LAGS = [0, 5, 10, 20, 40]
HORIZONS = {'1.0': 100, '2.0': 200}          # 지평(s) → 틱(10 ms)
AUTO = 1
LAMBDAS = [0.0, 1e-3, 1e-2, 1e-1, 1.0, 10.0, 100.0]
Q_LO, Q_HI = 2.5, 97.5


def feat(row, spec):
    if ':' in spec:
        fn, f = spec.split(':')
        v = math.radians(row[f])
        return math.sin(v) if fn == 'sin' else math.cos(v)
    return row[spec]


def load_csv(path):
    with open(path, encoding='utf-8-sig') as fh:
        r = csv.DictReader(fh)
        rows = []
        for d in r:
            rows.append({k: float(d[c]) if d[c] != '' else 0.0 for k, c in COL.items()})
    return rows


def load_hils(path):
    """HILS CSV → 같은 필드명. HILS 는 gyro rad/s, Flight_Mode 2 = 미션(→ Auto 로 매핑)."""
    m = {'roll': 'Roll', 'pitch': 'Pitch', 'yaw': 'Yaw', 'altitude': 'Altitude', 'target_yaw': 'Target_Yaw',
         'target_alt': 'Target_Altitude', 'gps_north_dist': 'GPS_north_dist', 'gps_east_dist': 'GPS_east_dist',
         'gps_down_dist': 'GPS_down_dist', 'roll_rate': 'Roll_rate', 'pitch_rate': 'Pitch_rate',
         'yaw_rate': 'Yaw_rate', 'acc_x': 'acc_x', 'acc_y': 'acc_y', 'acc_z': 'acc_z',
         'gps_north_speed': 'GPS_north_speed', 'gps_east_speed': 'GPS_east_speed',
         'gps_down_speed': 'GPS_down_speed', 'target_x': 'Target_Position_X', 'target_y': 'Target_Position_Y',
         'target_z': 'Target_Position_Z', 'gyro_x': 'gyro_x', 'gyro_y': 'gyro_y', 'gyro_z': 'gyro_z',
         'mot_1': 'Motor1'}
    rows = []
    with open(path, newline='') as fh:
        for d in csv.DictReader(fh):
            row = {k: float(d[c]) for k, c in m.items()}
            for g in ('gyro_x', 'gyro_y', 'gyro_z'):
                row[g] = math.degrees(row[g])
            row['flight_mode'] = AUTO if d['Flight_Mode'] == '2' else 0
            rows.append(row)
    return rows


def design(rows, h):
    """(X, Y, persist, idx) — 아밍·Auto 구간, t−40 … t 와 t+h 모두 Auto 인 표본."""
    n = len(rows)
    F = np.array([[feat(r, s) for s in FEATURES] for r in rows])
    ok = np.array([r['flight_mode'] == AUTO and r['mot_1'] >= 1 for r in rows])
    ml = max(LAGS)
    idx = [t for t in range(ml, n - h) if ok[t - ml:t + 1].all() and ok[t + h]]
    if not idx:
        return None
    idx = np.array(idx)
    X = np.hstack([F[idx - L] for L in LAGS])
    Y = np.array([[rows[t + h][k] for k in TARGETS] for t in idx])
    P = np.array([[rows[t][k] for k in TARGETS] for t in idx])
    return X, Y, P, idx
