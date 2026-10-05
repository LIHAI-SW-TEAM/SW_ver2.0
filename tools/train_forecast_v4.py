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
