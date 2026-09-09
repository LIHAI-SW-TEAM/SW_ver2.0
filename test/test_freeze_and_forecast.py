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


# ══════════════════════════════════════════════════════════════
#  [1] 동결 모니터
# ══════════════════════════════════════════════════════════════

# 게이트 (1, 2) 기준. frz_01 은 고장시점 Flight_Mode=1 이라 게이트 [2] 로는
# 놓치지만 [1,2] 로는 잡힌다 — 그래서 [1,2] 가 최적 게이트다.
EXPECTED_FREEZE = {
    'gps_01': 0.01, 'gps_02': 0.02, 'gps_03': 0.02,     # GPS 상실 (FC 1.00s)
    'frz_01': 0.20, 'frz_02': 0.20, 'frz_03': 0.22,     # 센서 동결 (FC 0.34s)
}
TOL = 0.15


def replay_freeze(name):
    """동결 모니터에 흘려보내고 (t, alert_type) 목록 반환."""
    mon = FreezeMonitor(error_sender=None, send_to_fc=False,
                        allowed_flight_modes=(1, 2))
    fired = []
    mon.set_alert_sink(lambda p: fired.append((p['time_ns'] / 1e9,
                                               p['alert_type'], p['active'])))
    for t_s, tel in rows(name):
        # 실제 시스템은 메시지별로 콜백된다. 0x11/0x12/0x13 순서로 재현.
        for mid in (0x11, 0x12, 0x13):
            mon.check(tel, mid, now=t_s)
    return [(t, a) for t, a, act in fired if act == 1]


def test_freeze():
    print("\n[1] 센서 동결 모니터 — HILS 재생")
    labels = load_labels()
    names = sorted(labels)

    print(f"\n  {'파일':11s} {'라벨':15s} {'고장':>8s} {'검출':>8s} {'지연':>7s}  그룹")
    print("  " + "-" * 68)
    fa = []
    first = {}
    for n in names:
        hits = replay_freeze(n)
        ft = labels[n]['ft']
        first[n] = hits[0] if hits else None
        if hits:
            t0, grp = hits[0]
            lat = f"{t0-ft:+.2f}" if ft is not None else "  --"
            print(f"  {n:11s} {labels[n]['label']:15s} "
                  f"{(f'{ft:8.2f}' if ft else '       -')} {t0:8.2f} {lat:>7s}  {grp}")
            if labels[n]['label'] == 'NORMAL':
                fa.append(n)
        else:
            print(f"  {n:11s} {labels[n]['label']:15s} "
                  f"{(f'{ft:8.2f}' if ft else '       -')} {'-':>8s} {'-':>7s}")
    print()

    check("정상 비행 6개 오탐 0건", not fa, f"오탐: {fa}" if fa else "0/6")

    for n, exp in EXPECTED_FREEZE.items():
        hit = first.get(n)
        ft = labels[n]['ft']
        if exp is None:
            check(f"{n} 미검출(문서와 일치)", hit is None,
                  "검출 없음" if hit is None else f"예상외 검출 {hit[0]:.2f}s")
        elif hit is None:
            check(f"{n} 검출", False, "검출 실패")
        else:
            actual = hit[0] - ft
            check(f"{n} 지연 {exp:+.2f}s", abs(actual - exp) <= TOL,
                  f"실측 {actual:+.2f}s")

    # 게이팅: 디스암 상태에서는 발동하지 않는다
    mon = FreezeMonitor(None, allowed_flight_modes=(1, 2))
    got = []
    mon.set_alert_sink(lambda p: got.append(p))
    tel = FCTelemetryData()
    tel.mot_1, tel.flight_mode = 0, 2          # 디스암
    def drive(m, t, lo, hi):
        """IMU 그룹 평가에 필요한 0x12 + 0x13 을 함께 구동한다."""
        for i in range(lo, hi):
            m.check(t, 0x12, now=i * 0.01)
            m.check(t, 0x13, now=i * 0.01)

    drive(mon, tel, 0, 60)                     # 값 전부 동일 = 동결 조건
    check("게이팅 - 디스암 시 발동 안 함", not got, f"{len(got)}건")

    tel.mot_1 = 1500
    drive(mon, tel, 60, 120)
    check("게이팅 - 아밍 후 발동", len(got) == 1, f"{len(got)}건")

    # 착륙(mode 4) 은 제외되어야 한다
    mon2 = FreezeMonitor(None, allowed_flight_modes=(1, 2))
    got2 = []
    mon2.set_alert_sink(lambda p: got2.append(p))
    t2 = FCTelemetryData()
    t2.mot_1, t2.flight_mode = 1500, 4
    drive(mon2, t2, 0, 60)
    check("게이팅 - 착륙(mode4) 제외", not got2, f"{len(got2)}건")

    # v4: flight_mode 0 은 유효한 Manual — 허용 모드(1,2)가 아니면 판정하지 않는다
    mon3 = FreezeMonitor(None, allowed_flight_modes=(1, 2))
    got3 = []
    mon3.set_alert_sink(lambda p: got3.append(p))
    t3 = FCTelemetryData()
    t3.mot_1, t3.flight_mode = 1500, 0
    drive(mon3, t3, 0, 60)
    check("Manual(0) 은 판정 안 함 (v4 엄격 게이트)", len(got3) == 0, f"{len(got3)}건")

    # 실제 모드 0(비상)에서는 게이트가 닫혀야 한다 — 미채움과 구별
    mon4 = FreezeMonitor(None, allowed_flight_modes=(1, 2))
    got4 = []
    mon4.set_alert_sink(lambda p: got4.append(p))
    t4 = FCTelemetryData()
    t4.mot_1, t4.flight_mode = 1500, 2
    drive(mon4, t4, 0, 5)                  # 먼저 모드 2 관측 -> 필드 채워짐 인지
    t4.flight_mode = 0                     # 페일세이프 -> 비상(모드 0)
    n_before = len(got4)
    drive(mon4, t4, 10, 70)
    check("실제 모드0(비상)은 게이트 닫힘", len(got4) == n_before,
          f"{len(got4)-n_before}건 추가")

    # FC 회신 기본 OFF (shadow mode)
    check("FC 회신 기본 OFF (shadow mode)",
          FreezeMonitor(None).send_to_fc is False)


# ══════════════════════════════════════════════════════════════
#  [2] 예측 엔진
# ══════════════════════════════════════════════════════════════

def model_path():
    """HILS 재생 검증은 HILS 로 학습한 v3 모델로 한다 (v4 운용 모델은 test/test_forecast_v4.py)."""
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        'config', 'forecast_model_hils_v3.json')


def replay_forecast(name, write_hz=10.0):
    eng = ForecastEngine(model_path(), write_hz=write_hz)  # 기본 트리거 0x14, 게이트 (2,)
    writes = []
    eng.set_write_sink(lambda p: writes.append(p))
    last_gated = 0.0          # 게이팅이 열려 있던 마지막 시각
    for t_s, tel in rows(name):
        before = eng.stats['skipped_gate']
        eng.on_telemetry(tel, 0x14, now=t_s)
        if eng.stats['skipped_gate'] == before:
            last_gated = t_s
    return eng, writes, last_gated
