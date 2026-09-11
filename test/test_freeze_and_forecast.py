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


def test_forecast():
    print("\n[2] 예측 엔진 — HILS 재생")
    eng0 = ForecastEngine(model_path())
    check("모델 로드", eng0.enabled, f"지평 {eng0.horizon_s}s" if eng0.enabled else "실패")
    if not eng0.enabled:
        return
    check("지평 2.0초", abs(eng0.horizon_s - 2.0) < 1e-9, f"{eng0.horizon_s}s")
    check("타깃 4개", len(eng0.targets) == 4, ', '.join(eng0.targets))
    check("예측 게이트는 mode[2] 만 (모델 학습 구간)",
          eng0.allowed_flight_modes == (2,), str(eng0.allowed_flight_modes))
    # 21개 피처가 모두 같은 패킷 주기의 값이 되도록 마지막 필요 메시지에서 트리거
    check("트리거는 0x14 (피처가 필요한 마지막 메시지)",
          eng0.trigger_message_id == 0x14, hex(eng0.trigger_message_id))

    eng, writes, last_gated = replay_forecast('normal_05')   # 학습 미사용 비행
    fc = [w for w in writes if w['measurement'] == FORECAST_MEASUREMENT]
    ev = [w for w in writes if w['measurement'] == EVAL_MEASUREMENT]
    check("예측 기록 발생", len(fc) > 100, f"{len(fc)}건")
    check("잔차 기록 발생", len(ev) > 100, f"{len(ev)}건")

    # ── 핵심: 예측은 미래 시각으로 기록되어야 한다
    ahead = [w['time'] / 1e9 for w in fc]
    # 기록 시점(now)은 payload 에 없으므로, 예측 시각이 항상 지평만큼 앞선지
    # 잔차 기록 시각과 비교해 확인한다.
    max_fc, max_ev = max(ahead), max(w['time'] / 1e9 for w in ev)
    check("예측 시각이 잔차 시각보다 미래",
          max_fc > max_ev, f"예측 max {max_fc:.2f}s > 잔차 max {max_ev:.2f}s")
    # 예측선은 마지막 입력 시각보다 지평만큼 앞서 뻗어야 한다
    check("예측이 마지막 입력보다 미래로 뻗음",
          max_fc > last_gated,
          f"예측 {max_fc:.2f}s vs 마지막입력 {last_gated:.2f}s "
          f"(+{max_fc-last_gated:.2f}s)")

    # ── 필드 이름 규약 (Grafana 쿼리가 의존한다)
    names_fc = set(fc[0]['fields'].keys())
    check("예측 필드명 pred_*",
          names_fc == {f'pred_{t}' for t in eng.targets}, ', '.join(sorted(names_fc)))
    names_ev = set(ev[-1]['fields'].keys())
    want_ev = {f'resid_{t}' for t in eng.targets} | \
              {f'resid_{t}_smooth' for t in eng.targets}
    check("잔차 필드명 resid_* / resid_*_smooth", names_ev == want_ev,
          f"{len(names_ev)}개")

    # ── 숫자만 기록되어야 한다 (batch_writer 가 bool/str 을 스킵)
    bad = [k for w in writes for k, v in w['fields'].items()
           if isinstance(v, bool) or not isinstance(v, (int, float))]
    check("필드가 전부 숫자형", not bad, f"위반: {bad[:3]}" if bad else "")

    # ── 예측 정확도: 문서화된 2초 오차와 정합해야 한다
    #    위치 0.49m · 고도 0.12m (학습 미사용 비행 기준)
    acc = {t: [] for t in eng.targets}
    for w in ev:
        for t in eng.targets:
            acc[t].append(w['fields'][f'resid_{t}'])
    print()
    print(f"  {'타깃':18s} {'평균잔차':>9s} {'문서값':>8s}")
    print("  " + "-" * 40)
    doc = {'gps_north_dist': 0.49, 'gps_east_dist': 0.49,
           'altitude': 0.12, 'pitch': 1.5}
    for t in eng.targets:
        m = sum(acc[t]) / len(acc[t])
        print(f"  {t:18s} {m:9.3f} {doc[t]:8.2f}")
    pos = sum(acc['gps_north_dist']) / len(acc['gps_north_dist'])
    check("위치 예측 오차가 문서값 3배 이내", pos < doc['gps_north_dist'] * 3,
          f"{pos:.3f}m (문서 {doc['gps_north_dist']}m)")
    alt = sum(acc['altitude']) / len(acc['altitude'])
    check("고도 예측 오차가 1m 이내", alt < 1.0,
          f"{alt:.3f}m (문서 {doc['altitude']}m)")

    # ── 게이팅: 미션 구간 외에는 예측선을 그리지 않는다
    check("게이팅으로 건너뛴 샘플 존재 (이·착륙 구간)",
          eng.stats['skipped_gate'] > 0, f"{eng.stats['skipped_gate']:,}개")

    # ── 단위 변환을 하지 않아야 한다 (실기가 이미 m/s²)
    #    운영 InfluxDB 실측: 정지 상태 |acc| = 9.824 -> m/s² 확정.
    #    field_definitions 의 'g' 선언이 틀렸다. 변환하면 9.8배 부풀려진다.
    e2 = ForecastEngine(model_path())
    t = FCTelemetryData()
    t.acc_z = -9.824                     # 실기 정지 상태 값 (m/s²)
    snap = e2._snapshot(t)
    iz = e2.features.index('acc_z')
    check("acc 는 변환 없이 그대로 들어간다", abs(snap[iz] - (-9.824)) < 1e-9,
          f"{snap[iz]:.5f} (입력 -9.824 m/s²)")
    check("변환 계수 1.0 · 변환 대상 없음",
          ACC_G_TO_MS2 == 1.0 and not ACC_FIELDS,
          f"계수={ACC_G_TO_MS2} 대상={ACC_FIELDS}")
    ir = e2.features.index('roll')
    t.roll = 12.34
    snap = e2._snapshot(t)
    check("다른 피처도 변환 없음", abs(snap[ir] - 12.34) < 1e-9, f"{snap[ir]}")

    # ── 모델 파일이 없으면 조용히 비활성 (기존 동작 유지)
    e3 = ForecastEngine('/nonexistent/model.json')
    check("모델 없으면 비활성", e3.enabled is False)
    e3.on_telemetry(FCTelemetryData(), 0x14)      # 예외 없이 통과해야 한다
    check("비활성 상태에서 호출 안전", True)


# ══════════════════════════════════════════════════════════════
#  [4] error_* 필드 (대시보드 패널 복구)
# ══════════════════════════════════════════════════════════════

# 운영 대시보드가 실제로 쿼리하는 필드들
DASHBOARD_ERROR_FIELDS = (
    'error_battery_critical', 'error_gps_weak',
    'error_rc_disconnected', 'error_motor_imbalance',
)


def test_error_fields():
    print("\n[4] error_* 필드 — 대시보드 패널 복구")
    from error_detection.system_monitor import SystemMonitor
    from error_detection.observation_monitor import ObservationMonitor
    from config.error_config import ErrorType

    sm = SystemMonitor()
    f = sm.get_error_fields()

    missing = [n for n in DASHBOARD_ERROR_FIELDS if n not in f]
    check("대시보드가 쿼리하는 4개 필드 전부 생성", not missing,
          f"누락 {missing}" if missing else ', '.join(DASHBOARD_ERROR_FIELDS))
    check("모든 값이 int (bool 은 batch_writer 가 스킵)",
          all(isinstance(v, int) and not isinstance(v, bool) for v in f.values()),
          f"{len(f)}개 필드")
    check("초기 상태는 전부 0 (자동 송신 차단 표시 error_fc_send_disabled 제외)",
          all(v == 0 for k, v in f.items() if k != 'error_fc_send_disabled'))
    check("v4 기본: 자동 송신 차단 → error_fc_send_disabled=1", f['error_fc_send_disabled'] == 1)
    check("System Error History 정규식 /^error_/ 에 전부 매칭",
          all(n.startswith('error_') for n in f))

    # 룰 판정이 필드에 반영되는가
    sm.error_sender.current_errors[ErrorType.GPS_ERROR] = True
    sm.freeze_monitor._active['ACC'] = True              # v4: 동결 표시는 동결 그룹 상태
    f = sm.get_error_fields()
    check("GPS 판정 -> error_gps_weak=1", f['error_gps_weak'] == 1)
    check("동결 판정 -> error_sensor_freeze=1", f['error_sensor_freeze'] == 1)
    check("가속도 동결 -> error_acc_dropout=1 (v4)", f['error_acc_dropout'] == 1)
    check("무관한 필드는 0 유지", f['error_battery_critical'] == 0)

    # ── 모터 불균형: 쿼드(mot_5/6=0)에서 오탐이 없어야 한다
    om = ObservationMonitor()
    t = FCTelemetryData()
    t.mot_1 = t.mot_2 = t.mot_3 = t.mot_4 = 1500
    t.mot_5 = t.mot_6 = 0                      # 쿼드 = 0
    for _ in range(40):
        om.check(t, 0x17)
    check("쿼드 mot_5/6=0 에 오탐 없음", not om.motor_imbalance,
          f"spread={om.motor_spread:.0f}us active={om.active_motors}")

    # 실제 불균형
    t.mot_4 = 1700                             # 200us 차이 (임계 100us)
    for _ in range(40):
        om.check(t, 0x17)
    check("실제 불균형 200us 감지", om.motor_imbalance,
          f"spread={om.motor_spread:.0f}us")

    # 디스암 시 판정 안 함
    om2 = ObservationMonitor()
    t2 = FCTelemetryData()
    for _ in range(40):
        om2.check(t2, 0x17)                    # 전부 0
    check("디스암(모터 전부 0) 시 불균형 판정 안 함", not om2.motor_imbalance,
          f"active={om2.active_motors}")

    # ── RC: 필드 미채움 상태에서는 두절로 보고하지 않는다
    om3 = ObservationMonitor()
    t3 = FCTelemetryData()
    t3.mot_1, t3.rc_status = 1500, 0           # 항상 0 = FC 미채움 가능성
    for _ in range(60):
        om3.check(t3, 0x16)
    check("rc_status 미채움 시 두절 보고 안 함", not om3.rc_disconnected,
          f"populated={om3.rc_field_populated}")

    # 한 번 채워진 뒤 0 이 되면 두절로 본다
    t3.rc_status = 1
    for _ in range(10):
        om3.check(t3, 0x16)
    check("rc_status 정상 관측 후 populated 인지", om3.rc_field_populated)
    t3.rc_status = 0
    for _ in range(60):
        om3.check(t3, 0x16)
    check("채워진 뒤 0 이면 두절 감지", om3.rc_disconnected)

    # FC 전송을 하지 않는다 (RC/MOTOR 는 enabled=False 의도 존중)
    before = dict(sm.error_sender.current_errors)
    sm.observation_monitor._rc.state = True
    sm.observation_monitor._motor.state = True
    sm.get_error_fields()
    check("관측 플래그는 FC 에러 상태를 바꾸지 않음",
          dict(sm.error_sender.current_errors) == before)


# ══════════════════════════════════════════════════════════════
#  [5] FC 전송 차단 + 수동 주입
# ══════════════════════════════════════════════════════════════

class FakeSerial:
    """시리얼 대체 — 쓰기 내용을 모아둔다."""
    def __init__(self):
        self.frames = []
        self.is_open = True

    def write(self, b):
        self.frames.append(bytes(b))

    def flush(self):
        pass

    def close(self):
        self.is_open = False


def _flags_of(frame):
    """20B 패킷에서 세워진 바이트 위치 목록."""
    return [p for p in range(3, 10) if frame[p] == 1]


def test_manual_error():
    print("\n[5] FC 전송 차단 + 수동 주입")
    import tempfile
    from error_detection.system_monitor import SystemMonitor
    from communication.manual_error_command import ManualErrorCommand
    from config.error_config import ErrorType, ErrorSendConfig

    # ── 자동 전송 차단 상태
    sm = SystemMonitor(send_to_fc=False)
    fs = FakeSerial()
    sm.error_sender.serial_conn = fs
    sm.set_alert_sink(lambda p: None)

    check("send_to_fc=False -> send_enabled False",
          sm.error_sender.send_enabled is False)

    t = FCTelemetryData()
    t.mot_1, t.flight_mode, t.voltage, t.gps_num_sv = 1500, 1, 90.0, 5
    for i in range(300):
        sm.check_all_systems(t, 0x11, now=i * 0.01)  # 10 ms 주기 · 위성 5개 3 s -> GPS 이상 (v4: 1 s 지속)

    check("차단 상태에서 FC 전송 없음", len(fs.frames) == 0, f"{len(fs.frames)}프레임")
    check("그래도 감지 상태는 기록됨",
          sm.error_sender.current_errors[ErrorType.GPS_ERROR] is True)
    check("차단 횟수 집계됨", sm.error_sender.suppressed_count >= 1,
          f"{sm.error_sender.suppressed_count}회")
    f = sm.get_error_fields()
    check("error_gps_weak=1 로 Grafana 에 노출", f['error_gps_weak'] == 1)
    check("error_fc_send_disabled=1 로 차단 상태 노출",
          f['error_fc_send_disabled'] == 1)

    # ── 수동 주입은 차단과 무관하게 전송 — v4 기본 펄스: 에러 ×3 → 100 ms → 정상 ×3
    with tempfile.TemporaryDirectory() as td:
        cmd_path = os.path.join(td, 'fc_error_cmd.json')
        mc = ManualErrorCommand(sm.error_sender, cmd_path)

        before = len(fs.frames)
        with open(cmd_path, 'w', encoding='utf-8') as fh:
            json.dump({'flags': {'imu_error': 1}}, fh)
        res = mc.apply_once()
        check("수동 주입 결과 'sent'", res == 'sent', res)
        check("차단 상태에서도 실제 전송됨", len(fs.frames) > before,
              f"{len(fs.frames)-before}프레임")
        check("펄스 1단계: 에러 패킷 ×3 즉시",
              len(fs.frames) - before == ErrorSendConfig.ERROR_SEND_REPEAT,
              f"{len(fs.frames)-before}회")

        last = fs.frames[-1]
        pos_imu = ErrorSendConfig.ERROR_FLAG_POSITIONS[ErrorType.IMU_ERROR]
        check(f"IMU 바이트({pos_imu}) 세워짐", last[pos_imu] == 1)
        chk = 0
        for i in range(19):
            chk ^= last[i]
        check("헤더·체크섬 정상",
              last[0] == 0x47 and last[1] == 0x53 and last[2] == 0x10 and last[19] == chk,
              ' '.join(f'{b:02X}' for b in last))
        import time as _time
        sm.error_sender.tick(_time.monotonic() + 0.05)
        check("100 ms 전에는 정상 패킷 아직 안 나감", len(fs.frames) - before == 3)
        sm.error_sender.tick(_time.monotonic() + 0.11)
        check("펄스 2단계: 100 ms 뒤 정상 패킷(전부 0) ×3",
              len(fs.frames) - before == 6 and all(_flags_of(x) == [] for x in fs.frames[-3:]),
              f"{len(fs.frames)-before}회")
        check("펄스는 상태를 남기지 않음 (manual_flags 비어 있음)", not sm.error_sender.manual_flags)

        # hold 방식(v3 호환)은 상태 유지
        with open(cmd_path + '.h', 'w', encoding='utf-8') as fh:
            json.dump({'flags': {'imu_error': 1}, 'mode': 'hold'}, fh)
        os.replace(cmd_path + '.h', cmd_path)
        mc.apply_once()
        check("hold 방식 → manual_flags 에 기록 · IMU 비트 유지",
              ErrorType.IMU_ERROR in sm.error_sender.manual_flags and fs.frames[-1][pos_imu] == 1)

        # 명령 파일이 소비되어 재발화하지 않는다
        check("명령 파일 소비됨", not os.path.exists(cmd_path))
        applied = [p for p in os.listdir(td) if p.endswith('.sent')]
        check("결과 접미사로 이력 남김", len(applied) >= 1,
              applied[0] if applied else '없음')
        check("재실행 시 아무 일 없음", mc.apply_once() == 'none')
        for x in os.listdir(td):
            if x.endswith('.sent'):
                os.remove(os.path.join(td, x))

        # ── 잘못된 명령
        with open(cmd_path, 'w', encoding='utf-8') as fh:
            fh.write('{ not json')
        check("깨진 JSON -> 'bad'", mc.apply_once() == 'bad')
        with open(cmd_path, 'w', encoding='utf-8') as fh:
            json.dump({'flags': {'없는플래그': 1}}, fh)
        check("알 수 없는 플래그만 있으면 'bad'", mc.apply_once() == 'bad')

        # ── 전체 해제는 차단과 무관하게 전송 (안전 방향)
        n = len(fs.frames)
        with open(cmd_path, 'w', encoding='utf-8') as fh:
            json.dump({'clear': True}, fh)
        check("clear 결과 'cleared'", mc.apply_once() == 'cleared')
        check("해제도 전송됨", len(fs.frames) > n)
        check("해제 패킷은 플래그 전부 0", _flags_of(fs.frames[-1]) == [],
              str(_flags_of(fs.frames[-1])))
        check("manual_flags 비워짐", not sm.error_sender.manual_flags)

        # ── 시리얼 미연결이면 'failed'
        sm.error_sender.serial_conn = None
        with open(cmd_path, 'w', encoding='utf-8') as fh:
            json.dump({'flags': {'imu_error': 1}}, fh)
        check("시리얼 미연결 -> 'failed'", mc.apply_once() == 'failed')

    # ── 전송 활성 상태에서는 자동 전송이 정상 동작
    from config.system_config import ErrorReportingConfig
    er2 = ErrorReportingConfig(); er2.send_to_fc = True; er2.auto_send = {k: True for k in er2.auto_send}
    sm2 = SystemMonitor(error_config=er2)
    fs2 = FakeSerial()
    sm2.error_sender.serial_conn = fs2
    sm2.set_alert_sink(lambda p: None)
    t2 = FCTelemetryData()
    t2.mot_1, t2.flight_mode, t2.voltage, t2.gps_num_sv = 1500, 1, 90.0, 5
    for i in range(300):
        sm2.check_all_systems(t2, 0x11, now=i * 0.01)
    check("send_to_fc=True 면 자동 전송됨 (펄스 에러×3 + 정상×3)", len(fs2.frames) == 6
          and fs2.frames[0][4] == 1 and _flags_of(fs2.frames[-1]) == [], f"{len(fs2.frames)}프레임")
    for i in range(300, 600):
        sm2.check_all_systems(t2, 0x11, now=i * 0.01)
    check("이상이 계속돼도 펄스를 반복하지 않음", len(fs2.frames) == 6, f"{len(fs2.frames)}프레임")
    check("활성 시 error_fc_send_disabled=0",
          sm2.get_error_fields()['error_fc_send_disabled'] == 0)
    check("v4 기본값은 차단 (설정 누락 시 자동 송신 안 함)", SystemMonitor().error_sender.send_enabled is False)
    er3 = ErrorReportingConfig(); er3.send_to_fc = True                 # 주 스위치만 켬
    check("주 스위치만 켜고 판정별 스위치를 안 켜면 송신 안 함 (기본 false)",
          not any(SystemMonitor(error_config=er3).error_sender.allowed(k) for k in er3.auto_send))


# ══════════════════════════════════════════════════════════════
#  [3] Grafana 계약
# ══════════════════════════════════════════════════════════════

# Grafana 에서 시간으로 렌더링되는 단위 ID.
# 특히 "m" 은 분(minutes)이다 — 미터로 착각해 쓰면 y축이 시간으로 표시된다.
# 미터는 "lengthm", 도는 "degree".
GRAFANA_TIME_UNITS = {'ns', 'us', 'µs', 'ms', 's', 'm', 'h', 'd',
                      'dtdurations', 'dtdurationms', 'dtdurationhms'}


def test_grafana_units():
    """물리량 패널에 시간 단위 ID 가 붙어 있지 않은지 검사."""
    print("\n[6] Grafana 단위 ID 검사")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    dash_dir = os.path.join(root, 'dashboards')
    if not os.path.isdir(dash_dir):
        print("  SKIP  dashboards/ 없음")
        return

    offenders = []
    checked = 0
    for fn in sorted(os.listdir(dash_dir)):
        if not fn.endswith('.json'):
            continue
        with open(os.path.join(dash_dir, fn), encoding='utf-8') as f:
            d = json.load(f)
        for pan in d.get('panels', []):
            if pan.get('type') == 'row':
                continue
            unit = (pan.get('fieldConfig') or {}).get('defaults', {}).get('unit')
            if not unit:
                continue
            checked += 1
            if unit in GRAFANA_TIME_UNITS:
                offenders.append(f"{fn} id{pan.get('id')} unit={unit!r} "
                                 f"({str(pan.get('title'))[:28]})")

    check(f"시간 단위 오용 없음 ({checked}개 패널 검사)", not offenders,
          "; ".join(offenders) if offenders else "전부 정상")
    if offenders:
        for o in offenders:
            print(f"        └ {o}   <- 미터라면 'lengthm' 을 쓸 것")


def test_grafana_contract():
    print("\n[3] Grafana 대시보드 계약")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    dash_dir = os.path.join(root, 'dashboards')
    # Jetson 배포 시 dashboards/ 는 제외하는 경우가 많다 (Grafana 에만 임포트하면 됨)
    if not os.path.isdir(dash_dir):
        print("  SKIP  dashboards/ 없음 — 배포본에서 제외된 것으로 보인다")
        return
    for fn in sorted(os.listdir(dash_dir)):
        if not fn.endswith('.json'):
            continue
        with open(os.path.join(dash_dir, fn), encoding='utf-8') as f:
            d = json.load(f)
        # 대시보드가 아닌 '패널 조각' 파일은 건너뛴다 (time 키가 없다)
        if 'time' not in d:
            print(f"  --    {fn}: 패널 조각 파일 (대시보드 아님)")
            continue
        rng = d.get('time', {})
        to = str(rng.get('to', ''))
        uses_forecast = FORECAST_MEASUREMENT in json.dumps(d)
        if uses_forecast:
            check(f"{fn}: 예측 패널이 있으면 시간범위가 미래까지",
                  to.startswith('now+'),
                  f'to="{to}"  <- 미래 점이 안 보인다' if not to.startswith('now+')
                  else f'to="{to}"')
        else:
            print(f"  --    {fn}: 예측 패널 없음 (to=\"{to}\")")


# ══════════════════════════════════════════════════════════════

if __name__ == '__main__':
    print("=" * 74)
    print("센서 동결 모니터 + 예측 엔진 검증")
    print("=" * 74)

    if BASE is None:
        print("\nHILS 데이터를 찾을 수 없습니다 (../../HILS_시뮬레이션) — 재생 검증 생략")
    else:
        test_freeze()
        test_forecast()
    test_error_fields()
    test_manual_error()
    test_grafana_units()
    test_grafana_contract()

    print("\n" + "=" * 74)
    total = PASS + FAIL
    print(f"결과: {PASS}/{total} PASS" + (f"  ({FAIL} FAIL)" if FAIL else "  — 전부 통과"))
    print("=" * 74)
    sys.exit(1 if FAIL else 0)
