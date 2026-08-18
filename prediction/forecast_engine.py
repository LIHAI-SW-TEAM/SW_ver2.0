#!/usr/bin/env python3
"""
prediction/forecast_engine.py
N초 후 신호값 예측 + Grafana 표시용 기록

■ Grafana 에 "실측선 + 예측선"을 그리는 원리

    t 시점에 t+H 값을 예측  ->  InfluxDB 에 timestamp = t+H 로 기록

  그러면 Grafana 가 실측선 오른쪽으로 H초 뻗은 선을 알아서 그린다.
  플러그인이 필요 없다.

    measurement          시각      내용
    fc_telemetry (기존)   t        실측값
    fc_forecast           t + H    예측값        <- 미래 시각
    fc_forecast_eval      t        예측 잔차     <- H초 전 예측 vs 현재 실측

  ⚠ 대시보드 시간 범위를 반드시 미래까지 열어야 한다.
     "to": "now"     -> 미래 점이 범위 밖이라 안 보인다
     "to": "now+10s" -> 예측선이 보인다

■ 단위 — 변환하지 않는다 (실측으로 확정)

  config/field_definitions.py 는 acc_* 를 'g' 로 선언하지만 **실기 데이터는 m/s² 다.**
  운영 InfluxDB 실측(2026-08-11): 정지 상태 |acc| = 9.824  <- 중력
  즉 HILS 학습 데이터와 단위가 같아 변환이 필요 없다.

  21개 피처 전부 단위가 일치한다(deg, deg/s, m, m/s, m/s², NED 부호 동일).

■ ⚠ 현재 실기에서는 예측이 유효하지 않다

  21개 피처 중 14개가 FC 미채움으로 항상 0 이다(실측 확인 — 아래 목록 기준. 기존 주석의 '10개'는 오기):
    roll · pitch · yaw · roll_rate · pitch_rate · yaw_rate
    gps_north_dist · gps_east_dist · gps_down_dist · target_x/y/z · target_alt · target_yaw
  예측 타깃 4개 중 gps_north_dist 와 pitch 도 0 이다.

  HILS README §2-1 이 "현행 FC 펌웨어가 이 필드들을 채우지 않아 내부 로그로
  대체했다"고 적어둔 목록과 정확히 일치한다. 펌웨어가 채우기 전까지
  예측선은 의미가 없다 — 코드 문제가 아니다.

■ 예측 정확도 (HILS 실측, 학습 4비행 / 검증 2비행)

    신호          0.1초    1초     2초     5초
    위치 N/E     0.08 m   0.17 m  0.49 m  1.99 m   <- 5초까지 실용적
    고도         0.21 m   0.29 m  0.12 m  0.14 m
    기울기       0.17°    1.2°    1.5°    2.5°     <- 0.3초까지만 신뢰

■ 자동 경보를 걸지 않는다

  잔차 기반 자동 경보는 격자 탐색으로 검증했으나 실패했다
  (오탐 0 설정에서 검출 1/13, RC_LOSS 0/3).
  docs/safety_and_packet_design 계열 문서의 R7 항목 참조.
  잔차는 "사람이 화면에서 보는" 지표로만 쓴다. 경보는 검증된 룰 모니터가 담당.
"""

import os
import json
import math
import time
import logging
from collections import deque
from typing import Any, Callable, Dict, List, Optional

# ── 가속도 단위: 변환 불필요 ──────────────────────────────────────
#
# config/field_definitions.py 는 acc_* 를 'g' 로 선언하고 있지만,
# **실기 데이터는 m/s² 다.** 운영 InfluxDB 실측(2026-08-11, 15,419 샘플):
#
#     정지 상태 acc_x=+0.001  acc_y=+0.001  acc_z=-9.824  ->  |acc| = 9.824
#
# 9.824 는 중력이다. 즉 선언이 틀렸고 실제 단위는 HILS 학습 데이터와 동일하다.
# 따라서 변환이 필요 없다. (초기에 ×9.80665 를 넣었는데 그러면 96 m/s² 이 되어
# 가속도 피처가 9.8배 부풀려진 채 모델에 들어간다)
ACC_G_TO_MS2 = 1.0          # 하위 호환용으로 이름은 유지 — 변환하지 않는다
ACC_FIELDS = ()             # 단위 변환 대상 없음

FORECAST_MEASUREMENT = 'fc_forecast'
EVAL_MEASUREMENT = 'fc_forecast_eval'


class ForecastEngineV3:
    """선형 예측 모델 실행 + InfluxDB 기록.

    수신 콜백에서 직접 호출해도 되는 정도로 가볍다(곱셈 106회 × 타깃 수).
    무거운 모델로 교체할 경우에는 큐 + 워커로 오프로드해야 한다
    (docs/anomaly_ai_data_contract.md §1).
    """

    def __init__(self, model_path: str,
                 write_hz: float = 10.0,
                 trigger_message_id: int = 0x14,
                 allowed_flight_modes=(2,),
                 min_motor_pwm: int = 1,
                 enabled: bool = True):
        self.logger = logging.getLogger(__name__)
        self.enabled = bool(enabled)
        self.trigger_message_id = int(trigger_message_id)
        self.allowed_flight_modes = tuple(allowed_flight_modes) if allowed_flight_modes else None
        self.min_motor_pwm = int(min_motor_pwm)

        self.model = None
        self._load(model_path)
        if self.model is None:
            self.enabled = False
            return

        m = self.model
        self.features: List[str] = m['features']
        self.targets: List[str] = m['targets']
        self.lags: List[int] = m['lags']
        self.horizon_samples: int = m['horizon_samples']
        self.coef: Dict[str, List[float]] = m['coefficients']
        self.smooth_n: int = int(m.get('smooth_samples', 30))

        self.horizon_s = self.horizon_samples / 100.0   # 모델은 100Hz 기준
        self.n_feat = len(self.features)
        self.max_lag = max(self.lags)

        expected = self.n_feat * len(self.lags) + 1
        for t, c in self.coef.items():
            if len(c) != expected:
                self.logger.error(
                    f"모델 계수 길이 불일치({t}): {len(c)} != {expected} — 예측 비활성")
                self.enabled = False
                return

        # 지연 피처용 링버퍼 (최근 max_lag+1 샘플)
        self._hist: deque = deque(maxlen=self.max_lag + 1)
        # 아직 실측이 도착하지 않은 예측: (평가시각, {타깃: 예측값})
        self._pending: deque = deque()
        # 잔차 평활용
        self._resid_hist: Dict[str, deque] = {t: deque(maxlen=self.smooth_n)
                                              for t in self.targets}

        self._write_interval = 1.0 / write_hz if write_hz > 0 else 0.1
        self._last_write = 0.0
        self._rate_warned = False
        self._last_ts: Optional[float] = None
        # flight_mode 가 한 번이라도 0 이 아니었는가 (FC 미채움 판별용)
        self._fm_populated = False

        self.write_sink: Optional[Callable[[dict], None]] = None
        self.stats = {'predictions': 0, 'written': 0, 'evaluated': 0, 'skipped_gate': 0}

        self.logger.info(
            f"예측 엔진 활성 — 지평 {self.horizon_s:.1f}s · 타깃 {len(self.targets)}개 "
            f"({', '.join(self.targets)}) · 피처 {self.n_feat}×{len(self.lags)}")

    # ── 모델 로드 ───────────────────────────────────────────────
    def _load(self, path: str):
        if not os.path.exists(path):
            self.logger.warning(f"예측 모델 파일 없음({path}) — 예측 비활성")
            return
        try:
            with open(path, 'r', encoding='utf-8') as f:
                self.model = json.load(f)
        except Exception as e:
            self.logger.error(f"예측 모델 로드 실패: {e} — 예측 비활성")
            self.model = None

    def set_write_sink(self, sink: Callable[[dict], None]):
        self.write_sink = sink

    # ── 게이팅 ──────────────────────────────────────────────────
    def _gate_open(self, t) -> bool:
        """미션 순항 구간(flight_mode == 2)에서만 예측선을 그린다.

        모델이 미션 순항만 학습했으므로 다른 단계에서는 예측이 붕괴한다.
        그 구간에 선을 그리면 화면 신뢰를 잃는다.

        ⚠ freeze_monitor 는 게이트가 (1, 2) 인데 여기는 (2,) 다. 의도된 차이다.
          동결 감지는 이륙·호버(mode 1) 중 고장도 잡아야 하므로 1 을 포함하고
          (그렇지 않으면 frz_01 을 놓친다), 예측 모델은 mode 1 데이터를
          학습한 적이 없다. mode 1 을 열면 고도 잔차가 0.1m -> 2.9m 로 악화된다
          (이륙 중 고도가 0 -> -30m 로 급변하는 구간을 모델이 모른다).
        """
        if int(getattr(t, 'mot_1', 0)) < self.min_motor_pwm:
            return False
        if self.allowed_flight_modes is None:
            return True

        fm = getattr(t, 'flight_mode', None)
        if fm is None:
            return True
        fm = int(fm)
        if fm != 0:
            self._fm_populated = True
        if self._fm_populated:
            # FC 가 필드를 채우고 있다 -> 엄격히 적용. 모드 0(비상)도 닫는다.
            return fm in self.allowed_flight_modes
        # FC 미채움(항상 0) -> 게이팅 불가. 예측선을 그리되 이·착륙 구간에서는
        # 정확도가 낮다는 점을 화면 설명에 명시한다.
        return True

    # ── 피처 추출 ───────────────────────────────────────────────
    def _snapshot(self, t) -> List[float]:
        out = []
        for f in self.features:
            v = float(getattr(t, f, 0.0))
            if f in ACC_FIELDS:
                v *= ACC_G_TO_MS2        # g -> m/s² (모델 학습 단위)
            out.append(v)
        return out

    def _design_row(self) -> Optional[List[float]]:
        """지연 피처를 이어붙인 1행. 이력이 부족하면 None."""
        if len(self._hist) < self.max_lag + 1:
            return None
        row: List[float] = []
        n = len(self._hist)
        for L in self.lags:
            row.extend(self._hist[n - 1 - L])
        row.append(1.0)                  # 절편
        return row

    # ── 메인 ────────────────────────────────────────────────────
    def on_telemetry(self, telemetry, message_id: int, now: Optional[float] = None):
        """수신 콜백에서 호출. trigger_message_id 에서만 1회 동작한다.

        트리거를 0x14 로 두는 이유 — 21개 피처가 5개 메시지에 흩어져 있다.

            0x10 roll·pitch·yaw·altitude·target_yaw·target_alt   (6개)
            0x11 gps_*_dist                                      (3개)
            0x12 roll/pitch/yaw_rate · acc_x/y/z                 (6개)
            0x13 gps_*_speed                                     (3개)
            0x14 target_x/y/z                                    (3개)

        수신기는 공유 telemetry 객체에 마지막 값을 이월하므로(dense-but-stale),
        마지막 필요 메시지인 0x14 에서 스냅샷을 떠야 21개가 모두 같은 패킷
        주기의 값이 된다. 0x10 에서 트리거하면 나머지 15개가 한 주기(10ms)
        이전 값이 되어, 학습 데이터(모든 열이 동시각)와 미세하게 어긋난다.

        게이팅에 쓰는 mot_1(0x17)·flight_mode(0x16)는 한 주기 이전 값이지만
        게이팅 목적에는 영향이 없다.
        """
        if not self.enabled or message_id != self.trigger_message_id:
            return
        now = time.time() if now is None else float(now)

        # 샘플 주기 점검 — 모델은 100Hz 지연 구조를 전제한다
        if self._last_ts is not None and not self._rate_warned:
            dt = now - self._last_ts
            if dt > 0 and not (0.008 <= dt <= 0.012):
                self.logger.warning(
                    f"예측 엔진: 샘플 주기 {dt*1000:.1f}ms — 모델은 10ms(100Hz) 전제. "
                    f"지연 피처 의미가 달라져 정확도가 낮아진다. 재학습 권장.")
                self._rate_warned = True
        self._last_ts = now

        # 1) 게이팅 — 구간 이탈 시 이력과 대기 예측을 버린다.
        #
        #    ⚠ 대기 예측을 "평가하고" 버리면 안 된다. 미션 종료 시점에는 최대
        #    지평만큼(2초 = 200건) 대기 예측이 쌓여 있는데, 이를 한꺼번에 꺼내
        #    착륙 시작 시점의 실측 하나와 비교하면 잔차가 크게 부풀려진다.
        #    (실측: 고도 평균 잔차가 0.1m -> 2.9m 로 왜곡)
        #    공정히 평가할 수 없는 예측이므로 폐기가 맞다.
        if not self._gate_open(telemetry):
            self._hist.clear()
            self._pending.clear()
            self.stats['skipped_gate'] += 1
            return

        # 2) 지난 예측을 실측과 대조 (게이팅 열린 구간에서만)
        self._evaluate_pending(telemetry, now)

        # 3) 이력 적재 후 예측
        self._hist.append(self._snapshot(telemetry))
        row = self._design_row()
        if row is None:
            return

        preds = {}
        for tgt in self.targets:
            c = self.coef[tgt]
            preds[tgt] = sum(a * b for a, b in zip(row, c))
        self.stats['predictions'] += 1

        eval_at = now + self.horizon_s
        self._pending.append((eval_at, preds))

        # 4) 기록 (쓰로틀) — timestamp 는 미래 시각
        if now - self._last_write >= self._write_interval:
            self._last_write = now
            self._write(FORECAST_MEASUREMENT,
                        {f'pred_{k}': float(v) for k, v in preds.items()},
                        eval_at)
            self.stats['written'] += 1

    def _evaluate_pending(self, telemetry, now: float):
        """평가 시각이 된 예측을 꺼내 실측과 비교하고 잔차를 기록."""
        wrote = False
        fields: Dict[str, float] = {}
        while self._pending and self._pending[0][0] <= now:
            _, preds = self._pending.popleft()
            for tgt, pv in preds.items():
                actual = float(getattr(telemetry, tgt, 0.0))
                r = abs(pv - actual)
                self._resid_hist[tgt].append(r)
                h = self._resid_hist[tgt]
                fields[f'resid_{tgt}'] = r
                fields[f'resid_{tgt}_smooth'] = sum(h) / len(h)
            wrote = True
            self.stats['evaluated'] += 1
        if wrote and fields and (now - self._last_write >= self._write_interval):
            self._write(EVAL_MEASUREMENT, fields, now)

    def _write(self, measurement: str, fields: Dict[str, float], when_s: float):
        if self.write_sink is None or not fields:
            return
        try:
            self.write_sink({
                'measurement': measurement,
                'fields': fields,
                'time': int(when_s * 1e9),
                'horizon_s': self.horizon_s,
            })
        except Exception as e:
            self.logger.error(f"예측 기록 실패({measurement}): {e}")

    def get_stats(self) -> Dict[str, Any]:
        s = dict(self.stats)
        s['enabled'] = self.enabled
        s['horizon_s'] = getattr(self, 'horizon_s', 0.0)
        s['pending'] = len(self._pending) if self.enabled else 0
        return s


# ══════════════════════════════════════════════════════════════════
#  v4 — 다중 지평(1 s · 2 s) · 신뢰구간 · 표준화 · 변환 피처
# ══════════════════════════════════════════════════════════════════

class ForecastEngineV4:
    """tools/train_forecast_v4.py 가 만든 모델(version 4) 실행.

    InfluxDB 기록 (지평마다 tag horizon_s)
      fc_forecast       t+h 시각   pred_<타깃> · pred_<타깃>_lo · pred_<타깃>_hi   ← 예측선 + 신뢰구간 띠
      fc_forecast_eval  t 시각     resid_<타깃> (h 초 전 예측 − 현재 실측)        ← 참고 지표 (경보 없음)
    게이트: 아밍 + 비행모드 Auto(1). 게이트가 닫히면 이력·대기 예측을 버린다(예측선이 끊긴다 =
    "예측 유효하지 않음"). forecast_valid 로 상태를 알린다(main 이 fc_telemetry 에 싣는다).
    """

    def __init__(self, model: dict, write_hz: float = 10.0, allowed_flight_modes=None,
                 min_motor_pwm: int = 1, enabled: bool = True):
        self.logger = logging.getLogger(__name__)
        self.enabled = bool(enabled)
        self.model = model
        self.features: List[str] = model['features']
        self.targets: List[str] = model['targets']
        self.lags: List[int] = model['lags']
        self.max_lag = max(self.lags)
        self.trigger_message_id = int(model.get('trigger_message_id', 0x14))
        modes = allowed_flight_modes if allowed_flight_modes is not None else model.get('gate_flight_modes', [1])
        self.allowed_flight_modes = tuple(modes) if modes else None
        self.min_motor_pwm = int(min_motor_pwm)
        self.period_s = float(model.get('sample_period_s', 0.01))
        self.horizons = {}
        n_in = len(self.features) * len(self.lags)
        for hk, h in sorted(model['horizons'].items(), key=lambda kv: float(kv[0])):
            mu, sd = h['norm_mean'], h['norm_std']
            if len(mu) != n_in or len(sd) != n_in:
                raise ValueError(f"지평 {hk}: 정규화 길이 {len(mu)} != {n_in}")
            tg = {}
            for t in self.targets:
                c = h['targets'][t]['coefficients']
                if len(c) != n_in + 1:
                    raise ValueError(f"지평 {hk} {t}: 계수 {len(c)} != {n_in + 1}")
                tg[t] = (c, h['targets'][t]['interval'])
            self.horizons[float(hk)] = {'mu': mu, 'sd': sd, 'targets': tg, 'samples': int(h['samples'])}
        self.horizon_s = max(self.horizons)                      # v3 호환 (대표 지평)
        self._hist: deque = deque(maxlen=self.max_lag + 1)
        self._pending: Dict[float, deque] = {h: deque() for h in self.horizons}
        self._write_interval = 1.0 / write_hz if write_hz > 0 else 0.1
        self._last_write = -1e9
        self._last_ts: Optional[float] = None
        self._rate_warned = False
        self.valid = False
        self.write_sink: Optional[Callable[[dict], None]] = None
        self.stats = {'predictions': 0, 'written': 0, 'evaluated': 0, 'skipped_gate': 0}
        self.logger.info(
            f"예측 엔진 v4 — 지평 {', '.join(f'{h:g}s' for h in self.horizons)} · 타깃 {len(self.targets)}개 "
            f"({', '.join(self.targets)}) · 피처 {len(self.features)}×{len(self.lags)} · 신뢰구간 "
            f"{model.get('interval', {}).get('lo_quantile', '?')}–{model.get('interval', {}).get('hi_quantile', '?')}%")

    def set_write_sink(self, sink):
        self.write_sink = sink

    def _gate_open(self, t) -> bool:
        if int(getattr(t, 'mot_1', 0)) < self.min_motor_pwm:
            return False
        if self.allowed_flight_modes is None:
            return True
        return int(getattr(t, 'flight_mode', 0)) in self.allowed_flight_modes

    def _snapshot(self, t) -> List[float]:
        out = []
        for spec in self.features:
            if ':' in spec:
                fn, f = spec.split(':', 1)
                v = math.radians(float(getattr(t, f, 0.0)))
                out.append(math.sin(v) if fn == 'sin' else math.cos(v))
            else:
                out.append(float(getattr(t, spec, 0.0)))
        return out

    def on_telemetry(self, telemetry, message_id: int, now: Optional[float] = None):
        if not self.enabled or message_id != self.trigger_message_id:
            return
        now = time.time() if now is None else float(now)
        if self._last_ts is not None and not self._rate_warned:
            dt = now - self._last_ts
            if dt > 0 and not (0.5 * self.period_s <= dt <= 1.5 * self.period_s):
                self.logger.warning(f"예측 엔진: 샘플 주기 {dt * 1000:.1f} ms — 모델은 "
                                    f"{self.period_s * 1000:.0f} ms 전제. 지연 피처 의미가 달라진다.")
                self._rate_warned = True
        gap = self._last_ts is not None and now - self._last_ts > 5 * self.period_s
        self._last_ts = now
        if not self._gate_open(telemetry) or gap:
            self._hist.clear()
            for q in self._pending.values():
                q.clear()
            self.valid = False
            self.stats['skipped_gate'] += 1
            return
        self._evaluate(telemetry, now)
        self._hist.append(self._snapshot(telemetry))
        if len(self._hist) < self.max_lag + 1:
            self.valid = False
            return
        self.valid = True
        n = len(self._hist)
        raw = []
        for L in self.lags:
            raw.extend(self._hist[n - 1 - L])
        write = now - self._last_write >= self._write_interval
        for h, hm in self.horizons.items():
            mu, sd = hm['mu'], hm['sd']
            x = [(v - m) / s for v, m, s in zip(raw, mu, sd)] + [1.0]
            preds = {}
            for tg, (c, iv) in hm['targets'].items():
                preds[tg] = (sum(a * b for a, b in zip(x, c)), iv)
            self.stats['predictions'] += 1
            self._pending[h].append((now + h, {k: v[0] for k, v in preds.items()}))
            if write:
                fields = {}
                for tg, (pv, (lo, hi)) in preds.items():
                    fields[f'pred_{tg}'] = float(pv)
                    fields[f'pred_{tg}_lo'] = float(pv + lo)       # 잔차 = 실측 − 예측 → 실측 구간
                    fields[f'pred_{tg}_hi'] = float(pv + hi)
                self._write(FORECAST_MEASUREMENT, fields, now + h, h)
                self.stats['written'] += 1
        if write:
            self._last_write = now

    def _evaluate(self, telemetry, now: float):
        for h, q in self._pending.items():
            fields = {}
            while q and q[0][0] <= now:
                _, preds = q.popleft()
                for tg, pv in preds.items():
                    fields[f'resid_{tg}'] = float(pv - float(getattr(telemetry, tg, 0.0)))
                self.stats['evaluated'] += 1
            if fields and now - self._last_write >= self._write_interval:
                self._write(EVAL_MEASUREMENT, fields, now, h)

    def _write(self, measurement, fields, when_s, horizon):
        if self.write_sink is None:
            return
        try:
            self.write_sink({'measurement': measurement, 'fields': fields,
                             'time': int(when_s * 1e9), 'horizon_s': float(horizon)})
        except Exception as e:
            self.logger.error(f"예측 기록 실패({measurement}): {e}")

    def get_stats(self) -> Dict[str, Any]:
        s = dict(self.stats)
        s.update({'enabled': self.enabled, 'valid': self.valid, 'horizons': sorted(self.horizons),
                  'pending': sum(len(q) for q in self._pending.values())})
        return s


def ForecastEngine(model_path: str, write_hz: float = 10.0, allowed_flight_modes=None, **kw):
    """모델 파일 버전에 맞는 엔진을 만든다. v4(다중 지평) / v3(HILS 2 s 단일 지평).

    모델이 없거나 잘못되면 v3 엔진(비활성)을 돌려준다 — 호출부는 enabled 만 보면 된다.
    """
    model = None
    if os.path.exists(model_path):
        try:
            with open(model_path, 'r', encoding='utf-8') as f:
                model = json.load(f)
        except Exception:
            model = None
    if model and int(model.get('version', 3)) >= 4:
        try:
            return ForecastEngineV4(model, write_hz=write_hz, allowed_flight_modes=allowed_flight_modes, **kw)
        except Exception as e:
            logging.getLogger(__name__).error(f"예측 모델 v4 로드 실패: {e} — 예측 비활성")
            return ForecastEngineV3('/nonexistent', write_hz=write_hz)
    args = dict(kw)
    if allowed_flight_modes is not None:
        args['allowed_flight_modes'] = allowed_flight_modes
    return ForecastEngineV3(model_path, write_hz=write_hz, **args)
