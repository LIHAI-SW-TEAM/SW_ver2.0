#!/usr/bin/env python3
"""
error_detection/observation_monitor.py
관측 전용(observation-only) 이상 플래그

대시보드가 쿼리하는 error_rc_disconnected / error_motor_imbalance 는 지금까지
test/mock_fc_data.py 에만 존재해서 실운용에서는 데이터가 없었다.
이 모듈이 실측값으로 그 플래그를 만든다.

■ FC 로는 전송하지 않는다 (중요)

  config/error_config.py 에서 RC_ERROR 와 MOTOR_ERROR 는 enabled=False
  ("추후 활성화")로 되어 있다. 그 의도를 존중한다. 이 모듈은 **화면 표시용
  플래그만** 만들고 error_sender.set_error 를 호출하지 않는다.
  임계값은 같은 설정에서 읽어오므로, 나중에 FC 전송을 켤 때 기준이 일치한다.

  (MOTOR_ERROR 는 error_sender.current_errors 에 아예 없어서
   set_error 를 불러도 조용히 무시된다 — error_sender.py:59)

■ 모터 불균형 계산 시 '구동하지 않는' 모터를 빼야 한다

  실기 실측 (2026-08-11, 운영 InfluxDB):
      mot_1=1376  mot_2=1373  mot_3=1373  mot_4=1376  mot_5=1000  mot_6=0

  구동 중인 것은 1~4 뿐이고 편차는 3µs 다. 그런데 mot_5 는 1000(최소 PWM),
  mot_6 은 0 이다. "0 보다 큰 모터"만 걸러도 mot_5=1000 이 들어와
  편차가 376µs 로 계산되어 임계 100µs 를 넘고 **영구 오탐**이 된다.
  실측에서 error_motor_imbalance 가 상시 1 로 확인되었다.

  그래서 기준을 MIN_ACTIVE_PWM(기본 1050µs)으로 올린다. 1000µs 는 ESC 의
  최소 스로틀/정지 신호이므로 '구동 중'이 아니다.
"""

import logging
from typing import Dict, Optional

from config.error_config import ErrorType, ERROR_THRESHOLDS

MOTOR_FIELDS = ('mot_1', 'mot_2', 'mot_3', 'mot_4', 'mot_5', 'mot_6')

# '구동 중'으로 볼 최소 PWM. 1000µs 는 ESC 최소 스로틀(정지) 신호이므로
# 이 값 이상만 불균형 계산에 넣는다. 실측에서 mot_5=1000, mot_6=0 이었다.
MIN_ACTIVE_PWM = 1050.0


class _Debounce:
    """N회 연속 위반 시 켜지고, M회 연속 정상 시 꺼진다."""

    def __init__(self, on_count: int, off_count: int):
        self.on_count = max(1, int(on_count))
        self.off_count = max(1, int(off_count))
        self._bad = 0
        self._good = 0
        self.state = False

    def update(self, violated: bool) -> bool:
        if violated:
            self._bad += 1
            self._good = 0
            if self._bad >= self.on_count:
                self.state = True
        else:
            self._good += 1
            self._bad = 0
            if self._good >= self.off_count:
                self.state = False
        return self.state

    def reset(self):
        self._bad = self._good = 0
        self.state = False


class ObservationMonitor:
    """RC 두절 · 모터 불균형 관측 플래그 (FC 전송 없음)."""

    def __init__(self, min_motor_pwm: int = 1):
        self.logger = logging.getLogger(__name__)
        self.min_motor_pwm = int(min_motor_pwm)

        rc = ERROR_THRESHOLDS.get(ErrorType.RC_ERROR)
        mo = ERROR_THRESHOLDS.get(ErrorType.MOTOR_ERROR)

        # RC: rc_status <= threshold(0) 이 consecutive_count 지속
        self.rc_threshold = float(rc.threshold_value) if rc else 0.0
        self._rc = _Debounce(rc.consecutive_count if rc else 20,
                             rc.recovery_count if rc else 5)

        # 모터: (max-min) > threshold(100µs) 가 consecutive_count 지속
        self.motor_threshold = float(mo.threshold_value) if mo else 100.0
        self._motor = _Debounce(mo.consecutive_count if mo else 10,
                                mo.recovery_count if mo else 5)

        # rc_status 가 FC 에서 채워지는지 판별 (항상 0 이면 미채움 가능성)
        self._rc_seen_nonzero = False

        self.motor_spread = 0.0
        self.active_motors = 0

    # ── 평가 ────────────────────────────────────────────────────
    def check(self, telemetry, message_id: int):
        """0x16(상태) 과 0x17(모터) 에서 각각 평가한다."""
        try:
            if message_id == 0x16:
                self._check_rc(telemetry)
            elif message_id == 0x17:
                self._check_motor(telemetry)
        except Exception as e:
            self.logger.error(f"관측 플래그 평가 에러: {e}")

    def _check_rc(self, t):
        rc = getattr(t, 'rc_status', None)
        if rc is None:
            return
        rc = int(rc)
        if rc != 0:
            self._rc_seen_nonzero = True

        # FC 가 이 필드를 한 번도 채운 적이 없으면 판정을 보류한다.
        # (미채움으로 항상 0 인 상태를 '두절'로 보고하면 영구 오탐)
        if not self._rc_seen_nonzero:
            self._rc.reset()
            return

        armed = int(getattr(t, 'mot_1', 0)) >= self.min_motor_pwm
        if not armed:
            self._rc.reset()
            return
        self._rc.update(rc <= self.rc_threshold)

    def _check_motor(self, t):
        vals = [float(getattr(t, f, 0.0)) for f in MOTOR_FIELDS]
        # '구동 중'인 모터만 대상. 1000µs 는 ESC 최소 스로틀(정지)이라 제외한다.
        # 0 초과만 걸러내면 mot_5=1000 이 섞여 편차가 376µs 로 잡힌다(실측).
        active = [v for v in vals if v >= MIN_ACTIVE_PWM]
        self.active_motors = len(active)

        # 아밍 전이거나 구동 모터가 1개 이하면 판정 불가
        if len(active) < 2:
            self.motor_spread = 0.0
            self._motor.reset()
            return

        self.motor_spread = max(active) - min(active)
        self._motor.update(self.motor_spread > self.motor_threshold)

    # ── 조회 ────────────────────────────────────────────────────
    @property
    def rc_disconnected(self) -> bool:
        return self._rc.state

    @property
    def motor_imbalance(self) -> bool:
        return self._motor.state

    @property
    def rc_field_populated(self) -> bool:
        return self._rc_seen_nonzero

    def get_fields(self) -> Dict[str, int]:
        return {
            'error_rc_disconnected': int(self._rc.state),
            'error_motor_imbalance': int(self._motor.state),
        }
