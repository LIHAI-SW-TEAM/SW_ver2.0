#!/usr/bin/env python3
"""
error_detection/vibration_monitor.py
IMU 진동(잡음) 감시 (v4 신규)

|acc| 의 최근 window_s(0.5 s) 표준편차가 threshold(2.5 m/s²) 를 hold_s(0.2 s) 넘게 유지 → IMU_ERROR (Byte 5)
표준편차가 clear_threshold(1.5) 아래로 clear_s(1.0 s) 유지 → 해제.

게이트: 아밍(mot_1 ≥ 1) + 비행모드 Auto(1). 이·착륙 과도구간은 정상 비행에서도 흔들림이 커서 제외한다.
  HILS 실제 정상 6비행: 미션 구간 최대 1.12 (이·착륙 포함 시 4.38)
  합성 100비행: 정상·배터리 60비행 Auto 구간 2.5 초과 0회, IMU 노이즈 20비행 모두 0.22 s 이상 초과
⚠ 기준값은 합성 데이터로 정했다 — 실비행 로그로 재검증할 것.
"""
import math
import time
import logging
from collections import deque
from typing import Callable, Optional, Sequence
from config.error_config import ErrorType


class VibrationMonitor:
    def __init__(self, error_sender=None, threshold: float = 2.5, window_s: float = 0.5,
                 hold_s: float = 0.2, clear_threshold: float = 1.5, clear_s: float = 1.0,
                 flight_modes: Optional[Sequence[int]] = (1,), min_motor_pwm: int = 1,
                 enabled: bool = True):
        self.error_sender = error_sender
        self.threshold, self.window_s, self.hold_s = float(threshold), float(window_s), float(hold_s)
        self.clear_threshold, self.clear_s = float(clear_threshold), float(clear_s)
        self.flight_modes = tuple(flight_modes) if flight_modes else None
        self.min_motor_pwm = int(min_motor_pwm)
        self.enabled = bool(enabled)
        self._win: deque = deque()             # (t, |acc|)
        self._s = self._s2 = 0.0
        self._over_since: Optional[float] = None
        self._under_since: Optional[float] = None
        self.active = False
        self.sd = 0.0
        self.alert_sink: Optional[Callable[[dict], None]] = None
        self._wall = time.time()
        self.logger = logging.getLogger(__name__)

    def set_alert_sink(self, sink):
        self.alert_sink = sink

    def _reset(self):
        self._win.clear(); self._s = self._s2 = 0.0
        self._over_since = self._under_since = None
        self.sd = 0.0

    def check(self, t, message_id: int, now: Optional[float] = None):
        """0x12(가속도) 에서만 평가."""
        if not self.enabled or message_id != 0x12:
            return
        self._wall = time.time() if now is None else float(now)
        now = time.monotonic() if now is None else float(now)
        gate = int(getattr(t, 'mot_1', 0)) >= self.min_motor_pwm and (
            self.flight_modes is None or int(getattr(t, 'flight_mode', 0)) in self.flight_modes)
        if not gate:
            self._reset()
            if self.active:
                self._set(False, now, '게이트 닫힘')
            return
        m = math.sqrt(t.acc_x ** 2 + t.acc_y ** 2 + t.acc_z ** 2)
        if self._win and now - self._win[-1][0] > 0.05:
            self._reset()                        # 수신 공백 — 창을 새로 채운다
        self._win.append((now, m)); self._s += m; self._s2 += m * m
        while self._win and now - self._win[0][0] > self.window_s:
            _, o = self._win.popleft(); self._s -= o; self._s2 -= o * o
        n = len(self._win)
        if n < 20 or now - self._win[0][0] < self.window_s * 0.8:
            return                              # 창이 아직 덜 찼다
        mu = self._s / n
        self.sd = math.sqrt(max(0.0, self._s2 / n - mu * mu))
        if self.sd > self.threshold:
            self._under_since = None
            self._over_since = now if self._over_since is None else self._over_since
            if not self.active and now - self._over_since >= self.hold_s:
                self._set(True, now)
        else:
            self._over_since = None
            if self.active and self.sd < self.clear_threshold:
                self._under_since = now if self._under_since is None else self._under_since
                if now - self._under_since >= self.clear_s:
                    self._set(False, now)
            else:
                self._under_since = None

    def _set(self, on: bool, now: float, reason: str = ''):
        self.active = on
        if on:
            self.logger.warning(f"[ALERT] IMU 진동 감지: |acc| 표준편차 {self.sd:.2f} m/s² "
                                f"> {self.threshold:g} ({self.hold_s:g}s 지속)")
        else:
            self.logger.info(f"[ALERT-CLEARED] IMU 진동 해제{(' — ' + reason) if reason else ''}")
        if self.alert_sink:
            try:
                self.alert_sink({'alert_type': 'imu_vibration', 'severity': 'CRITICAL',
                                 'active': int(on), 'value': float(self.sd),
                                 'time_ns': int(self._wall * 1e9)})
            except Exception as e:
                self.logger.error(f"진동 경보 기록 실패: {e}")
        if self.error_sender:
            self.error_sender.set_error(ErrorType.IMU_ERROR, on, source='vibration', now=now)
