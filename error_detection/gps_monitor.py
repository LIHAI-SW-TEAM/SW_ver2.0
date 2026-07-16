#!/usr/bin/env python3
"""
error_detection/gps_monitor.py
GPS 위성 수 감시 — 시간 기준 (v4)

위성 수 < threshold(6) 이 trigger_s(1.0 s) 지속 → GPS_ERROR (Byte 4)
위성 수 ≥ threshold 가 clear_s(0.5 s) 지속 → 해제
(v3 는 "10회 연속"이었는데 10 ms 주기에서는 0.1 s 라 주석의 의도(1 s)와 달랐다)
"""
import time
import logging
from typing import Optional
from config.error_config import ErrorType, ERROR_THRESHOLDS

MAX_GAP_S = 0.05      # 샘플 간격이 이보다 벌어지면(10 ms 주기 5개 누락) 연속으로 보지 않는다


class GPSMonitor:
    def __init__(self, error_sender, trigger_s: float = 1.0, clear_s: float = 0.5):
        self.error_sender = error_sender
        self.cfg = ERROR_THRESHOLDS[ErrorType.GPS_ERROR]
        self.trigger_s, self.clear_s = trigger_s, clear_s
        self._bad_since: Optional[float] = None
        self._good_since: Optional[float] = None
        self.active = False
        self._last_t: Optional[float] = None
        self.logger = logging.getLogger(__name__)

    def check_gps_status(self, gps_num_sv: int, now: Optional[float] = None):
        if not self.cfg.enabled:
            return
        now = time.monotonic() if now is None else now
        if self._last_t is not None and now - self._last_t > MAX_GAP_S:
            self._bad_since = self._good_since = None      # 수신 공백 — 지속시간을 새로 잰다
        self._last_t = now
        if gps_num_sv < self.cfg.threshold_value:
            self._good_since = None
            self._bad_since = now if self._bad_since is None else self._bad_since
            if not self.active and now - self._bad_since >= self.trigger_s:
                self.active = True
                self.logger.warning(f"GPS 에러 감지: 위성 수 {gps_num_sv}개 ({self.trigger_s:g}s 지속)")
                self.error_sender.set_error(ErrorType.GPS_ERROR, True, source='gps', now=now)
        else:
            self._bad_since = None
            self._good_since = now if self._good_since is None else self._good_since
            if self.active and now - self._good_since >= self.clear_s:
                self.active = False
                self.logger.info(f"GPS 복구: 위성 수 {gps_num_sv}개")
                self.error_sender.set_error(ErrorType.GPS_ERROR, False, source='gps', now=now)
