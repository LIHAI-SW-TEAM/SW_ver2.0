#!/usr/bin/env python3
"""
error_detection/imu_monitor.py
IMU 가속도 크기 감시 — 시간 기준 (v4)

|acc| > threshold(29.42 m/s² = 3 g) 이 trigger_s(0.05 s) 지속 → IMU_ERROR (Byte 5)
정상이 clear_s(0.03 s) 지속 → 해제.  (v3: 5회/3회 연속 — 10 ms 주기에서 같은 시간)
가속도 단위는 m/s² (실측·HILS·합성 로그 모두 정지 시 |acc| ≈ 9.8).
"""
import math
import time
import logging
from typing import Optional
from config.error_config import ErrorType, ERROR_THRESHOLDS

MAX_GAP_S = 0.05      # 샘플 간격이 이보다 벌어지면(10 ms 주기 5개 누락) 연속으로 보지 않는다


class IMUMonitor:
    def __init__(self, error_sender, trigger_s: float = 0.05, clear_s: float = 0.03):
        self.error_sender = error_sender
        self.cfg = ERROR_THRESHOLDS[ErrorType.IMU_ERROR]
        self.trigger_s, self.clear_s = trigger_s, clear_s
        self._bad_since: Optional[float] = None
        self._good_since: Optional[float] = None
        self.active = False
        self._last_t: Optional[float] = None
        self.logger = logging.getLogger(__name__)

    def check_imu_status(self, acc_x: float, acc_y: float, acc_z: float,
                         now: Optional[float] = None):
        if not self.cfg.enabled:
            return
        now = time.monotonic() if now is None else now
        if self._last_t is not None and now - self._last_t > MAX_GAP_S:
            self._bad_since = self._good_since = None      # 수신 공백 — 지속시간을 새로 잰다
        self._last_t = now
        mag = math.sqrt(acc_x ** 2 + acc_y ** 2 + acc_z ** 2)
        if mag > self.cfg.threshold_value:
            self._good_since = None
            self._bad_since = now if self._bad_since is None else self._bad_since
            if not self.active and now - self._bad_since >= self.trigger_s:
                self.active = True
                self.logger.warning(f"IMU 에러 감지: 가속도 크기 {mag:.1f} m/s²")
                self.error_sender.set_error(ErrorType.IMU_ERROR, True, source='imu', now=now)
        else:
            self._bad_since = None
            self._good_since = now if self._good_since is None else self._good_since
            if self.active and now - self._good_since >= self.clear_s:
                self.active = False
                self.logger.info(f"IMU 복구: 가속도 크기 {mag:.1f} m/s²")
                self.error_sender.set_error(ErrorType.IMU_ERROR, False, source='imu', now=now)
