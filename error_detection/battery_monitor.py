#!/usr/bin/env python3
"""
error_detection/battery_monitor.py
24S 배터리 감시 (v4) — 전압 + SOC

■ 전압 (v3 규칙, 시간 기준으로 변경)
    < 76.8 V (셀 3.2 V) 0.3 s 지속 → BATTERY_CRITICAL      해제: ≥ 76.8 V 0.5 s
    < 79.2 V (셀 3.3 V) 0.5 s 지속 → BATTERY_LOW           해제: ≥ 79.2 V 0.3 s
■ SOC (v4 신규 — FC 와 같은 기준)
    SOC < 15 % 1.0 s 지속 → BATTERY_CRITICAL   (FC: 15 % 미만 1 s → Emergency)
    SOC < 20 % 1.0 s 지속 → BATTERY_LOW        (복귀 권장 경고)
    drop_window_s(5 s) 안에 SOC 가 drop_pct(20 %p) 이상 급락 → BATTERY_CRITICAL (모듈 이상 의심)
        급락 판정은 SOC 가 급락 전 수준 −10 %p 위로 회복될 때까지 유지한다.
■ 전압 0 V 는 "데이터 없음"(전압 판정 보류). SOC 는 전압·SOC 가 모두 0 일 때만 데이터 없음으로 보고,
  전압이 있는데 SOC 0 % 면 실제 위험 값으로 판정한다. 수신 공백(> 50 ms)이 있으면 지속시간을 새로 잰다.
모두 FC 비트 Bat_Error(Byte 3) 로 나간다(BATTERY_LOW/CRITICAL 이 같은 Byte 3 에 OR).
합성 30비행: SOC 30/30 감지 · 정상 30비행 오경보 0. 급락형 20비행은 FC Emergency 표시보다 약 1.6 s 빠름.
"""
import time
import logging
from collections import deque
from typing import Optional
from config.error_config import ErrorType, ERROR_THRESHOLDS, BatteryVoltageConstants


class _Timer:
    """조건이 on_s 동안 이어지면 켜지고, 반대가 off_s 이어지면 꺼진다."""
    def __init__(self, on_s, off_s):
        self.on_s, self.off_s = on_s, off_s
        self.state = False; self._a = None; self._b = None

    def update(self, cond: bool, now: float) -> Optional[bool]:
        """상태가 바뀌면 새 상태, 아니면 None."""
        if cond:
            self._b = None
            self._a = now if self._a is None else self._a
            if not self.state and now - self._a >= self.on_s:
                self.state = True; return True
        else:
            self._a = None
            self._b = now if self._b is None else self._b
            if self.state and now - self._b >= self.off_s:
                self.state = False; return False
        return None

    def reset(self):
        self._a = self._b = None


class BatteryMonitor:
    def __init__(self, error_sender, soc_critical: float = 15.0, soc_low: float = 20.0,
                 soc_hold_s: float = 1.0, drop_pct: float = 20.0, drop_window_s: float = 5.0,
                 soc_enabled: bool = True):
        self.error_sender = error_sender
        self.low_cfg = ERROR_THRESHOLDS[ErrorType.BATTERY_LOW_ERROR]
        self.crit_cfg = ERROR_THRESHOLDS[ErrorType.BATTERY_CRITICAL_ERROR]
        self.v_crit = _Timer(0.3, 0.5)
        self.v_low = _Timer(0.5, 0.3)
        self.soc_enabled = bool(soc_enabled)
        self.soc_critical, self.soc_low = float(soc_critical), float(soc_low)
        self.s_crit = _Timer(soc_hold_s, soc_hold_s)
        self.s_low = _Timer(soc_hold_s, soc_hold_s)
        self.drop_pct, self.drop_window_s = float(drop_pct), float(drop_window_s)
        self._soc_hist: deque = deque()
        self.drop_active = False
        self._drop_ref = None
        self.no_data = False
        self.soc_no_data = False
        self._no_data_warned = False
        self.voltage = self.soc = 0.0
        self._last_t: Optional[float] = None
        self.logger = logging.getLogger(__name__)

    # 표시용 (v3 호환)
    @property
    def low_voltage_active(self): return self.v_low.state
    @property
    def critical_voltage_active(self): return self.v_crit.state

    def _send(self, et, on, sub, now):
        self.error_sender.set_error(et, on, source=f'battery:{sub}', now=now)

    MAX_GAP_S = 0.05

    def check_battery_status(self, voltage: float, current: float = None, soc: float = None,
                             now: Optional[float] = None):
        now = time.monotonic() if now is None else now
        if self._last_t is not None and now - self._last_t > self.MAX_GAP_S:
            for tm in (self.v_crit, self.v_low, self.s_crit, self.s_low):
                tm.reset()                                   # 수신 공백 — 지속시간을 새로 잰다
            self._soc_hist.clear()                           # 급락 창도 연속 관측부터 다시
        self._last_t = now
        self.voltage = voltage
        # ── 전압
        if voltage <= 0.0:
            self.no_data = True
            if not self._no_data_warned:
                self.logger.warning("배터리 전압 0 V 수신 — 데이터 없음으로 보고 전압 판정을 보류합니다")
                self._no_data_warned = True
            for tm, et, sub in ((self.v_crit, ErrorType.BATTERY_CRITICAL_ERROR, 'v_crit'),
                                (self.v_low, ErrorType.BATTERY_LOW_ERROR, 'v_low')):
                if tm.state:
                    tm.state = False; self._send(et, False, sub, now)
                tm.reset()
        else:
            self.no_data = False
            if self.crit_cfg.enabled:
                ch = self.v_crit.update(voltage < self.crit_cfg.threshold_value, now)
                if ch is not None:
                    self.logger.log(50 if ch else 20, f"배터리 위험 전압 {'감지' if ch else '복구'}: {voltage:.1f} V")
                    self._send(ErrorType.BATTERY_CRITICAL_ERROR, ch, 'v_crit', now)
            if self.low_cfg.enabled:
                ch = self.v_low.update(voltage < self.low_cfg.threshold_value, now)
                if ch is not None:
                    self.logger.log(30 if ch else 20, f"배터리 저전압 {'감지' if ch else '복구'}: {voltage:.1f} V")
                    self._send(ErrorType.BATTERY_LOW_ERROR, ch, 'v_low', now)
        # ── SOC
        if soc is None or not self.soc_enabled:
            return
        self.soc = soc
        # 0x15 가 비어 있으면(전압·SOC 모두 0) 데이터 없음. 전압이 있는데 SOC 0 % 는 실제 위험 값이다.
        if voltage <= 0.0 and soc <= 0.0:
            self.soc_no_data = True
            return
        self.soc_no_data = False
        ch = self.s_crit.update(soc < self.soc_critical, now)
        if ch is not None:
            self.logger.log(50 if ch else 20, f"SOC {'위험' if ch else '복구'}: {soc:.1f} % (기준 {self.soc_critical:g} %)")
            self._send(ErrorType.BATTERY_CRITICAL_ERROR, ch, 'soc_crit', now)
        ch = self.s_low.update(soc < self.soc_low, now)
        if ch is not None:
            self.logger.log(30 if ch else 20, f"SOC {'저하' if ch else '복구'}: {soc:.1f} % (기준 {self.soc_low:g} %)")
            self._send(ErrorType.BATTERY_LOW_ERROR, ch, 'soc_low', now)
        # 급락
        self._soc_hist.append((now, soc))
        while self._soc_hist and now - self._soc_hist[0][0] > self.drop_window_s:
            self._soc_hist.popleft()
        peak = max(s for _, s in self._soc_hist)
        if not self.drop_active and peak - soc >= self.drop_pct:
            self.drop_active = True; self._drop_ref = peak
            self.logger.critical(f"SOC 급락: {peak:.1f} → {soc:.1f} % ({self.drop_window_s:g}s 이내) — 배터리 모듈 이상 의심")
            self._send(ErrorType.BATTERY_CRITICAL_ERROR, True, 'soc_drop', now)
        elif self.drop_active and soc >= self._drop_ref - 10.0:
            self.drop_active = False
            self.logger.info(f"SOC 급락 해제: {soc:.1f} %")
            self._send(ErrorType.BATTERY_CRITICAL_ERROR, False, 'soc_drop', now)

    def get_fields(self) -> dict:
        return {
            'error_soc_low': int(self.s_low.state),
            'error_soc_critical': int(self.s_crit.state),
            'error_soc_drop': int(self.drop_active),
        }

    def get_battery_status(self, voltage: float) -> dict:
        soc = BatteryVoltageConstants.voltage_to_soc(voltage)
        if voltage < BatteryVoltageConstants.PACK_VOLTAGE_CUTOFF: status, msg = "CRITICAL_SHUTDOWN", "즉시 착륙"
        elif voltage < BatteryVoltageConstants.PACK_VOLTAGE_CRITICAL: status, msg = "CRITICAL", "긴급 착륙"
        elif voltage < BatteryVoltageConstants.PACK_VOLTAGE_SAFE: status, msg = "LOW", "복귀 권장"
        elif voltage < BatteryVoltageConstants.PACK_VOLTAGE_WARNING: status, msg = "WARNING", "주의 필요"
        else: status, msg = "NORMAL", "정상"
        return {"voltage": voltage, "soc_estimated": soc, "status": status, "message": msg,
                "low_voltage_active": self.v_low.state, "critical_voltage_active": self.v_crit.state}
