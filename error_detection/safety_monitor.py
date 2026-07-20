#!/usr/bin/env python3
"""
error_detection/safety_monitor.py
안전 모니터링 — 규칙 엔진 + 히스테리시스

현재 패킷(20B 메시지)으로 구현 가능한 규칙만 우선 이식:
  - comms_loss       : GCS/RC 통신 두절 (0x16)
  - target_deviation : 목표 대비 수평 편차 초과 (cross-track 근사, 0x11 + 0x14)
  - gps_fix_loss     : GPS 위성 수 부족 (0x11)

경보는 콘솔·로그로 항상 출력하고, alert_sink가 설정되면 InfluxDB(fc_alerts)로도 전송.
지오펜스 경계·정밀 웨이포인트 경로 이탈은 패킷 확장/설계서 확보 후 구현(하단 TODO 스텁).
"""

import math
import logging
from typing import Callable, Optional
from config.error_config import SAFETY_RULES


class _RuleState:
    """규칙별 히스테리시스 상태"""
    def __init__(self, key: str, cfg):
        self.key = key
        self.cfg = cfg
        self.trip = 0
        self.recover = 0
        self.active = False


class SafetyMonitor:
    """경로/통신/위치 기반 안전 경보 모니터"""

    def __init__(self, alert_sink: Optional[Callable[[dict], None]] = None):
        self.rules = {k: _RuleState(k, c) for k, c in SAFETY_RULES.items()}
        self.alert_sink = alert_sink
        self.logger = logging.getLogger(__name__)
        self.active_alerts = 0

    def set_alert_sink(self, sink: Callable[[dict], None]):
        """InfluxDB 등 외부 경보 싱크 등록"""
        self.alert_sink = sink

    # ------------------------------------------------------------------ 평가 루틴
    def _evaluate(self, key: str, breached: bool, value: float):
        rule = self.rules.get(key)
        if rule is None or not rule.cfg.enabled:
            return

        if breached:
            rule.trip += 1
            rule.recover = 0
            if rule.trip >= rule.cfg.consecutive_count and not rule.active:
                rule.active = True
                self._raise(rule, value, active=True)
        else:
            rule.recover += 1
            rule.trip = 0
            if rule.recover >= rule.cfg.recovery_count and rule.active:
                rule.active = False
                self._raise(rule, value, active=False)

    def _raise(self, rule: _RuleState, value: float, active: bool):
        state = "발생" if active else "해제"
        msg = f"[안전경보:{rule.cfg.severity}] {rule.cfg.description} {state} (value={value:.2f})"
        if active:
            self.active_alerts += 1
            self.logger.warning(msg)
        else:
            self.active_alerts = max(0, self.active_alerts - 1)
            self.logger.info(msg)
        print(msg)

        if self.alert_sink:
            try:
                self.alert_sink({
                    "alert_type": rule.key,
                    "severity": rule.cfg.severity,
                    "active": 1 if active else 0,
                    "value": float(value),
                })
            except Exception as e:
                self.logger.error(f"안전경보 전송 실패: {e}")

    # ------------------------------------------------------------------- 진입점
    def check(self, telemetry, message_id: int):
        """메시지 타입별 안전 규칙 평가"""
        try:
            if message_id == 0x16:
                # GCS/RC 중 하나라도 연결(=1)이면 정상, 둘 다 아니면 두절
                comms_ok = (telemetry.gcs_status == 1) or (telemetry.rc_status == 1)
                self._evaluate("comms_loss", breached=not comms_ok, value=0.0)

            elif message_id == 0x11:
                # GPS fix 상실
                gps_rule = self.rules["gps_fix_loss"]
                self._evaluate(
                    "gps_fix_loss",
                    breached=telemetry.gps_num_sv < gps_rule.cfg.threshold_value,
                    value=float(telemetry.gps_num_sv),
                )
                # 목표 대비 수평 편차 (cross-track 근사)
                dev = self._horizontal_deviation(telemetry)
                if dev is not None:
                    dev_rule = self.rules["target_deviation"]
                    self._evaluate(
                        "target_deviation",
                        breached=dev > dev_rule.cfg.threshold_value,
                        value=dev,
                    )
        except Exception as e:
            self.logger.error(f"안전 모니터 평가 에러: {e}")

    def _horizontal_deviation(self, telemetry) -> Optional[float]:
        """현재 위치(gps north/east dist)와 목표(target_x/y)의 수평거리(m) 근사.

        주의: 이들 필드의 정확한 의미(좌표계·기준)는 펌웨어 명세로 확정되지 않음 → 근사값.
        목표가 설정되지 않은(0,0) 경우 오경보 방지를 위해 평가하지 않는다.
        """
        try:
            tx, ty = telemetry.target_x, telemetry.target_y
            if tx == 0.0 and ty == 0.0:
                return None
            dn = telemetry.gps_north_dist - tx
            de = telemetry.gps_east_dist - ty
            return math.sqrt(dn * dn + de * de)
        except Exception:
            return None

    # ------------------------------------------- TODO: 패킷 확장/설계서 확보 후 구현
    def check_geofence(self, telemetry):
        """지오펜스 경계 이탈 판정 — 경계 좌표/설정 확보 후 구현 (미구현).

        TODO: docs/safety_and_packet_design.md 및 지오펜스 설정 확보 후.
        """
        return None

    def check_path_crosstrack(self, telemetry):
        """웨이포인트 경로 이탈 정밀(cross-track) 판정 — 경로/웨이포인트 데이터 확보 후 (미구현).

        TODO: 패킷에 목표 웨이포인트·xtrack_error 추가(펌웨어 협의) 후.
        """
        return None
