#!/usr/bin/env python3
"""
error_detection/system_monitor.py
통합 시스템 모니터
"""

import logging
from communication.error_sender import ErrorSender
from .gps_monitor import GPSMonitor
from .imu_monitor import IMUMonitor
from protocol.data_structures import FCTelemetryData
from .battery_monitor import BatteryMonitor
from .safety_monitor import SafetyMonitor
from .freeze_monitor import FreezeMonitor
from .observation_monitor import ObservationMonitor
from .route_monitor import RouteMonitor
from .vibration_monitor import VibrationMonitor
from config.error_config import ErrorType

class SystemMonitor:
    """통합 시스템 에러 모니터 (v4)

    판정 모니터 → ErrorSender.set_error(비트, 상태, source) → 송신 여부·방식은 ErrorSender 가 결정.
    """

    def __init__(self, freeze_send_to_fc=None, send_to_fc=None, route_config=None,
                 route_save_dir=None, error_config=None, detection_config=None):
        er = error_config
        auto = dict(er.auto_send) if er else {}
        if freeze_send_to_fc is not None:               # v3 호출 호환
            auto['sensor_freeze'] = bool(freeze_send_to_fc)
        self.error_sender = ErrorSender(
            send_enabled=(er.send_to_fc if er else False) if send_to_fc is None else send_to_fc,
            send_mode=er.send_mode if er else 'pulse',
            auto_send=auto,
            repeat=er.pulse_repeat if er else 3,
            normal_delay_s=(er.normal_delay_ms / 1000.0) if er else 0.1,
            same_bit_holdoff_s=er.same_bit_holdoff_s if er else 2.0)
        dc = detection_config
        self.gps_monitor = GPSMonitor(self.error_sender)
        self.imu_monitor = IMUMonitor(self.error_sender)
        self.battery_monitor = BatteryMonitor(
            self.error_sender,
            soc_critical=dc.soc_critical if dc else 15.0, soc_low=dc.soc_low if dc else 20.0,
            soc_hold_s=dc.soc_hold_s if dc else 1.0, drop_pct=dc.soc_drop_pct if dc else 20.0,
            drop_window_s=dc.soc_drop_window_s if dc else 5.0,
            soc_enabled=dc.soc_enabled if dc else True)
        self.safety_monitor = SafetyMonitor()
        # 센서 동결 (GPS·IMU·가속도) — GPS→Byte4, IMU·가속도→Byte5
        self.freeze_monitor = FreezeMonitor(self.error_sender)
        # IMU 진동(잡음) — Byte5
        self.vibration_monitor = VibrationMonitor(
            self.error_sender,
            threshold=dc.vibration_threshold if dc else 2.5,
            window_s=dc.vibration_window_s if dc else 0.5,
            hold_s=dc.vibration_hold_s if dc else 0.2,
            flight_modes=(tuple(dc.flight_modes) or None) if dc else (1,),
            enabled=dc.vibration_enabled if dc else True)
        # RC 두절 · 모터 불균형 관측 플래그 (화면 표시용, FC 전송 없음)
        self.observation_monitor = ObservationMonitor()
        # 웨이포인트 경로 이탈 — Byte9
        rc = route_config
        self.route_monitor = RouteMonitor(
            self.error_sender,
            threshold_m=rc.threshold_m if rc else 20.0,
            clear_m=rc.clear_m if rc else 15.0,
            trigger_s=rc.trigger_s if rc else 5.0,
            clear_s=rc.clear_s if rc else 2.0,
            allowed_flight_modes=(tuple(rc.flight_modes) or None) if rc else (1,),
            min_motor_pwm=rc.min_motor_pwm if rc else 1,
            min_num_sv=rc.min_num_sv if rc else 6,
            include_home=rc.include_home if rc else True,
            enabled=rc.enabled if rc else True,
            save_dir=route_save_dir,
            mode=rc.mode if rc else 'progress',
            settle_s=rc.settle_s if rc else 2.0,
            capture_m=rc.capture_m if rc else 5.0,
            jump_confirm_s=rc.jump_confirm_s if rc else 0.5,
            require_crc=rc.require_crc if rc else True)
        self.logger = logging.getLogger(__name__)

    def set_alert_sink(self, sink):
        """안전 경보 외부 싱크(InfluxDB fc_alerts) 등록"""
        for m in (self.safety_monitor, self.freeze_monitor, self.route_monitor, self.vibration_monitor):
            m.set_alert_sink(sink)

    def start(self) -> bool:
        if self.error_sender.connect():
            self.logger.info("시스템 모니터 시작")
            return True
        return False
