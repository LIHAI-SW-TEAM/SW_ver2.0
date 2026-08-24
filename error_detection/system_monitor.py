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
