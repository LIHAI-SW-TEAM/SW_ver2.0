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

    def stop(self):
        self.error_sender.shutdown()          # 진행 중 펄스만 마무리 (무조건 해제 패킷 송신 안 함)
        self.error_sender.disconnect()
        self.logger.info("시스템 모니터 중지")

    def check_all_systems(self, telemetry: FCTelemetryData, message_id: int, now=None):
        """메시지 1건마다 호출. now 를 주면(재생·시험) 모든 판정이 그 시각을 쓴다."""
        try:
            if message_id == 0x11:
                self.gps_monitor.check_gps_status(telemetry.gps_num_sv, now=now)
            elif message_id == 0x12:
                self.imu_monitor.check_imu_status(telemetry.acc_x, telemetry.acc_y,
                                                  telemetry.acc_z, now=now)
            elif message_id == 0x15:
                self.battery_monitor.check_battery_status(telemetry.voltage, telemetry.current,
                                                          telemetry.soc, now=now)
            self.safety_monitor.check(telemetry, message_id)
            self.freeze_monitor.check(telemetry, message_id, now=now)
            self.vibration_monitor.check(telemetry, message_id, now=now)
            self.observation_monitor.check(telemetry, message_id)
            self.route_monitor.check(telemetry, message_id, now=now)
            # 예약된 정상 패킷(100 ms 뒤)·실패 재전송
            self.error_sender.tick(now)
        except Exception as e:
            self.logger.error(f"시스템 체크 에러: {e}")

    # ------------------------------------------------------------------
    # 대시보드용 error_* 필드
    # ------------------------------------------------------------------
    #
    # Grafana 대시보드가 fc_telemetry 의 error_* 필드를 쿼리한다
    # (System Error History 패널은 /^error_/ 정규식). 지금까지 이 필드들은
    # test/mock_fc_data.py 에만 있어서 실운용에서 빈 패널이었다.
    #
    # 여기서 룰 모니터의 현재 판정을 그 이름으로 노출한다.
    # bool 은 batch_writer._to_line_protocol 이 스킵하므로 반드시 int 로 낸다.
    ERROR_FIELD_NAMES = {
        ErrorType.GPS_ERROR:              'error_gps_weak',
        ErrorType.IMU_ERROR:              'error_imu_anomaly',
        ErrorType.BATTERY_LOW_ERROR:      'error_battery_low',
        ErrorType.BATTERY_CRITICAL_ERROR: 'error_battery_critical',
        ErrorType.BAROMETER_ERROR:        'error_barometer',
        ErrorType.RC_ERROR:               'error_rc_failsafe',
        ErrorType.ANGLE_CONTROL_ERROR:    'error_angle_control',
        ErrorType.POSITION_CONTROL_ERROR: 'error_position_control',
    }

    def get_status_fields(self):
        """판정 보조값 (error_ 접두어 없음): IMU 진동 표준편차 · SOC · 송신 대기."""
        return {
            'vib_acc_sd': float(round(self.vibration_monitor.sd, 3)),
            'fc_tx_pending': int(self.error_sender.pending()),
        }

    def get_route_fields(self):
        """경로 추종 상태값: route_xtrack_m · route_gate · route_wp_count · route_segment."""
        try:
            return self.route_monitor.get_status_fields()
        except Exception as e:
            self.logger.error(f"경로 필드 수집 실패: {e}")
            return {}

    def get_error_fields(self):
        """현재 에러 상태를 error_* int 필드 dict 로 반환."""
        fields = {}
        try:
            for etype, name in self.ERROR_FIELD_NAMES.items():
                fields[name] = int(self.error_sender.effective_flag(etype))   # 자동 OR 수동
            # 관측 전용(FC 미전송) 플래그
            fields.update(self.observation_monitor.get_fields())
            # 경로 이탈 플래그 (추종 상태값은 get_route_fields)
            fields.update(self.route_monitor.get_error_fields())
            # 배터리 필드 미수신 — 0V 를 방전으로 오판하지 않도록 판정을 보류한 상태.
            # FC 로는 보내지 않고 화면에만 드러낸다.
            fields['error_battery_nodata'] = int(bool(
                getattr(self.battery_monitor, 'no_data', False)))
            # FC 회신이 '차단된' 상태를 1 로 낸다.
            #
            # enabled 를 그대로 내면 정상 운용에서 상시 1 이 되어,
            # Grafana 의 /^error_/ 패널에서 "에러가 계속 켜져 있다"로 오해된다.
            # 다른 error_* 와 의미를 맞춰 1 = 주의해야 할 상태로 뒤집는다.
            # (자동 전송을 막아둔 채 실비행하는 것을 잊지 않도록 드러내는 목적)
            fields['error_fc_send_disabled'] = int(not self.error_sender.send_enabled)
            # v4 판정별 상태
            groups = set(self.freeze_monitor.active_groups)
            fields['error_sensor_freeze'] = int(bool(groups))
            fields['error_acc_dropout'] = int('ACC' in groups)
            fields['error_vibration'] = int(self.vibration_monitor.active)
            fields.update(self.battery_monitor.get_fields())
        except Exception as e:
            self.logger.error(f"에러 필드 수집 실패: {e}")
        return fields
