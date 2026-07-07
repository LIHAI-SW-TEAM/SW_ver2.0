#!/usr/bin/env python3
"""
config/error_config.py
24S 배터리 시스템용 에러 설정 수정
"""

from dataclasses import dataclass
from typing import Dict, Optional
from enum import Enum

class ErrorType(Enum):
    """에러 타입 정의"""
    GPS_ERROR = "gps_error"
    IMU_ERROR = "imu_error"
    BATTERY_LOW_ERROR = "battery_low_error"        # 배터리 저전압 (기존)
    BATTERY_CRITICAL_ERROR = "battery_critical_error"  # 배터리 위험 (추가)
    RC_ERROR = "rc_error"
    BAROMETER_ERROR = "barometer_error"
    ANGLE_CONTROL_ERROR = "angle_control_error"
    POSITION_CONTROL_ERROR = "position_control_error"
    MOTOR_ERROR = "motor_error"
    COMMUNICATION_ERROR = "communication_error"

@dataclass
class ErrorThreshold:
    """에러 임계값 설정"""
    error_type: ErrorType
    threshold_value: float
    consecutive_count: int          # 연속 몇 번 발생 시 에러
    recovery_count: int            # 연속 몇 번 정상 시 복구
    enabled: bool = True           # 에러 감지 활성화 여부
    description: str = ""          # 설명
    severity: str = "WARNING"      # INFO, WARNING, ERROR, CRITICAL

# 24S 배터리 에러 임계값 설정
ERROR_THRESHOLDS = {
    # GPS 에러 (기존)
    ErrorType.GPS_ERROR: ErrorThreshold(
        error_type=ErrorType.GPS_ERROR,
        threshold_value=6.0,           # 위성 수 6개 미만
        consecutive_count=10,          # 10회 연속 (1초)
        recovery_count=5,              # 5회 연속 정상
        enabled=True,
        description="GPS 위성 수 부족",
        severity="ERROR"
    ),

    # IMU 에러
    #
    # ⚠ 단위 정정 (2026-08-11, 운영 InfluxDB 실측 15,419 샘플)
    #
    #   field_definitions.py 는 acc_* 를 'g' 로 선언하지만 **실기는 m/s² 다.**
    #     정지 상태 acc_x=+0.001  acc_y=+0.001  acc_z=-9.824  ->  |acc| = 9.824
    #
    #   기존 임계값 3.0 은 "3g" 의도였는데, 실제 단위가 m/s² 이므로
    #   **정지 상태(9.82)에서도 초과해 IMU_ERROR 가 영구 발생**했다.
    #   실측에서 error_imu_anomaly 가 상시 1 로 확인되었다.
    #   send_to_fc=true 였다면 FC 가 계속 현위치 착륙에 들어갔을 것이다.
    #
    #   3g 를 m/s² 로 환산: 3 × 9.80665 = 29.42
    ErrorType.IMU_ERROR: ErrorThreshold(
        error_type=ErrorType.IMU_ERROR,
        threshold_value=29.42,         # 가속도 크기 3g 초과 (= 29.42 m/s²)
        consecutive_count=5,           # 5회 연속 (50ms)
        recovery_count=3,              # 3회 연속 정상
        enabled=True,
        description="IMU 가속도 이상 (|acc| > 3g = 29.42 m/s²)",
        severity="WARNING"
    ),

    # 배터리 저전압 경고 (20% SOC)
    ErrorType.BATTERY_LOW_ERROR: ErrorThreshold(
        error_type=ErrorType.BATTERY_LOW_ERROR,
        threshold_value=79.2,          # 79.2V 미만 (20% SOC, 3.3V/cell)
        consecutive_count=5,           # 5회 연속 (0.5초)
        recovery_count=3,              # 3회 연속 정상
        enabled=True,
        description="배터리 저전압 - 복귀 권장 (20% SOC)",
        severity="WARNING"
    ),

    # 배터리 위험 전압 (10% SOC)
    ErrorType.BATTERY_CRITICAL_ERROR: ErrorThreshold(
        error_type=ErrorType.BATTERY_CRITICAL_ERROR,
        threshold_value=76.8,          # 76.8V 미만 (10% SOC, 3.2V/cell)
        consecutive_count=3,           # 3회 연속 (0.3초)
        recovery_count=5,              # 5회 연속 정상 (복구 어려움)
        enabled=True,
        description="배터리 위험 전압 - 긴급 착륙 필요 (10% SOC)",
        severity="CRITICAL"
    ),

    # RC 에러
    ErrorType.RC_ERROR: ErrorThreshold(
        error_type=ErrorType.RC_ERROR,
        threshold_value=0.0,           # RC 상태 0 (끊어짐)
        consecutive_count=20,          # 20회 연속 (200ms)
        recovery_count=5,              # 5회 연속 정상
        enabled=False,                 # 추후 활성화
        description="RC 통신 두절",
        severity="ERROR"
    ),

    # 모터 에러
    ErrorType.MOTOR_ERROR: ErrorThreshold(
        error_type=ErrorType.MOTOR_ERROR,
        threshold_value=100.0,         # PWM 차이 100µs 이상
        consecutive_count=10,          # 10회 연속
        recovery_count=5,              # 5회 연속 정상
        enabled=False,                 # 추후 활성화
        description="모터 출력 불균형",
        severity="WARNING"
    ),

    # 센서 스트림 동결 (freeze_monitor.py) — HILS 데이터로 실측 검증한 규칙
    #
    # 정상 비행에서는 노이즈 때문에 값이 매 샘플 미세하게 바뀐다. 여러 신호가
    # 소수점까지 완전히 동일한 채 일정 시간 지속되면 센서가 먹통이 된 것이다.
    #
    # HILS 측정 (정상 6비행 + 고장 13비행, 100Hz, 게이팅 적용):
    #   임계 100ms -> 정상 오탐 2/6, 검출 지연 0.09s
    #   임계 200ms -> 정상 오탐 0/6, 검출 지연 0.19s   <- 채택
    #   임계 340ms -> 정상 오탐 0/6, 검출 지연 0.33s
    # GPS 상실은 이 규칙으로 지연 0.00초에 잡힌다 (FC 자체 검출은 1.00초).
    #
    # BAROMETER_ERROR 에 배선한 이유:
    #   ① 이 플래그는 현재 어떤 모니터도 소유하지 않는다 (단일 생산자 = 충돌 없음).
    #   ② HILS 라벨에서 SENSOR_FREEZE 는 barometer_error 와 항상 동시 발생한다.
    #   ③ FC 페일세이프는 기압계를 감시하지 않는다 (HILS README §4).
    # IMU_ERROR 에 배선하면 imu_monitor 와 비트를 공유해 플래핑이 발생한다
    # (docs/anomaly_ai_data_contract.md §4).
    ErrorType.BAROMETER_ERROR: ErrorThreshold(
        error_type=ErrorType.BAROMETER_ERROR,
        threshold_value=0.20,          # 동결 지속 시간[초]
        consecutive_count=1,           # 지속시간으로 판정하므로 미사용
        recovery_count=1,              # 동일
        enabled=True,
        description="센서 스트림 동결 (값 무변화)",
        severity="CRITICAL"
    )
}

class ErrorSendConfig:
    """에러 전송 프로토콜 설정"""

    # 에러 전송 헤더
    ERROR_HEADER1 = 0x47  # 'G'
    ERROR_HEADER2 = 0x53  # 'S'
    ERROR_MSG_TYPE = 0x10  # 에러 메시지 타입

    # 에러 전송 주기
    ERROR_SEND_INTERVAL = 0.1  # 100ms마다 전송

    # 상태 전환 시 반복 전송 횟수 (래치형 FC — 특히 0 패킷 유실 방지)
    ERROR_SEND_REPEAT = 3

    # 에러 메시지 크기
    ERROR_MESSAGE_SIZE = 20  # 20바이트 고정

    # 에러 플래그 바이트 위치 (FC 스펙 일치: 배터리 단일 플래그 = byte 3)
    # BATTERY_LOW/CRITICAL 둘 다 byte 3에 매핑 → _create_error_message에서 OR 통합
    ERROR_FLAG_POSITIONS = {
        ErrorType.BATTERY_LOW_ERROR: 3,        # Bat_Error (저전압)
        ErrorType.BATTERY_CRITICAL_ERROR: 3,   # Bat_Error (위험) — 저전압과 OR 통합
        ErrorType.GPS_ERROR: 4,                # GPS_Error
        ErrorType.IMU_ERROR: 5,                # IMU_Error
        ErrorType.BAROMETER_ERROR: 6,          # Barometer_Error
        ErrorType.RC_ERROR: 7,                 # RC_Error
        ErrorType.ANGLE_CONTROL_ERROR: 8,      # Angle_Control_Error
        ErrorType.POSITION_CONTROL_ERROR: 9    # Position_Control_Error
    }

# ----- 안전 모니터링 (경로/통신/위치 기반 경보) -----
@dataclass
class SafetyRuleConfig:
    """안전 규칙 설정 (규칙 엔진 + 히스테리시스)"""
    threshold_value: float
    consecutive_count: int      # 연속 위반 횟수 → 경보 발생
    recovery_count: int         # 연속 정상 횟수 → 경보 해제
    enabled: bool = True
    severity: str = "WARNING"   # INFO, WARNING, ERROR, CRITICAL
    description: str = ""

# 현재 패킷으로 구현 가능한 규칙만 정의. 지오펜스/정밀 경로이탈은 패킷 확장 후.
SAFETY_RULES = {
    # GCS/RC 모두 두절 (0x16 필요)
    "comms_loss": SafetyRuleConfig(0.0, 20, 5, True, "ERROR", "GCS/RC 통신 두절"),
    # 목표 대비 수평 편차(m) 초과 — cross-track 근사 (0x11 + 0x14)
    "target_deviation": SafetyRuleConfig(50.0, 10, 5, True, "WARNING", "목표 대비 수평 편차 초과(m)"),
    # GPS fix 상실 (위성 수 부족)
    "gps_fix_loss": SafetyRuleConfig(6.0, 10, 5, True, "ERROR", "GPS 위성 수 부족"),
}

# 안전 경보를 기록할 InfluxDB measurement
ALERT_MEASUREMENT = "fc_alerts"


# 24S 배터리 전압 상수
class BatteryVoltageConstants:
    """24S 배터리 전압 상수"""
    
    # 셀 개수
    CELL_COUNT = 24
    
    # 셀당 전압 (V)
    CELL_VOLTAGE_MAX = 4.2      # 만충전
    CELL_VOLTAGE_NOMINAL = 3.7  # 공칭 전압
    CELL_VOLTAGE_SAFE = 3.3     # 안전 하한
    CELL_VOLTAGE_WARNING = 3.5  # 경고 시작
    CELL_VOLTAGE_CRITICAL = 3.2 # 위험 전압
    CELL_VOLTAGE_CUTOFF = 3.0   # 강제 차단
    
    # 총 전압 (V)
    PACK_VOLTAGE_MAX = CELL_VOLTAGE_MAX * CELL_COUNT        # 100.8V
    PACK_VOLTAGE_NOMINAL = CELL_VOLTAGE_NOMINAL * CELL_COUNT # 88.8V
    PACK_VOLTAGE_SAFE = CELL_VOLTAGE_SAFE * CELL_COUNT      # 79.2V (20% SOC)
    PACK_VOLTAGE_WARNING = CELL_VOLTAGE_WARNING * CELL_COUNT # 84.0V (40% SOC)
    PACK_VOLTAGE_CRITICAL = CELL_VOLTAGE_CRITICAL * CELL_COUNT # 76.8V (10% SOC)
    PACK_VOLTAGE_CUTOFF = CELL_VOLTAGE_CUTOFF * CELL_COUNT  # 72.0V (5% SOC)
    
    # SOC 추정 (%)
    @staticmethod
    def voltage_to_soc(voltage: float) -> float:
        """전압을 SOC(%)로 변환 (근사치)"""
        if voltage >= BatteryVoltageConstants.PACK_VOLTAGE_MAX:
            return 100.0
        elif voltage >= BatteryVoltageConstants.PACK_VOLTAGE_WARNING:  # 84V
            return 40.0 + (voltage - 84.0) / (100.8 - 84.0) * 60.0
        elif voltage >= BatteryVoltageConstants.PACK_VOLTAGE_SAFE:     # 79.2V
            return 20.0 + (voltage - 79.2) / (84.0 - 79.2) * 20.0
        elif voltage >= BatteryVoltageConstants.PACK_VOLTAGE_CRITICAL: # 76.8V
            return 10.0 + (voltage - 76.8) / (79.2 - 76.8) * 10.0
        elif voltage >= BatteryVoltageConstants.PACK_VOLTAGE_CUTOFF:   # 72.0V
            return 5.0 + (voltage - 72.0) / (76.8 - 72.0) * 5.0
        else:
            return 0.0
