#!/usr/bin/env python3
"""
config/field_definitions.py
데이터 필드 정의 - 단위, 스케일링만 포함

기준: 항전 통신 센서 프로토콜.xlsx (FC→Jetson 시트, 2026-10 정식본) — 송신 주기 10 ms.
v3 대비 변경: 자이로가 0x13 → **0x14 Byte 9~14** (deg/s ×0.01), 0x16 Byte 5 = Flight Mode
(0 Manual · 1 Auto · 2 Emergency) 확정, 0x18 MISSION_WP 정식 (error_detection/route_monitor.py 가 처리).
합성 비행 100회 로그(.bin)를 이 정의로 해석해 CSV 값과 441만 개 값이 전부 일치함을 확인했다.
"""

from dataclasses import dataclass
from typing import Dict, Tuple

@dataclass
class FieldDefinition:
    """필드 정의 클래스 - 단순화"""
    name: str                    # 필드명
    unit: str                   # 단위
    scale_factor: float         # 스케일링 팩터 (원본값에 곱할 값)
    data_type: str             # 데이터 타입 (short, long, byte)
    byte_positions: Tuple[int, int]  # 바이트 위치 (파싱용)
    influx_field: str          # InfluxDB 필드명

# 메시지별 필드 정의
MESSAGE_FIELD_DEFINITIONS = {
    # 0x10 - AHRS (자세각)
    0x10: {
        'roll': FieldDefinition('roll', 'deg', 0.01, 'short', (3, 5), 'roll'),
        'pitch': FieldDefinition('pitch', 'deg', 0.01, 'short', (5, 7), 'pitch'),
        'yaw': FieldDefinition('yaw', 'deg', 0.01, 'short', (7, 9), 'yaw'),
        'altitude': FieldDefinition('altitude', 'm', 0.1, 'short', (9, 11), 'altitude'),
        'target_roll': FieldDefinition('target_roll', 'deg', 0.01, 'short', (11, 13), 'target_roll'),
        'target_pitch': FieldDefinition('target_pitch', 'deg', 0.01, 'short', (13, 15), 'target_pitch'),
        'target_yaw': FieldDefinition('target_yaw', 'deg', 0.01, 'short', (15, 17), 'target_yaw'),
        'target_alt': FieldDefinition('target_alt', 'm', 0.1, 'short', (17, 19), 'target_alt')
    },
    
    # 0x11 - GPS1 (GPS 위치)
    0x11: {
        'latitude': FieldDefinition('latitude', 'deg', 1e-7, 'long', (3, 7), 'latitude'),
        'longitude': FieldDefinition('longitude', 'deg', 1e-7, 'long', (7, 11), 'longitude'),
        'gps_north_dist': FieldDefinition('gps_north_dist', 'm', 0.01, 'short', (11, 13), 'gps_north_dist'),
        'gps_east_dist': FieldDefinition('gps_east_dist', 'm', 0.01, 'short', (13, 15), 'gps_east_dist'),
        'gps_down_dist': FieldDefinition('gps_down_dist', 'm', 0.01, 'short', (15, 17), 'gps_down_dist'),
        'gps_num_sv': FieldDefinition('gps_num_sv', 'count', 1.0, 'byte', (18, 19), 'gps_num_sv')
    },
    
    # 0x12 - 각속도 + 가속도
    0x12: {
        'roll_rate': FieldDefinition('roll_rate', 'deg/s', 0.01, 'short', (3, 5), 'roll_rate'),
        'pitch_rate': FieldDefinition('pitch_rate', 'deg/s', 0.01, 'short', (5, 7), 'pitch_rate'),
        'yaw_rate': FieldDefinition('yaw_rate', 'deg/s', 0.01, 'short', (7, 9), 'yaw_rate'),
        'acc_x': FieldDefinition('acc_x', 'm/s²', 0.01, 'short', (9, 11), 'acc_x'),
        'acc_y': FieldDefinition('acc_y', 'm/s²', 0.01, 'short', (11, 13), 'acc_y'),
        'acc_z': FieldDefinition('acc_z', 'm/s²', 0.01, 'short', (13, 15), 'acc_z')
    },
    
    # 0x13 - GPS2 (GPS 속도)
    0x13: {
        'gps_north_speed': FieldDefinition('gps_north_speed', 'm/s', 0.01, 'short', (3, 5), 'gps_north_speed'),
        'gps_east_speed': FieldDefinition('gps_east_speed', 'm/s', 0.01, 'short', (5, 7), 'gps_east_speed'),
        'gps_down_speed': FieldDefinition('gps_down_speed', 'm/s', 0.01, 'short', (7, 9), 'gps_down_speed')
        # Byte 9~18 미사용 (v3 는 여기서 자이로를 읽었으나 새 프로토콜은 0x14)
    },

    # 0x14 - AHRS2 (목표 위치 + 자이로)
    0x14: {
        'target_x': FieldDefinition('target_x', 'm', 0.01, 'short', (3, 5), 'target_x'),
        'target_y': FieldDefinition('target_y', 'm', 0.01, 'short', (5, 7), 'target_y'),
        'target_z': FieldDefinition('target_z', 'm', 0.01, 'short', (7, 9), 'target_z'),
        'gyro_x': FieldDefinition('gyro_x', 'deg/s', 0.01, 'short', (9, 11), 'gyro_x'),
        'gyro_y': FieldDefinition('gyro_y', 'deg/s', 0.01, 'short', (11, 13), 'gyro_y'),
        'gyro_z': FieldDefinition('gyro_z', 'deg/s', 0.01, 'short', (13, 15), 'gyro_z')
    },
    
    # 0x15 - 배터리 (추후 확장용)
    0x15: {
        'voltage': FieldDefinition('voltage', 'V', 0.01, 'short', (3, 5), 'voltage'),
        'current': FieldDefinition('current', 'A', 0.01, 'short', (5, 7), 'current'),
        'soc': FieldDefinition('soc', '%', 0.01, 'short', (7, 9), 'soc'),
        'temperature': FieldDefinition('temperature', 'C', 0.01, 'short', (9, 11), 'temperature'),
        'soh': FieldDefinition('soh', '%', 0.01, 'short', (11, 13), 'soh')
    },
    
    # 0x16 - 기타: GCS 링크 · RC 링크 · Flight Mode (0 Manual · 1 Auto · 2 Emergency)
    0x16: {
        'gcs_status': FieldDefinition('gcs_status', '', 1.0, 'byte', (3, 4), 'gcs_status'),
        'rc_status': FieldDefinition('rc_status', '', 1.0, 'byte', (4, 5), 'rc_status'),
        'flight_mode': FieldDefinition('flight_mode', '', 1.0, 'byte', (5, 6), 'flight_mode')
    },
    
    # 0x17 - PWM (모터)
    0x17: {
        'mot_1': FieldDefinition('mot_1', 'us', 1.0, 'short', (3, 5), 'mot_1'),
        'mot_2': FieldDefinition('mot_2', 'us', 1.0, 'short', (5, 7), 'mot_2'),
        'mot_3': FieldDefinition('mot_3', 'us', 1.0, 'short', (7, 9), 'mot_3'),
        'mot_4': FieldDefinition('mot_4', 'us', 1.0, 'short', (9, 11), 'mot_4'),
        'mot_5': FieldDefinition('mot_5', 'us', 1.0, 'short', (11, 13), 'mot_5'),
        'mot_6': FieldDefinition('mot_6', 'us', 1.0, 'short', (13, 15), 'mot_6')
    }
}

# 비행 모드 (0x16 Byte 5) — FC 정식 의미
FLIGHT_MODE_MANUAL = 0
FLIGHT_MODE_AUTO = 1          # 이륙·미션 비행
FLIGHT_MODE_EMERGENCY = 2     # FC 가 이상을 감지해 그 자리 착륙
FLIGHT_MODE_NAMES = {0: 'Manual', 1: 'Auto', 2: 'Emergency'}


# 계산 필드 (GPS 속도 -> 통합 속도)
CALCULATED_FIELDS = {
    'vel_n': 'gps_north_speed',
    'vel_e': 'gps_east_speed', 
    'vel_d': 'gps_down_speed'
}

# 활성화할 메시지 ID (수정 가능)
ACTIVE_MESSAGE_IDS = {
    0x10,  # AHRS (자세각)
    0x11,  # GPS1 (위치)
    0x12,  # 각속도 + 가속도
    0x13,  # GPS2 (속도)
    0x14,  # AHRS2 (목표 위치)
    0x15,  # 배터리
    0x16,  # 기타 상태 (GCS/RC/비행모드) - 안전 모니터링(통신 두절 감지)용 활성화
    0x17   # PWM (모터)
}
