#!/usr/bin/env python3
"""
protocol/data_structures.py
데이터 구조체 정의
"""

from dataclasses import dataclass, field
from typing import Dict, Optional
import time

@dataclass
class FCTelemetryData:
    """FC 텔레메트리 통합 데이터"""
    
    # 0x10 - AHRS (자세각)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    altitude: float = 0.0
    target_roll: float = 0.0
    target_pitch: float = 0.0
    target_yaw: float = 0.0
    target_alt: float = 0.0
    
    # 0x11 - GPS1 (위치)
    latitude: float = 0.0
    longitude: float = 0.0
    gps_north_dist: float = 0.0
    gps_east_dist: float = 0.0
    gps_down_dist: float = 0.0
    gps_num_sv: int = 0
    
    # 0x12 - 각속도 + 가속도
    roll_rate: float = 0.0
    pitch_rate: float = 0.0
    yaw_rate: float = 0.0
    acc_x: float = 0.0
    acc_y: float = 0.0
    acc_z: float = 0.0
    
    # 0x13 - GPS2 (속도)
    gps_north_speed: float = 0.0
    gps_east_speed: float = 0.0
    gps_down_speed: float = 0.0

    # 0x14 - AHRS2 (목표 위치 + 자이로 deg/s)
    target_x: float = 0.0
    target_y: float = 0.0
    target_z: float = 0.0
    gyro_x: float = 0.0
    gyro_y: float = 0.0
    gyro_z: float = 0.0
    
    # 0x15 - 배터리 (추후 확장)
    voltage: float = 0.0
    current: float = 0.0
    soc: float = 0.0
    temperature: float = 0.0
    soh: float = 0.0
    
    # 0x16 - 상태 (추후 확장)
    gcs_status: int = 0
    rc_status: int = 0
    flight_mode: int = 0
    
    # 0x17 - PWM (모터)
    mot_1: int = 0
    mot_2: int = 0
    mot_3: int = 0
    mot_4: int = 0
    mot_5: int = 0
    mot_6: int = 0
    
    # 계산 필드 (GPS 속도 기반)
    vel_n: float = 0.0
    vel_e: float = 0.0
    vel_d: float = 0.0
    
    # 메타데이터
    timestamp: float = field(default_factory=time.time)
    message_count: Dict[int, int] = field(default_factory=dict)
    
    def update_calculated_fields(self):
        """계산 필드 업데이트"""
        self.vel_n = self.gps_north_speed
        self.vel_e = self.gps_east_speed
        self.vel_d = self.gps_down_speed
        self.timestamp = time.time()
    
    def to_influx_dict(self, drone_id: str, location: str) -> Dict:
        """InfluxDB용 딕셔너리 변환"""
        fields = {}
        
        # 모든 float, int 필드를 포함
        for field_name, field_value in self.__dict__.items():
            if isinstance(field_value, (int, float)) and field_name != 'timestamp':
                fields[field_name] = field_value
        
        return {
            'measurement': 'fc_telemetry',
            'tags': {
                'drone_id': drone_id,
                'location': location
            },
            'fields': fields,
            'time': int(self.timestamp * 1e9)  # 나노초 변환
        }

@dataclass
class PerformanceStats:
    """성능 통계"""
    total_received: int = 0
    total_processed: int = 0
    checksum_errors: int = 0
    parse_errors: int = 0
    message_counts: Dict[int, int] = field(default_factory=dict)
    data_rate: float = 0.0
    last_update: float = field(default_factory=time.time)
    
    def update_rate(self):
        """데이터 레이트 업데이트"""
        current_time = time.time()
        elapsed = current_time - self.last_update
        if elapsed > 0:
            self.data_rate = self.total_received / elapsed
        self.last_update = current_time