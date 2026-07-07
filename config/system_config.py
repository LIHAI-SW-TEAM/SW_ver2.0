#!/usr/bin/env python3
"""
config/system_config.py
시스템 전체 설정 관리
"""

import json
import os
from dataclasses import dataclass, field
from typing import Dict, Any, Optional

@dataclass
class InfluxDBConfig:
    """InfluxDB 설정"""
    url: str = ""
    token: str = ""  # config.json 에 실제 토큰 입력 (환경변수 권장)
    org: str = "myorg"
    bucket: str = "fc-data"
    measurement: str = "fc_telemetry"
    # 클라이언트 내장 배치 write 옵션 (WriteOptions)
    batch_size: int = 500          # 배치 크기
    flush_interval: int = 1000     # 플러시 주기 (ms) — 단위: 밀리초
    jitter_interval: int = 200     # 플러시 지터 (ms)
    retry_interval: int = 5000     # 재시도 간격 (ms)
    max_retries: int = 5           # 최대 재시도 횟수
    max_retry_delay: int = 30000   # 최대 재시도 지연 (ms)
    reconnect_interval: float = 5.0  # 연결 끊김 시 재연결 시도 최소 간격 (s)
    timeout: float = 10.0          # 연결/요청 타임아웃 (s)
    enable_gzip: bool = True

@dataclass
class UARTConfig:
    """UART 통신 설정"""
    port: str = "/dev/ttyTHS1"
    baudrate: int = 115200
    timeout: float = 0.01
    bytesize: int = 8
    parity: str = "N"
    stopbits: int = 1

@dataclass
class DroneConfig:
    """드론 메타데이터"""
    id: str = "drone_001"
    location: str = "test_field"
    operator: str = "pilot_name"

@dataclass
class PerformanceConfig:
    """성능 설정"""
    stats_interval: float = 2.0
    connection_timeout: float = 5.0
    max_retry_attempts: int = 3
    circular_buffer_size: int = 8192
    worker_threads: int = 3
    influx_write_hz: float = 10.0  # InfluxDB 전송 쓰로틀 (Hz), 0 이하면 매 메시지 전송

@dataclass
class DataLoggingConfig:
    """전체 데이터 로깅(CSV/Parquet) 설정 — LSTM/Autoencoder 학습용"""
    enabled: bool = True
    directory: str = "data"
    format: str = "both"        # "csv" | "parquet" | "both"
    downsample_hz: float = 0.0  # 0 = 전부 저장(full rate)
    flush_interval_s: float = 1.0

def _default_auto_send():
    """판정별 스위치 — 기본 전부 false (주 스위치 하나만 켜서 전부 나가는 실수 방지)."""
    return {'gps': False, 'imu': False, 'battery': False, 'sensor_freeze': False,
            'vibration': False, 'route': False}


@dataclass
class ErrorReportingConfig:
    """FC 에러 회신 설정 (v4)

    send_to_fc       : 주 스위치. **기본 False** — 설정이 빠져도 FC 로 자동 송신하지 않는다.
    auto_send        : 판정별 스위치. 주 스위치와 둘 다 true 여야 그 판정이 FC 로 나간다.
                       gps · imu · battery · sensor_freeze · vibration · route
    send_mode        : pulse (에러 × repeat → normal_delay_ms 뒤 정상 × repeat) | latch (v3 상태 유지)
    수동 주입(tools/fc_error.py)·전체 해제는 스위치와 무관하게 항상 전송된다.
    """
    send_to_fc: bool = False
    auto_send: dict = field(default_factory=_default_auto_send)
    send_mode: str = "pulse"
    pulse_repeat: int = 3
    normal_delay_ms: float = 100.0
    same_bit_holdoff_s: float = 2.0
    freeze_send_to_fc: Optional[bool] = None      # v3 호환 — 있으면 auto_send.sensor_freeze 로 옮긴다
    manual_command_file: str = "fc_error_cmd.json"
    manual_poll_interval_s: float = 0.2


@dataclass
class DetectionConfig:
    """v4 신규 감지 기준 (합성 100비행으로 정함 — 실비행으로 재검증할 것)"""
    flight_modes: tuple = (1,)            # 진동·예측 판정 비행모드 (0 Manual · 1 Auto · 2 Emergency)
    vibration_enabled: bool = True
    vibration_threshold: float = 2.5      # |acc| 표준편차 m/s²
    vibration_window_s: float = 0.5
    vibration_hold_s: float = 0.2
    soc_enabled: bool = True
    soc_critical: float = 15.0            # % (FC 와 같은 기준)
    soc_low: float = 20.0
    soc_hold_s: float = 1.0
    soc_drop_pct: float = 20.0            # %p
    soc_drop_window_s: float = 5.0


@dataclass
class RouteMonitorConfig:
    """웨이포인트 경로 이탈 감지 (error_detection/route_monitor.py)

    FC 가 비행 전 0x18(MISSION_WP) 로 웨이포인트를 보내면 그 경로를 쓴다.
    FC 가 아직 보내지 못하면 mission_file(JSON) 을 폴백으로 쓴다.
    FC 송신은 error_reporting.send_to_fc + error_reporting.auto_send.route (Position_Control_Error, Byte 9).
    send_to_fc(이 섹션)는 v3 호환용 — 있으면 auto_send.route 로 옮긴다.
    """
    enabled: bool = True
    threshold_m: float = 20.0       # 경로 최단거리 이탈 기준
    clear_m: float = 15.0           # 해제 기준 (히스테리시스)
    trigger_s: float = 5.0          # 이탈 지속 시간 -> 경보 (v4: 5 s)
    clear_s: float = 2.0            # 복귀 지속 시간 -> 해제
    flight_modes: tuple = (1,)      # 판정할 비행모드 (1 = Auto 미션). 빈 목록이면 아밍만으로 판정
    min_motor_pwm: int = 1          # 아밍 판정 (mot_1)
    min_num_sv: int = 6             # GPS 위성 수 하한
    include_home: bool = True       # 홈 -> WP1 구간 포함
    mode: str = "progress"          # progress(현재 구간 추적) | nearest(전체 최단거리)
    settle_s: float = 2.0           # 미션 진입·GPS 재획득 직후 판정 유예
    capture_m: float = 5.0          # progress: 앞 구간으로 건너뛰려면 이 거리 이내로 붙어야 함
    jump_confirm_s: float = 0.5     # progress: 그 상태가 이 시간 유지돼야 건너뜀
    require_crc: bool = True        # 0x18 목록 CRC 필수 (false = list_crc 0 이면 검증 생략)
    mission_file: str = "mission.json"
    send_to_fc: Optional[bool] = None


class SystemConfig:
    """시스템 설정 관리자"""

    def __init__(self, config_file: str = "config.json"):
        self.config_file = config_file
        self.influxdb = InfluxDBConfig()
        self.uart = UARTConfig()
        self.drone = DroneConfig()
        self.performance = PerformanceConfig()
        self.data_logging = DataLoggingConfig()
        self.error_reporting = ErrorReportingConfig()
        self.route_monitor = RouteMonitorConfig()
        self.detection = DetectionConfig()

        # 설정 파일이 있으면 로드
        if os.path.exists(config_file):
            self.load_from_file(config_file)
    
    def load_from_file(self, config_file: str):
        """JSON 파일에서 설정 로드"""
        try:
            with open(config_file, 'r', encoding='utf-8') as f:
                config_data = json.load(f)
            
            # InfluxDB 설정
            if 'influxdb' in config_data:
                influx_data = config_data['influxdb']
                for key, value in influx_data.items():
                    if hasattr(self.influxdb, key):
                        setattr(self.influxdb, key, value)
            
            # UART 설정
            if 'uart' in config_data:
                uart_data = config_data['uart']
                for key, value in uart_data.items():
                    if hasattr(self.uart, key):
                        setattr(self.uart, key, value)
            
            # 드론 설정
            if 'drone' in config_data:
                drone_data = config_data['drone']
                for key, value in drone_data.items():
                    if hasattr(self.drone, key):
                        setattr(self.drone, key, value)
            
            # 성능 설정
            if 'performance' in config_data:
                perf_data = config_data['performance']
                for key, value in perf_data.items():
                    if hasattr(self.performance, key):
                        setattr(self.performance, key, value)

            # 데이터 로깅 설정
            if 'data_logging' in config_data:
                log_data = config_data['data_logging']
                for key, value in log_data.items():
                    if hasattr(self.data_logging, key):
                        setattr(self.data_logging, key, value)

            # FC 에러 회신 설정
            if 'error_reporting' in config_data:
                er_data = config_data['error_reporting']
                for key, value in er_data.items():
                    if key == 'auto_send' and isinstance(value, dict):
                        self.error_reporting.auto_send.update({k: bool(v) for k, v in value.items()})
                    elif hasattr(self.error_reporting, key) and not key.startswith('_'):
                        setattr(self.error_reporting, key, value)
                if self.error_reporting.freeze_send_to_fc is not None:      # v3 호환
                    self.error_reporting.auto_send['sensor_freeze'] = bool(self.error_reporting.freeze_send_to_fc)

            # v4 감지 기준
            for key, value in (config_data.get('detection') or {}).items():
                if hasattr(self.detection, key) and not key.startswith('_'):
                    if key == 'flight_modes':
                        value = (int(value),) if isinstance(value, (int, float)) else tuple(int(v) for v in value)
                    setattr(self.detection, key, value)

            # 경로 이탈 감지 설정 (키 하나가 잘못돼도 나머지는 적용한다)
            for key, value in (config_data.get('route_monitor') or {}).items():
                if not hasattr(self.route_monitor, key):
                    continue
                try:
                    if key == 'flight_modes':
                        if isinstance(value, (int, float)):
                            value = (int(value),)
                        value = tuple(int(v) for v in value) if value else ()
                    setattr(self.route_monitor, key, value)
                except Exception as e:
                    print(f"설정 route_monitor.{key}={value!r} 무시: {e}")
            if self.route_monitor.send_to_fc is not None:                   # v3 호환
                self.error_reporting.auto_send['route'] = bool(self.route_monitor.send_to_fc)


        except Exception as e:
            print(f"설정 파일 로드 실패: {e}")
    
    def save_to_file(self, config_file: str = None):
        """설정을 JSON 파일로 저장"""
        if config_file is None:
            config_file = self.config_file
        
        config_data = {
            'influxdb': self.influxdb.__dict__,
            'uart': self.uart.__dict__,
            'drone': self.drone.__dict__,
            'performance': self.performance.__dict__,
            'data_logging': self.data_logging.__dict__,
            'error_reporting': self.error_reporting.__dict__,
            'detection': {**self.detection.__dict__, 'flight_modes': list(self.detection.flight_modes)},
            'route_monitor': {**self.route_monitor.__dict__,
                              'flight_modes': list(self.route_monitor.flight_modes)},
        }
        
        try:
            with open(config_file, 'w', encoding='utf-8') as f:
                json.dump(config_data, f, indent=4, ensure_ascii=False)
        except Exception as e:
            print(f"설정 파일 저장 실패: {e}")

# 전역 설정 인스턴스
system_config = SystemConfig()
