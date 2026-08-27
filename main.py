#!/usr/bin/env python3
"""
main.py
FC 텔레메트리 시스템 메인
"""

import os
import sys
import json
import signal
import time
import logging
import threading
from communication.receiver import FCReceiver
from influx_writer.batch_writer import BatchWriter
from error_detection.system_monitor import SystemMonitor
from monitoring.display_monitor import DisplayMonitor
from data_logger.data_logger import DataLogger
from prediction.forecast_engine import ForecastEngine
from communication.manual_error_command import ManualErrorCommand
from config.system_config import system_config
#from test.mock_fc_data import MockFCReceiver

class FCTelemetrySystem:
    """FC 텔레메트리 시스템"""

    def __init__(self):
        #self.fc_receiver = MockFCReceiver()
        self.fc_receiver = FCReceiver()
        self.batch_writer = BatchWriter()
        # FC 에러 회신 — config.json error_reporting
        #   send_to_fc (주 스위치, 기본 false) + auto_send.<판정> 이 둘 다 true 여야 그 판정이 FC 로 나간다.
        #   send_mode = pulse: 에러 ×3 → 100 ms → 정상 ×3 (communication/error_sender.py)
        here = os.path.dirname(os.path.abspath(__file__))
        self.system_monitor = SystemMonitor(
            error_config=system_config.error_reporting,
            detection_config=system_config.detection,
            route_config=system_config.route_monitor,
            route_save_dir=os.path.join(here, 'logs'))
        # FC 로 실제 보낸 패킷 → InfluxDB fc_error_tx (Grafana "FC 송신 이력")
        self.system_monitor.error_sender.set_tx_sink(self._write_error_tx)

        # 웨이포인트: FC 0x18 수신 -> 경로 이탈 모니터. 미션 파일은 폴백.
        route = self.system_monitor.route_monitor
        self.fc_receiver.add_raw_handler(0x18, route.on_mission_frame)
        self._mission_path = os.path.join(here, system_config.route_monitor.mission_file)
        self.display_monitor = DisplayMonitor()
        self.data_logger = DataLogger()

        # 수동 에러 주입 — 명령 파일 감시 (communication/manual_error_command.py)
        self._cmd_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            system_config.error_reporting.manual_command_file)
        self.manual_cmd = ManualErrorCommand(
            self.system_monitor.error_sender,
            self._cmd_path,
            system_config.error_reporting.manual_poll_interval_s)

        self.running = False
        self.logger = self._setup_logging()

        # InfluxDB 전송 쓰로틀 상태
        hz = system_config.performance.influx_write_hz
        self._influx_min_interval = (1.0 / hz) if hz and hz > 0 else 0.0
        self._last_influx_write = 0.0

        # 예측 엔진 — 모델 파일이 없으면 자동 비활성(기존 동작 유지)
        model_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                  'config', 'forecast_model.json')
        self.forecast_engine = ForecastEngine(model_path, write_hz=(hz or 10.0),
                                              allowed_flight_modes=system_config.detection.flight_modes)
        self.forecast_engine.set_write_sink(self._write_forecast)

        # 계획 경로(웨이포인트) → InfluxDB fc_route_plan (Grafana 지도). 바뀌면 즉시, 이후 10 s 마다 재기록
        # (InfluxDB 가 늦게 연결되거나 대시보드 시간 범위가 짧아도 지도에 경로가 보이도록)
        self._plan_written_version = -1
        self._plan_written_at = 0.0
        self.PLAN_REWRITE_S = 10.0

        # 신호 핸들러 등록
        signal.signal(signal.SIGINT, self._signal_handler)
    
    def _setup_logging(self):
        """로깅 설정"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(name)s - %(levelname)s - %(message)s',
            handlers=[
                logging.StreamHandler(),
                logging.FileHandler('logs/fc_telemetry.log')
            ]
        )
        return logging.getLogger(__name__)
    
    def _signal_handler(self, signum, frame):
        """시그널 핸들러"""
        self.logger.info("종료 신호 받음")
        self.stop()
        sys.exit(0)
    
    def _log_fc_mode(self):
        """FC 회신 설정을 시작 시 눈에 띄게 남긴다(켜진 채 벤치 시험·꺼진 채 실비행 방지)."""
        er = system_config.error_reporting
        es = self.system_monitor.error_sender
        bar = "=" * 66
        log = self.logger.info if er.send_to_fc else self.logger.warning
        log(bar)
        log(f"FC 에러 자동 송신: {'[활성]' if er.send_to_fc else '[차단] — 감지·로그·Grafana 만 동작'}"
            f" · 방식 {es.send_mode}"
            + (f" (에러 ×{es.repeat} → {es.normal_delay_s * 1000:.0f} ms → 정상 ×{es.repeat})"
               if es.send_mode == 'pulse' else ''))
        names = {'gps': 'GPS(Byte4)', 'imu': 'IMU 가속도(Byte5)', 'battery': '배터리 전압·SOC(Byte3)',
                 'sensor_freeze': '센서 동결(GPS→Byte4, IMU→Byte5)', 'vibration': 'IMU 진동(Byte5)',
                 'route': '경로 이탈(Byte9)'}
        for k, label in names.items():
            on = es.allowed(k)
            log(f"  {'●' if on else '○'} {label:28s} {'송신' if on else '차단'}"
                + ('' if er.send_to_fc else f"  (auto_send.{k}={es.auto_send.get(k)})"))
        if not er.send_to_fc:
            log("  켜려면 config.json → error_reporting.send_to_fc = true (판정별은 auto_send)")
            log("  수동 송신: python3 tools/fc_error.py imu --yes")
        log(bar)
        self.logger.info(f"수동 주입 명령 파일: {self._cmd_path}")

        # 경로 이탈 감지 상태
        rm = system_config.route_monitor
        route = self.system_monitor.route_monitor
        if not rm.enabled:
            self.logger.info("경로 이탈 감지: [비활성] route_monitor.enabled=false")
            return
        if route.load_mission_file(self._mission_path):
            self.logger.info(f"경로 이탈 감지: 미션 파일 사용 ({self._mission_path}) — "
                             f"FC 가 0x18 을 보내면 그 경로로 교체")
        else:
            self.logger.info("경로 이탈 감지: FC 의 웨이포인트(0x18) 대기 중 — "
                             "수신 전에는 판정하지 않음")
        to_fc = self.system_monitor.error_sender.allowed('route')
        self.logger.info(f"  기준 {rm.threshold_m:.0f} m · {rm.trigger_s:.1f}s 지속 · 비행모드 {list(rm.flight_modes)} · "
                         f"FC 회신 {'[활성] Position_Control_Error(Byte9)' if to_fc else '[차단] 감지만'}")
