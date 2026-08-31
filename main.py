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

    def start(self) -> bool:
        """시스템 시작"""
        self.logger.info("FC 텔레메트리 시스템 시작")
        self._log_fc_mode()

        # InfluxDB 배치 쓰기 시작 (연결 실패는 non-fatal — 수신/로컬 저장은 계속)
        if not self.batch_writer.start():
            self.logger.warning("InfluxDB 초기 연결 실패 — 백그라운드 재연결로 계속 진행")

        # 전체 데이터 로거 시작 (CSV/Parquet)
        self.data_logger.start()

        # 시스템 모니터 시작 (연결 실패는 non-fatal)
        if not self.system_monitor.start():
            self.logger.warning("시스템 모니터 시작 실패 — 에러 회신 없이 계속 진행")
        # FC 송신 큐 워커 (연결 실패여도 시작 — 재연결·재시도를 워커가 진행)
        self.system_monitor.error_sender.start_worker()

        # 안전 경보 → InfluxDB(fc_alerts) 싱크 연결
        self.system_monitor.set_alert_sink(self._emit_alert)

        # 콜백 등록
        self.fc_receiver.add_data_callback(self._on_telemetry_received)

        # FC 수신 시작 (치명적 — 수신기 없으면 시스템 의미 없음)
        if not self.fc_receiver.start_receiving():
            self.logger.error("FC 수신 시작 실패 — 시작한 구성요소를 정리합니다")
            # running 이 False 라 stop() 이 아무것도 안 하므로 여기서 역순으로 정리한다
            for name, fn in (("시스템 모니터", self.system_monitor.stop),
                             ("데이터 로거", self.data_logger.stop),
                             ("InfluxDB", self.batch_writer.stop)):
                try:
                    fn()
                except Exception as e:
                    self.logger.error(f"{name} 정리 실패: {e}")
            return False
        
        # 수동 에러 주입 감시 시작
        self.manual_cmd.start()

        # 화면 모니터 시작
        self.display_monitor.start()
        
        self.running = True
        self.logger.info("모든 시스템 시작 완료")
        return True
    
    def stop(self):
        """시스템 중지"""
        if not self.running:
            return
        
        self.logger.info("시스템 종료 중...")
        self.running = False
        self.manual_cmd.stop()
        
        # 각 컴포넌트 중지
        self.fc_receiver.stop_receiving()
        self.system_monitor.stop()
        self.batch_writer.stop()
        self.data_logger.stop()
        self.display_monitor.stop()

        self.logger.info("시스템 종료 완료")
    
    def _on_telemetry_received(self, telemetry, message_id):
        """텔레메트리 데이터 수신 콜백"""
        try:
            # 전체 데이터 로깅 (full rate, InfluxDB 쓰로틀과 독립)
            self.data_logger.log(telemetry, message_id)

            # 시스템 모니터링 — InfluxDB 전송보다 먼저 실행한다.
            # 전송하는 error_* 필드가 "이번 샘플"의 판정을 담아야 하기 때문이다.
            self.system_monitor.check_all_systems(telemetry, message_id)

            # N초 후 예측 (Grafana 예측선용) — trigger 메시지에서만 1회 동작
            self.forecast_engine.on_telemetry(telemetry, message_id)

            # InfluxDB 전송 — influx_write_hz로 쓰로틀 (쓰기량 감소)
            now = time.time()
            if now - self._last_influx_write >= self._influx_min_interval:
                self._last_influx_write = now
                data_point = telemetry.to_influx_dict(
                    system_config.drone.id,
                    system_config.drone.location
                )
                # 룰 모니터 판정을 error_* 필드로 함께 실어 보낸다.
                # Grafana 의 System Error History 패널(/^error_/)과
                # 각 stat 패널의 ⚠️ 오버라이드가 이 필드를 쿼리한다.
                data_point['fields'].update(self.system_monitor.get_error_fields())
                # 경로 추종 상태 (route_xtrack_m 등 — Grafana 경로 편차 그래프용)
                data_point['fields'].update(self.system_monitor.get_route_fields())
                data_point['fields'].update(self.system_monitor.get_status_fields())
                # 예측선 유효 여부 (Auto 구간 · 이력 충분) — Grafana 에서 예측선이 끊긴 이유 표시용
                data_point['fields']['forecast_valid'] = int(bool(getattr(self.forecast_engine, 'valid', False)))
                self.batch_writer.write_data(data_point)

            # 계획 경로 기록 (지도 패널용)
            if message_id == 0x11:
                self._write_route_plan()

            # 화면 업데이트
            self.display_monitor.update_telemetry(telemetry, message_id)
            self.display_monitor.update_stats(self.fc_receiver.stats)
            if message_id == 0x11:          # 경로 상태는 위치 갱신 시에만
                self.display_monitor.update_route(self.system_monitor.route_monitor.get_stats())
            self.display_monitor.update_influx_stats(
                self.batch_writer.total_written,
                self.batch_writer.write_errors
            )

        except Exception as e:
            self.logger.error(f"텔레메트리 처리 에러: {e}")

    def _write_error_tx(self, rec):
        """FC 로 보낸 에러/정상 패킷 1건 → fc_error_tx (kind: error·normal·state·clear, source: 판정)."""
        self.logger.info(f"FC 송신 [{rec['kind']}/{rec['source']}] {rec['hex']}")
        self.batch_writer.write_data({
            'measurement': 'fc_error_tx',
            'tags': {'drone_id': system_config.drone.id, 'location': system_config.drone.location,
                     'kind': rec['kind'], 'source': rec['source'].split(':')[0]},
            'fields': rec['fields'],
            'time': time.time_ns(),
        })

    def _emit_alert(self, payload):
        """안전 경보를 InfluxDB measurement 'fc_alerts'로 전송"""
        from config.error_config import ALERT_MEASUREMENT
        point = {
            'measurement': ALERT_MEASUREMENT,
            'tags': {
                'drone_id': system_config.drone.id,
                'location': system_config.drone.location,
                'alert_type': payload['alert_type'],
                'severity': payload['severity'],
            },
            'fields': {
                'active': payload['active'],
                'value': payload['value'],
            },
            # 경보를 낸 모니터가 시각을 주면 그것을 쓴다(로그 재생 시 필요)
            'time': int(payload.get('time_ns') or (time.time() * 1e9)),
        }
        self.batch_writer.write_data(point)

    def _write_route_plan(self):
        """웨이포인트를 fc_route_plan 으로 기록. 점마다 time 을 1 ns 씩 늘려 순서를 보존한다
        (Grafana 지도의 경로선은 시간 순으로 점을 잇는다)."""
        route = self.system_monitor.route_monitor
        now = time.monotonic()
        if not route.has_route:
            return
        if (route.route_version == self._plan_written_version
                and now - self._plan_written_at < self.PLAN_REWRITE_S):
            return
        if not self.batch_writer.connection.connected:
            return                      # 연결되면 다음 0x11 에서 기록
        base = time.time_ns()
        mid = route.mission_id if isinstance(route.mission_id, int) else -1
        wp_no = 0
        for i, pt in enumerate(route.plan_points()):
            wp_no += pt['kind'] == 'wp'          # 웨이포인트 번호 1, 2, … (홈 = 0)
            self.batch_writer.write_data({
                'measurement': 'fc_route_plan',
                'tags': {'drone_id': system_config.drone.id,
                         'location': system_config.drone.location,
                         'wp': f"{i:03d}", 'kind': pt['kind']},
                'fields': {'lat': float(pt['lat']), 'lon': float(pt['lon']),
                           'wp_index': int(i),
                           'wp_no': int(wp_no if pt['kind'] == 'wp' else 0),
                           'mission_id': int(mid)},
                'time': base + i,
            })
        self._plan_written_version = route.route_version
        self._plan_written_at = now

    def _write_forecast(self, payload):
        """예측/잔차를 InfluxDB로 전송.

        fc_forecast 는 **미래 시각**으로 기록된다. Grafana 대시보드 시간 범위를
        "to": "now+10s" 같이 열어두지 않으면 화면에 나타나지 않는다.
        """
        point = {
            'measurement': payload['measurement'],
            'tags': {
                'drone_id': system_config.drone.id,
                'location': system_config.drone.location,
                'horizon_s': payload.get('horizon_s', 0.0),
            },
            'fields': payload['fields'],
            'time': payload['time'],
        }
        self.batch_writer.write_data(point)

    def run(self):
        """메인 실행 루프"""
        if not self.start():
            return False
        
        try:
            while self.running:
                time.sleep(0.1)
        except KeyboardInterrupt:
            self.logger.info("키보드 인터럽트")
        finally:
            self.stop()
        
        return True

def main():
    """메인 함수"""
    print("FC 텔레메트리 시스템 v1.0")
    print("=" * 50)
    
    # logs 디렉터리 생성
    import os
    os.makedirs('logs', exist_ok=True)
    
    system = FCTelemetrySystem()
    
    try:
        system.run()
    except Exception as e:
        print(f"시스템 에러: {e}")
        return 1
    
    return 0

if __name__ == "__main__":
    sys.exit(main())
