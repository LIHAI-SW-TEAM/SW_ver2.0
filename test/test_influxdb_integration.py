#!/usr/bin/env python3
"""
test/test_influxdb_integration.py
InfluxDB 통합 테스트
"""

import sys
import time
import signal
from mock_fc_data import MockFCReceiver
from influxdb_client.batch_writer import BatchWriter
from monitoring.display_monitor import DisplayMonitor
from config.system_config import system_config

class InfluxDBIntegrationTest:
    """InfluxDB 통합 테스트"""
    
    def __init__(self):
        self.mock_receiver = MockFCReceiver()
        self.batch_writer = BatchWriter()
        self.display_monitor = DisplayMonitor()
        self.running = False
        
        # 통계
        self.data_sent = 0
        self.start_time = time.time()
        
        signal.signal(signal.SIGINT, self._signal_handler)
    
    def _signal_handler(self, signum, frame):
        """종료 신호 처리"""
        self.stop()
        sys.exit(0)
    
    def start(self) -> bool:
        """테스트 시작"""
        print("InfluxDB 통합 테스트 시작")
        print("=" * 50)
        
        # InfluxDB 연결
        if not self.batch_writer.start():
            print("InfluxDB 연결 실패")
            return False
        
        # 콜백 등록
        self.mock_receiver.add_data_callback(self._on_data_received)
        
        # 모의 데이터 생성 시작
        if not self.mock_receiver.start_receiving():
            print("모의 데이터 생성 실패")
            return False
        
        # 화면 모니터 시작
        self.display_monitor.start()
        
        self.running = True
        print("테스트 실행 중... (Ctrl+C로 종료)")
        return True
    
    def stop(self):
        """테스트 중지"""
        if not self.running:
            return
        
        print("\n테스트 종료 중...")
        self.running = False
        
        self.mock_receiver.stop_receiving()
        self.batch_writer.stop()
        self.display_monitor.stop()
        
        # 결과 출력
        elapsed = time.time() - self.start_time
        rate = self.data_sent / elapsed if elapsed > 0 else 0
        
        print(f"테스트 결과:")
        print(f"  실행시간: {elapsed:.1f}초")
        print(f"  전송 데이터: {self.data_sent}개")
        print(f"  전송율: {rate:.1f} msg/s")
        print(f"  InfluxDB 저장: {self.batch_writer.total_written}개")
        print(f"  InfluxDB 에러: {self.batch_writer.write_errors}개")
    
    def _on_data_received(self, telemetry, message_id):
        """데이터 수신 콜백"""
        try:
            # InfluxDB에 저장
            data_point = telemetry.to_influx_dict(
                f"test_{system_config.drone.id}",
                "test_location"
            )
            self.batch_writer.write_data(data_point)
            self.data_sent += 1
            
            # 화면 업데이트
            self.display_monitor.update_telemetry(telemetry, message_id)
            self.display_monitor.update_influx_stats(
                self.batch_writer.total_written,
                self.batch_writer.write_errors
            )
            
        except Exception as e:
            print(f"데이터 처리 에러: {e}")
    
    def run(self):
        """테스트 실행"""
        if not self.start():
            return False
        
        try:
            while self.running:
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()
        
        return True

def main():
    """메인 함수"""
    print("FC 텔레메트리 → InfluxDB 통합 테스트")
    print("실제 FC 없이 모의 데이터로 테스트")
    print("=" * 50)
    
    test = InfluxDBIntegrationTest()
    test.run()

if __name__ == "__main__":
    main()
