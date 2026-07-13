#!/usr/bin/env python3
"""
influx_writer/connection.py
InfluxDB 연결 관리 — 클라이언트 내장 배치 write + 콜백 통계 + 재연결
"""

import time
import logging
from typing import Optional, List
from influxdb_client import InfluxDBClient
from influxdb_client.client.write_api import WriteOptions
from influxdb_client.domain.write_precision import WritePrecision
from config.system_config import system_config


class InfluxDBConnection:
    """InfluxDB 연결 관리자 (배치 write / 재시도 / 재연결)"""

    def __init__(self):
        self.config = system_config.influxdb
        self.client: Optional[InfluxDBClient] = None
        self.write_api = None
        self.logger = logging.getLogger(__name__)

        # 연결 상태
        self.connected = False
        self._last_reconnect = 0.0

        # 콜백 기반 통계
        self.points_submitted = 0   # write API에 제출된 포인트 수
        self.batches_written = 0    # 실제로 성공 전송된 배치 수
        self.write_errors = 0
        self.retries = 0

    # ----- write API 콜백 (백그라운드 스레드에서 호출됨) -----
    def _on_success(self, conf, data):
        self.batches_written += 1
        self.connected = True

    def _on_error(self, conf, data, exception):
        self.write_errors += 1
        self.connected = False
        self.logger.error(f"InfluxDB write 실패: {exception}")

    def _on_retry(self, conf, data, exception):
        self.retries += 1
        self.logger.warning(f"InfluxDB write 재시도: {exception}")

    def connect(self) -> bool:
        """InfluxDB 연결 + 배치 write API 생성"""
        try:
            self.client = InfluxDBClient(
                url=self.config.url,
                token=self.config.token,
                org=self.config.org,
                timeout=int(self.config.timeout * 1000),  # s -> ms
                enable_gzip=self.config.enable_gzip,
            )

            # 클라이언트 내장 배치 write (버퍼링·재시도·플러시 담당)
            write_options = WriteOptions(
                batch_size=self.config.batch_size,
                flush_interval=self.config.flush_interval,       # ms
                jitter_interval=self.config.jitter_interval,     # ms
                retry_interval=self.config.retry_interval,       # ms
                max_retries=self.config.max_retries,
                max_retry_delay=self.config.max_retry_delay,     # ms
            )
            self.write_api = self.client.write_api(
                write_options=write_options,
                success_callback=self._on_success,
                error_callback=self._on_error,
                retry_callback=self._on_retry,
            )

            # 연결 테스트
            health = self.client.health()
            if health.status == "pass":
                self.connected = True
                self.logger.info(f"InfluxDB 연결 성공: {self.config.url}")
                return True

            self.connected = False
            self.logger.error(f"InfluxDB 상태 이상: {health.status}")
            return False

        except Exception as e:
            self.connected = False
            self.logger.error(f"InfluxDB 연결 실패: {e}")
            return False

    def write(self, records: List[str]) -> bool:
        """Line Protocol 레코드를 논블로킹으로 제출 (나노초 정밀도)"""
        if not self.write_api:
            return False
        try:
            self.write_api.write(
                bucket=self.config.bucket,
                record=records,
                write_precision=WritePrecision.NS,
            )
            self.points_submitted += len(records)
            return True
        except Exception as e:
            self.write_errors += 1
            self.connected = False
            self.logger.error(f"InfluxDB write 제출 실패: {e}")
            return False

    def try_reconnect(self) -> bool:
        """연결이 끊긴 경우 시간 쓰로틀을 두고 재연결 시도"""
        if self.connected:
            return True

        now = time.time()
        if now - self._last_reconnect < self.config.reconnect_interval:
            return False
        self._last_reconnect = now

        self.logger.info("InfluxDB 재연결 시도...")
        self.disconnect(quiet=True)
        return self.connect()

    def disconnect(self, quiet: bool = False):
        """연결 해제 (write_api.close()로 잔여 버퍼 플러시)"""
        try:
            if self.write_api:
                self.write_api.close()
        except Exception:
            pass
        try:
            if self.client:
                self.client.close()
        except Exception:
            pass
        self.write_api = None
        self.client = None
        self.connected = False
        if not quiet:
            self.logger.info("InfluxDB 연결 해제")

    def is_connected(self) -> bool:
        """상태 플래그 반환 (네트워크 왕복 없음)"""
        return self.connected
