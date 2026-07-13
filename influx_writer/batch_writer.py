#!/usr/bin/env python3
"""
influx_writer/batch_writer.py
InfluxDB 쓰기 어댑터 — 클라이언트 내장 배치에 위임, 백그라운드 재연결 유지
"""

import threading
import time
import logging
from typing import Dict, Optional
from .connection import InfluxDBConnection
from config.system_config import system_config


class BatchWriter:
    """InfluxDB 쓰기 관리자 (배칭·재시도는 connection의 클라이언트가 담당)"""

    def __init__(self):
        self.config = system_config
        self.connection = InfluxDBConnection()
        self.logger = logging.getLogger(__name__)
        self.running = False
        self._maint_thread: Optional[threading.Thread] = None

    def start(self) -> bool:
        """쓰기 시작. 초기 연결 실패해도 백그라운드 재연결을 계속한다(non-fatal)."""
        connected = self.connection.connect()

        self.running = True
        self._maint_thread = threading.Thread(target=self._maintain_loop, daemon=True)
        self._maint_thread.start()

        if connected:
            self.logger.info("InfluxDB 배치 쓰기 시작")
        else:
            self.logger.warning(
                "InfluxDB 초기 연결 실패 — 백그라운드 재연결 시도 (수신/로컬 저장은 계속됩니다)"
            )
        return connected

    def stop(self):
        """쓰기 중지 (잔여 버퍼 플러시)"""
        self.running = False
        if self._maint_thread:
            self._maint_thread.join(timeout=2.0)
        self.connection.disconnect()
        self.logger.info("InfluxDB 배치 쓰기 중지")

    def _maintain_loop(self):
        """연결이 끊기면 주기적으로(쓰로틀 적용) 재연결 시도"""
        while self.running:
            if not self.connection.connected:
                self.connection.try_reconnect()
            time.sleep(1.0)

    def write_data(self, data_point: Dict) -> bool:
        """데이터 포인트를 write API에 제출. 미연결 시 조용히 스킵(로컬 CSV가 보존)."""
        if not self.connection.connected:
            return False
        line = self._to_line_protocol(data_point)
        if line is None:
            return False
        return self.connection.write([line])

    # 기존 호출부(main.py) 호환용 통계 프로퍼티
    @property
    def total_written(self) -> int:
        return self.connection.points_submitted

    @property
    def write_errors(self) -> int:
        return self.connection.write_errors

    def _to_line_protocol(self, data_point: Dict) -> Optional[str]:
        """dict -> InfluxDB Line Protocol 문자열 (숫자 필드만, float 호환 유지)"""
        try:
            measurement = data_point['measurement']
            tags = data_point.get('tags', {})
            fields = data_point.get('fields', {})

            field_parts = []
            for name, value in fields.items():
                # bool은 int의 하위형이므로 먼저 배제, 숫자만 기록(기존 스키마와 float 호환)
                if isinstance(value, bool) or value is None:
                    continue
                if isinstance(value, (int, float)):
                    field_parts.append(f"{name}={value}")
            if not field_parts:
                return None

            tag_str = ",".join(f"{k}={v}" for k, v in tags.items())
            field_str = ",".join(field_parts)
            prefix = f"{measurement},{tag_str}" if tag_str else measurement
            return f"{prefix} {field_str} {data_point['time']}"

        except Exception as e:
            self.logger.error(f"Line Protocol 변환 실패: {e}")
            return None
