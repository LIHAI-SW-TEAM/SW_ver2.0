#!/usr/bin/env python3
"""
communication/receiver.py
FC 데이터 수신기
"""

import serial
import threading
import time
import logging
from typing import Callable, Dict, List, Optional
from protocol.message_types import ProtocolConstants
from protocol.checksum import verify_checksum
from protocol.data_structures import FCTelemetryData, PerformanceStats
from parsers.universal_parser import UniversalParser
from utils.circular_buffer import CircularBuffer
from config.system_config import system_config

class FCReceiver:
    """FC 데이터 수신기"""
    
    def __init__(self):
        self.config = system_config
        self.serial_conn: Optional[serial.Serial] = None
        self.buffer = CircularBuffer(self.config.performance.circular_buffer_size)
        self.parser = UniversalParser()
        self.telemetry = FCTelemetryData()
        self.stats = PerformanceStats()
        
        self.running = False
        self.receive_thread: Optional[threading.Thread] = None
        self.data_callbacks: List[Callable] = []
        # 텔레메트리 필드가 아닌 메시지(예: 0x18 웨이포인트)를 원본 페이로드로 받는 핸들러
        self.raw_handlers: Dict[int, Callable[[int, bytes], None]] = {}
        
        self.logger = logging.getLogger(__name__)
    
    def add_data_callback(self, callback: Callable):
        """데이터 콜백 추가"""
        self.data_callbacks.append(callback)
    
    def add_raw_handler(self, message_id: int, handler: Callable[[int, bytes], None]):
        """message_id 메시지를 파서 대신 handler(message_id, payload16) 로 넘긴다."""
        self.raw_handlers[message_id] = handler

    def connect(self) -> bool:
        """UART 연결"""
        try:
            self.serial_conn = serial.Serial(
                port=self.config.uart.port,
                baudrate=self.config.uart.baudrate,
                bytesize=self.config.uart.bytesize,
                parity=self.config.uart.parity,
                stopbits=self.config.uart.stopbits,
                timeout=self.config.uart.timeout
            )
            self.serial_conn.reset_input_buffer()
            self.logger.info(f"UART 연결 성공: {self.config.uart.port}")
            return True
        except Exception as e:
            self.logger.error(f"UART 연결 실패: {e}")
            return False
    
    def start_receiving(self) -> bool:
        """수신 시작"""
        if not self.connect():
            return False
        
        self.running = True
        self.receive_thread = threading.Thread(target=self._receive_loop, daemon=True)
        self.receive_thread.start()
        self.logger.info("FC 데이터 수신 시작")
        return True
    
    def stop_receiving(self):
        """수신 중지"""
        self.running = False
        if self.receive_thread:
            self.receive_thread.join(timeout=2.0)
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        self.logger.info("FC 데이터 수신 중지")
    
    def _receive_loop(self):
        """데이터 수신 루프"""
        last_stats_time = time.time()
        
        while self.running:
            try:
                # 시리얼 데이터 읽기
                if self.serial_conn and self.serial_conn.in_waiting > 0:
                    raw_data = self.serial_conn.read(self.serial_conn.in_waiting)
                    if raw_data:
                        self.buffer.write(raw_data)
                
                # 메시지 처리
                self._process_messages()
                
                # 성능 통계 업데이트
                current_time = time.time()
                if current_time - last_stats_time >= self.config.performance.stats_interval:
                    self.stats.update_rate()
                    last_stats_time = current_time
                
                time.sleep(0.001)  # 1ms 대기
                
            except Exception as e:
                self.logger.error(f"수신 루프 에러: {e}")
                time.sleep(0.1)
    
    def _process_messages(self):
        """메시지 처리"""
        while self.buffer.available() >= ProtocolConstants.MESSAGE_SIZE:
            # 헤더 찾기
            header_pos = self._find_header()
            if header_pos == -1:
                # 헤더가 없으면 일부 데이터 폐기
                discard_size = min(50, self.buffer.available())
                self.buffer.discard(discard_size)
                continue
            
            # 헤더 위치로 이동
            if header_pos > 0:
                self.buffer.discard(header_pos)
            
            # 메시지 읽기
            message_data = self.buffer.peek(ProtocolConstants.MESSAGE_SIZE)
            if not message_data or len(message_data) < ProtocolConstants.MESSAGE_SIZE:
                break
            
            # 메시지 파싱
            if self._parse_message(message_data):
                self.stats.total_processed += 1
            
            # 처리된 메시지 제거
            self.buffer.discard(ProtocolConstants.MESSAGE_SIZE)
    
    def _find_header(self) -> int:
        """헤더 위치 찾기"""
        search_size = min(100, self.buffer.available())
        if search_size < 2:
            return -1
        
        data = self.buffer.peek(search_size)
        if not data:
            return -1
        
        for i in range(len(data) - 1):
            if (data[i] == ProtocolConstants.SYNC1 and 
                data[i + 1] == ProtocolConstants.SYNC2):
                return i
        
        return -1
    
    def _parse_message(self, message_data: bytes) -> bool:
        """메시지 파싱"""
        try:
            # 기본 검증
            if (len(message_data) != ProtocolConstants.MESSAGE_SIZE or
                message_data[0] != ProtocolConstants.SYNC1 or
                message_data[1] != ProtocolConstants.SYNC2):
                return False
            
            # 체크섬 검증
            if not verify_checksum(message_data):
                self.stats.checksum_errors += 1
                return False
            
            message_id = message_data[2]
            payload = message_data[3:19]  # 16바이트 페이로드

            # 원본 페이로드 핸들러 (텔레메트리 객체를 갱신하지 않는 메시지)
            handler = self.raw_handlers.get(message_id)
            if handler is not None:
                handler(message_id, bytes(payload))
                self.stats.total_received += 1
                self.stats.message_counts[message_id] = self.stats.message_counts.get(message_id, 0) + 1
                return True

            # 파싱 실행
            parsed_data = self.parser.parse_message(message_id, payload)
            if not parsed_data:
                return False
            
            # 텔레메트리 데이터 업데이트
            self._update_telemetry(parsed_data)
            
            # 통계 업데이트
            self.stats.total_received += 1
            self.stats.message_counts[message_id] = self.stats.message_counts.get(message_id, 0) + 1
            
            # 콜백 호출
            for callback in self.data_callbacks:
                callback(self.telemetry, message_id)
            
            return True
            
        except Exception as e:
            self.logger.error(f"메시지 파싱 에러: {e}")
            self.stats.parse_errors += 1
            return False
    
    def _update_telemetry(self, parsed_data: dict):
        """텔레메트리 데이터 업데이트"""
        for field_name, value in parsed_data.items():
            if hasattr(self.telemetry, field_name):
                setattr(self.telemetry, field_name, value)
        
        # 계산 필드 업데이트
        self.telemetry.update_calculated_fields()