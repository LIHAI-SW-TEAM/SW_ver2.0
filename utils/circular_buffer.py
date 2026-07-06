#!/usr/bin/env python3
"""
utils/circular_buffer.py
고성능 원형 버퍼
"""

import threading
from typing import Optional

class CircularBuffer:
    """스레드 안전 원형 버퍼"""
    
    def __init__(self, size: int = 8192):
        self.buffer = bytearray(size)
        self.size = size
        self.head = 0
        self.tail = 0
        self.count = 0
        self.lock = threading.Lock()
    
    def write(self, data: bytes) -> bool:
        """데이터 쓰기"""
        if not data:
            return False
        
        with self.lock:
            data_len = len(data)
            
            # 버퍼 오버플로우 방지
            if data_len > self.size - self.count:
                self._discard_unsafe(data_len)
            
            # 데이터 쓰기
            for byte in data:
                self.buffer[self.tail] = byte
                self.tail = (self.tail + 1) % self.size
                self.count += 1
            
            return True
    
    def read(self, length: int) -> Optional[bytes]:
        """데이터 읽기 (제거)"""
        with self.lock:
            if length > self.count:
                return None
            
            result = bytearray()
            for _ in range(length):
                result.append(self.buffer[self.head])
                self.head = (self.head + 1) % self.size
                self.count -= 1
            
            return bytes(result)
    
    def peek(self, length: int) -> Optional[bytes]:
        """데이터 미리보기 (제거하지 않음)"""
        with self.lock:
            if length > self.count:
                return None
            
            result = bytearray()
            temp_head = self.head
            for _ in range(length):
                result.append(self.buffer[temp_head])
                temp_head = (temp_head + 1) % self.size
            
            return bytes(result)
    
    def discard(self, length: int):
        """데이터 폐기"""
        with self.lock:
            self._discard_unsafe(length)
    
    def _discard_unsafe(self, length: int):
        """스레드 안전하지 않은 폐기 (내부용)"""
        discard_len = min(length, self.count)
        self.head = (self.head + discard_len) % self.size
        self.count -= discard_len
    
    def available(self) -> int:
        """사용 가능한 데이터 크기"""
        return self.count
    
    def clear(self):
        """버퍼 비우기"""
        with self.lock:
            self.head = 0
            self.tail = 0
            self.count = 0