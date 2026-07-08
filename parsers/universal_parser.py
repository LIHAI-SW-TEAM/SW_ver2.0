#!/usr/bin/env python3
"""
parsers/universal_parser.py
통합 메시지 파서
"""

import struct
from typing import Dict, Any, Optional
from config.field_definitions import ACTIVE_MESSAGE_IDS, MESSAGE_FIELD_DEFINITIONS

class UniversalParser:
    """통합 메시지 파서"""

    def __init__(self):
        self.field_definitions = MESSAGE_FIELD_DEFINITIONS
        self.active_messages = ACTIVE_MESSAGE_IDS
    
    def parse_message(self, message_id: int, payload: bytes) -> Optional[Dict[str, Any]]:
        """메시지 파싱"""
        # 비활성화된 메시지는 스킵
        if message_id not in self.active_messages:
            return None
        
        # 필드 정의가 없는 메시지는 스킵
        if message_id not in self.field_definitions:
            return None
        
        result = {}
        field_defs = self.field_definitions[message_id]
        
        for field_name, field_def in field_defs.items():
            start, end = field_def.byte_positions
            start -= 3  # 페이로드는 3번째 바이트부터
            end -= 3
            
            try:
                if field_def.data_type == 'short':
                    raw_value = self._extract_short(payload, start)
                elif field_def.data_type == 'long':
                    raw_value = self._extract_long(payload, start)
                elif field_def.data_type == 'byte':
                    raw_value = self._extract_byte(payload, start)
                else:
                    raw_value = 0
                
                # 스케일링 적용
                scaled_value = raw_value * field_def.scale_factor
                result[field_name] = scaled_value
                
            except Exception:
                result[field_name] = 0.0
        
        return result
    
    def _extract_short(self, payload: bytes, start: int) -> int:
        """2바이트 short 추출 (리틀 엔디안)"""
        if start + 2 <= len(payload):
            return struct.unpack('<h', payload[start:start+2])[0]
        return 0
    
    def _extract_long(self, payload: bytes, start: int) -> int:
        """4바이트 long 추출 (리틀 엔디안)"""
        if start + 4 <= len(payload):
            return struct.unpack('<l', payload[start:start+4])[0]
        return 0
    
    def _extract_byte(self, payload: bytes, start: int) -> int:
        """1바이트 추출"""
        if start < len(payload):
            return payload[start]
        return 0