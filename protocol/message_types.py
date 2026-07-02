#!/usr/bin/env python3
"""
protocol/message_types.py
메시지 타입 정의
"""

from enum import Enum

class MessageType(Enum):
    """FC 메시지 타입"""
    AHRS = 0x10         # 자세각
    GPS1 = 0x11         # GPS 위치
    MOTION = 0x12       # 각속도 + 가속도
    GPS2 = 0x13         # GPS 속도
    AHRS2 = 0x14        # 목표 위치
    BATTERY = 0x15      # 배터리
    STATUS = 0x16       # 기타 상태
    PWM = 0x17          # 모터 PWM
    MISSION_WP = 0x18   # 웨이포인트 목록 (비행 전 지상에서 반복 송신, 프레임당 1점) — 정식

class ProtocolConstants:
    """프로토콜 상수"""
    SYNC1 = 0x46  # 'F'
    SYNC2 = 0x43  # 'C'
    MESSAGE_SIZE = 20
    PAYLOAD_SIZE = 16
    CHECKSUM_POS = 19