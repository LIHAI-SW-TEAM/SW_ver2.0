#!/usr/bin/env python3
"""
protocol/checksum.py
체크섬 계산 모듈
"""

def calculate_xor_checksum(data: bytes, start: int = 0, end: int = 19) -> int:
    """XOR 체크섬 계산"""
    checksum = 0
    for i in range(start, min(end, len(data))):
        checksum ^= data[i]
    return checksum

def verify_checksum(data: bytes) -> bool:
    """체크섬 검증"""
    if len(data) != 20:
        return False
    
    calculated = calculate_xor_checksum(data, 0, 19)
    received = data[19]
    
    return calculated == received