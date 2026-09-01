#!/usr/bin/env python3
"""
communication/error_sender.py
Jetson → FC 에러 전송 (v4)

■ 패킷 (20 B, Jetson→FC 시트 — 항전 통신 센서 프로토콜.xlsx)
    Byte 0~2  'G' 'S' 0x10
    Byte 3    Bat_Error          Byte 4  GPS_Error        Byte 5  IMU_Error
    Byte 6    Barometer_Error    Byte 7  RC_Error         Byte 8  Angle_Control_Error
    Byte 9    Position_Control_Error                      Byte 10~18  0
    Byte 19   XOR(Byte 0~18)                              값: 0 = 정상, 1 = 에러

■ 송신 방식 (error_reporting.send_mode)
    pulse (기본) — 판정이 새로 켜지는 순간(상승 에지)에만
                     ① 에러 패킷(켜진 비트) × repeat(3) 즉시
                     ② normal_delay(100 ms) 뒤 정상 패킷(전부 0) × repeat(3)
                   이상이 계속돼도 반복하지 않는다. 해제(하강 에지)는 보내지 않는다.
                   100 ms 안에 다른 비트가 새로 켜지면 그 비트를 합친 에러 패킷을 다시 보내고
                   정상 패킷 시각을 그로부터 100 ms 뒤로 미룬다.
    latch        — v3 방식. 비트 상태가 바뀔 때마다 현재 상태 패킷 × repeat.

■ 자동 송신 스위치 (기본 전부 차단 — 감지·로그·Grafana 는 항상 동작)
    error_reporting.send_to_fc = true  (주 스위치)  그리고
    error_reporting.auto_send.<판정> = true      둘 다여야 그 판정이 FC 로 나간다.
    판정(source): gps · imu · battery · sensor_freeze · vibration · route
    수동 주입(send_manual)·전체 해제(clear_all_errors)는 스위치와 무관하게 항상 나간다.

■ 전송 실패
    시리얼이 닫혔거나 write 가 실패하면 패킷을 큐에 남겨 0.5 s 마다 다시 보내고,
    포트가 닫혀 있으면 5 s 마다 다시 연다. tick() 을 주기적으로 불러야 한다(수신 콜백마다).
"""
import serial
import threading
import time
import logging
from typing import Callable, Dict, List, Optional
from config.error_config import ErrorType, ErrorSendConfig
from config.system_config import system_config

# 판정(source) 이름 — auto_send 키
SOURCES = ('gps', 'imu', 'battery', 'sensor_freeze', 'vibration', 'route')

# FC 비트 이름 (InfluxDB fc_error_tx 필드)
BIT_FIELDS = {3: 'bat', 4: 'gps', 5: 'imu', 6: 'baro', 7: 'rc', 8: 'angle', 9: 'pos'}


class ErrorSender:
    """Jetson → FC 에러 전송기"""
