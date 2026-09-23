#!/usr/bin/env python3
"""
test/test_route_monitor.py
웨이포인트 경로 이탈 감지 검증

  [1] 기하 — 선분/폴리라인 최단거리, 위경도 → 로컬 변환
  [2] 0x18 프레임 — 실제 수신기(FCReceiver) 경로로 웨이포인트 목록 조립
  [3] 판정 로직 — 지속시간·히스테리시스·게이팅·비행 중 미션 교체
  [4] HILS 재생 — 19비행 오탐 확인 + 합성 이탈(계단·완만한 표류) 검출 지연

HILS 에는 웨이포인트 목록이 없다. Target_Position_X/Y 는 기체 약 3 m 앞의 추종점이므로
그 궤적을 단순화(RDP)해 꼭짓점을 웨이포인트로 복원한다. 경로는 **평가 대상과 다른 비행**에서
복원해 쓴다(자기 궤적으로 평가하면 낙관적으로 편향된다). 단 WP4 미션은 완주 정상 비행이
normal_01 하나뿐이라 normal_01 만은 자기 궤적으로 평가된다(독립 검증 아님 — codex 2차 리뷰 지적).

실행:
    python3 test/test_route_monitor.py
"""

import os
import sys
import csv
import math
import struct

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.makedirs(os.path.join(ROOT, 'logs'), exist_ok=True)

from protocol.data_structures import FCTelemetryData                       # noqa: E402
from error_detection.route_monitor import (RouteMonitor, WaypointAssembler,  # noqa: E402
                                           latlon_to_local, point_to_segment,
                                           distance_to_polyline, EARTH_RADIUS_M,
                                           crc16_ccitt, mission_list_crc,
                                           MISSION_READY, MISSION_ERROR, MISSION_RECEIVING)

PASS = FAIL = 0


def check(label, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {label}" + (f"   {detail}" if detail else ""))
    else:
        FAIL += 1
        print(f"  FAIL  {label}" + (f"   {detail}" if detail else ""))


def local_to_latlon(n, e, lat0, lon0):
    lat = lat0 + math.degrees(n / EARTH_RADIUS_M)
    lon = lon0 + math.degrees(e / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
    return lat, lon


def _flags(frame) -> list:
    """에러 패킷에서 1 인 바이트 번호 목록."""
    return [i for i in range(3, 10) if frame[i] == 1]


def build_frame(msg_id: int, payload16: bytes, sync=(0x46, 0x43)) -> bytes:
    m = bytearray(20)
    m[0], m[1], m[2] = sync[0], sync[1], msg_id
    m[3:19] = payload16
    c = 0
    for b in m[:19]:
        c ^= b
    m[19] = c
    return bytes(m)


def wp_raw(lat, lon, alt=-30.0) -> bytes:
    return struct.pack('<llh', int(round(lat * 1e7)), int(round(lon * 1e7)), int(round(alt * 10)))


def wp_payload(idx, cnt, lat, lon, alt=-30.0, mission_id=7, crc=0) -> bytes:
    return struct.pack('<BB', idx, cnt) + wp_raw(lat, lon, alt) + struct.pack('<HH', mission_id, crc)


def wp_list(points, mission_id=7, with_crc=True):
    """[(lat, lon), ...] -> 0x18 페이로드 목록 (FC 가 보낼 형태)."""
    crc = mission_list_crc([wp_raw(la, lo) for la, lo in points]) if with_crc else 0
    return [wp_payload(i, len(points), la, lo, mission_id=mission_id, crc=crc)
            for i, (la, lo) in enumerate(points)]


def tel(lat, lon, mot=1500, mode=2, nsv=12):
    t = FCTelemetryData()
    t.latitude, t.longitude, t.mot_1, t.flight_mode, t.gps_num_sv = lat, lon, mot, mode, nsv
    return t
