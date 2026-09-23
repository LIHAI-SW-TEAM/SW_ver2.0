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


# ══════════════════════════════════════════════════════════════
#  [1] 기하
# ══════════════════════════════════════════════════════════════
def test_geometry():
    print("\n[1] 기하")
    check("선분 수직거리", abs(point_to_segment(5, 3, 0, 0, 10, 0) - 3.0) < 1e-9)
    check("선분 밖 → 끝점 거리", abs(point_to_segment(13, 4, 0, 0, 10, 0) - 5.0) < 1e-9)
    check("퇴화 선분(점)", abs(point_to_segment(3, 4, 0, 0, 0, 0) - 5.0) < 1e-9)
    d, seg = distance_to_polyline((20, -1), [(0, 0), (10, 0), (10, -10), (30, -10)])
    check("폴리라인 최단 구간 선택", seg == 2 and abs(d - 9.0) < 1e-9, f"d={d:.2f} seg={seg}")
    lat0, lon0 = 37.5000000, 127.0000000
    la, lo = local_to_latlon(30.0, -40.0, lat0, lon0)
    n, e = latlon_to_local(la, lo, lat0, lon0)
    check("위경도 ↔ 로컬 왕복 오차 < 1 cm", abs(n - 30) < 0.01 and abs(e + 40) < 0.01,
          f"n={n:.4f} e={e:.4f}")


# ══════════════════════════════════════════════════════════════
#  [2] 0x18 프레임 — 실제 수신기 경로
# ══════════════════════════════════════════════════════════════
def test_frames():
    print("\n[2] 0x18 웨이포인트 프레임 (FCReceiver 경유)")
    from communication.receiver import FCReceiver
    rx = FCReceiver()
    mon = RouteMonitor()
    rx.add_raw_handler(0x18, lambda mid, p: mon.on_mission_frame(mid, p, now=0.0))
    fired = []
    rx.add_data_callback(lambda t, mid: fired.append(mid))

    lat0, lon0 = 37.5000000, 127.0000000
    wps = [local_to_latlon(n, e, lat0, lon0) for n, e in [(37, 0), (37, -24), (1, -22)]]
    frames = [build_frame(0x18, p) for p in wp_list(wps)]

    # 순서 뒤섞기 + 중복
    for f in (frames[2], frames[0], frames[0]):
        rx._parse_message(f)
    check("미완성 상태에서는 경로 미설정", not mon.has_route, f"missing={mon.assembler.missing()}")
    rx._parse_message(frames[1])
    check("3점 모두 수신 → 경로 설정", mon.has_route and len(mon.waypoints) == 3)
    err = max(abs(w['lat'] - la) + abs(w['lon'] - lo) for w, (la, lo) in zip(mon.waypoints, wps))
    check("좌표 복원 오차 ≤ 1e-7°", err <= 2e-7, f"{err:.1e}")
    check("0x18 은 텔레메트리 콜백을 부르지 않음", not fired)
    check("수신 통계에 0x18 집계", rx.stats.message_counts.get(0x18) == 4)

    bad = bytearray(frames[0])
    bad[19] ^= 0xFF
    before = mon.assembler.frames
    rx._parse_message(bytes(bad))
    check("체크섬 깨진 프레임 무시", mon.assembler.frames == before)

    # 새 mission_id → 교체
    new = [build_frame(0x18, p) for p in wp_list(wps[:2], mission_id=8)]
    for f in new:
        rx._parse_message(f)
    check("새 mission_id 수신 시 경로 교체", mon.mission_id == 8 and len(mon.waypoints) == 2)

    check("수신 상태 = 경로 준비됨(2)", mon.mission_state == MISSION_READY)

    a = WaypointAssembler()
    check("index ≥ count 거부", a.add(wp_payload(3, 3, 36.0, 128.0), 0) is None and a.rejected == 1)
    check("위경도 0,0 거부", a.add(wp_payload(0, 1, 0.0, 0.0), 0) is None and a.rejected == 2)
    check("wp_count > 100 거부", a.add(wp_payload(0, 200, 36.0, 128.0), 0) is None and a.rejected == 3)

    # CRC-16/CCITT-FALSE 표준 검사값
    check("CRC-16/CCITT-FALSE('123456789') = 0x29B1", crc16_ccitt(b'123456789') == 0x29B1)
    good = wp_list(wps)
    bad_crc = [p[:14] + struct.pack('<H', (struct.unpack_from('<H', p, 14)[0] ^ 1)) for p in good]
    a = WaypointAssembler()
    res = [a.add(p, 0) for p in bad_crc]
    check("목록 CRC 불일치 → 폐기", res[-1] is None and a.state == MISSION_ERROR and a.errors == 1)
    a = WaypointAssembler()
    res = [a.add(p, 0) for p in good]
    check("목록 CRC 일치 → 완성", res[-1] is not None and res[-1]['crc_checked'])
    nocrc = wp_list(wps, with_crc=False)
    a = WaypointAssembler()
    check("CRC 필수(기본) — list_crc 0 인 목록 거부", [a.add(p, 0) for p in nocrc][-1] is None
          and a.state == MISSION_ERROR)
    a = WaypointAssembler(require_crc=False)
    check("require_crc=false — CRC 0 이면 검증 없이 완성", [a.add(p, 0) for p in nocrc][-1] is not None)
    # CRC 가 있으면: 같은 mission_id 로 다른 목록의 index 가 섞여도 잡는다 (codex 2차 #5)
    other = [local_to_latlon(n, e, lat0, lon0) for n, e in [(0, 50), (50, 50), (90, 0)]]
    mixed = [wp_list(wps)[0], wp_list(other)[1], wp_list(wps)[2]]
    a = WaypointAssembler()
    res = [a.add(p, 0) for p in mixed]
    check("서로 다른 목록 index 혼합(같은 mission_id) — CRC 로 거부", res[-1] is None)

    # 같은 index 에 다른 좌표 → 목록 혼합으로 보고 폐기
    a = WaypointAssembler(require_crc=False)
    a.add(nocrc[0], 0)
    la, lo = wps[0]
    conflict = wp_payload(0, 3, la + 1e-4, lo, mission_id=7)
    check("같은 index 다른 좌표 → 목록 폐기", a.add(conflict, 0) is None and a.state == MISSION_ERROR)
    check("  폐기 후 재전송으로 복구", [a.add(p, 1) for p in nocrc][-1] is not None)

    # 반복 송신: 같은 목록 3회 → 경로 1회만 설정
    mon2 = RouteMonitor()
    sets = []
    orig = mon2.set_mission
    mon2.set_mission = lambda *a_, **k: sets.append(orig(*a_, **k)) or sets[-1]
    for _ in range(3):
        for p in good:
            mon2.on_mission_frame(0x18, p, now=0.0)
    check("같은 목록 3회 반복 송신 → 경로 교체 1회", sets.count(True) == 1, f"{sets}")

    # 미완성 타임아웃 경고
    import logging as _lg
    class H(_lg.Handler):
        def __init__(self): super().__init__(); self.msgs = []
        def emit(self, r): self.msgs.append(r.getMessage())
    h = H()
    a = WaypointAssembler(_lg.getLogger('t_asm'), require_crc=False)
    a.logger.addHandler(h)
    a.add(nocrc[0], 0.0); a.add(nocrc[2], 0.1)
    a.poll(3.0)
    check("미완성 3초 — 아직 경고 안 함", not any('미완성' in m for m in h.msgs))
    a.poll(6.0)
    check("미완성 5초 초과 → 누락 index 경고", any('누락 index=[1]' in m for m in h.msgs))
    check("  수신 상태 = 수신 중(1)", a.state == MISSION_RECEIVING)
