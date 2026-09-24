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


# ══════════════════════════════════════════════════════════════
#  [3] 판정 로직
# ══════════════════════════════════════════════════════════════
def test_logic():
    print("\n[3] 판정 로직 (지속시간 · 히스테리시스 · 게이팅)")
    lat0, lon0 = 37.5000000, 127.0000000
    wps = [{'lat': la, 'lon': lo, 'alt': 0.0} for la, lo in
           [local_to_latlon(100, 0, lat0, lon0)]]
    alerts = []
    m = RouteMonitor(include_home=True)
    m.set_alert_sink(alerts.append)
    m.home = (lat0, lon0)
    m.set_mission(wps, mission_id=1, source='file')

    def at(e_off, t, **kw):
        la, lo = local_to_latlon(50, e_off, lat0, lon0)
        m.check(tel(la, lo, **kw), 0x11, now=t)

    t = 0.0
    for _ in range(30):                    # 경로 위 (편차 0) 3초
        at(0, t); t += 0.1
    check("경로 위 비행 — 경보 없음", not m.active and m.xtrack_m < 0.5, f"{m.xtrack_m:.2f} m")

    # 안정화 유예: 게이트가 막 열린 새 모니터는 2초간 판정하지 않는다
    ms = RouteMonitor()
    ms.home = (lat0, lon0)
    ms.set_mission(wps, mission_id=1, source='file')
    la, lo = local_to_latlon(50, 40, lat0, lon0)
    for i in range(16):
        ms.check(tel(la, lo), 0x11, now=i * 0.1)
    check("  유예 중(1.5 s)에는 route_gate=0 (대시보드에 '판정 중 · 0 m' 로 보이지 않게)",
          not ms.gate_open and ms.get_status_fields()['route_gate'] == 0)
    for i in range(16, 29):
        ms.check(tel(la, lo), 0x11, now=i * 0.1)
    check("게이트 열린 직후 2.0s 유예 — 이탈 상태여도 경보 안 함", not ms.active and ms.gate_open)
    for i in range(29, 32):
        ms.check(tel(la, lo), 0x11, now=i * 0.1)
    check("  유예 + 지속 1.0s 후 경보", ms.active)

    for _ in range(5):                     # 25 m 이탈 0.5초 → 아직
        at(25, t); t += 0.1
    check("이탈 0.5초 — 아직 경보 안 함 (trigger 1.0s)", not m.active)
    t0 = t
    while not m.active and t < t0 + 3:
        at(25, t); t += 0.1
    check("이탈 1.0s 지속 → 경보", m.active and alerts and alerts[-1]['active'] == 1,
          f"{m.xtrack_m:.1f} m")

    for _ in range(30):                    # 17 m: 히스테리시스 구간 → 유지
        at(17, t); t += 0.1
    check("15~20 m 구간 — 경보 유지 (히스테리시스)", m.active)
    for _ in range(15):
        at(5, t); t += 0.1
    check("복귀 1.5s — 아직 유지 (clear 2.0s)", m.active)
    for _ in range(10):
        at(5, t); t += 0.1
    check("복귀 2.0s 지속 → 해제", not m.active and alerts[-1]['active'] == 0)

    for _ in range(30):                    # 19.5 m 오래 → 경보 없음
        at(19.5, t); t += 0.1
    check("19.5 m (기준 미만) — 경보 없음", not m.active)

    for _ in range(30):                    # 착륙 모드(4)에서는 판정 안 함
        at(40, t, mode=4); t += 0.1
    check("비행모드 4(착륙) — 판정 안 함", not m.active and not m.gate_open)
    for _ in range(30):
        at(40, t, nsv=4); t += 0.1
    check("GPS 위성 4개 — 판정 안 함", not m.active)
    for _ in range(30):
        at(40, t, mot=0); t += 0.1
    check("디스암 — 판정 안 함", not m.active)

    # 비행 중 새 미션 → 보류, 디스암 후 적용
    at(0, t, mot=1500); t += 0.1
    changed = m.set_mission([{'lat': lat0, 'lon': lon0 + 0.01, 'alt': 0}], mission_id=2, source='fc')
    check("비행 중 새 미션은 보류", not changed and m.mission_id == 1)
    at(0, t, mot=0); t += 0.1
    check("디스암 후 보류 미션 적용", m.mission_id == 2)

    f = {**m.get_error_fields(), **m.get_status_fields()}
    check("InfluxDB 필드 — 플래그는 int", isinstance(f['error_route_deviation'], int)
          and isinstance(f['route_gate'], int), str(f))
    check("상태값은 error_ 접두어를 쓰지 않음 (/^error_/ 패널 오염 방지)",
          list(m.get_error_fields()) == ['error_route_deviation']
          and not any(k.startswith('error_') for k in m.get_status_fields()))

    # flight_mode 의미 불일치 진단 — FC 가 1(Auto) 만 보내면 (2,) 게이트가 영원히 닫힌다
    import logging as _lg
    class H(_lg.Handler):
        def __init__(self): super().__init__(); self.msgs = []
        def emit(self, r): self.msgs.append(r.getMessage())
    md = RouteMonitor()
    h = H(); md.logger.addHandler(h)
    md.home = (lat0, lon0); md.set_mission(wps, mission_id=1, source='file')
    la, lo = local_to_latlon(50, 0, lat0, lon0)
    for i in range(700):
        md.check(tel(la, lo, mode=1), 0x11, now=i * 0.1)
    md.logger.removeHandler(h)
    check("게이트 60초 미개방 → flight_mode 진단 경고", any('flight_mode=[1]' in m for m in h.msgs))
    # 유예(2 s)만 반복하고 실제 판정은 못 한 경우에도 경고가 나가야 한다 (codex 지적)
    md = RouteMonitor()
    h = H(); md.logger.addHandler(h)
    md.home = (lat0, lon0); md.set_mission(wps, mission_id=1, source='file')
    for i in range(700):
        md.check(tel(la, lo, mode=2 if (i % 30) < 10 else 1), 0x11, now=i * 0.1)   # 1 s 씩만 미션 모드
    md.logger.removeHandler(h)
    check("  유예만 반복(실제 판정 0회) → 진단 경고", any('60초' in m for m in h.msgs))

    # 진행 구간 추적(progress) vs 전체 최단거리(nearest) — 되돌아가기
    #   경로 홈(0,0) → WP1(200,0) → WP2(200,-200) → WP3(0,-200)
    #   WP1 도착 후 다음 구간으로 가지 않고 왔던 길로 되돌아간다 (이미 지난 구간 위)
    big = [{'lat': la, 'lon': lo, 'alt': 0.0} for la, lo in
           (local_to_latlon(n, e, lat0, lon0) for n, e in [(200, 0), (200, -200), (0, -200)])]
    path = ([(n, 0.0) for n in range(0, 201, 2)] +           # 1구간 정상 비행
            [(200.0, -e) for e in range(0, 11, 2)] +           # 2구간 진입 10 m
            [(200 - n, -10.0 + n * 0.1) for n in range(0, 101, 2)])  # 되돌아감
    res = {}
    for mode in ('progress', 'nearest'):
        mm = RouteMonitor(mode=mode)
        mm.home = (lat0, lon0)
        mm.set_mission(big, 1, 'file')
        first = None
        for i, (n, e) in enumerate(path):
            la, lo = local_to_latlon(n, e, lat0, lon0)
            mm.check(tel(la, lo), 0x11, now=i * 0.1)     # 0x11 은 수십 Hz 로 들어온다
            if mm.active and first is None:
                first = (n, e)
        res[mode] = first
    check("progress — 지난 구간으로 되돌아가기 감지", res['progress'] is not None,
          f"감지 위치 N={res['progress'][0]:.0f} m" if res['progress'] else "")
    check("nearest — 되돌아가기 못 잡음 (모드 차이 확인)", res['nearest'] is None)

    # FC 회신 — v4: 경로 모니터는 항상 판정을 넘기고, 송신 여부는 ErrorSender 가 결정한다
    class FakeSender:
        def __init__(self): self.calls = []
        def set_error(self, et, s, source=None, now=None): self.calls.append((et.value, s, source))
    m3 = RouteMonitor(error_sender=(fs3 := FakeSender()))
    m3.home = (lat0, lon0); m3.set_mission(wps, 1, 'file')
    tt = 0.0
    for _ in range(40):                    # 안정화 2s + 지속 1s 이상
        la, lo = local_to_latlon(50, 30, lat0, lon0)
        m3.check(tel(la, lo), 0x11, now=tt); tt += 0.1
    check("경로 이탈 → Position_Control_Error 판정 전달 (source=route)",
          ('position_control_error', True, 'route') in fs3.calls)
