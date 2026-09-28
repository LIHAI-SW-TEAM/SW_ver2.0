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


# ══════════════════════════════════════════════════════════════
#  [3-1] codex 2차 리뷰 재현 시나리오 (회귀 방지)
# ══════════════════════════════════════════════════════════════
def test_review_regressions():
    print("\n[3-1] 2차 교차검토 지적 사항 재현 → 수정 확인")
    lat0, lon0 = 37.5000000, 127.0000000

    def LL(n, e):
        return local_to_latlon(n, e, lat0, lon0)

    def mon(points, **kw):
        m = RouteMonitor(**kw)
        m.home = (lat0, lon0)
        m.set_mission([{'lat': la, 'lon': lo, 'alt': 0} for la, lo in (LL(n, e) for n, e in points)], 1, 'file')
        return m

    def fly(m, path, t0=0.0, dt=0.1, **kw):
        t = t0
        for n, e in path:
            la, lo = LL(n, e)
            m.check(tel(la, lo, **kw), 0x11, now=t)
            t += dt
        return t

    # #1 새 미션 수신 중이면 이전 경로로 판정하지 않는다
    m = mon([(100, 0)])
    newB = wp_list([LL(0, 100), LL(100, 100)], mission_id=2)
    m.on_mission_frame(0x18, newB[0], now=0.0)                    # 2개 중 1개만 수신
    t = fly(m, [(50, 100)] * 40)
    check("#1 새 미션 미완성 — 이전 경로로 판정 안 함(경보 없음)", not m.active and not m.gate_open,
          f"mission_state={m.mission_state}")
    m.on_mission_frame(0x18, newB[1], now=t)
    fly(m, [(50, 100)] * 40, t0=t, mot=0)                          # 디스암 상태에서 완성 → 적용
    check("  완성되면 새 경로 적용", m.mission_id == 2 and m.route_ready)
    m2 = mon([(100, 0)])
    bad = wp_list([LL(0, 100), LL(100, 100)], mission_id=3)
    bad = [p[:14] + struct.pack('<H', struct.unpack_from('<H', p, 14)[0] ^ 0xFFFF) for p in bad]  # 목록 전체 같은 틀린 CRC
    for p in bad:
        m2.on_mission_frame(0x18, p, now=0.0)
    fly(m2, [(50, 100)] * 40)
    check("#1 새 미션 CRC 오류 — 이전 경로로 판정 안 함", not m2.active and m2.mission_state == MISSION_ERROR)

    # #2 평행 왕복 경로에서 순간 GPS 오차 → 미래 구간으로 잘못 건너뛰지 않는다
    m = mon([(100, 0), (100, 30), (0, 30)])
    path = [(n, 0.0) for n in range(0, 50, 1)] + [(50, 16)] + [(n, 0.0) for n in range(50, 100, 1)]
    fly(m, [(0, 0)] * 25 + path)
    check("#2 평행 구간 근처 순간 튐 16 m — 구간 유지 · 경보 없음",
          not m.active and m.alert_count == 0 and m.segment in (0, 1), f"seg={m.segment} max={m.max_xtrack_m:.1f}")
    # 그래도 정상적으로 코너를 돌면 진행한다
    m = mon([(100, 0), (100, 30), (0, 30)])
    fly(m, [(0, 0)] * 25 + [(n, 0.0) for n in range(0, 101, 1)] + [(100.0, e) for e in range(0, 31, 1)]
        + [(n, 30.0) for n in range(100, -1, -1)])
    check("  정상 코너 진행 — 마지막 구간(#2)까지 진행 · 경보 없음", m.segment == 2 and not m.alert_count,
          f"seg={m.segment}")

    # #3 v4 프로토콜 — 0x16 Byte5 = Flight Mode, 자이로 = 0x14 Byte 9~14
    from parsers.universal_parser import UniversalParser
    up = UniversalParser()
    r16 = up.parse_message(0x16, bytes([1, 1, 2]) + bytes(13))
    check("#3 0x16 Byte5 → flight_mode (2 = Emergency)", r16['flight_mode'] == 2 and r16['gcs_status'] == 1)
    r14 = up.parse_message(0x14, struct.pack('<hhhhhh', 100, 200, -300, 57, -12, 3) + bytes(4))
    check("#3 0x14 Byte 9~14 → 자이로 deg/s (×0.01)",
          abs(r14['gyro_x'] - 0.57) < 1e-9 and abs(r14['gyro_y'] + 0.12) < 1e-9 and abs(r14['target_z'] + 3.0) < 1e-9)
    check("#3 0x13 에는 자이로가 없다", 'gyro_x' not in (up.parse_message(0x13, bytes(16)) or {}))

    # #4 0x11 만 끊기고 다른 메시지는 계속 → 게이트 닫힘
    m = mon([(100, 0)])
    t = fly(m, [(0, 0)] * 25 + [(10, 0)] * 5)
    was = m.gate_open
    x = tel(*LL(10, 0))
    for i in range(10):
        m.check(x, 0x17, now=t + i * 0.1)
    check("#4 0x11 0.5 s 넘게 중단 → route_gate=0", was and not m.gate_open,
          f"{m.get_status_fields()['route_gate']}")

    # #6 FC 송신 실패 후 재전송 (v4 펄스)
    from communication.error_sender import ErrorSender
    from config.error_config import ErrorType
    class FakeSerial:
        def __init__(self): self.is_open, self.frames = False, []
        def write(self, b): self.frames.append(bytes(b))
        def flush(self): pass
    es = ErrorSender(send_enabled=True, auto_send={'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True})
    es.serial_conn = FakeSerial()
    es.connect = lambda: False
    es.set_error(ErrorType.POSITION_CONTROL_ERROR, True, source='route', now=0.0)   # 포트 닫힘 → 실패
    check("#6 송신 실패 시 프레임 없음 · 큐에 대기", not es.serial_conn.frames and es.pending() == 2)
    es.serial_conn.is_open = True
    es.tick(now=1.0)
    es.tick(now=1.11)                       # 정상은 에러 송신 성공(1.0 s) 100 ms 뒤
    fr = es.serial_conn.frames
    check("  포트 복구 후 재전송 — 에러 ×3 (Byte9=1) → 정상 ×3 순서",
          len(fr) == 6 and all(x[9] == 1 for x in fr[:3]) and all(_flags(x) == [] for x in fr[3:]))
    check("  재전송 후 대기 없음", es.pending() == 0)

    # #7 수동 주입(hold) 플래그는 자동 판정 해제에 지워지지 않는다 (latch 방식)
    es = ErrorSender(send_enabled=True, send_mode='latch', auto_send={'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True})
    es.serial_conn = FakeSerial(); es.serial_conn.is_open = True
    es.send_manual({ErrorType.POSITION_CONTROL_ERROR: True}, mode='hold', now=0.0)
    es.set_error(ErrorType.POSITION_CONTROL_ERROR, True, source='route', now=0.1)
    es.set_error(ErrorType.POSITION_CONTROL_ERROR, False, source='route', now=0.2)
    check("#7 [latch] 자동 해제 후에도 수동 플래그 유지 (byte 9 = 1)", es.serial_conn.frames[-1][9] == 1)
    es.send_manual({ErrorType.POSITION_CONTROL_ERROR: False}, mode='hold', now=0.3)
    check("  수동 --off 로만 내려감 (byte 9 = 0)", es.serial_conn.frames[-1][9] == 0)
    es.set_error(ErrorType.POSITION_CONTROL_ERROR, True, source='route', now=0.4)
    es.send_manual({ErrorType.POSITION_CONTROL_ERROR: False}, mode='hold', now=0.5)
    check("  수동 --off 는 자동 판정 플래그를 지우지 않음 (byte 9 = 1)",
          es.serial_conn.frames[-1][9] == 1 and es.current_errors[ErrorType.POSITION_CONTROL_ERROR])
    es.clear_all_errors(now=0.6)
    check("  --clear 는 전부 강제 해제 (byte 9 = 0)", es.serial_conn.frames[-1][9] == 0)

    # #7b 같은 비트를 쓰는 판정끼리 서로 해제하지 않는다 (source 별 상태)
    es = ErrorSender(send_enabled=True, auto_send={'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True})
    es.set_error(ErrorType.IMU_ERROR, True, source='vibration', now=0.0)
    es.set_error(ErrorType.IMU_ERROR, True, source='sensor_freeze:ACC', now=0.0)
    es.set_error(ErrorType.IMU_ERROR, False, source='vibration', now=0.1)
    check("#7b 진동 해제돼도 가속도 동결이 남아 있으면 IMU 감지 유지",
          es.current_errors[ErrorType.IMU_ERROR])

    # #6b 포트가 닫혀 있으면 재연결을 시도한다 (5 s 간격)
    es = ErrorSender(send_enabled=True, auto_send={'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True})
    calls = []
    def fake_connect():
        calls.append(1)
        es.serial_conn = FakeSerial(); es.serial_conn.is_open = True
        return True
    es.connect = fake_connect
    es.set_error(ErrorType.GPS_ERROR, True, source='gps', now=10.0)    # serial_conn None → 재연결
    check("#6b 포트 미연결 → 재연결 후 송신", calls and es.serial_conn.frames
          and es.serial_conn.frames[-1][4] == 1)

    # 펄스 세부 — 100 ms 안에 다른 비트가 켜지면 합쳐서 다시 보내고 정상은 뒤로 미룬다
    es = ErrorSender(send_enabled=True, auto_send={'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True})
    es.serial_conn = FakeSerial(); es.serial_conn.is_open = True
    es.set_error(ErrorType.IMU_ERROR, True, source='imu', now=0.0)
    es.set_error(ErrorType.GPS_ERROR, True, source='gps', now=0.05)
    es.tick(now=0.12)
    # 정상 타이머는 마지막 에러 송신 성공(0.05 s)부터 100 ms → 0.15 s
    check("펄스 병합 — 50 ms 뒤 GPS 추가: 두 번째 에러 패킷에 IMU+GPS, 정상은 0.15 s 에",
          len(es.serial_conn.frames) == 6 and _flags(es.serial_conn.frames[5]) == [4, 5])
    es.tick(now=0.16)
    check("  0.15 s 에 정상 ×3", len(es.serial_conn.frames) == 9 and _flags(es.serial_conn.frames[-1]) == [])
    es.set_error(ErrorType.IMU_ERROR, False, source='imu', now=0.5)
    check("  해제(하강 에지)는 송신 안 함 (pulse)", len(es.serial_conn.frames) == 9)
    es.set_error(ErrorType.IMU_ERROR, True, source='vibration', now=0.6)
    check("  같은 비트(IMU)를 2 s 안에 다른 판정이 다시 켜도 중복 펄스 없음", len(es.serial_conn.frames) == 9)
    es.set_error(ErrorType.IMU_ERROR, False, source='vibration', now=0.7)
    es.set_error(ErrorType.IMU_ERROR, True, source='vibration', now=3.0)
    es.tick(now=3.2)
    check("  2 s 지나 다시 켜지면 새 펄스", len(es.serial_conn.frames) == 15)
    # 재연결로 에러가 늦게 나가도 정상 패킷이 앞지르지 않는다
    es = ErrorSender(send_enabled=True, auto_send={'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True})
    es.serial_conn = FakeSerial(); es.connect = lambda: False
    es.set_error(ErrorType.GPS_ERROR, True, source='gps', now=0.0)
    es.tick(now=0.2)                                         # 포트 닫힘 — 아무것도 못 보냄
    es.serial_conn.is_open = True
    es.tick(now=0.6)
    fr = es.serial_conn.frames
    check("  늦은 송신: 에러 ×3 먼저, 정상은 그 뒤 100 ms 까지 보류",
          len(fr) == 3 and fr[0][4] == 1 and es.pending() == 1)
    es.tick(now=0.71)
    check("  … 그리고 100 ms 뒤 정상 ×3", len(es.serial_conn.frames) == 6 and _flags(es.serial_conn.frames[-1]) == [])
    off = ErrorSender(send_enabled=True, auto_send={**{'gps': True, 'imu': True, 'battery': True, 'sensor_freeze': True, 'vibration': True, 'route': True}, 'route': False})
    off.serial_conn = FakeSerial(); off.serial_conn.is_open = True
    off.set_error(ErrorType.POSITION_CONTROL_ERROR, True, source='route', now=0.0)
    check("auto_send.route=false → 송신 안 함 · 감지는 기록",
          not off.serial_conn.frames and off.current_errors[ErrorType.POSITION_CONTROL_ERROR])

    # #8 NTP 로 벽시계가 뒤로 가도 지속시간 판정 유지 (monotonic)
    import error_detection.route_monitor as RMmod
    m = mon([(100, 0)])
    clock = {'mono': 100.0, 'wall': 1_700_000_000.0}
    real_time, real_mono = RMmod.time.time, RMmod.time.monotonic
    RMmod.time.time = lambda: clock['wall']
    RMmod.time.monotonic = lambda: clock['mono']
    try:
        for i in range(60):
            la, lo = LL(50, 0 if i < 30 else 30)
            m.check(tel(la, lo), 0x11)
            clock['mono'] += 0.1
            clock['wall'] += 0.1 if i != 40 else -30.0             # 이탈 1초 째에 벽시계 30초 역행
    finally:
        RMmod.time.time, RMmod.time.monotonic = real_time, real_mono
    check("#8 벽시계 30 s 역행에도 경보 정상 발생", m.active)

    # #10 디스암(0x17) 즉시 게이트·편차 표시 내림
    m = mon([(100, 0)])
    t = fly(m, [(0, 0)] * 25 + [(50, 10)] * 5)
    was = (m.gate_open, round(m.xtrack_m))
    m.check(tel(*LL(50, 10), mot=0), 0x17, now=t)
    check("#10 0x17 디스암 → 즉시 route_gate=0 · xtrack=0", was == (True, 10)
          and not m.gate_open and m.xtrack_m == 0.0, f"before={was}")

    # #2 시작 구간 — 첫 구간 근처에서 게이트가 열리면 첫 구간부터 (평행 미래 구간이 더 가까워도)
    m = mon([(100, 0), (100, 8), (0, 8)])                       # 8 m 간격 평행 왕복
    fly(m, [(0, 5.0)] * 21)            # 유예 2.0 s 직후 첫 판정 — 첫 구간 5 m, 미래 구간(#2) 3 m
    check("#2 시작 구간 = 첫 구간 (더 가까운 평행 미래 구간을 고르지 않음)", m.segment == 0,
          f"seg={m.segment}")

    # #9 include_home=false + WP 1개 거부
    m = RouteMonitor(include_home=False)
    ok = m.set_mission([{'lat': LL(100, 0)[0], 'lon': LL(100, 0)[1], 'alt': 0}], 1, 'file')
    check("#9 include_home=false + WP 1개 → 거부", not ok and not m.has_route)

    # #10 새 미션에서 편차·최대편차 초기화
    m = mon([(100, 0)])
    fly(m, [(0, 0)] * 25 + [(50, 40)] * 20)
    before = m.max_xtrack_m
    m.set_mission([{'lat': LL(0, 100)[0], 'lon': LL(0, 100)[1], 'alt': 0}], 9, 'fc') if not m._armed else None
    fly(m, [(0, 0)] * 2, t0=100, mot=0)
    m.set_mission([{'lat': LL(0, 100)[0], 'lon': LL(0, 100)[1], 'alt': 0}], 9, 'file')
    check("#10 새 미션 적용 시 편차 통계 초기화", before > 30 and m.max_xtrack_m == 0.0 and m.segment == -1)

    # 설정값 검증
    m = RouteMonitor(threshold_m=-1, trigger_s=-1, allowed_flight_modes=2)
    check("설정 검증 — 음수 임계·지속은 기본값, flight_modes 정수 허용",
          m.threshold_m == 20.0 and m.trigger_s == 1.0 and m.allowed_flight_modes == (2,))
    from config.system_config import SystemConfig
    import tempfile, json as _j
    with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
        _j.dump({'route_monitor': {'flight_modes': 2, 'threshold_m': 25}}, f)
    sc = SystemConfig(f.name)
    os.remove(f.name)
    check("설정 로드 — flight_modes: 2 (배열 아님)도 적용, 다른 키 유지",
          sc.route_monitor.flight_modes == (2,) and sc.route_monitor.threshold_m == 25)


# ══════════════════════════════════════════════════════════════
#  [4] HILS 재생
# ══════════════════════════════════════════════════════════════
def find_hils():
    env = os.environ.get('HILS_DIR')
    cands = [env] if env else []
    cands += [os.path.join(ROOT, '..', 'AI모델', 'HILS_시뮬레이션'),
              os.path.join(ROOT, '..', 'HILS_시뮬레이션'),
              os.path.join(ROOT, 'HILS_시뮬레이션')]
    for p in cands:
        if p and os.path.isdir(os.path.join(p, 'csv')):
            return os.path.normpath(p)
    return None


def load(base, name):
    with open(os.path.join(base, 'csv', name + '.csv'), newline='') as f:
        return list(csv.DictReader(f))


def rdp(pts, eps):
    """Ramer–Douglas–Peucker 단순화."""
    if len(pts) < 3:
        return pts
    a, b = pts[0], pts[-1]
    dmax, idx = -1.0, 0
    for i in range(1, len(pts) - 1):
        d = point_to_segment(pts[i][0], pts[i][1], a[0], a[1], b[0], b[1])
        if d > dmax:
            dmax, idx = d, i
    if dmax > eps:
        return rdp(pts[:idx + 1], eps)[:-1] + rdp(pts[idx:], eps)
    return [a, b]


def fc_origin(rows):
    """FC 로컬 좌표(GPS_*_dist, Target_Position_*) 의 원점 위경도.

    파일 첫 행은 FC 홈이 아닐 수 있다(normal_03 은 첫 행이 홈에서 약 23 m).
    위경도와 GPS_north/east_dist 의 관계로 원점을 역산한다(미션 구간 중앙값).
    """
    la, lo = [], []
    for r in rows:
        if r['Flight_Mode'] != '2':
            continue
        lat, lon = float(r['Latitude']), float(r['Longitude'])
        n, e = float(r['GPS_north_dist']), float(r['GPS_east_dist'])
        la.append(lat - math.degrees(n / EARTH_RADIUS_M))
        lo.append(lon - math.degrees(e / (EARTH_RADIUS_M * math.cos(math.radians(lat)))))
    la.sort(); lo.sort()
    return la[len(la) // 2], lo[len(lo) // 2]


def route_from_flight(rows):
    """미션 구간 추종점 궤적 → 웨이포인트(위경도). 첫 점(이륙 직후 호버점)은 홈 구간이 대신한다."""
    lat0, lon0 = fc_origin(rows)
    tr = [(float(r['Target_Position_X']), float(r['Target_Position_Y']))
          for r in rows if r['Flight_Mode'] == '2']
    simp = rdp(tr[::5], 1.0)
    return [{'lat': la, 'lon': lo, 'alt': 0.0}
            for la, lo in (local_to_latlon(n, e, lat0, lon0) for n, e in simp)], simp


class Perp:
    """진행 방향의 수직(왼쪽)으로 dist(t) 만큼 밀어낸 합성 이탈.

    고정 방향으로 밀면 코너를 돈 뒤 '경로를 따라' 밀리는 셈이 되어 이탈이 아니게 된다.
    진행 방향은 HILS 의 GPS 속도로 정한다(저속이면 직전 방향 유지).
    """
    def __init__(self, dist_fn, side=+1):
        self.dist_fn = dist_fn
        self.side = side            # +1 = 진행 방향 왼쪽, -1 = 오른쪽
        self.u = (1.0, 0.0)

    def __call__(self, t, n, e, r):
        vn, ve = float(r['GPS_north_speed']), float(r['GPS_east_speed'])
        sp = math.hypot(vn, ve)
        if sp > 0.3:
            self.u = (vn / sp, ve / sp)
        d = self.dist_fn(t) * self.side
        return -self.u[1] * d, self.u[0] * d


def replay(rows, waypoints, offset=None, cfg=None):
    """offset(t, n, e, row) -> (dn, de) 로 위치를 합성 변형할 수 있다."""
    m = RouteMonitor(**(cfg or {}))
    alerts = []
    m.set_alert_sink(alerts.append)
    m.set_mission(waypoints, mission_id=1, source='file')
    lat0, lon0 = float(rows[0]['Latitude']), float(rows[0]['Longitude'])
    for r in rows:
        t = float(r['t_s'])
        la, lo = float(r['Latitude']), float(r['Longitude'])
        if offset:
            n, e = latlon_to_local(la, lo, lat0, lon0)
            dn, de = offset(t, n, e, r)
            la, lo = local_to_latlon(n + dn, e + de, lat0, lon0)
        x = tel(la, lo, mot=int(float(r['Motor1'])), mode=int(float(r['Flight_Mode'])),
                nsv=int(float(r['numSV'])))
        m.check(x, 0x11, now=t)
    first = next((a for a in alerts if a['active'] == 1), None)
    return m, first, alerts


def test_hils():
    print("\n[4] HILS 재생 — 실비행 오탐 + 합성 이탈 검출")
    base = find_hils()
    if base is None:
        print("  SKIP  HILS 데이터 없음 (HILS_DIR 환경변수 또는 ../AI모델/HILS_시뮬레이션)")
        return
    with open(os.path.join(base, 'labels.csv'), newline='', encoding='utf-8-sig') as f:
        labels = {r['file'].replace('.csv', ''): r for r in csv.DictReader(f)}

    flights = {n: load(base, n) for n in labels}
    # 미션 2종: WP4 = normal_01 · imu_01 · frz_02,  WP5 = 나머지 (HILS README §1)
    wp4 = {'normal_01', 'imu_01', 'frz_02'}
    routes = {}
    for src in ('normal_01', 'normal_02', 'normal_03'):
        routes[src], simp = route_from_flight(flights[src])
        print(f"        복원 경로 {src}: 꼭짓점 {len(simp)}개  "
              + " → ".join(f"({n:.0f},{e:.0f})" for n, e in simp))

    def route_for(name):
        if name in wp4:
            return routes['normal_01']               # WP4 완주 비행은 normal_01 뿐
        return routes['normal_03'] if name == 'normal_02' else routes['normal_02']

    print(f"\n        {'비행':10s} {'라벨':14s} {'최대편차':>8s}  결과")
    fp = 0
    for name in sorted(flights):
        m, first, _ = replay(flights[name], route_for(name))
        lab = labels[name]['label']
        res = '경보 없음' if first is None else f"경보 t={first['time_ns']/1e9:.1f}s ({first['value']:.1f} m)"
        if first and lab == 'NORMAL':
            fp += 1
        print(f"        {name:10s} {lab:14s} {m.max_xtrack_m:7.1f}m  {res}")
    normal_fp = sum(1 for n in flights if labels[n]['label'] == 'NORMAL'
                    and replay(flights[n], route_for(n))[1])
    check("정상 6비행 오탐 0 (progress)", normal_fp == 0, f"{normal_fp}/6")
    nfp = sum(1 for n in flights if labels[n]['label'] == 'NORMAL'
              and replay(flights[n], route_for(n), cfg={'mode': 'nearest'})[1])
    check("정상 6비행 오탐 0 (nearest)", nfp == 0, f"{nfp}/6")
    allfp = sum(1 for n in flights if replay(flights[n], route_for(n))[1])
    check("19비행 전체 — 실제 경로 이탈이 없으므로 경보 0", allfp == 0, f"{allfp}/19")
    maxdev = max(replay(flights[n], route_for(n))[0].max_xtrack_m
                 for n in flights if labels[n]['label'] == 'NORMAL')
    check("정상 비행 최대 편차가 기준(20 m)의 절반 미만", maxdev < 10.0, f"{maxdev:.1f} m")

    # 합성 이탈 — 미션 중간 시점에서 동쪽으로 이탈
    rows = flights['normal_04']
    ts = [float(r['t_s']) for r in rows if r['Flight_Mode'] == '2']
    t_inj = ts[0] + (ts[-1] - ts[0]) * 0.4
    route = route_for('normal_04')

    def step(dist):
        return Perp(lambda t: dist if t >= t_inj else 0.0)

    for dist, expect in ((25.0, True), (40.0, True), (12.0, False)):
        _, first, _ = replay(rows, route, offset=step(dist))
        if expect:
            lat = (first['time_ns'] / 1e9 - t_inj) if first else None
            check(f"계단 이탈 {dist:.0f} m → 검출", first is not None,
                  f"지연 {lat:.2f}s" if lat is not None else "미검출")
            if lat is not None:
                check("  검출 지연 ≤ trigger_s+0.2s", lat <= 1.2, f"{lat:.2f}s")
        else:
            check(f"계단 이탈 {dist:.0f} m (기준 미만) → 경보 없음", first is None)

    # 완만한 표류 0.5 m/s — 경로 편차가 20 m 를 넘는 시각 + 1 s 근처에서 검출되어야 한다
    # HILS 미션은 반시계(좌회전) 사각형 38 x 25 m 이다. 바깥쪽(오른쪽) 표류로 검증한다.
    # 안쪽은 어느 점이든 경로에서 12.5 m 이내라 20 m 이탈이 물리적으로 생기지 않는다(한계).
    m, first, _ = replay(rows, route, offset=Perp(lambda t: max(0.0, t - t_inj) * 0.5, side=-1))
    lat = first['time_ns'] / 1e9 - t_inj if first else None
    check("완만한 표류 0.5 m/s (바깥쪽) → 검출", first is not None,
          f"이탈 시작 후 {lat:.1f}s, 편차 {first['value']:.1f} m (20 m 도달 40s + 지속 1s)" if first else "")
    if lat is not None:
        check("  표류 검출 시각이 이론값(41s) ±2s", abs(lat - 41.0) <= 2.0, f"{lat:.1f}s")
    for side, nm in ((+1, '왼쪽'), (-1, '오른쪽')):
        _, first, _ = replay(rows, route, offset=step(25.0).__class__(lambda t: 25.0 if t >= t_inj else 0.0, side=side))
        check(f"계단 이탈 25 m {nm} → 검출", first is not None)

    # 짧은 튐(GPS 순간 오차) 0.5 s 동안 30 m → 경보 없음
    _, first, _ = replay(rows, route,
                         offset=Perp(lambda t: 30.0 if t_inj <= t < t_inj + 0.5 else 0.0))
    check("0.5s 순간 튐 30 m → 경보 없음 (지속시간 필터)", first is None)


# ══════════════════════════════════════════════════════════════
#  [5] 통합 — main.py 시스템에 FC 바이트 프레임 주입
# ══════════════════════════════════════════════════════════════
def test_e2e():
    print("\n[5] 통합 — main.FCTelemetrySystem 에 실제 20B 프레임 주입 (UART·InfluxDB 없이)")
    import time as _t
    import main as app
    sysm = app.FCTelemetrySystem()
    rm = sysm.system_monitor.route_monitor
    rm.settle_s, rm.trigger_s = 0.3, 0.3          # 실시간 진행이라 짧게
    points = []
    sysm.batch_writer.write_data = lambda p: points.append(p) or True
    # start() 가 하는 연결 중 UART·InfluxDB 를 제외한 부분
    sysm.system_monitor.set_alert_sink(sysm._emit_alert)
    sysm.fc_receiver.add_data_callback(sysm._on_telemetry_received)
    rx = sysm.fc_receiver

    lat0, lon0 = 37.5000000, 127.0000000
    wps = [local_to_latlon(n, e, lat0, lon0) for n, e in [(100, 0), (100, -100)]]
    for p in wp_list(wps, mission_id=21):
        rx._parse_message(build_frame(0x18, p))
    check("0x18 프레임 → 경로 설정", rm.mission_id == 21 and len(rm.waypoints) == 2)

    def f11(n, e, nsv=12):
        la, lo = local_to_latlon(n, e, lat0, lon0)
        pl = struct.pack('<llhhhBB', int(round(la * 1e7)), int(round(lo * 1e7)),
                         int(n * 100), int(e * 100), 0, 0, nsv)
        return build_frame(0x11, pl[:16])
    f16 = build_frame(0x16, bytes([1, 1, 1]) + bytes(13))           # byte5 = flight_mode 1 (Auto)
    f17 = build_frame(0x17, struct.pack('<hhhhhh', 1500, 1500, 1500, 1500, 0, 0) + bytes(4))

    def run(sec, n, e):
        end = _t.time() + sec
        while _t.time() < end:
            for fr in (f16, f17, f11(n, e)):
                rx._parse_message(fr)
            _t.sleep(0.02)
    run(0.6, 0, 0)                 # 홈 설정 + 유예
    run(0.6, 50, 0)
    check("경로 위 — 경보 없음", not rm.active and rm.gate_open, f"xtrack={rm.xtrack_m:.1f} m")
    run(0.8, 50, 30)
    check("30 m 이탈 → 경보", rm.active, f"xtrack={rm.xtrack_m:.1f} m")
    tele = [p for p in points if p['measurement'] == 'fc_telemetry']
    alerts = [p for p in points if p['measurement'] == 'fc_alerts'
              and p['tags'].get('alert_type') == 'route_deviation']
    last = tele[-1]['fields'] if tele else {}
    check("fc_telemetry 에 error_route_deviation=1 · route_xtrack_m 기록",
          last.get('error_route_deviation') == 1 and last.get('route_xtrack_m', 0) > 20,
          f"{ {k: last.get(k) for k in ('error_route_deviation', 'route_xtrack_m', 'route_gate', 'route_segment', 'route_mission_state')} }")
    check("fc_alerts 에 route_deviation 발생 기록", any(a['fields']['active'] == 1 for a in alerts))
    lp = sysm.batch_writer._to_line_protocol(tele[-1]) if tele else ''
    check("Line Protocol 변환 정상", lp and 'error_route_deviation=1' in lp and 'route_xtrack_m=' in lp)
    es = sysm.system_monitor.error_sender
    check("FC 회신 기본 차단 — 감지는 기록, 송신 패킷 0",
          es.current_errors.get(__import__('config.error_config', fromlist=['ErrorType']).ErrorType.POSITION_CONTROL_ERROR)
          and es.sent_packets == 0)


def main():
    print("=" * 74)
    print("웨이포인트 경로 이탈 감지 검증")
    print("=" * 74)
    test_geometry()
    test_frames()
    test_logic()
    test_review_regressions()
    test_hils()
    test_e2e()
    print("\n" + "=" * 74)
    print(f"결과: {PASS}/{PASS + FAIL} PASS" + ("  — 전부 통과" if FAIL == 0 else f"  — {FAIL} 실패"))
    print("=" * 74)
    return 1 if FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
