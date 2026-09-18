#!/usr/bin/env python3
"""
error_detection/route_monitor.py
웨이포인트 경로 이탈 감지

■ 동작

  비행 전에 FC 가 웨이포인트 목록을 1회 보낸다(0x18 MISSION_WP, 프레임당 1점).
  비행 중에는 0x11(GPS1) 의 위도·경도를 받을 때마다, 현재 위치에서
  "홈 → WP1 → WP2 → … → WPn" 폴리라인까지의 최단 수평거리(cross-track)를 구한다.
  그 거리가 threshold_m(기본 20 m)을 trigger_s 동안 계속 넘으면 경로 이탈 경보를 낸다.
  clear_m 아래로 clear_s 동안 들어오면 해제한다(히스테리시스).

     WP1 ────────── WP2
      │               │      ● 현재 위치
      │  ← 20 m →     │      최단거리 = 가장 가까운 구간까지의 수직거리
     홈              WP3     (구간 밖이면 가까운 끝점까지의 거리)

■ 왜 "현재 구간 추적"이 아니라 "전체 폴리라인 최단거리"인가

  FC 가 지금 몇 번째 웨이포인트로 가고 있는지는 패킷에 없다. 구간을 추정하면
  웨이포인트 도착 판정이 어긋나는 순간 멀쩡한 비행을 이탈로 오판한다.
  전체 폴리라인 최단거리는 추정이 필요 없어 오탐이 없다. 대신 "다른 구간 근처로
  지름길을 가는" 이상은 놓칠 수 있다(한계, docs 참고).

■ 게이팅 — 판정하지 않는 구간

  - 미션 미수신                         -> 기준 경로가 없음
  - 디스암(mot_1 < min_motor_pwm)        -> 지상
  - GPS 위성 수 부족 / 위경도 0          -> 위치를 믿을 수 없음 (GPS 상실은 다른 규칙 담당)
  - flight_mode 가 허용 목록 밖           -> 이륙·RTL·착륙은 FC 가 의도적으로 경로를 떠난다
    (FC 가 flight_mode 를 한 번도 채우지 않았으면 아밍만으로 판정 — freeze_monitor 와 동일 규칙)

■ FC 회신 (v4)

  감지·로그·InfluxDB(error_route_deviation, route_xtrack_m)·fc_alerts 는 항상 동작한다.
  FC 송신은 ErrorSender 가 결정한다: error_reporting.send_to_fc + auto_send.route (기본 차단).
  켜면 Position_Control_Error(Byte 9) 를 펄스로 보낸다(에러 ×3 → 100 ms → 정상 ×3).
■ 기준 (v4): 20 m 초과가 5 s 지속, 비행모드 Auto(1) 에서만 판정.
"""

import json
import math
import os
import struct
import time
import logging
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from config.error_config import ErrorType

EARTH_RADIUS_M = 6_371_000.0

# 0x18 MISSION_WP 프레임 (FC -> Jetson, 비행 전) — 프레임 byte 기준 (페이로드 = byte 3~18)
#   byte 3     wp_index   u8    0 부터
#   byte 4     wp_count   u8    전체 웨이포인트 수 (1 ~ MAX_WAYPOINTS)
#   byte 5-8   latitude   s32   x1e-7 deg
#   byte 9-12  longitude  s32   x1e-7 deg
#   byte 13-14 altitude   s16   x0.1 m (0x10 Altitude 와 같은 NED 규약 — 참고용, 판정에 미사용)
#   byte 15-16 mission_id u16   업로드마다 FC 가 바꾸는 번호
#   byte 17-18 list_crc   u16   목록 전체 CRC-16/CCITT-FALSE (기본 필수. require_crc=false 일 때만 0=생략)
#                               = 모든 WP 의 byte 5~14(10 B)를 index 순으로 이어붙인 값의 CRC
#   byte 19    checksum         기존 프레임 XOR
# FC 는 목록 전체를 비행 전에 3회 이상 반복 송신할 것을 권장한다(프레임 유실 대비).
MISSION_WP_MSG_ID = 0x18
MAX_WAYPOINTS = 100
ASSEMBLY_TIMEOUT_S = 5.0
_WP_STRUCT = struct.Struct('<BBllhHH')         # 16 바이트 (페이로드 전체)

# route_mission_state 값
MISSION_NONE, MISSION_RECEIVING, MISSION_READY, MISSION_ERROR = 0, 1, 2, 3


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, 반사 없음, xorout 0)."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def mission_list_crc(raw_points: Sequence[bytes]) -> int:
    """웨이포인트별 10 B(lat s32, lon s32, alt s16 — 리틀엔디안)를 index 순으로 이은 CRC."""
    return crc16_ccitt(b''.join(raw_points))


# ══════════════════════════════════════════════════════════════════
#  기하 (순수 함수)
# ══════════════════════════════════════════════════════════════════

def latlon_to_local(lat: float, lon: float,
                    ref_lat: float, ref_lon: float) -> Tuple[float, float]:
    """기준점 대비 (north_m, east_m). 수 km 범위에서 충분히 정확한 등거리 근사."""
    north = math.radians(lat - ref_lat) * EARTH_RADIUS_M
    east = math.radians(lon - ref_lon) * EARTH_RADIUS_M * math.cos(math.radians((lat + ref_lat) / 2.0))
    return north, east


def point_to_segment(px: float, py: float, ax: float, ay: float,
                     bx: float, by: float) -> float:
    """점 P 에서 선분 AB 까지 최단거리."""
    abx, aby = bx - ax, by - ay
    seg2 = abx * abx + aby * aby
    if seg2 == 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / seg2))
    return math.hypot(px - (ax + t * abx), py - (ay + t * aby))


def segment_info(p: Tuple[float, float], a: Tuple[float, float],
                 b: Tuple[float, float]) -> Tuple[float, float]:
    """(최단거리, 투영 위치 t). t<0 = 시작점 이전, t>1 = 끝점 지남."""
    abx, aby = b[0] - a[0], b[1] - a[1]
    seg2 = abx * abx + aby * aby
    if seg2 == 0.0:
        return math.hypot(p[0] - a[0], p[1] - a[1]), 1.0
    t = ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / seg2
    tc = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (a[0] + tc * abx), p[1] - (a[1] + tc * aby)), t


def distance_to_polyline(p: Tuple[float, float],
                         pts: Sequence[Tuple[float, float]]) -> Tuple[float, int]:
    """폴리라인 최단거리와 그 구간 번호(0 = pts[0]→pts[1]). 점 1개면 그 점까지 거리."""
    if not pts:
        return float('inf'), -1
    if len(pts) == 1:
        return math.hypot(p[0] - pts[0][0], p[1] - pts[0][1]), 0
    best, seg = float('inf'), -1
    for i in range(len(pts) - 1):
        d = point_to_segment(p[0], p[1], pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
        if d < best:
            best, seg = d, i
    return best, seg


# ══════════════════════════════════════════════════════════════════
#  0x18 프레임 조립
# ══════════════════════════════════════════════════════════════════

class WaypointAssembler:
    """0x18 프레임을 모아 완전한 웨이포인트 목록을 만든다.

    - 같은 mission_id 의 0..count-1 이 모두 모이면 완성(순서 무관).
    - 같은 index 가 **같은 내용**으로 다시 오면 무시(반복 송신 허용),
      **다른 내용**이면 서로 다른 목록이 섞인 것이므로 그 목록을 폐기한다.
    - mission_id 가 바뀌면 새 업로드로 보고 처음부터 다시 모은다.
    - 같은 mission_id 인데 count/list_crc 가 바뀌면 깨진 업로드로 보고 다시 모은다.
    - list_crc 가 0 이 아니면 완성 시 검증한다. 불일치면 폐기.
    - 마지막 프레임 후 ASSEMBLY_TIMEOUT_S 가 지나도 미완성이면 누락 index 를 경고한다.
    """

    def __init__(self, logger: Optional[logging.Logger] = None, require_crc: bool = True):
        self.logger = logger or logging.getLogger(__name__)
        # True: list_crc 를 항상 검증한다(0 도 값으로 취급). False: 0 이면 검증 생략(시험용).
        # CRC 없이는 같은 mission_id 의 서로 다른 목록 프레임이 섞여도 알 수 없다.
        self.require_crc = bool(require_crc)
        self.mission_id: Optional[int] = None
        self.count = 0
        self.crc = 0
        self.points: Dict[int, dict] = {}
        self.frames = 0
        self.rejected = 0
        self.errors = 0
        self.last_frame_t = 0.0
        self.state = MISSION_NONE
        self._timeout_warned = False

    @staticmethod
    def decode(payload: bytes) -> Optional[dict]:
        if len(payload) < _WP_STRUCT.size:
            return None
        idx, cnt, lat, lon, alt, mid, crc = _WP_STRUCT.unpack_from(payload, 0)
        return {'index': idx, 'count': cnt, 'lat': lat * 1e-7, 'lon': lon * 1e-7,
                'alt': alt * 0.1, 'mission_id': mid, 'crc': crc,
                'raw': bytes(payload[2:12])}

    def _restart(self, f):
        self.mission_id, self.count, self.crc = f['mission_id'], f['count'], f['crc']
        self.points = {}
        self._timeout_warned = False

    def add(self, payload: bytes, now: float) -> Optional[dict]:
        """프레임 1개 반영. 목록이 완성·검증되면 {'mission_id', 'waypoints'} 반환."""
        f = self.decode(payload)
        self.frames += 1
        self.last_frame_t = now
        if (f is None or not (1 <= f['count'] <= MAX_WAYPOINTS) or f['index'] >= f['count']
                or not (-90.0 <= f['lat'] <= 90.0) or not (-180.0 <= f['lon'] <= 180.0)
                or (f['lat'] == 0.0 and f['lon'] == 0.0)):
            self.rejected += 1
            return None

        if (f['mission_id'] != self.mission_id or f['count'] != self.count
                or f['crc'] != self.crc or not self.points and self.state != MISSION_RECEIVING):
            self._restart(f)
        self.state = MISSION_RECEIVING

        prev = self.points.get(f['index'])
        if prev is not None and prev['raw'] != f['raw']:
            self.errors += 1
            self.state = MISSION_ERROR
            self.logger.error(
                f"웨이포인트 목록 충돌: mission_id={f['mission_id']} index={f['index']} 의 "
                f"좌표가 서로 다르게 수신됨 — 목록 폐기, 재전송 대기")
            self.points = {}
            return None
        self.points[f['index']] = f

        if len(self.points) < self.count:
            return None

        raw = [self.points[i]['raw'] for i in range(self.count)]
        if (self.require_crc or self.crc) and mission_list_crc(raw) != self.crc:
            self.errors += 1
            self.state = MISSION_ERROR
            self.logger.error(
                f"웨이포인트 목록 CRC 불일치: mission_id={self.mission_id} "
                f"수신 0x{self.crc:04X} / 계산 0x{mission_list_crc(raw):04X} — 목록 폐기")
            self.points = {}
            return None

        wps = [{'lat': self.points[i]['lat'], 'lon': self.points[i]['lon'],
                'alt': self.points[i]['alt']} for i in range(self.count)]
        self.state = MISSION_READY
        self.points = {}           # 반복 송신된 같은 목록은 RouteMonitor 가 동일 미션으로 무시
        return {'mission_id': self.mission_id, 'waypoints': wps,
                'crc_checked': bool(self.require_crc or self.crc)}

    def poll(self, now: float):
        """미완성 목록이 타임아웃되면 누락 index 를 한 번 경고한다."""
        if (self.state == MISSION_RECEIVING and self.points and not self._timeout_warned
                and now - self.last_frame_t > ASSEMBLY_TIMEOUT_S):
            self._timeout_warned = True
            self.logger.warning(
                f"웨이포인트 목록 미완성: mission_id={self.mission_id} "
                f"{len(self.points)}/{self.count} 수신, 누락 index={self.missing()[:20]} "
                f"— FC 재전송 필요. 그때까지 경로 이탈 판정 안 함")

    def missing(self) -> List[int]:
        return [i for i in range(self.count) if i not in self.points]


# ══════════════════════════════════════════════════════════════════
#  모니터
# ══════════════════════════════════════════════════════════════════

class RouteMonitor:
    """웨이포인트 경로 이탈 모니터."""

    def __init__(self, error_sender=None, send_to_fc: bool = False,
                 threshold_m: float = 20.0, clear_m: float = 15.0,
                 trigger_s: float = 1.0, clear_s: float = 2.0,
                 allowed_flight_modes: Optional[Sequence[int]] = (2,),
                 min_motor_pwm: int = 1, min_num_sv: int = 6,
                 include_home: bool = True, gps_stale_s: float = 0.5,
                 enabled: bool = True, save_dir: Optional[str] = None,
                 mode: str = 'progress', settle_s: float = 2.0,
                 capture_m: float = 5.0, jump_confirm_s: float = 0.5,
                 require_crc: bool = True):
        self.logger = logging.getLogger(__name__)
        self.error_sender = error_sender
        self.send_to_fc = bool(send_to_fc)
        self.enabled = bool(enabled)

        # ── 설정값 검증 (잘못된 값이면 기본값으로 되돌리고 경고)
        def pos(name, v, default):
            try:
                v = float(v)
            except (TypeError, ValueError):
                v = -1.0
            if v > 0:
                return v
            self.logger.warning(f"route_monitor.{name}={v!r} 은 양수가 아님 — 기본값 {default} 사용")
            return default

        def nonneg(name, v, default):
            try:
                v = float(v)
            except (TypeError, ValueError):
                v = -1.0
            if v >= 0:
                return v
            self.logger.warning(f"route_monitor.{name}={v!r} 은 음수 — 기본값 {default} 사용")
            return default

        self.threshold_m = pos('threshold_m', threshold_m, 20.0)
        self.clear_m = min(pos('clear_m', clear_m, 15.0), self.threshold_m)
        self.trigger_s = nonneg('trigger_s', trigger_s, 1.0)
        self.clear_s = nonneg('clear_s', clear_s, 2.0)
        settle_s = nonneg('settle_s', settle_s, 2.0)
        gps_stale_s = pos('gps_stale_s', gps_stale_s, 0.5)
        # progress 모드: 앞 구간으로 "건너뛰기"는 그 구간에 capture_m 이내로 jump_confirm_s 동안
        # 붙어 있을 때만 한다. (순간 GPS 오차로 평행한 미래 구간에 잘못 넘어가면 되돌아올 수 없어
        #  정상 비행이 영구 오경보가 된다 — codex 2차 리뷰 지적)
        self.capture_m = min(pos('capture_m', capture_m, 5.0), self.clear_m)
        self.jump_confirm_s = nonneg('jump_confirm_s', jump_confirm_s, 0.5)
        self._jump_cand: Optional[Tuple[int, float]] = None
        if isinstance(allowed_flight_modes, int):
            allowed_flight_modes = (allowed_flight_modes,)
        self.allowed_flight_modes = tuple(allowed_flight_modes) if allowed_flight_modes else None
        self.min_motor_pwm = int(min_motor_pwm)
        self.min_num_sv = int(min_num_sv)
        self.include_home = bool(include_home)
        self.gps_stale_s = float(gps_stale_s)
        self.save_dir = save_dir
        # 게이트가 열린 직후(미션 진입·GPS 재획득·Jetson 재시작) 이 시간 동안은 판정을 유예한다
        self.settle_s = float(settle_s)
        self._gate_since: Optional[float] = None
        # 'progress': 현재 구간(+다음 구간)까지 거리. 구간은 앞으로만 진행 — 미션 구역 안쪽
        #             가로지르기·되돌아가기도 잡는다.
        # 'nearest' : 전체 폴리라인 최단거리. 구간 추적이 필요 없지만 구역 안쪽 이탈은 못 잡는다.
        self.mode = mode if mode in ('progress', 'nearest') else 'progress'
        self._seg_k: Optional[int] = None       # progress 모드의 현재 구간

        self.assembler = WaypointAssembler(self.logger, require_crc=require_crc)
        self.waypoints: List[dict] = []         # [{'lat','lon','alt'}]
        self.mission_id: Optional[int] = None
        self.mission_source = ''                # 'fc' | 'file'
        self._pending: Optional[dict] = None    # 비행 중 수신된 새 미션 (디스암 후 적용)

        self.home: Optional[Tuple[float, float]] = None
        self._fixed_home: Optional[Tuple[float, float]] = None   # 미션 파일에 명시된 홈
        self._ref: Optional[Tuple[float, float]] = None
        self._route_local: List[Tuple[float, float]] = []
        self.route_version = 0

        self._armed = False
        self._last_gps_t: Optional[float] = None
        self._over_since: Optional[float] = None
        self._under_since: Optional[float] = None

        self.active = False                     # 경보 상태
        self.gate_open = False
        self.xtrack_m = 0.0
        self.segment = -1
        self.max_xtrack_m = 0.0
        self.alert_count = 0
        self.next_wp_m = 0.0          # 다음 웨이포인트까지 수평거리
        self.next_wp_no = 0           # 다음 웨이포인트 번호 (1 부터, 0 = 없음)

        self.alert_sink: Optional[Callable[[dict], None]] = None
        self._wall = time.time()                # 마지막 check() 의 벽시계 (경보 기록 시각)

        # 진단: 아밍 중 관측된 flight_mode 값과, 게이트가 한 번도 안 열린 채 흐른 시간
        self.seen_flight_modes = set()
        self._armed_since: Optional[float] = None
        self._gate_ever_open = False
        self._gate_warned = False

    # ── 외부 연결 ────────────────────────────────────────────────
    def set_alert_sink(self, sink: Callable[[dict], None]):
        self.alert_sink = sink

    @property
    def has_route(self) -> bool:
        return bool(self.waypoints)

    @property
    def route_ready(self) -> bool:
        """판정 가능한 경로가 있는가.

        새 미션을 수신 중이거나 수신 오류(CRC·충돌)면 **이전 경로로 판정하지 않는다**.
        FC 가 새 경로로 날고 있을 수 있기 때문이다(codex 2차 리뷰 지적 — 이전 경로로 오경보).
        """
        return (self.has_route and len(self._route_local) >= 2
                and self.assembler.state not in (MISSION_RECEIVING, MISSION_ERROR))

    @property
    def mission_state(self) -> int:
        """0=미수신 1=수신 중 2=경로 준비됨 3=수신 오류(충돌·CRC). 수신 중/오류가 우선."""
        if self.assembler.state in (MISSION_RECEIVING, MISSION_ERROR):
            return self.assembler.state
        return MISSION_READY if self.has_route else MISSION_NONE

    # ── 미션 입력 ────────────────────────────────────────────────
    def on_mission_frame(self, message_id: int, payload: bytes, now: Optional[float] = None):
        """receiver 의 raw 핸들러 (0x18)."""
        now = time.monotonic() if now is None else float(now)
        done = self.assembler.add(payload, now)
        if done:
            self.set_mission(done['waypoints'], mission_id=done['mission_id'], source='fc')

    def load_mission_file(self, path: str) -> bool:
        """mission.json 폴백. FC 가 0x18 을 보내기 전까지(또는 못 보내면) 사용."""
        if not path or not os.path.exists(path):
            return False
        try:
            with open(path, 'r', encoding='utf-8') as f:
                m = json.load(f)
            wps = [{'lat': float(w['lat']), 'lon': float(w['lon']),
                    'alt': float(w.get('alt', 0.0))} for w in m['waypoints']]
            home = m.get('home')
            if home:
                self._fixed_home = (float(home['lat']), float(home['lon']))
                self.home = self._fixed_home
            return self.set_mission(wps, mission_id=m.get('mission_id'), source='file')
        except Exception as e:
            self.logger.error(f"미션 파일 로드 실패({path}): {e}")
            return False

    def set_mission(self, waypoints: List[dict], mission_id=None, source='fc') -> bool:
        if not waypoints:
            return False
        if not self.include_home and len(waypoints) < 2:
            # 구간이 없으면 "점까지 거리"가 되어 정상 직선 접근을 이탈로 본다
            self.logger.error("include_home=false 인데 웨이포인트가 1개 — 구간이 없어 경로로 쓸 수 없음")
            return False
        if (source == self.mission_source and mission_id == self.mission_id
                and waypoints == self.waypoints):
            return False                        # 반복 송신된 같은 미션
        if self._armed:
            # 비행 중 경로 교체는 판정 기준이 흔들린다 -> 착륙(디스암) 후 적용
            self._pending = {'waypoints': waypoints, 'mission_id': mission_id, 'source': source}
            self.logger.warning(f"비행 중 새 미션 수신(id={mission_id}, {len(waypoints)}점) — 디스암 후 적용")
            return False

        self.waypoints = list(waypoints)
        self.mission_id = mission_id
        self.mission_source = source
        self._pending = None
        self._rebuild_route()
        self._reset_timers()
        self._seg_k = None
        self._jump_cand = None
        self.xtrack_m, self.segment, self.max_xtrack_m = 0.0, -1, 0.0
        self.logger.info(
            f"경로 설정 [{source}] mission_id={mission_id} · 웨이포인트 {len(waypoints)}개 · "
            f"이탈 기준 {self.threshold_m:.0f} m / {self.trigger_s:.1f}s")
        if source == 'fc':
            self._save_mission()
        return True

    def _save_mission(self):
        """FC 에서 받은 미션을 기록으로 남긴다 (사후 분석·재현용)."""
        if not self.save_dir:
            return
        try:
            os.makedirs(self.save_dir, exist_ok=True)
            p = os.path.join(self.save_dir, f"mission_fc_{time.strftime('%Y%m%d_%H%M%S')}.json")
            with open(p, 'w', encoding='utf-8') as f:
                json.dump({'mission_id': self.mission_id, 'waypoints': self.waypoints},
                          f, ensure_ascii=False, indent=1)
        except Exception as e:
            self.logger.error(f"미션 기록 실패: {e}")

    def plan_points(self) -> List[dict]:
        """Grafana 지도용 계획 경로 점 목록 (홈 포함 시 index 0 = 홈)."""
        out = []
        if self.include_home and self.home:
            out.append({'kind': 'home', 'lat': self.home[0], 'lon': self.home[1]})
        out += [{'kind': 'wp', 'lat': w['lat'], 'lon': w['lon']} for w in self.waypoints]
        return out

    def _rebuild_route(self):
        self.route_version += 1            # 경로(홈 포함)가 바뀔 때마다 증가 — 지도 갱신 트리거
        pts = [(w['lat'], w['lon']) for w in self.waypoints]
        if self.include_home and self.home:
            pts = [self.home] + pts
        self._ref = pts[0] if pts else None
        self._route_local = [latlon_to_local(la, lo, *self._ref) for la, lo in pts] if pts else []

    # ── 게이팅 ──────────────────────────────────────────────────
    def _flight_mode_ok(self, t) -> bool:
        if self.allowed_flight_modes is None:
            return True
        fm = getattr(t, 'flight_mode', None)
        if fm is None:
            return True
        # v4 프로토콜: 0 은 유효한 Manual 이다(미채움 아님). 엄격히 허용 모드만 판정한다.
        return int(fm) in self.allowed_flight_modes

    # ── 평가 ────────────────────────────────────────────────────
    def check(self, telemetry, message_id: int, now: Optional[float] = None):
        """메시지 1건. 0x11(GPS1) 에서만 거리 판정.

        타이머는 monotonic 시계로 잰다(비행 중 NTP 보정으로 벽시계가 뛰어도 지속시간이 틀어지지 않게).
        경보 기록 시각만 벽시계를 쓴다. 테스트는 now 로 둘 다 대체한다.
        """
        self._wall = time.time() if now is None else float(now)
        return self._check(telemetry, message_id, time.monotonic() if now is None else float(now))

    def _check(self, telemetry, message_id: int, now: float):
        if not self.enabled:
            return
        self.assembler.poll(now)

        armed = int(getattr(telemetry, 'mot_1', 0)) >= self.min_motor_pwm
        if armed != self._armed:
            self._armed = armed
            self._armed_since = now if armed else None
            if armed:
                self.max_xtrack_m = 0.0             # 비행마다 새로 잰다
            else:
                self._on_disarm()
        if armed:
            self.seen_flight_modes.add(int(getattr(telemetry, 'flight_mode', 0) or 0))
        if message_id != 0x11:
            # 다른 메시지는 오는데 0x11 만 끊긴 경우 — 판정하지 못하는 상태를 '판정 중'으로 두지 않는다
            if (self.gate_open and self._last_gps_t is not None
                    and now - self._last_gps_t > self.gps_stale_s):
                self._close_gate(now, reason='GPS(0x11) 수신 중단')
            return

        lat = float(getattr(telemetry, 'latitude', 0.0))
        lon = float(getattr(telemetry, 'longitude', 0.0))
        nsv = int(getattr(telemetry, 'gps_num_sv', 0))
        gps_ok = nsv >= self.min_num_sv and not (lat == 0.0 and lon == 0.0)

        # 홈 = 아밍 후 첫 유효 GPS (미션 파일에 home 이 있으면 그것을 쓴다)
        if armed and gps_ok and self.home is None:
            self.home = (lat, lon)
            self._rebuild_route()
            self._seg_k = None
            self.logger.info(f"경로 홈 설정: {lat:.7f}, {lon:.7f}")

        stale = self._last_gps_t is not None and now - self._last_gps_t > self.gps_stale_s
        self._last_gps_t = now

        gate = (self.route_ready and armed and gps_ok and self._flight_mode_ok(telemetry))
        self._diagnose_gate(now)
        if not gate:
            self._close_gate(now, reason='게이트 닫힘')
            return
        if stale:
            self._reset_timers()         # GPS 가 끊겼다 이어지면 지속시간을 새로 잰다
            self._gate_since = None
        if self._gate_since is None:
            self._gate_since = now
        if now - self._gate_since < self.settle_s:
            # 안정화 유예 — 거리 계산·타이머 모두 보류. 대시보드에 "판정 중 · 편차 0 m"로
            # 보이지 않도록 route_gate 도 아직 0 이다 (codex 대시보드 검토 지적)
            self.gate_open = False
            return
        self.gate_open = True            # route_gate=1 = 실제로 거리를 계산하고 있음
        self._gate_ever_open = True      # 진단: 유예를 넘겨 실제 판정이 시작된 적이 있다

        p = latlon_to_local(lat, lon, *self._ref)
        if self.mode == 'progress':
            d, seg = self._progress_distance(p, now)
        else:
            d, seg = distance_to_polyline(p, self._route_local)
        self.xtrack_m, self.segment = d, seg
        self.max_xtrack_m = max(self.max_xtrack_m, d)
        # 다음 웨이포인트 = 현재 구간의 끝점. 번호는 홈 제외 1 부터.
        if 0 <= seg < len(self._route_local) - 1:
            nx = self._route_local[seg + 1]
            self.next_wp_m = math.hypot(p[0] - nx[0], p[1] - nx[1])
            self.next_wp_no = seg + 1 if (self.include_home and self.home) else seg + 2

        if d > self.threshold_m:
            self._under_since = None
            if self._over_since is None:
                self._over_since = now
            if not self.active and now - self._over_since >= self.trigger_s:
                self._raise(d, seg, now)
        elif d < self.clear_m:
            self._over_since = None
            if self.active:
                if self._under_since is None:
                    self._under_since = now
                if now - self._under_since >= self.clear_s:
                    self._clear(now)
        else:
            # clear_m ~ threshold_m 사이: 현재 상태 유지, 타이머만 끊는다
            self._over_since = None
            self._under_since = None

    # 앞으로 내다볼 구간 수. 웨이포인트 근처에서 짧은 구간(코너 꺾임, 근접 WP)이 이어지면
    # 바로 다음 구간만 봐서는 넘어가지 못한다(HILS 복원 경로에서 실측 — 구간 고착 → 오탐).
    LOOKAHEAD = 3
    MAX_SKIP_M = 10.0

    def _progress_distance(self, p, now: float) -> Tuple[float, int]:
        """현재 구간 k 기준 거리. k 는 앞으로만 진행한다(지난 구간으로 돌아가지 않는다).

        진행 규칙
          ① 현재 구간의 끝을 지났으면(t ≥ 1) 다음 구간으로 — 즉시, 연쇄 가능(짧은 구간 연속 대비)
          ② 앞쪽 LOOKAHEAD 구간 중 하나에 capture_m 이내로 붙어 있고 현재 구간보다 가까운 상태가
             jump_confirm_s 동안 유지되면 그 구간으로 건너뛴다 — 호출당 1회.
             (코너를 질러 가서 ① 이 성립하지 않는 경우와, 웨이포인트 사이의 짧은 꺾임 구간 대비)
        판정 거리는 현재 구간과 다음 구간 중 가까운 쪽(코너 오버슈트를 이탈로 보지 않기 위해).
        """
        pts = self._route_local
        nseg = len(pts) - 1
        if nseg < 1:
            return distance_to_polyline(p, pts)
        seg = lambda i: segment_info(p, pts[i], pts[i + 1])
        if self._seg_k is None:
            # 게이트가 처음 열린 시점. 정상이라면 첫 구간 위(홈→WP1)에 있다 → 첫 구간에서 시작.
            # 첫 구간에서 멀 때만(비행 중 Jetson 재시작 등) 전체 최근접 구간으로 추정한다.
            # (처음부터 전체 최근접을 쓰면 교차·평행 경로에서 미래 구간을 고를 수 있다 — codex 3차)
            self._seg_k = 0 if seg(0)[0] <= self.clear_m else distance_to_polyline(p, pts)[1]
        k = self._seg_k
        while k + 1 < nseg and seg(k)[1] >= 1.0:            # ①
            k += 1
        if k + 1 < nseg:                                      # ②
            dk = seg(k)[0]
            # 사이에 낀 구간 길이 합이 MAX_SKIP_M 이하인 앞 구간만 후보 — 고리·교차 경로에서
            # 멀리 떨어진 미래 구간으로 건너뛰지 않게 (합성 비행 028: 홈 근처로 돌아오는 마지막 구간으로
            # 이륙 전 건너뛰어 정상 비행에 22 m 오경보)
            cands, skipped = [], 0.0
            for i in range(k + 1, min(nseg, k + 1 + self.LOOKAHEAD)):
                if i > k + 1:
                    a, b = pts[i - 1], pts[i]
                    skipped += math.hypot(b[0] - a[0], b[1] - a[1])
                if skipped > self.MAX_SKIP_M:
                    break
                cands.append((seg(i)[0], i))
            dj, j = min(cands)
            if dj < dk and dj <= self.capture_m:
                if self._jump_cand is None or self._jump_cand[0] != j:
                    self._jump_cand = (j, now)
                elif now - self._jump_cand[1] >= self.jump_confirm_s:
                    k, self._jump_cand = j, None
            else:
                self._jump_cand = None
        self._seg_k = k
        d = seg(k)[0]
        if k + 1 < nseg:
            d = min(d, seg(k + 1)[0])
        return d, k

    def _diagnose_gate(self, now: float):
        """경로가 있고 아밍된 지 60초가 지나도 게이트가 한 번도 안 열리면 원인을 1회 경고한다.

        가장 흔한 원인은 flight_mode 의미 불일치다. 코드는 2=미션(HILS 규약)을 기다리는데
        FC 가 0=Manual/1=Auto(프로토콜 엑셀 규약)를 보내거나, 0x16 의 다른 바이트(Fail-safe)를
        flight_mode 로 읽고 있으면 게이트가 영구히 닫힌다.
        """
        if (self._gate_warned or self._gate_ever_open or not self.has_route
                or self._armed_since is None or now - self._armed_since < 60.0):
            return
        self._gate_warned = True
        self.logger.warning(
            f"경로 이탈 판정이 아밍 후 60초 동안 한 번도 시작되지 않았습니다. "
            f"아밍 중 관측된 flight_mode={sorted(self.seen_flight_modes)}, "
            f"판정 허용 모드={list(self.allowed_flight_modes or [])}. "
            f"FC 의 flight_mode 의미가 다르면 config.json route_monitor.flight_modes 를 맞추거나 "
            f"[] (아밍만으로 판정)로 두십시오. GPS 위성 수 ≥{self.min_num_sv} 도 확인.")

    def _close_gate(self, now: float, reason: str):
        self.gate_open = False
        self._reset_timers()
        self._gate_since = None
        self._jump_cand = None
        self.xtrack_m, self.segment = 0.0, -1
        if self.active:
            self._clear(now, reason=reason)

    def _reset_timers(self):
        self._over_since = None
        self._under_since = None

    def _on_disarm(self):
        """착륙 후: 다음 비행을 위해 홈을 비우고 대기 미션을 적용."""
        self._close_gate(None, reason='디스암')     # 이전 편차·게이트 표시를 바로 내린다
        self._seg_k = None
        self._gate_ever_open = False
        self._gate_warned = False
        self.home = self._fixed_home
        if self._pending:
            p = self._pending
            self.set_mission(p['waypoints'], p['mission_id'], p['source'])
        else:
            self._rebuild_route()

    # ── 경보 ────────────────────────────────────────────────────
    def _raise(self, d: float, seg: int, now: float):
        self.active = True
        self.alert_count += 1
        self.logger.warning(
            f"[ALERT] 경로 이탈: 최단거리 {d:.1f} m > {self.threshold_m:.0f} m "
            f"({self.trigger_s:.1f}s 지속, 가까운 구간 #{seg})")
        self._emit(1, d, now)
        if self.error_sender:      # 송신 여부는 ErrorSender 가 결정 (auto_send.route)
            self.error_sender.set_error(ErrorType.POSITION_CONTROL_ERROR, True, source='route', now=now)

    def _clear(self, now: float, reason: str = ''):
        self.active = False
        self.logger.info(f"[ALERT-CLEARED] 경로 이탈 해제{(' — ' + reason) if reason else ''}")
        self._emit(0, self.xtrack_m, now)
        if self.error_sender:
            self.error_sender.set_error(ErrorType.POSITION_CONTROL_ERROR, False, source='route', now=now)

    def _emit(self, active: int, value: float, now: float):
        if self.alert_sink is None:
            return
        try:
            self.alert_sink({'alert_type': 'route_deviation', 'severity': 'WARNING',
                             'active': int(active), 'value': float(value),
                             'time_ns': int(self._wall * 1e9)})
        except Exception as e:
            self.logger.error(f"경로 이탈 경보 전송 실패: {e}")

    # ── 조회 ────────────────────────────────────────────────────
    def get_error_fields(self) -> Dict[str, int]:
        """대시보드 /^error_/ 패널용 플래그 (int — bool 은 batch_writer 가 기록하지 않는다)."""
        return {'error_route_deviation': int(self.active)}

    def get_status_fields(self) -> Dict[str, float]:
        """경로 추종 상태 (fc_telemetry 에 함께 기록). error_ 접두어를 쓰지 않는다."""
        return {
            'route_xtrack_m': float(round(self.xtrack_m, 2)) if self.gate_open else 0.0,
            'route_gate': int(self.gate_open),
            'route_wp_count': int(len(self.waypoints)),
            'route_segment': int(self.segment),
            'route_next_wp_m': float(round(self.next_wp_m, 1)) if self.gate_open else 0.0,
            'route_next_wp_no': int(self.next_wp_no) if self.gate_open else 0,
            'route_mission_state': int(self.mission_state),
        }

    def get_stats(self) -> dict:
        return {
            'enabled': self.enabled, 'waypoints': len(self.waypoints),
            'mission_id': self.mission_id, 'source': self.mission_source,
            'active': self.active, 'xtrack_m': self.xtrack_m, 'max_xtrack_m': self.max_xtrack_m,
            'alerts': self.alert_count, 'frames': self.assembler.frames,
            'rejected_frames': self.assembler.rejected, 'missing': self.assembler.missing(),
            'mission_errors': self.assembler.errors,
            'seen_flight_modes': sorted(self.seen_flight_modes),
        }
