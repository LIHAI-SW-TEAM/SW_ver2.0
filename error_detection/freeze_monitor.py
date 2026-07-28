#!/usr/bin/env python3
"""
error_detection/freeze_monitor.py
센서 스트림 동결 감지 (HILS 실측 검증 규칙)

정상 비행에서는 센서 노이즈 때문에 값이 매 샘플 미세하게 바뀐다.
여러 신호가 소수점까지 완전히 동일한 채 일정 시간 지속되면 센서가 먹통이다.

■ HILS 측정 결과 (정상 6비행 + 고장 13비행, 100Hz, 임계 200ms)

    고장            기존 FC 검출    본 규칙      검출률   정상 오탐
    GPS 상실         1.00 s        0.00 s      3/3     0/6
    센서 동결         0.34 s        0.19 s      2/3     0/6

  GPS 상실에서 1초를 통째로 줄인다. 고도 30m에서 1초는 수십 m 표류에 해당.

■ 게이팅이 필수다

  게이팅 없이 적용하면 정상 비행 6개 중 5개에서 오탐이 났다. 원인은 전부
  지상 대기(디스암)와 착륙 단계였고, 그 구간에는 기체가 실제로 움직이지 않아
  위치값이 양자화 격자 안에서 변하지 않는다. 고장이 아니라 물리적 정상이다.

  게이팅 조합 전수 비교 (HILS):
      아밍만           고장 10/13, 정상 오탐 1/6   (착륙 중 오탐)
      아밍 + mode[2]    고장  9/13, 정상 오탐 0/6   (이륙중 고장 놓침)
      아밍 + mode[1,2]  고장 10/13, 정상 오탐 0/6   <- 채택
      아밍 + mode[1,2,4] 고장 10/13, 정상 오탐 1/6

■ FC 회신 (v4)

  GPS 동결 → GPS_Error(Byte 4), IMU·가속도 동결 → IMU_Error(Byte 5).
  송신 여부는 ErrorSender 가 결정한다(error_reporting.send_to_fc + auto_send.sensor_freeze, 기본 차단).
  v3 는 Barometer(Byte 6)에 배선했으나 사용자 확정 대응표에 따라 바꿨다.
  같은 비트를 쓰는 다른 판정과는 source 로 구분되어 서로 해제하지 않는다(플래핑 없음).
"""

import time
import logging
from typing import Callable, Dict, Optional, Tuple

from config.error_config import ErrorType, ERROR_THRESHOLDS
from communication.error_sender import ErrorSender


class FreezeMonitor:
    """센서 스트림 동결 모니터.

    메시지 단위로 평가한다. 각 메시지가 도착했을 때 그 메시지가 실어오는
    필드만 검사하므로, "메시지 미수신으로 값이 안 바뀐 것"을 동결로
    오판하지 않는다.
    """

    # 감시 그룹. 필드 구성은 HILS 로 검증된 것을 그대로 유지해야 한다.
    #
    # ⚠ 그룹 구성을 바꾸면 임계값(200ms)의 근거가 사라진다.
    #   GPS 그룹에서 속도 3개를 빼고 위치만 남기면 정상 비행에서 오탐이 난다
    #   (실측: 정상 6비행 중 2건). 순항 속도 1.5m/s 에서 위치는 0.01m 격자를
    #   ~7ms마다 넘는 반면 속도는 매 샘플 흔들려 판별력이 훨씬 높다.
    #
    # 필드가 여러 메시지에 걸쳐 있으므로, 마지막 메시지(eval_on)가 도착했을 때
    # 평가하고 나머지 필수 메시지가 신선한지 확인한다.
    GROUPS: Dict[str, dict] = {
        'GPS': {
            'fields': ('gps_north_dist', 'gps_east_dist',
                       'gps_north_speed', 'gps_east_speed', 'gps_down_speed'),
            'requires': (0x11, 0x13),      # 위치(0x11) + 속도(0x13)
            'eval_on': 0x13,
        },
        'IMU': {
            'fields': ('acc_x', 'acc_y', 'acc_z', 'gyro_x', 'gyro_y', 'gyro_z'),
            'requires': (0x12, 0x14),      # 가속도(0x12) + 자이로(0x14 — v4 프로토콜)
            'eval_on': 0x14,
        },
        # v4 신규: 가속도만 끊기고 자이로는 정상인 고장(합성 로그 IMU 끊김 20비행) —
        # IMU 그룹은 자이로가 계속 변해 동결로 안 잡힌다. 가속도 3축만 따로 본다.
        # 합성 100비행: 20/20 감지(고장 후 0.21 s), 정상 30비행 오경보 0.
        'ACC': {
            'fields': ('acc_x', 'acc_y', 'acc_z'),
            'requires': (0x12,),
            'eval_on': 0x12,
        },
    }

    # 그룹 → FC 비트 (v4: 사용자 확정 대응표)
    GROUP_ERROR = {'GPS': ErrorType.GPS_ERROR, 'IMU': ErrorType.IMU_ERROR, 'ACC': ErrorType.IMU_ERROR}

    # 필수 메시지가 이 시간 안에 도착해 있어야 평가한다.
    # (메시지 누락으로 값이 안 바뀐 것을 동결로 오판하지 않기 위해)
    FRESHNESS_S = 0.05

    def __init__(self, error_sender: Optional[ErrorSender] = None,
                 send_to_fc: bool = False,
                 allowed_flight_modes: Tuple[int, ...] = (1, 2),
                 min_motor_pwm: int = 1):
        self.error_sender = error_sender
        self.send_to_fc = bool(send_to_fc)
        self.allowed_flight_modes = tuple(allowed_flight_modes) if allowed_flight_modes else None
        self.min_motor_pwm = int(min_motor_pwm)

        cfg = ERROR_THRESHOLDS[ErrorType.BAROMETER_ERROR]
        self.enabled = cfg.enabled
        self.duration_s = float(cfg.threshold_value)   # 0.20 s
        self.severity = cfg.severity

        # 그룹별 상태
        self._prev: Dict[str, Optional[tuple]] = {}
        self._frozen_since: Dict[str, Optional[float]] = {}
        self._active: Dict[str, bool] = {}
        # 메시지별 마지막 도착 시각 (신선도 판정용)
        self._msg_seen: Dict[int, float] = {}
        self._last_eval: Dict[str, float] = {}   # 그룹별 마지막 평가 시각 (자기 스트림 공백 판별)
        # flight_mode 가 한 번이라도 0 이 아닌 값으로 온 적이 있는가.
        # FC 가 이 필드를 채우지 않으면 영원히 0 이므로, "미채움"과
        # "실제로 모드 0(비상·지상)"을 구별하는 데 쓴다.

        self.alert_sink: Optional[Callable[[dict], None]] = None
        self._wall = time.time()
        self.logger = logging.getLogger(__name__)

    # ── 외부 연결 ────────────────────────────────────────────────
    def set_alert_sink(self, sink: Callable[[dict], None]):
        self.alert_sink = sink

    @property
    def active_groups(self):
        return [g for g, v in self._active.items() if v]

    # ── 게이팅 ──────────────────────────────────────────────────
    def _gate_open(self, telemetry) -> bool:
        """아밍 + 허용 비행모드 구간에서만 판정한다.

        v4 프로토콜에서 flight_mode 는 0 Manual · 1 Auto · 2 Emergency 로 항상 채워진다.
        0 을 '미채움'으로 보던 v3 호환 처리는 Manual 비행에서 게이트를 여는 문제가 있어 없앴다.
        """
        if int(getattr(telemetry, 'mot_1', 0)) < self.min_motor_pwm:
            return False
        if self.allowed_flight_modes is None:
            return True

        fm = getattr(telemetry, 'flight_mode', None)
        if fm is None:
            return True
        # v4 프로토콜: 0 은 유효한 Manual 이다(미채움 아님). 엄격히 허용 모드만 판정한다.
        return int(fm) in self.allowed_flight_modes

    # ── 평가 ────────────────────────────────────────────────────
    def check(self, telemetry, message_id: int, now: Optional[float] = None):
        """메시지 1건 평가. 상태 전이 시에만 경보를 낸다."""
        if not self.enabled:
            return
        # 타이머는 monotonic(NTP 보정 영향 없음), 경보 기록 시각만 벽시계. ErrorSender 도 monotonic 이라
        # 시계를 섞으면 100 ms 정상 패킷 예약이 어긋난다 (v4 재생 시험에서 발견).
        self._wall = time.time() if now is None else float(now)
        now = time.monotonic() if now is None else float(now)
        self._msg_seen[message_id] = now

        gate = self._gate_open(telemetry)

        for name, spec in self.GROUPS.items():
            if message_id != spec['eval_on']:
                continue

            if not gate:
                # 게이팅 닫힘 — 상태 초기화 (착륙 중 잔류 경보 방지)
                self._prev[name] = None
                self._frozen_since[name] = None
                if self._active.get(name):
                    self._clear(name, now)
                continue

            # 필수 메시지가 모두 신선해야 평가한다
            stale = [m for m in spec['requires']
                     if now - self._msg_seen.get(m, -1e9) > self.FRESHNESS_S]
            if stale:
                self._prev[name] = None          # 비교 기준 무효화
                self._frozen_since[name] = None
                continue

            try:
                cur = tuple(round(float(getattr(telemetry, f, 0.0)), 6)
                            for f in spec['fields'])
            except Exception as e:
                self.logger.error(f"동결 감지 필드 읽기 실패({name}): {e}")
                continue

            # 자기 평가 스트림에 공백(> FRESHNESS_S)이 있었으면 비교 기준·타이머를 새로 잡는다.
            # (_msg_seen 은 이번 메시지로 이미 갱신돼 공백을 못 본다 — codex 구현 검토)
            last = self._last_eval.get(name)
            self._last_eval[name] = now
            if last is not None and now - last > self.FRESHNESS_S:
                self._prev[name] = None
                self._frozen_since[name] = None

            prev = self._prev.get(name)
            self._prev[name] = cur

            if prev is not None and cur == prev:
                if self._frozen_since.get(name) is None:
                    self._frozen_since[name] = now
                held = now - self._frozen_since[name]
                if not self._active.get(name) and held >= self.duration_s:
                    self._raise(name, held, now)
            else:
                self._frozen_since[name] = None
                if self._active.get(name):
                    self._clear(name, now)

    # ── 경보 ────────────────────────────────────────────────────
    def _raise(self, name: str, held: float, now: float):
        self._active[name] = True
        self.logger.warning(
            f"[ALERT] 센서 동결 감지: {name} — {held*1000:.0f}ms 무변화")
        self._emit(name, active=1, value=held, now=now)
        if self.error_sender:
            # 송신 여부는 ErrorSender 가 결정(auto_send.sensor_freeze). 같은 비트를 쓰는 다른 판정과는
            # source 로 구분돼 서로 덮어쓰지 않는다.
            self.error_sender.set_error(self.GROUP_ERROR[name], True,
                                        source=f'sensor_freeze:{name}', now=now)

    def _clear(self, name: str, now: float):
        self._active[name] = False
        self.logger.info(f"[ALERT-CLEARED] 센서 동결 해제: {name}")
        self._emit(name, active=0, value=0.0, now=now)
        if self.error_sender:
            self.error_sender.set_error(self.GROUP_ERROR[name], False,
                                        source=f'sensor_freeze:{name}', now=now)

    def _emit(self, name: str, active: int, value: float, now: float):
        if self.alert_sink is None:
            return
        try:
            self.alert_sink({
                'alert_type': f'sensor_freeze_{name.lower()}',
                'severity': self.severity,
                'active': int(active),
                'value': float(value),
                'time_ns': int(self._wall * 1e9),
            })
        except Exception as e:
            self.logger.error(f"동결 경보 전송 실패: {e}")
