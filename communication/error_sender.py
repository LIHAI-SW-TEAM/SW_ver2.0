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

    RECONNECT_INTERVAL_S = 5.0
    RETRY_INTERVAL_S = 0.5
    WRITE_TIMEOUT_S = 0.1

    def __init__(self, send_enabled: bool = False, send_mode: str = 'pulse',
                 auto_send: Optional[Dict[str, bool]] = None,
                 repeat: int = ErrorSendConfig.ERROR_SEND_REPEAT,
                 normal_delay_s: float = 0.1, same_bit_holdoff_s: float = 2.0):
        self.config = system_config
        self.serial_conn = None
        self.lock = threading.RLock()
        self.logger = logging.getLogger(__name__)

        self.send_enabled = bool(send_enabled)                 # 주 스위치
        self.send_mode = send_mode if send_mode in ('pulse', 'latch') else 'pulse'
        # 판정별 스위치도 기본 차단 — 주 스위치 하나만 켜서 전부 나가는 실수를 막는다 (codex 설계 검토)
        self.auto_send = {s: False for s in SOURCES}
        self.auto_send.update({k: bool(v) for k, v in (auto_send or {}).items() if k in SOURCES})
        self.repeat = max(1, int(repeat))
        self.normal_delay_s = max(0.0, float(normal_delay_s))
        # 같은 FC 비트를 다른 판정이 곧바로 다시 켜도(예: 가속도 끊김 → 0.02 s 뒤 진동) 같은 고장을
        # 두 번 펄스하지 않도록, 비트별로 마지막 펄스 후 holdoff 동안 재송신하지 않는다.
        self.same_bit_holdoff_s = max(0.0, float(same_bit_holdoff_s))
        self._last_pulse_t: Dict[int, float] = {}

        # 판정 상태: (source, ErrorType) → bool.  current_errors = 판정 OR (감지 표시용)
        self._src_state: Dict[tuple, bool] = {}
        self.current_errors = {et: False for et in ErrorSendConfig.ERROR_FLAG_POSITIONS}
        self.manual_flags = set()          # latch 방식 수동 플래그 (pulse 수동은 상태를 남기지 않음)
        self._latched_bits = 0             # latch 방식에서 마지막으로 보낸 비트

        # 송신 큐: [{'due', 'bits', 'kind', 'source'}]
        self._queue: List[dict] = []
        self._pulse_bits = 0               # 현재 펄스 창에서 켠 비트
        self._last_reconnect = -1e9
        self._worker: Optional[threading.Thread] = None
        self._worker_stop = threading.Event()

        self.sent_packets = 0              # write 성공한 패킷 묶음 수
        self.suppressed_count = 0
        self.tx_sink: Optional[Callable[[dict], None]] = None   # 송신 기록 → InfluxDB fc_error_tx

    # ── 연결 ────────────────────────────────────────────────────
    def connect(self) -> bool:
        try:
            self.serial_conn = serial.Serial(
                port=self.config.uart.port, baudrate=self.config.uart.baudrate,
                bytesize=self.config.uart.bytesize, parity=self.config.uart.parity,
                stopbits=self.config.uart.stopbits, timeout=self.config.uart.timeout,
                write_timeout=self.WRITE_TIMEOUT_S)   # 쓰기가 멈춰 잠금을 쥔 채 정지하지 않게
            self.logger.info("에러 전송기 연결 성공")
            return True
        except Exception as e:
            self.logger.error(f"에러 전송기 연결 실패: {e}")
            return False

    def disconnect(self):
        if self.serial_conn and getattr(self.serial_conn, 'is_open', False):
            self.serial_conn.close()

    def set_tx_sink(self, sink: Callable[[dict], None]):
        self.tx_sink = sink

    # ── 판정 입력 ────────────────────────────────────────────────
    def allowed(self, source: str) -> bool:
        """source 는 'battery' 또는 'battery:soc' 처럼 세부 판정을 붙일 수 있다(스위치는 앞부분)."""
        return self.send_enabled and self.auto_send.get(source.split(':')[0], False)

    def set_error(self, error_type: ErrorType, error_state: bool, source: str = 'imu',
                  now: Optional[float] = None):
        """판정 모니터가 호출. 감지 상태는 항상 기록하고, 송신은 스위치·방식에 따른다."""
        if error_type not in self.current_errors:
            return
        now = time.monotonic() if now is None else now
        with self.lock:
            key = (source, error_type)
            prev = self._src_state.get(key, False)
            if prev == bool(error_state):
                return
            self._src_state[key] = bool(error_state)
            self.current_errors[error_type] = any(
                v for (s, et), v in self._src_state.items() if et == error_type)
            status = "발생" if error_state else "해제"

            if not self.allowed(source):
                if error_state:
                    self.suppressed_count += 1
                self.logger.warning(
                    f"{error_type.value} {status} [{source}] — FC 전송 차단 "
                    f"(send_to_fc={self.send_enabled}, auto_send.{source.split(':')[0]}="
                    f"{self.auto_send.get(source.split(':')[0], False)}). 감지 상태만 기록합니다.")
                return

            if self.send_mode == 'pulse':
                if error_state:
                    n_before = len(self._queue)
                    self._pulse(1 << ErrorSendConfig.ERROR_FLAG_POSITIONS[error_type], source, now)
                    if len(self._queue) != n_before or any(q['kind'] == 'error' and q['source'] == source
                                                          for q in self._queue):
                        self.logger.warning(f"{error_type.value} 발생 [{source}] — FC 펄스 송신")
                    else:
                        self.logger.warning(f"{error_type.value} 발생 [{source}] — 같은 비트를 "
                                            f"{self.same_bit_holdoff_s:g}s 안에 이미 송신해 중복 펄스 생략")
            else:
                self._send_latched_state(source, now)
                self.logger.warning(f"{error_type.value} {status} [{source}] — FC 상태 송신")
        self.tick(now)

    # ── 수동 주입 ────────────────────────────────────────────────
    def send_manual(self, flags: dict, mode: Optional[str] = None,
                    now: Optional[float] = None) -> bool:
        """사람이 지정한 플래그를 FC 로 전송 (스위치와 무관).

        mode 'pulse'(기본=send_mode): 켤 비트로 펄스(에러×3 → 100 ms → 정상×3). OFF 지정은 무시.
        mode 'hold' : v3 방식. 수동 플래그를 켠 상태로 유지(자동 판정과 OR). --off / --clear 로 내린다.
        반환: 첫 패킷을 실제로 시리얼에 썼는지
        """
        now = time.monotonic() if now is None else now
        mode = mode or ('pulse' if self.send_mode == 'pulse' else 'hold')
        with self.lock:
            if mode == 'pulse':
                bits = 0
                for et, state in flags.items():
                    if et in self.current_errors and bool(state):
                        bits |= 1 << ErrorSendConfig.ERROR_FLAG_POSITIONS[et]
                if not bits:
                    return False
                self._pulse(bits, 'manual', now, holdoff=False)     # 사람이 보낸 것은 억제하지 않는다
            else:
                for et, state in flags.items():
                    if et not in self.current_errors:
                        continue
                    (self.manual_flags.add if state else self.manual_flags.discard)(et)
                self._send_latched_state('manual', now, force=True)
        sent_before = self.sent_packets
        self.tick(now)
        return self.sent_packets > sent_before

    # ── 송신 워커 ───────────────────────────────────────────────
    def start_worker(self, period_s: float = 0.01):
        """큐를 주기적으로 처리하는 전용 스레드. 텔레메트리가 끊겨도 100 ms 정상 패킷·재시도·재연결이 진행된다.
        (수신 콜백의 tick 만으로는 FC 수신이 멈추면 정상 패킷이 무기한 대기 — codex 구현 검토)

        워커는 실제 monotonic 시계를 쓴다. 시험·재생처럼 now 를 주입하는 경우에는 워커를 켜지 말고
        주입 시각으로 tick() 할 것 (시계를 섞으면 100 ms 지연이 어긋난다). main.py 운용 경로만 워커를 켠다."""
        if self._worker and self._worker.is_alive():
            return
        self._worker_stop.clear()

        def run():
            while not self._worker_stop.wait(period_s):
                try:
                    self.tick()
                except Exception as e:
                    self.logger.error(f"FC 송신 워커 오류: {e}")
        self._worker = threading.Thread(target=run, name='fc-error-tx', daemon=True)
        self._worker.start()

    def stop_worker(self) -> bool:
        """워커 정지. 제한시간 안에 끝나지 않으면 False (참조는 유지 — 상태를 숨기지 않는다)."""
        self._worker_stop.set()
        if self._worker:
            self._worker.join(timeout=1.0)
            if self._worker.is_alive():
                self.logger.error("FC 송신 워커가 1 s 안에 끝나지 않음 (시리얼 쓰기 정지?)")
                return False
            self._worker = None
        return True

    def shutdown(self, timeout_s: float = 0.5):
        """정상 종료 — 진행 중인 펄스(정상 패킷 대기)는 마저 보내고 닫는다.

        pulse 방식에서는 평상시 새 정상 패킷을 만들지 않는다(FC 래치형 가정에서 불필요한 0 송신 방지).
        latch 방식에서 켜 둔 비트가 있으면 v3 처럼 해제 패킷을 보낸다.
        """
        if not self.stop_worker():
            return                              # 워커가 잠금을 쥔 채 멈춤 — 같은 잠금을 기다리지 않는다
        # latch 해제 패킷을 먼저 큐에 넣고 아래 드레인(재시도 포함)으로 함께 처리한다
        if self.send_mode == 'latch' and (self._latched_bits or self.manual_flags):
            self.clear_all_errors()
        t0 = time.monotonic()
        while self._queue and time.monotonic() - t0 < timeout_s:
            if not self.lock.acquire(timeout=0.2):
                break
            try:
                self.tick(time.monotonic())
            finally:
                self.lock.release()
            time.sleep(0.01)
        if self._queue:
            self.logger.warning(f"종료 시 미전송 패킷 {len(self._queue)}건 (포트 미연결?)")

    def clear_all_errors(self, now: Optional[float] = None):
        """전부 해제 — 정상 패킷 × repeat 를 즉시 보낸다(스위치와 무관). 종료 시에도 호출."""
        now = time.monotonic() if now is None else now
        with self.lock:
            for k in self._src_state:
                self._src_state[k] = False
            for et in self.current_errors:
                self.current_errors[et] = False
            self.manual_flags.clear()
            self._queue = [q for q in self._queue if q['kind'] not in ('normal', 'error')]
            self._pulse_bits = 0
            self._latched_bits = 0
            self._queue.append({'due': now, 'bits': 0, 'kind': 'clear', 'source': 'clear'})
        self.tick(now)
        self.logger.info("모든 에러 해제 — 정상 패킷 송신")

    # ── 내부: 패킷 큐 ────────────────────────────────────────────
    def _pulse(self, bits: int, source: str, now: float, holdoff: bool = True):
        """에러 패킷 즉시 → (에러 송신 성공 시점 + normal_delay) 정상 패킷.

        - 펄스 창(정상 패킷 전) 안에서 새 비트가 켜지면 기존 비트와 OR 해 에러 패킷을 다시 보내고
          정상 패킷은 그 송신 성공 시점부터 다시 normal_delay 뒤로 미룬다.
        - 이미 창 안에 있는 비트이거나, 같은 비트를 holdoff 안에 이미 펄스했으면 다시 보내지 않는다.
        """
        if holdoff:
            bits &= ~self._pulse_bits
            for pos in BIT_FIELDS:
                if bits & (1 << pos) and now - self._last_pulse_t.get(pos, -1e9) < self.same_bit_holdoff_s:
                    bits &= ~(1 << pos)
        if not bits:
            return
        for pos in BIT_FIELDS:
            if bits & (1 << pos):
                self._last_pulse_t[pos] = now
        self._pulse_bits |= bits
        self._queue = [q for q in self._queue if q['kind'] not in ('error', 'normal')]
        self._queue.append({'due': now, 'bits': self._pulse_bits, 'kind': 'error', 'source': source})
        # 정상 패킷의 due 는 에러 패킷 송신 성공 시점에 정한다 (None = 대기)
        self._queue.append({'due': None, 'bits': 0, 'kind': 'normal', 'source': source})

    def _effective_latched_bits(self) -> int:
        bits = 0
        for et, pos in ErrorSendConfig.ERROR_FLAG_POSITIONS.items():
            auto = any(v for (s, e), v in self._src_state.items() if e == et and self.allowed(s))
            if auto or et in self.manual_flags:
                bits |= 1 << pos
        return bits

    def _send_latched_state(self, source: str, now: float, force: bool = False):
        bits = self._effective_latched_bits()
        if bits == self._latched_bits and not force:
            return
        self._latched_bits = bits
        self._queue = [q for q in self._queue if q['kind'] != 'state']
        self._queue.append({'due': now, 'bits': bits, 'kind': 'state', 'source': source})

    def pending(self) -> int:
        return len(self._queue)

    def tick(self, now: Optional[float] = None):
        """기한이 된 패킷을 보낸다. 수신 콜백마다 호출(10 ms) — 100 ms 정상 패킷 타이밍과 재전송."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if not self._queue:
                return
            if not self._port_open():
                if now - self._last_reconnect >= self.RECONNECT_INTERVAL_S:
                    self._last_reconnect = now
                    self.connect()
                if not self._port_open():
                    return
            for item in sorted([q for q in self._queue if q['due'] is not None and q['due'] <= now],
                               key=lambda q: q['due']):
                if self._write(item['bits']):
                    self._queue.remove(item)
                    if item['kind'] == 'error':
                        # 정상 패킷 타이머는 에러 패킷 송신 '성공' 시점부터 — 재연결로 늦게 나가도
                        # 0 이 1 을 추월하거나 곧바로 붙어 나가지 않는다 (codex 설계 검토)
                        for q in self._queue:
                            if q['kind'] == 'normal':
                                q['due'] = now + self.normal_delay_s
                    if item['kind'] in ('normal', 'clear'):
                        self._pulse_bits = 0
                    self._record(item, now)
                else:
                    item['due'] = now + self.RETRY_INTERVAL_S
                    break

    def _port_open(self) -> bool:
        return bool(self.serial_conn and getattr(self.serial_conn, 'is_open', False))

    def build_packet(self, bits: int) -> bytes:
        m = bytearray(ErrorSendConfig.ERROR_MESSAGE_SIZE)
        m[0], m[1], m[2] = (ErrorSendConfig.ERROR_HEADER1, ErrorSendConfig.ERROR_HEADER2,
                            ErrorSendConfig.ERROR_MSG_TYPE)
        for pos in BIT_FIELDS:
            if bits & (1 << pos):
                m[pos] = 1
        c = 0
        for b in m[:19]:
            c ^= b
        m[19] = c
        return bytes(m)

    def _write(self, bits: int) -> bool:
        try:
            pkt = self.build_packet(bits)
            for _ in range(self.repeat):
                n = self.serial_conn.write(pkt)
                if isinstance(n, int) and n != len(pkt):
                    raise IOError(f"부분 쓰기 {n}/{len(pkt)} B")
            self.serial_conn.flush()
            self.sent_packets += 1
            return True
        except Exception as e:
            self.logger.error(f"에러 메시지 전송 실패: {e} — 포트를 닫고 재연결 대기")
            # 장치 분리 시 is_open 이 True 로 남아 재연결이 안 되는 문제 방지 (codex 구현 검토)
            try:
                self.serial_conn.close()
            except Exception:
                pass
            self.serial_conn = None
            self._last_reconnect = -1e9          # 다음 tick 에서 바로 재연결 시도
            return False

    def _record(self, item: dict, now: float):
        if self.tx_sink is None:
            return
        try:
            fields = {f'tx_{name}': int(bool(item['bits'] & (1 << pos)))
                      for pos, name in BIT_FIELDS.items()}
            fields['tx_any'] = int(item['bits'] != 0)
            self.tx_sink({'kind': item['kind'], 'source': item['source'], 'fields': fields,
                          'hex': self.build_packet(item['bits']).hex(' ').upper()})
        except Exception as e:
            self.logger.error(f"송신 기록 실패: {e}")

    # ── 조회 ────────────────────────────────────────────────────
    def effective_flag(self, error_type) -> bool:
        """감지 표시용 = 판정 OR 수동(hold) 플래그."""
        return bool(self.current_errors.get(error_type, False) or error_type in self.manual_flags)

    def source_active(self, source: str) -> bool:
        return any(v for (s, _), v in self._src_state.items() if s == source or s.startswith(source + ':'))

    def get_stats(self) -> dict:
        return {
            'send_enabled': self.send_enabled, 'send_mode': self.send_mode,
            'auto_send': dict(self.auto_send), 'sent_packets': self.sent_packets,
            'suppressed': self.suppressed_count, 'pending': len(self._queue),
            'manual_active': sorted(e.value for e in self.manual_flags),
            'serial_open': self._port_open(),
        }

    # v3 호환 (system_monitor 가 매 메시지 호출)
    def retry_pending(self, now: Optional[float] = None, interval_s: float = 0.5) -> bool:
        before = self.sent_packets
        self.tick(now)
        return self.sent_packets > before
