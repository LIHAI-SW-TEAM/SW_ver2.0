"""v4 구현 검토(codex) 지적 회귀 시험.

1. 경로 이탈: Manual(0) 비행에서는 판정하지 않는다 (0 = 미채움으로 보지 않음)
2. 송신 워커: 텔레메트리가 끊겨도 100 ms 뒤 정상 패킷이 나간다
3. 쓰기 실패: 포트를 닫고 재연결한다 (is_open 이 True 로 남는 장치 분리)
4. 가속도 동결: 수신 공백 뒤 첫 샘플로 즉시 경보하지 않는다
5. SOC 급락: 수신 공백을 사이에 둔 두 값으로 급락 경보하지 않는다
6. 가속도 단위 메타데이터 m/s²

실행:  python3 test/test_v4_regressions.py
"""
import os
import sys
import time
import logging

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
logging.disable(logging.CRITICAL)

from protocol.data_structures import FCTelemetryData            # noqa: E402
from communication.error_sender import ErrorSender              # noqa: E402
from config.error_config import ErrorType                       # noqa: E402
from error_detection.route_monitor import RouteMonitor          # noqa: E402
from error_detection.freeze_monitor import FreezeMonitor        # noqa: E402
from error_detection.battery_monitor import BatteryMonitor      # noqa: E402
from config.field_definitions import MESSAGE_FIELD_DEFINITIONS  # noqa: E402

RESULTS = []


def check(label, cond, detail=""):
    RESULTS.append(bool(cond))
    print(f"  {'PASS' if cond else 'FAIL'}  {label}   {detail}")


class FakeSerial:
    def __init__(self, fail=False):
        self.is_open, self.fail, self.frames = True, fail, []

    def write(self, b):
        if self.fail:
            raise OSError("device disconnected")
        self.frames.append(bytes(b))
        return len(b)

    def flush(self):
        pass

    def close(self):
        self.closed = True


ALL = {k: True for k in ErrorSender.SOURCES} if hasattr(ErrorSender, 'SOURCES') else None

print("=" * 74)
print("v4 구현 검토 회귀 시험")
print("=" * 74)

# ── 1. 경로 이탈 — Manual(0) 에서는 판정 안 함
print("\n[1] 경로 이탈 게이트 — Manual(0)")
for mode, expect in ((0, False), (1, True)):
    rm = RouteMonitor(trigger_s=5.0, allowed_flight_modes=(1,), settle_s=0.0)
    rm.set_mission([{'lat': 37.0, 'lon': 127.0}, {'lat': 37.0, 'lon': 127.001}], mission_id=1)
    t = FCTelemetryData()
    t.mot_1, t.flight_mode, t.gps_num_sv = 1500, mode, 12
    t.latitude, t.longitude = 37.0, 127.0                     # 홈 = 경로 시작점
    rm.check(t, 0x11, now=0.0)
    t.latitude = 37.0 + 30 / 111_320                          # 북쪽 30 m (경로는 동서 방향)
    for i in range(1, 801):                                   # 8 s
        rm.check(t, 0x11, now=i * 0.01)
    name = 'Manual(0)' if mode == 0 else 'Auto(1)'
    check(f"{name} 30 m 8 s → 경보 {'있음' if expect else '없음'}", bool(rm.active) == expect,
          f"active={rm.active}")

# ── 2. 송신 워커 — 텔레메트리 없이도 정상 패킷
print("\n[2] 송신 워커")
es = ErrorSender(send_enabled=True, auto_send={'imu': True})
es.serial_conn = FakeSerial()
es.start_worker(period_s=0.005)
es.set_error(ErrorType.IMU_ERROR, True, source='imu')        # now=None → monotonic (운용과 같음)
time.sleep(0.35)                                              # 이 동안 tick 호출 없음
es.stop_worker()
fr = es.serial_conn.frames
check("에러 ×3 후 정상 ×3 (워커만으로)", len(fr) == 6 and fr[0][5] == 1 and fr[3][5] == 0,
      f"{len(fr)} 프레임")

# ── 3. 쓰기 실패 → 재연결
print("\n[3] 쓰기 실패 시 재연결")
es = ErrorSender(send_enabled=True, auto_send={'imu': True})
es.serial_conn = failing = FakeSerial(fail=True)
calls = []


def fake_connect():
    calls.append(1)
    es.serial_conn = FakeSerial()
    return True


es.connect = fake_connect
es.set_error(ErrorType.IMU_ERROR, True, source='imu', now=0.0)
es.tick(0.0)                                                  # 쓰기 실패 → 포트 해제 → 같은 tick 다음 주기에 재연결
check("실패한 포트를 닫음", getattr(failing, 'closed', False))
es.tick(0.01)
check("재연결 1회", len(calls) == 1 and es.serial_conn is not failing, f"connect {len(calls)}회")
es.tick(0.6)                                                  # 재시도 간격 0.5 s 경과
es.tick(0.75)
fr = es.serial_conn.frames
check("재연결 후 에러 → 정상 순서로 송신", len(fr) == 6 and fr[0][5] == 1 and fr[3][5] == 0,
      f"{len(fr)} 프레임")

# ── 3-1. 쓰기가 멈춰도 종료가 멈추지 않는다 (pyserial write_timeout 동작 모사)
print("\n[3-1] 쓰기 정지 중 종료")


class StuckSerial(FakeSerial):
    def write(self, b):
        time.sleep(ErrorSender.WRITE_TIMEOUT_S)
        raise OSError("Write timeout")                         # serial.SerialTimeoutException 과 같은 효과


es = ErrorSender(send_enabled=True, auto_send={'imu': True})
es.serial_conn = StuckSerial()
es.connect = lambda: False                                    # 재연결도 실패하는 상황
es.start_worker(period_s=0.005)
es.set_error(ErrorType.IMU_ERROR, True, source='imu')          # 워커 또는 이 호출이 write 에서 멈춘다
t0 = time.monotonic()
import threading                                               # noqa: E402
th = threading.Thread(target=es.shutdown, daemon=True)
th.start()
th.join(5.0)
check("shutdown 이 2 s 안에 끝남", not th.is_alive() and time.monotonic() - t0 < 2.0,
      f"{time.monotonic() - t0:.1f}s")

# ── 4. 가속도 동결 — 공백 리셋
print("\n[4] 가속도 동결 공백 리셋")
fm = FreezeMonitor(None, allowed_flight_modes=(1,))
alerts = []
fm.set_alert_sink(lambda p: alerts.append(p))
t = FCTelemetryData()
t.mot_1, t.flight_mode = 1500, 1
t.acc_x, t.acc_y, t.acc_z = 0.1, 0.2, -9.8
fm.check(t, 0x12, now=0.00)
fm.check(t, 0x12, now=0.01)
fm.check(t, 0x12, now=1.00)                                   # 0.99 s 공백 뒤 같은 값
check("공백 뒤 첫 샘플로 경보 안 함", not alerts, f"{len(alerts)}건")
for i in range(1, 30):                                        # 이후 0.29 s 연속 동일 → 경보
    fm.check(t, 0x12, now=1.00 + i * 0.01)
check("연속 0.2 s 이상 동일하면 경보", len(alerts) == 1, f"{len(alerts)}건")

# ── 5. SOC 급락 — 공백 리셋
print("\n[5] SOC 급락 공백 리셋")
class _Null:
    def set_error(self, *a, **k):
        pass


bm = BatteryMonitor(_Null())
bm.check_battery_status(84.0, 10.0, 80.0, now=0.00)
bm.check_battery_status(84.0, 10.0, 50.0, now=0.10)           # 100 ms 공백
check("공백을 사이에 둔 80→50 % 로 급락 경보 안 함", not bm.drop_active)
bm2 = BatteryMonitor(_Null())
for i in range(300):                                          # 3 s 동안 80 → 50 % 연속
    bm2.check_battery_status(84.0, 10.0, 80.0 - i * 0.1, now=i * 0.01)
check("연속 관측 급락은 경보", bm2.drop_active)

# ── 6. 단위
print("\n[6] 필드 단위")
units = {MESSAGE_FIELD_DEFINITIONS[0x12][f].unit for f in ('acc_x', 'acc_y', 'acc_z')}
check("acc_x/y/z 단위 m/s²", units == {'m/s²'}, str(units))

ok = sum(RESULTS)
print("\n" + "=" * 74)
print(f"결과: {ok}/{len(RESULTS)} PASS" + ("  — 전부 통과" if ok == len(RESULTS) else f"  ({len(RESULTS) - ok} FAIL)"))
print("=" * 74)
sys.exit(0 if ok == len(RESULTS) else 1)
