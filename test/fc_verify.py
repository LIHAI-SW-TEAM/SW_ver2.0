#!/usr/bin/env python3
"""
test/fc_verify.py
검증 하네스 1 — 파싱 정확성 / 헤더 동기 / 체크섬 / 미지 ID / 전송 쓰로틀 / 성능

실제 모듈을 import 하여 알려진 값의 더미 20B 메시지를 주입해 검증한다.
(UART·InfluxDB 불필요)
"""

import os
import sys
import time
import struct

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
os.makedirs("logs", exist_ok=True)

from protocol.message_types import ProtocolConstants
from protocol.checksum import calculate_xor_checksum, verify_checksum
from parsers.universal_parser import UniversalParser
from communication.receiver import FCReceiver

PASS, FAIL = 0, 0


def check(name, cond):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  [PASS] {name}")
    else:
        FAIL += 1
        print(f"  [FAIL] {name}")


def build_message(msg_id: int, payload: bytes) -> bytes:
    """20B 메시지 조립 (payload 16B, XOR 체크섬)"""
    assert len(payload) == 16
    msg = bytearray(20)
    msg[0] = ProtocolConstants.SYNC1
    msg[1] = ProtocolConstants.SYNC2
    msg[2] = msg_id
    msg[3:19] = payload
    msg[19] = calculate_xor_checksum(bytes(msg), 0, 19)
    return bytes(msg)


def pl(*shorts_at):
    """payload 헬퍼: (payload_index, value) 목록으로 short(리틀엔디안) 채우기"""
    buf = bytearray(16)
    for idx, val in shorts_at:
        buf[idx:idx + 2] = struct.pack("<h", val)
    return bytes(buf)


def test_parsing_accuracy():
    print("[1] 파싱 정확성")
    p = UniversalParser()

    # 0x10 AHRS: roll(payload 0-2)=100 -> 1.0deg(scale 0.01), altitude(payload 6-8)=250 -> 25.0m(scale 0.1)
    payload = pl((0, 100), (6, 250))
    r = p.parse_message(0x10, payload)
    check("0x10 roll 스케일링(100->1.0)", abs(r["roll"] - 1.0) < 1e-6)
    check("0x10 altitude 스케일링(250->25.0)", abs(r["altitude"] - 25.0) < 1e-6)

    # 0x11 GPS: latitude(long, payload 0-4)=375000000 -> 37.5 (scale 1e-7), num_sv(byte 18->payload 15)=12
    buf = bytearray(16)
    buf[0:4] = struct.pack("<l", 375000000)
    buf[15] = 12
    r = p.parse_message(0x11, bytes(buf))
    check("0x11 latitude 스케일링(long, 1e-7)", abs(r["latitude"] - 37.5) < 1e-4)
    check("0x11 gps_num_sv (byte@18->payload15)=12", r["gps_num_sv"] == 12)

    # 0x12 IMU: acc_z(payload 10-12)=100 -> 1.0g
    r = p.parse_message(0x12, pl((10, 100)))
    check("0x12 acc_z 스케일링(100->1.0)", abs(r["acc_z"] - 1.0) < 1e-6)

    # 0x17 PWM: mot_1(payload 0-2)=1500 (scale 1.0)
    r = p.parse_message(0x17, pl((0, 1500)))
    check("0x17 mot_1(scale 1.0)=1500", r["mot_1"] == 1500)


def test_unknown_and_checksum():
    print("[2] 미지 ID / 체크섬")
    p = UniversalParser()
    check("미지 ID(0x99)는 None 반환", p.parse_message(0x99, bytes(16)) is None)

    good = build_message(0x10, pl((0, 100)))
    check("정상 메시지 체크섬 통과", verify_checksum(good) is True)

    bad = bytearray(good)
    bad[3] ^= 0xFF  # payload 손상 → 체크섬 불일치
    check("손상 메시지 체크섬 실패", verify_checksum(bytes(bad)) is False)


def test_header_sync_and_stats():
    print("[3] 헤더 동기 / 체크섬 실패 스킵 (receiver)")
    rx = FCReceiver()  # connect() 하지 않음 — 버퍼에 직접 주입
    good = build_message(0x10, pl((0, 100)))  # roll -> 1.0

    # 앞에 쓰레기 2바이트 후 정상 메시지 → 헤더 동기 후 복구되어야 함
    rx.buffer.write(b"\xAA\xBB" + good)
    rx._process_messages()
    check("쓰레기 바이트 후 헤더 동기 복구", rx.stats.total_received == 1)
    check("동기 후 roll 파싱값 반영(1.0)", abs(rx.telemetry.roll - 1.0) < 1e-6)

    # 체크섬 손상 메시지는 카운트만 되고 텔레메트리 미갱신
    rx2 = FCReceiver()
    bad = bytearray(build_message(0x10, pl((0, 500))))  # roll이 5.0이 되어야 하나
    bad[19] ^= 0xFF  # 체크섬 손상
    rx2.buffer.write(bytes(bad))
    rx2._process_messages()
    check("체크섬 실패 시 checksum_errors 증가", rx2.stats.checksum_errors >= 1)
    check("체크섬 실패 시 텔레메트리 미갱신(roll==0)", rx2.telemetry.roll == 0.0)


def test_throttle():
    print("[4] InfluxDB 전송 쓰로틀 (influx_write_hz=10)")
    import main as main_mod
    from config.system_config import system_config
    from protocol.data_structures import FCTelemetryData

    system_config.performance.influx_write_hz = 10.0
    system = main_mod.FCTelemetrySystem()  # 스레드 시작 안 함

    # 가짜 시계 주입 (main 모듈의 time 참조 치환)
    class FakeClock:
        def __init__(self):
            self.t = 0.0
        def time(self):
            return self.t
        def sleep(self, s):
            pass
    fake = FakeClock()
    real_time = main_mod.time
    main_mod.time = fake

    # write_data 호출 카운트
    calls = {"n": 0}
    system.batch_writer.write_data = lambda dp: calls.__setitem__("n", calls["n"] + 1) or True
    system._last_influx_write = -999.0

    telem = FCTelemetryData()
    # 100Hz 입력을 1.0초 동안 (100회) → 10Hz면 약 10~11회 전송
    for i in range(100):
        fake.t = i * 0.01
        system._on_telemetry_received(telem, 0x10)

    main_mod.time = real_time
    check(f"1.0s/100Hz 입력 → 전송 {calls['n']}회 (9~12 기대)", 9 <= calls["n"] <= 12)


def test_performance():
    print("[5] 파싱 처리량")
    rx = FCReceiver()
    msgs = b"".join(build_message(0x10, pl((0, i % 100))) for i in range(5000))
    rx.buffer = type(rx.buffer)(len(msgs) + 64)  # 충분한 버퍼
    rx.buffer.write(msgs)
    t0 = time.time()
    rx._process_messages()
    dt = time.time() - t0
    rate = rx.stats.total_received / dt if dt > 0 else 0
    check("5000 메시지 전부 처리(누락 0)", rx.stats.total_received == 5000)
    check("체크섬 에러 0", rx.stats.checksum_errors == 0)
    print(f"    처리량: {rate:,.0f} msg/s (경과 {dt*1000:.1f}ms)")


def main():
    print("=" * 60)
    print("fc_verify.py — 파싱/동기/체크섬/미지ID/쓰로틀/성능")
    print("=" * 60)
    test_parsing_accuracy()
    test_unknown_and_checksum()
    test_header_sync_and_stats()
    test_throttle()
    test_performance()
    print("-" * 60)
    print(f"결과: {PASS} PASS / {FAIL} FAIL")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
