#!/usr/bin/env python3
"""
test/fc_verify3.py
검증 하네스 3 — 서버 다운 복원력 / 방어 로직

InfluxDB 서버가 도달 불가한 상황에서도:
  - 시스템 기동이 막히지 않고(non-fatal)
  - 로컬 CSV 로깅은 계속되며
  - 체크섬 실패/미지 ID/로거 None 상황에서 크래시하지 않는다.
"""

import os
import sys
import csv
import shutil

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
os.makedirs("logs", exist_ok=True)

from config.system_config import system_config
from protocol.data_structures import FCTelemetryData

PASS, FAIL = 0, 0
TEST_DIR = os.path.join("data", "_verify3_tmp")


def check(name, cond):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  [PASS] {name}")
    else:
        FAIL += 1
        print(f"  [FAIL] {name}")


def test_server_down_nonfatal():
    print("[1] 서버 다운 — non-fatal 기동 & write 무해")
    # 도달 불가 주소 + 짧은 타임아웃
    system_config.influxdb.url = "http://192.0.2.1:8086"  # TEST-NET (라우팅 불가)
    system_config.influxdb.timeout = 0.5

    from influx_writer.batch_writer import BatchWriter
    writer = BatchWriter()
    connected = writer.start()
    # 재연결 스레드가 네트워크로 반복 시도하지 않도록 쓰로틀 시드
    writer.connection._last_reconnect = 1e18

    check("초기 연결 실패(connected=False) 반환", connected is False)
    check("start() 후에도 running=True (기동 계속)", writer.running is True)

    # 미연결 상태에서 write_data 는 예외 없이 False
    dp = FCTelemetryData().to_influx_dict("drone_001", "test_field")
    ok = writer.write_data(dp)
    check("미연결 write_data → 예외 없이 False", ok is False)

    writer.stop()
    check("stop() 정상 종료(예외 없음)", writer.running is False)


def test_logging_continues_when_server_down():
    print("[2] 서버 다운에도 CSV 로깅 지속")
    if os.path.exists(TEST_DIR):
        shutil.rmtree(TEST_DIR)
    system_config.data_logging.enabled = True
    system_config.data_logging.directory = TEST_DIR
    system_config.data_logging.format = "csv"
    system_config.data_logging.downsample_hz = 0.0
    system_config.data_logging.flush_interval_s = 0.1

    from data_logger.data_logger import DataLogger
    logger = DataLogger()
    logger.start()
    for i in range(30):
        t = FCTelemetryData()
        t.roll = float(i)
        logger.log(t, 0x10)
    logger.stop()

    ok = os.path.exists(logger.csv_path)
    rows = 0
    if ok:
        with open(logger.csv_path, newline="", encoding="utf-8") as f:
            rows = len(list(csv.DictReader(f)))
    check("서버 다운 상태에서도 CSV 생성", ok)
    check("CSV 행 수 == 30", rows == 30)


def test_defensive():
    print("[3] 방어 로직 (체크섬/미지ID/로거 None)")
    from parsers.universal_parser import UniversalParser
    from communication.receiver import FCReceiver
    from protocol.message_types import ProtocolConstants
    from protocol.checksum import calculate_xor_checksum

    def build(msg_id, payload):
        m = bytearray(20)
        m[0], m[1], m[2] = ProtocolConstants.SYNC1, ProtocolConstants.SYNC2, msg_id
        m[3:19] = payload
        m[19] = calculate_xor_checksum(bytes(m), 0, 19)
        return bytes(m)

    p = UniversalParser()
    check("미지 ID(0x99) → None (크래시 없음)", p.parse_message(0x99, bytes(16)) is None)

    rx = FCReceiver()
    bad = bytearray(build(0x10, bytes(16)))
    bad[19] ^= 0xFF
    rx.buffer.write(bytes(bad))
    rx._process_messages()
    check("체크섬 실패 → checksum_errors 증가, 크래시 없음", rx.stats.checksum_errors >= 1)

    # 로거 start 전 log() 호출 → no-op, 크래시 없음
    from data_logger.data_logger import DataLogger
    lg = DataLogger()
    try:
        lg.log(FCTelemetryData(), 0x10)  # running=False
        no_crash = True
    except Exception:
        no_crash = False
    check("로거 start 전 log() 호출 → no-op(크래시 없음)", no_crash and lg.rows_logged == 0)


def main():
    print("=" * 60)
    print("fc_verify3.py — 서버다운 복원력 / 방어 로직")
    print("=" * 60)
    try:
        test_server_down_nonfatal()
        test_logging_continues_when_server_down()
        test_defensive()
    finally:
        if os.path.exists(TEST_DIR):
            shutil.rmtree(TEST_DIR, ignore_errors=True)
    print("-" * 60)
    print(f"결과: {PASS} PASS / {FAIL} FAIL")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())

==============
#!/usr/bin/env python3
"""
test/fc_verify3.py
검증 하네스 3 — 서버 다운 복원력 / 방어 로직

InfluxDB 서버가 도달 불가한 상황에서도:
  - 시스템 기동이 막히지 않고(non-fatal)
  - 로컬 CSV 로깅은 계속되며
  - 체크섬 실패/미지 ID/로거 None 상황에서 크래시하지 않는다.
"""

import os
import sys
import csv
import shutil

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
os.makedirs("logs", exist_ok=True)

from config.system_config import system_config
from protocol.data_structures import FCTelemetryData

PASS, FAIL = 0, 0
TEST_DIR = os.path.join("data", "_verify3_tmp")


def check(name, cond):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  [PASS] {name}")
    else:
        FAIL += 1
        print(f"  [FAIL] {name}")


def test_server_down_nonfatal():
    print("[1] 서버 다운 — non-fatal 기동 & write 무해")
    # 도달 불가 주소 + 짧은 타임아웃
    system_config.influxdb.url = "http://192.0.2.1:8086"  # TEST-NET (라우팅 불가)
    system_config.influxdb.timeout = 0.5

    from influx_writer.batch_writer import BatchWriter
    writer = BatchWriter()
    connected = writer.start()
    # 재연결 스레드가 네트워크로 반복 시도하지 않도록 쓰로틀 시드
    writer.connection._last_reconnect = 1e18

    check("초기 연결 실패(connected=False) 반환", connected is False)
    check("start() 후에도 running=True (기동 계속)", writer.running is True)

    # 미연결 상태에서 write_data 는 예외 없이 False
    dp = FCTelemetryData().to_influx_dict("drone_001", "test_field")
    ok = writer.write_data(dp)
    check("미연결 write_data → 예외 없이 False", ok is False)

    writer.stop()
    check("stop() 정상 종료(예외 없음)", writer.running is False)


def test_logging_continues_when_server_down():
    print("[2] 서버 다운에도 CSV 로깅 지속")
    if os.path.exists(TEST_DIR):
        shutil.rmtree(TEST_DIR)
    system_config.data_logging.enabled = True
    system_config.data_logging.directory = TEST_DIR
    system_config.data_logging.format = "csv"
    system_config.data_logging.downsample_hz = 0.0
    system_config.data_logging.flush_interval_s = 0.1

    from data_logger.data_logger import DataLogger
    logger = DataLogger()
    logger.start()
    for i in range(30):
        t = FCTelemetryData()
        t.roll = float(i)
        logger.log(t, 0x10)
    logger.stop()

    ok = os.path.exists(logger.csv_path)
    rows = 0
    if ok:
        with open(logger.csv_path, newline="", encoding="utf-8") as f:
            rows = len(list(csv.DictReader(f)))
    check("서버 다운 상태에서도 CSV 생성", ok)
    check("CSV 행 수 == 30", rows == 30)


def test_defensive():
    print("[3] 방어 로직 (체크섬/미지ID/로거 None)")
    from parsers.universal_parser import UniversalParser
    from communication.receiver import FCReceiver
    from protocol.message_types import ProtocolConstants
    from protocol.checksum import calculate_xor_checksum

    def build(msg_id, payload):
        m = bytearray(20)
        m[0], m[1], m[2] = ProtocolConstants.SYNC1, ProtocolConstants.SYNC2, msg_id
        m[3:19] = payload
        m[19] = calculate_xor_checksum(bytes(m), 0, 19)
        return bytes(m)

    p = UniversalParser()
    check("미지 ID(0x99) → None (크래시 없음)", p.parse_message(0x99, bytes(16)) is None)

    rx = FCReceiver()
    bad = bytearray(build(0x10, bytes(16)))
    bad[19] ^= 0xFF
    rx.buffer.write(bytes(bad))
    rx._process_messages()
    check("체크섬 실패 → checksum_errors 증가, 크래시 없음", rx.stats.checksum_errors >= 1)

    # 로거 start 전 log() 호출 → no-op, 크래시 없음
    from data_logger.data_logger import DataLogger
    lg = DataLogger()
    try:
        lg.log(FCTelemetryData(), 0x10)  # running=False
        no_crash = True
    except Exception:
        no_crash = False
    check("로거 start 전 log() 호출 → no-op(크래시 없음)", no_crash and lg.rows_logged == 0)


def main():
    print("=" * 60)
    print("fc_verify3.py — 서버다운 복원력 / 방어 로직")
    print("=" * 60)
    try:
        test_server_down_nonfatal()
        test_logging_continues_when_server_down()
        test_defensive()
    finally:
        if os.path.exists(TEST_DIR):
            shutil.rmtree(TEST_DIR, ignore_errors=True)
    print("-" * 60)
    print(f"결과: {PASS} PASS / {FAIL} FAIL")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())

