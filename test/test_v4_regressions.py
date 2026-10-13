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
