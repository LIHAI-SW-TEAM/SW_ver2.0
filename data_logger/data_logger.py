#!/usr/bin/env python3
"""
data_logger/data_logger.py
전체 텔레메트리 데이터 로거 (CSV/Parquet) — LSTM/Autoencoder 학습용

- InfluxDB 전송(쓰로틀)과 독립적으로 수신되는 모든 스냅샷을 full rate로 저장
- Wide format: 1행 = 1시점, 컬럼 = FCTelemetryData 전 필드(자동 추출) + 메타
- 등간격 리샘플링용 timestamp_ns / timestamp_iso, 시퀀스 경계용 session_id
- 수신 스레드 비블로킹: 메모리 버퍼 + 주기 flush 스레드
"""

import os
import csv
import time
import threading
import logging
from dataclasses import fields
from datetime import datetime
from typing import List, Optional

from protocol.data_structures import FCTelemetryData
from config.system_config import system_config

# 스칼라가 아니거나 메타로 별도 처리하는 필드는 자동 feature 목록에서 제외
_EXCLUDED_FIELDS = {"timestamp", "message_count"}


class DataLogger:
    """전체 데이터 CSV/Parquet 로거"""

    def __init__(self):
        self.config = system_config.data_logging
        self.logger = logging.getLogger(__name__)

        # FCTelemetryData의 스칼라 필드를 자동 추출(유지보수성)
        self.feature_fields: List[str] = [
            f.name for f in fields(FCTelemetryData) if f.name not in _EXCLUDED_FIELDS
        ]
        self.columns: List[str] = [
            "session_id", "timestamp_ns", "timestamp_iso", "message_id"
        ] + self.feature_fields

        self.session_id: str = ""
        self.csv_path: Optional[str] = None
        self._csv_file = None
        self._csv_writer = None

        self.running = False
        self._flush_thread: Optional[threading.Thread] = None
        self._buffer: List[dict] = []
        self._lock = threading.Lock()

        self.rows_logged = 0

        # downsample 쓰로틀
        hz = self.config.downsample_hz
        self._min_interval = (1.0 / hz) if hz and hz > 0 else 0.0
        self._last_log = 0.0

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> bool:
        """세션 시작 — CSV 파일 생성 및 헤더 기록, flush 스레드 시작"""
        if not self.config.enabled:
            self.logger.info("데이터 로깅 비활성화됨")
            return False

        self.session_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        os.makedirs(self.config.directory, exist_ok=True)
        self.csv_path = os.path.join(
            self.config.directory, f"fc_data_{self.session_id}.csv"
        )

        try:
            self._csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
            self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=self.columns)
            self._csv_writer.writeheader()
            self._csv_file.flush()
        except Exception as e:
            self.logger.error(f"데이터 로그 파일 생성 실패: {e}")
            self._csv_file = None
            return False

        self.running = True
        self._flush_thread = threading.Thread(target=self._flush_loop, daemon=True)
        self._flush_thread.start()
        self.logger.info(f"데이터 로깅 시작: {self.csv_path}")
        return True

    def stop(self):
        """세션 종료 — 잔여 flush, 파일 닫기, Parquet 변환"""
        if not self.running:
            return
        self.running = False
        if self._flush_thread:
            self._flush_thread.join(timeout=2.0)

        self._flush()  # 남은 버퍼 기록
        if self._csv_file:
            try:
                self._csv_file.close()
            except Exception:
                pass
            self._csv_file = None

        self.logger.info(f"데이터 로깅 종료: {self.rows_logged} rows")
        self._convert_to_parquet()

    # ------------------------------------------------------------------- record
    def log(self, telemetry: FCTelemetryData, message_id: int):
        """스냅샷 1행 버퍼링 (수신 스레드 비블로킹)"""
        if not self.running:
            return

        # downsample 쓰로틀 (0이면 full rate)
        if self._min_interval > 0.0:
            now = time.time()
            if now - self._last_log < self._min_interval:
                return
            self._last_log = now

        ts = getattr(telemetry, "timestamp", None) or time.time()
        row = {
            "session_id": self.session_id,
            "timestamp_ns": int(ts * 1e9),
            "timestamp_iso": datetime.fromtimestamp(ts).isoformat(),
            "message_id": message_id,
        }
        for name in self.feature_fields:
            row[name] = getattr(telemetry, name, None)

        with self._lock:
            self._buffer.append(row)

    def _flush_loop(self):
        while self.running:
            time.sleep(self.config.flush_interval_s)
            self._flush()

    def _flush(self):
        """버퍼의 행들을 CSV로 기록"""
        if not self._csv_writer:
            return
        with self._lock:
            if not self._buffer:
                return
            rows, self._buffer = self._buffer, []
        try:
            self._csv_writer.writerows(rows)
            self._csv_file.flush()
            self.rows_logged += len(rows)
        except Exception as e:
            self.logger.error(f"데이터 로그 flush 실패: {e}")

    # ------------------------------------------------------------------ parquet
    def _convert_to_parquet(self):
        """CSV → Parquet 변환 (pandas/pyarrow 미설치 시 graceful skip)"""
        if self.config.format not in ("parquet", "both"):
            return
        if not self.csv_path or not os.path.exists(self.csv_path):
            return
        try:
            import pandas as pd  # noqa: F401
        except Exception:
            self.logger.warning("pandas/pyarrow 미설치 — Parquet 변환 건너뜀 (CSV 유지)")
            return
        try:
            import pandas as pd
            parquet_path = self.csv_path.replace(".csv", ".parquet")
            df = pd.read_csv(self.csv_path)
            df.to_parquet(parquet_path, index=False)
            self.logger.info(f"Parquet 변환 완료: {parquet_path}")
        except Exception as e:
            self.logger.warning(f"Parquet 변환 실패(CSV 유지): {e}")


=========
#!/usr/bin/env python3
"""
data_logger/data_logger.py
전체 텔레메트리 데이터 로거 (CSV/Parquet) — LSTM/Autoencoder 학습용

- InfluxDB 전송(쓰로틀)과 독립적으로 수신되는 모든 스냅샷을 full rate로 저장
- Wide format: 1행 = 1시점, 컬럼 = FCTelemetryData 전 필드(자동 추출) + 메타
- 등간격 리샘플링용 timestamp_ns / timestamp_iso, 시퀀스 경계용 session_id
- 수신 스레드 비블로킹: 메모리 버퍼 + 주기 flush 스레드
"""

import os
import csv
import time
import threading
import logging
from dataclasses import fields
from datetime import datetime
from typing import List, Optional

from protocol.data_structures import FCTelemetryData
from config.system_config import system_config

# 스칼라가 아니거나 메타로 별도 처리하는 필드는 자동 feature 목록에서 제외
_EXCLUDED_FIELDS = {"timestamp", "message_count"}


class DataLogger:
    """전체 데이터 CSV/Parquet 로거"""

    def __init__(self):
        self.config = system_config.data_logging
        self.logger = logging.getLogger(__name__)

        # FCTelemetryData의 스칼라 필드를 자동 추출(유지보수성)
        self.feature_fields: List[str] = [
            f.name for f in fields(FCTelemetryData) if f.name not in _EXCLUDED_FIELDS
        ]
        self.columns: List[str] = [
            "session_id", "timestamp_ns", "timestamp_iso", "message_id"
        ] + self.feature_fields

        self.session_id: str = ""
        self.csv_path: Optional[str] = None
        self._csv_file = None
        self._csv_writer = None

        self.running = False
        self._flush_thread: Optional[threading.Thread] = None
        self._buffer: List[dict] = []
        self._lock = threading.Lock()

        self.rows_logged = 0

        # downsample 쓰로틀
        hz = self.config.downsample_hz
        self._min_interval = (1.0 / hz) if hz and hz > 0 else 0.0
        self._last_log = 0.0

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> bool:
        """세션 시작 — CSV 파일 생성 및 헤더 기록, flush 스레드 시작"""
        if not self.config.enabled:
            self.logger.info("데이터 로깅 비활성화됨")
            return False

        self.session_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        os.makedirs(self.config.directory, exist_ok=True)
        self.csv_path = os.path.join(
            self.config.directory, f"fc_data_{self.session_id}.csv"
        )

        try:
            self._csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
            self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=self.columns)
            self._csv_writer.writeheader()
            self._csv_file.flush()
        except Exception as e:
            self.logger.error(f"데이터 로그 파일 생성 실패: {e}")
            self._csv_file = None
            return False

        self.running = True
        self._flush_thread = threading.Thread(target=self._flush_loop, daemon=True)
        self._flush_thread.start()
        self.logger.info(f"데이터 로깅 시작: {self.csv_path}")
        return True

    def stop(self):
        """세션 종료 — 잔여 flush, 파일 닫기, Parquet 변환"""
        if not self.running:
            return
        self.running = False
        if self._flush_thread:
            self._flush_thread.join(timeout=2.0)

        self._flush()  # 남은 버퍼 기록
        if self._csv_file:
            try:
                self._csv_file.close()
            except Exception:
                pass
            self._csv_file = None

        self.logger.info(f"데이터 로깅 종료: {self.rows_logged} rows")
        self._convert_to_parquet()

    # ------------------------------------------------------------------- record
    def log(self, telemetry: FCTelemetryData, message_id: int):
        """스냅샷 1행 버퍼링 (수신 스레드 비블로킹)"""
        if not self.running:
            return

        # downsample 쓰로틀 (0이면 full rate)
        if self._min_interval > 0.0:
            now = time.time()
            if now - self._last_log < self._min_interval:
                return
            self._last_log = now

        ts = getattr(telemetry, "timestamp", None) or time.time()
        row = {
            "session_id": self.session_id,
            "timestamp_ns": int(ts * 1e9),
            "timestamp_iso": datetime.fromtimestamp(ts).isoformat(),
            "message_id": message_id,
        }
        for name in self.feature_fields:
            row[name] = getattr(telemetry, name, None)

        with self._lock:
            self._buffer.append(row)

    def _flush_loop(self):
        while self.running:
            time.sleep(self.config.flush_interval_s)
            self._flush()

    def _flush(self):
        """버퍼의 행들을 CSV로 기록"""
        if not self._csv_writer:
            return
        with self._lock:
            if not self._buffer:
                return
            rows, self._buffer = self._buffer, []
        try:
            self._csv_writer.writerows(rows)
            self._csv_file.flush()
            self.rows_logged += len(rows)
        except Exception as e:
            self.logger.error(f"데이터 로그 flush 실패: {e}")

    # ------------------------------------------------------------------ parquet
    def _convert_to_parquet(self):
        """CSV → Parquet 변환 (pandas/pyarrow 미설치 시 graceful skip)"""
        if self.config.format not in ("parquet", "both"):
            return
        if not self.csv_path or not os.path.exists(self.csv_path):
            return
        try:
            import pandas as pd  # noqa: F401
        except Exception:
            self.logger.warning("pandas/pyarrow 미설치 — Parquet 변환 건너뜀 (CSV 유지)")
            return
        try:
            import pandas as pd
            parquet_path = self.csv_path.replace(".csv", ".parquet")
            df = pd.read_csv(self.csv_path)
            df.to_parquet(parquet_path, index=False)
            self.logger.info(f"Parquet 변환 완료: {parquet_path}")
        except Exception as e:
            self.logger.warning(f"Parquet 변환 실패(CSV 유지): {e}")
