#!/usr/bin/env python3
"""
communication/manual_error_command.py
수동 에러 주입 — 명령 파일 감시

별도 프로세스가 UART 를 직접 열면 실행 중인 수신기와 포트를 함께 쓰게 된다.
그래서 파일로 명령을 받아 **이 프로세스가** 전송한다. 포트 경합이 없고
systemd 로 돌 때도 동작한다.

  ┌──────────────┐  명령파일   ┌──────────┐  20B 패킷   ┌────┐
  │ fc_error.py  │ ─────────▶ │ main.py  │ ─────────▶ │ FC │
  └──────────────┘            └──────────┘             └────┘

명령 파일 형식 (tools/fc_error.py 가 생성):
    {"flags": {"imu_error": 1}, "mode": "pulse"}   ← 에러 ×3 → 100 ms → 정상 ×3
    {"flags": {"imu_error": 1}, "mode": "hold"}    ← 켠 상태 유지(v3 방식)
    {"clear": true}

처리 후 파일은 결과 접미사가 붙은 이름으로 바뀐다. 재발화하지 않고 이력이 남는다.
    fc_error_cmd.json.20260811_154233.sent
    ... .cleared / .failed / .bad

수동 주입은 error_reporting.send_to_fc 와 **무관하게** 전송된다
(ErrorSender.send_manual 이 force 경로를 쓴다). 자동 전송을 막아둔 상태에서
원하는 시점에만 사람이 넣어 FC 반응을 확인하는 것이 목적이다.
"""

import os
import json
import time
import logging
import threading
from typing import Optional

from config.error_config import ErrorType


class ManualErrorCommand:
    """명령 파일을 감시해 ErrorSender 로 넘긴다."""

    def __init__(self, error_sender, path: str,
                 poll_interval_s: float = 0.2,
                 logger: Optional[logging.Logger] = None):
        self.error_sender = error_sender
        self.path = path
        self.poll_interval = max(0.05, float(poll_interval_s))
        self.logger = logger or logging.getLogger(__name__)

        self._thread = None
        self._watching = False
        self.applied_count = 0

    # ── 감시 스레드 ──────────────────────────────────────────────
    def start(self):
        self._watching = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.logger.info(f"수동 주입 감시 시작 — {self.path}")

    def stop(self):
        """감시 중지 — 처리 중인 명령이 끝날 때까지 기다린다(ErrorSender 종료 뒤 큐를 건드리지 않게)."""
        self._watching = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=self.poll_interval + 1.0)

    def _loop(self):
        while self._watching:
            try:
                if os.path.exists(self.path):
                    self.apply_once()
            except Exception as e:
                self.logger.error(f"수동 주입 명령 처리 에러: {e}")
            time.sleep(self.poll_interval)

    # ── 1회 처리 (테스트에서 직접 호출) ──────────────────────────
    def apply_once(self) -> str:
        """명령 파일 1건을 처리하고 결과 문자열을 반환.

        반환: 'sent' | 'cleared' | 'failed' | 'bad' | 'none'
        """
        if not os.path.exists(self.path):
            return 'none'

        try:
            with open(self.path, 'r', encoding='utf-8') as f:
                cmd = json.load(f)
            if not isinstance(cmd, dict):
                raise ValueError("최상위가 객체가 아님")
        except Exception as e:
            self.logger.error(f"명령 파일 파싱 실패: {e}")
            return self._consume('bad')

        if cmd.get('clear'):
            self.error_sender.clear_all_errors()
            self.applied_count += 1
            return self._consume('cleared')

        by_value = {e.value: e for e in ErrorType}
        flags, unknown = {}, []
        for name, val in (cmd.get('flags') or {}).items():
            et = by_value.get(str(name))
            if et is None:
                unknown.append(name)
                continue
            try:
                flags[et] = bool(int(val))
            except (TypeError, ValueError):
                unknown.append(name)
        if unknown:
            self.logger.warning(f"알 수 없거나 잘못된 플래그 무시: {unknown}")
        if not flags:
            self.logger.warning("명령 파일에 유효한 플래그가 없습니다")
            return self._consume('bad')

        mode = cmd.get('mode')                       # 'pulse' | 'hold' | None(설정 따름)
        ok = self.error_sender.send_manual(flags, mode=mode if mode in ('pulse', 'hold') else None)
        self.applied_count += 1
        return self._consume('sent' if ok else 'failed')

    def _consume(self, result: str) -> str:
        """처리한 명령 파일에 결과 접미사를 붙여 보관한다."""
        stamp = time.strftime('%Y%m%d_%H%M%S')
        target = f"{self.path}.{stamp}.{result}"
        try:
            os.replace(self.path, target)
        except Exception as e:
            self.logger.error(f"명령 파일 정리 실패: {e}")
            try:
                os.remove(self.path)      # 최소한 재발화는 막는다
            except Exception:
                pass
        return result
