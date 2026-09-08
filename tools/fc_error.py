#!/usr/bin/env python3
"""
tools/fc_error.py
FC 에러 플래그 수동 주입

실행 중인 main.py 에 명령 파일로 지시한다. 별도 프로세스가 UART 를 직접 열지
않으므로 수신기와 포트를 다투지 않고, systemd 로 돌 때도 동작한다.

  ┌──────────────┐  명령파일   ┌──────────┐  20B 패킷   ┌────┐
  │ fc_error.py  │ ─────────▶ │ main.py  │ ─────────▶ │ FC │
  └──────────────┘            └──────────┘             └────┘

■ 자동 전송과의 관계

  config.json 의 error_reporting.send_to_fc=false 여도 **수동 주입은 전송된다.**
  자동 전송을 막아둔 상태에서 원하는 시점에만 사람이 넣어 FC 반응을 확인하는
  것이 이 도구의 목적이다.

■ 사용법

    python3 tools/fc_error.py --list              # 플래그 이름 목록
    python3 tools/fc_error.py imu                 # 미리보기만 (기본 = dry-run)
    python3 tools/fc_error.py imu --yes           # 실제 주입 — 펄스: 에러 ×3 → 100 ms → 정상 ×3
    python3 tools/fc_error.py imu gps --yes       # 여러 개 동시 (한 패킷에 함께)
    python3 tools/fc_error.py imu --hold --yes    # 켠 상태 유지(v3 방식) — 해제는 --off / --clear
    python3 tools/fc_error.py --off imu --yes     # 수동으로 세운 플래그 내리기
                                                  #  (자동 판정이 세운 플래그는 유지됨 — 강제 해제는 --clear)
    python3 tools/fc_error.py --clear --yes       # 전부 해제

기본이 dry-run 이다. --yes 없이는 아무것도 보내지 않는다.
"""

import os
import sys
import json
import time
import argparse

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from config.error_config import ErrorType, ErrorSendConfig     # noqa: E402
from config.system_config import SystemConfig                  # noqa: E402

# 짧은 별칭 -> ErrorType
ALIAS = {
    'bat':      ErrorType.BATTERY_CRITICAL_ERROR,
    'bat_crit': ErrorType.BATTERY_CRITICAL_ERROR,
    'bat_low':  ErrorType.BATTERY_LOW_ERROR,
    'gps':      ErrorType.GPS_ERROR,
    'imu':      ErrorType.IMU_ERROR,
    'baro':     ErrorType.BAROMETER_ERROR,
    'rc':       ErrorType.RC_ERROR,
    'angle':    ErrorType.ANGLE_CONTROL_ERROR,
    'pos':      ErrorType.POSITION_CONTROL_ERROR,
}

# FC 가 이 플래그를 받으면 무엇을 하는지 (HILS 로그에서 관측된 동작)
FC_ACTION = {
    ErrorType.BATTERY_CRITICAL_ERROR: '긴급 착륙 (⚠ 비행 중 주의)',
    ErrorType.BATTERY_LOW_ERROR:      '복귀 권장 경고',
    ErrorType.GPS_ERROR:              '기압계 폴백 하강 → 착륙 (⚠ 수평 제어 불가)',
    ErrorType.IMU_ERROR:              '현위치 착륙 (⚠ 비행 중 주의)',
    ErrorType.BAROMETER_ERROR:        'FC 에 진단 로직 없음 — 반응 미지',
    ErrorType.RC_ERROR:               'RTL 홈 복귀',
    ErrorType.ANGLE_CONTROL_ERROR:    '사례 없음 — 반응 미지',
    ErrorType.POSITION_CONTROL_ERROR: '사례 없음 — 반응 미지',
}
DANGEROUS = {ErrorType.BATTERY_CRITICAL_ERROR, ErrorType.IMU_ERROR,
             ErrorType.GPS_ERROR, ErrorType.RC_ERROR}


def build_packet(flags_on):
    """지정한 플래그만 세워진 20B 패킷 (미리보기용)."""
    m = bytearray(ErrorSendConfig.ERROR_MESSAGE_SIZE)
    m[0] = ErrorSendConfig.ERROR_HEADER1
    m[1] = ErrorSendConfig.ERROR_HEADER2
    m[2] = ErrorSendConfig.ERROR_MSG_TYPE
    for et in flags_on:
        pos = ErrorSendConfig.ERROR_FLAG_POSITIONS.get(et)
        if pos is not None:
            m[pos] = 1
    chk = 0
    for i in range(19):
        chk ^= m[i]
    m[19] = chk
    return bytes(m)


def print_list():
    print("사용 가능한 플래그\n")
    print(f"  {'별칭':10s} {'플래그':26s} {'byte':>4s}  FC 동작")
    print("  " + "-" * 74)
    seen = set()
    for alias, et in ALIAS.items():
        key = (et, alias)
        if key in seen:
            continue
        seen.add(key)
        pos = ErrorSendConfig.ERROR_FLAG_POSITIONS.get(et, '-')
        mark = ' ⚠' if et in DANGEROUS else ''
        print(f"  {alias:10s} {et.value:26s} {pos:>4}  {FC_ACTION.get(et, '')}{mark}")
    print("\n  ⚠ 표시는 FC 가 즉시 착륙·복귀 동작에 들어가는 플래그입니다.")
