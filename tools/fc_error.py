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


def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('flags', nargs='*', help='세울 플래그 별칭 (예: imu gps)')
    ap.add_argument('--off', nargs='+', default=[], metavar='F', help='내릴 플래그')
    ap.add_argument('--clear', action='store_true', help='모든 플래그 해제')
    ap.add_argument('--yes', action='store_true', help='실제 전송 (없으면 미리보기)')
    ap.add_argument('--hold', action='store_true', help='펄스 대신 켠 상태 유지 (v3 방식)')
    ap.add_argument('--list', action='store_true', help='플래그 목록')
    ap.add_argument('--wait', type=float, default=3.0, help='적용 대기 초 (기본 3)')
    ap.add_argument('-h', '--help', action='store_true')
    a = ap.parse_args()

    if a.help or (not a.flags and not a.off and not a.clear and not a.list):
        print(__doc__)
        return 0
    if a.list:
        print_list()
        return 0

    cfg = SystemConfig(os.path.join(ROOT, 'config.json'))
    cmd_path = os.path.join(ROOT, cfg.error_reporting.manual_command_file)

    # ── 별칭 해석
    on, off, bad = [], [], []
    for name in a.flags:
        et = ALIAS.get(name.lower())
        (on.append(et) if et else bad.append(name))
    for name in a.off:
        et = ALIAS.get(name.lower())
        (off.append(et) if et else bad.append(name))
    if bad:
        print(f"알 수 없는 플래그: {', '.join(bad)}")
        print("--list 로 목록을 확인하십시오.")
        return 1

    # ── 미리보기
    print("=" * 74)
    if a.clear:
        print("작업: 모든 플래그 해제")
        packet = build_packet([])
        cmd = {'clear': True}
    else:
        print("작업: 플래그 설정")
        for et in on:
            mark = '  ⚠ ' + FC_ACTION.get(et, '') if et in DANGEROUS else \
                   '  ' + FC_ACTION.get(et, '')
            print(f"  ON   {et.value:26s} byte {ErrorSendConfig.ERROR_FLAG_POSITIONS.get(et)}{mark}")
        for et in off:
            print(f"  OFF  {et.value:26s} byte {ErrorSendConfig.ERROR_FLAG_POSITIONS.get(et)}")
        packet = build_packet(on)
        cmd = {'flags': {et.value: 1 for et in on}}
        cmd['flags'].update({et.value: 0 for et in off})
        cmd['mode'] = 'hold' if (a.hold or (off and not on)) else 'pulse'
        if cmd['mode'] == 'pulse':
            print(f"방식: 펄스 — 에러 패킷 ×3 → 100 ms 뒤 정상 패킷(전부 0) ×3")
        else:
            print("방식: 상태 유지(hold) — --off / --clear 로 내릴 때까지 비트 유지")

    print(f"\n예상 패킷 (지정 플래그만 있을 때):")
    print("  " + ' '.join(f'{b:02X}' for b in packet))
    print("  주의: 실제 패킷은 FC 로 이미 나가 있는 다른 플래그와 합쳐집니다.")

    print(f"\nFC 자동 전송 설정 : send_to_fc = {cfg.error_reporting.send_to_fc}"
          f"  (수동 주입은 이 값과 무관하게 전송됩니다)")
    print(f"명령 파일         : {cmd_path}")

    if not a.yes:
        print("\n" + "=" * 74)
        print("미리보기입니다 — 아무것도 전송하지 않았습니다.")
        print("실제로 보내려면 --yes 를 붙이십시오.")
        print("=" * 74)
        return 0

    danger = [e for e in on if e in DANGEROUS]
    if danger:
        print(f"\n⚠ 다음 플래그는 FC 가 즉시 착륙·복귀에 들어갑니다: "
              f"{', '.join(e.value for e in danger)}")
        print("  비행 중이라면 중단하십시오.")

    # ── 명령 파일 기록
    try:
        # 원자적 게시: 임시 파일에 완성본을 쓰고 rename — 감시 스레드가 반쯤 쓴 파일을 읽지 않게
        tmp = f'{cmd_path}.{os.getpid()}.tmp'          # 프로세스별 임시 파일 (동시 실행 시 섞이지 않게)
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(cmd, f, ensure_ascii=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, cmd_path)
    except Exception as e:
        print(f"\n명령 파일 기록 실패: {e}")
        return 1
    print(f"\n명령 파일 기록 완료 — main.py 가 읽어 전송합니다")

    # ── main.py 가 소비했는지 확인 (파일이 사라지면 처리된 것)
    deadline = time.time() + a.wait
    while time.time() < deadline:
        if not os.path.exists(cmd_path):
            applied = sorted(
                p for p in os.listdir(ROOT)
                if p.startswith(os.path.basename(cmd_path) + '.'))
            tail = applied[-1] if applied else ''
            if tail.endswith('.sent'):
                print("전송 확인됨 ✓   (" + tail + ")")
                return 0
            if tail.endswith('.cleared'):
                print("해제 확인됨 ✓   (" + tail + ")")
                return 0
            if tail.endswith('.failed'):
                print("⚠ main.py 가 처리했지만 전송 실패 — 시리얼 미연결로 보입니다")
                print("  로그에서 '에러 전송기 연결 성공' 여부를 확인하십시오")
                return 1
            if tail.endswith('.bad'):
                print("⚠ 명령 형식 오류로 거부됨")
                return 1
            print("처리됨 (" + (tail or '결과 불명') + ")")
            return 0
        time.sleep(0.1)

    print(f"\n⚠ {a.wait:.0f}초 안에 처리되지 않았습니다.")
    print("  main.py 가 실행 중이 아닐 수 있습니다. 확인:")
    print("    systemctl status failsafe     또는     pgrep -af main.py")
    print("  명령 파일은 남아 있으므로 main.py 를 띄우면 그때 적용됩니다.")
    print(f"  취소하려면: rm {cmd_path}")
    return 1


if __name__ == '__main__':
    sys.exit(main())
