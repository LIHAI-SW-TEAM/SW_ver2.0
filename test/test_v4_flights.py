#!/usr/bin/env python3
"""
test/test_v4_flights.py
합성 비행 100회(.bin) 재생 회귀 시험 — v4 프로토콜 · 감지 · FC 펄스 송신

데이터: '미션추가 프로토콜 적용 및 로그 파일/*_bin' (환경변수 FLIGHT_LOG_DIR 로 지정 가능)
  정상 30 · IMU 가속도 끊김 20 · IMU 노이즈 20 · 배터리 이상 30 (안내 시트 — 비행별 정답은 없음)
  유형은 데이터 특징으로 판별한다: Emergency(0x16=2) 없음 → 정상 / 가속도 3축 0 → 끊김 /
  SOC<15 % → 배터리 / 그 외 → 노이즈 (30/20/20/30 이 안내와 일치하는지도 확인)

확인 항목
  1) 프레임 해석: 체크섬 오류 0, 0x18 목록 완성(CRC) 100/100
  2) 감지: 정상 비행 오경보 0, 끊김·노이즈·배터리 전부 감지, 경로 이탈 오경보 0
  3) FC 송신(send_to_fc=true 로 시험): 각 펄스 = 에러 ×3 → 100 ms(±10 ms) 뒤 정상(전부 0) ×3,
     정상 비행은 송신 0, 비트가 판정에 맞는가 (IMU→Byte5, 배터리→Byte3)

실행:
    python3 test/test_v4_flights.py            # 100 비행 (병렬)
    python3 test/test_v4_flights.py --quick    # 유형별 3 비행씩
"""
import os
import glob
import sys
import json
import math
from collections import Counter, defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

PASS = FAIL = 0


def check(label, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {label}" + (f"   {detail}" if detail else ""))
    else:
        FAIL += 1
        print(f"  FAIL  {label}" + (f"   {detail}" if detail else ""))


def find_logs():
    env = os.environ.get('FLIGHT_LOG_DIR')
    cands = [env] if env else []
    cands += sorted(glob.glob(os.path.join(ROOT, '..', '미션추가 프로토콜 적용 및 로그 파일', '*_bin')))
    for p in cands:
        if p and os.path.isdir(p):
            return os.path.normpath(p)
    return None


class FakeSerial:
    """FC 로 나가는 바이트를 시각과 함께 모은다."""
    def __init__(self, clock):
        self.is_open, self.frames, self.clock = True, [], clock

    def write(self, b):
        self.frames.append((self.clock['t'], bytes(b)))

    def flush(self):
        pass


def replay(path, inject_east_m=0.0, side=1):
    """한 비행 재생 → 요약 dict (멀티프로세스용 최상위 함수).

    inject_east_m > 0: Auto 진입 30 s 뒤 순항(속도 > 1 m/s) 중부터 위치를 **진행 방향의 수직(오른쪽)**으로
    그만큼 밀어 경로 이탈을 합성한다. (고정 방향으로 밀면 그 구간 방향과 겹칠 때 이탈이 아니게 된다)
    """
    import logging
    logging.disable(logging.CRITICAL)
    from protocol.checksum import verify_checksum
    from protocol.data_structures import FCTelemetryData
    from parsers.universal_parser import UniversalParser
    from error_detection.system_monitor import SystemMonitor
    from config.system_config import ErrorReportingConfig, DetectionConfig, RouteMonitorConfig

    er = ErrorReportingConfig(); er.send_to_fc = True          # 시험에서는 송신을 켜고 패킷을 검사한다
    er.auto_send = {k: True for k in er.auto_send}
    sm = SystemMonitor(error_config=er, detection_config=DetectionConfig(), route_config=RouteMonitorConfig())
    clock = {'t': 0.0}
    sm.error_sender.serial_conn = FakeSerial(clock)
    alerts = defaultdict(list)
    sm.set_alert_sink(lambda a: alerts[a['alert_type']].append((round(clock['t'], 2), a['active'])))
    parser = UniversalParser()
    tel = FCTelemetryData()
    info = {'mode2': None, 'acc0': None, 'soc_min': 999.0, 'bad': 0, 'mission': None}
    data = open(path, 'rb').read()
    i, tick, zero_run = 0, -1, 0
    while i + 20 <= len(data):
        fr = data[i:i + 20]
        if not (fr[0] == 0x46 and fr[1] == 0x43 and verify_checksum(fr)):
            info['bad'] += 1; i += 1; continue
        i += 20
        mid = fr[2]
        if mid == 0x10:
            tick += 1
        t = tick * 0.01
        clock['t'] = t
        if mid == 0x18:
            sm.route_monitor.on_mission_frame(0x18, fr[3:19], now=t)
            if sm.route_monitor.has_route and info['mission'] is None:
                info['mission'] = len(sm.route_monitor.waypoints)
            continue
        for k, v in (parser.parse_message(mid, fr[3:19]) or {}).items():
            setattr(tel, k, v)
        if mid == 0x16 and tel.flight_mode == 1 and info.get('auto') is None:
            info['auto'] = t
        if inject_east_m and mid == 0x11 and info.get('auto') is not None and t >= info['auto'] + 30:
            sp = math.hypot(tel.gps_north_speed, tel.gps_east_speed)
            if 'inject_t' not in info and sp > 1.0:
                info['inject_t'] = t
            if sp > 0.3:
                info['u'] = (tel.gps_north_speed / sp, tel.gps_east_speed / sp)
            if 'inject_t' in info:
                un, ue = info.get('u', (1.0, 0.0))
                dn, de = -ue * inject_east_m * side, un * inject_east_m * side   # +1 오른쪽, −1 왼쪽
                tel.latitude += math.degrees(dn / 6371000.0)
                tel.longitude += math.degrees(de / (6371000.0 * math.cos(math.radians(tel.latitude))))
        if mid == 0x16 and tel.flight_mode == 2 and info['mode2'] is None:
            info['mode2'] = t
        if mid == 0x12 and tel.mot_1 >= 1:
            if tel.acc_x == 0 and tel.acc_y == 0 and tel.acc_z == 0:
                zero_run += 1
                if zero_run == 10 and info['acc0'] is None:
                    info['acc0'] = round(t - 0.09, 2)
            else:
                zero_run = 0
        if mid == 0x15 and tel.soc > 0:
            info['soc_min'] = min(info['soc_min'], tel.soc)
        sm.check_all_systems(tel, mid, now=t)
    sm.error_sender.tick(clock['t'] + 1.0)
    info['alerts'] = {k: v for k, v in alerts.items()}
    info['tx'] = [(round(ts, 3), list(b)) for ts, b in sm.error_sender.serial_conn.frames]
    return os.path.basename(path), info


def classify(info):
    if info['mode2'] is None:
        return 'NORMAL'
    if info['acc0'] is not None:
        return 'IMU_DROPOUT'
    if info['soc_min'] < 15:
        return 'BATTERY'
    return 'IMU_NOISE'


def pulses(tx):
    """송신 프레임 → [(에러 시각, 에러 비트, 정상 시각)] 와 규칙 위반 목록."""
    out, bad = [], []
    i = 0
    while i < len(tx):
        grp = tx[i:i + 3]
        if len(grp) < 3 or any(g[1] != grp[0][1] for g in grp):
            bad.append(f"3회 반복 아님 @{tx[i][0]}"); i += 1; continue
        bits = [k for k in range(3, 10) if grp[0][1][k] == 1]
        if bits:
            # 같은 펄스 창의 병합 재송신(비트 추가)을 건너뛰고 정상 묶음을 찾는다
            j = i + 3
            while j + 3 <= len(tx) and any(tx[j][1][k] for k in range(3, 10)):
                j += 3
            if j + 3 > len(tx):
                bad.append(f"정상 패킷 없음 @{grp[0][0]}"); break
            last_err = tx[j - 3][0]
            dt = tx[j][0] - last_err
            if not (0.09 <= dt <= 0.111):
                bad.append(f"정상까지 {dt*1000:.0f} ms @{grp[0][0]}")
            out.append((grp[0][0], bits, tx[j][0]))
            i = j + 3
        else:
            i += 3
    return out, bad
