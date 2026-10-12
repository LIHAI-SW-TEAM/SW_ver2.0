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
