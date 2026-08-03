#!/usr/bin/env python3
"""
deploy/preflight_check.py
Jetson 배포 전 환경 점검

프로그램을 실제로 띄우기 전에 "지금 이 환경에서 돌 수 있는가"를 확인한다.
특히 **조용히 실패하는 항목**을 잡는 것이 목적이다 —
config.json 이 없어도 프로그램은 죽지 않고 InfluxDB 만 안 되기 때문에,
실행해보고 판단하면 원인을 찾기 어렵다.

실행 (반드시 프로젝트 루트에서):
    cd ~/failsafe
    python3 deploy/preflight_check.py

종료코드: 0 = 모두 통과(경고는 허용), 1 = 치명적 문제 있음
"""

import os
import sys
import json
import importlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

OK, WARN, FAIL = [], [], []


def ok(label, detail=""):
    OK.append(label)
    print(f"  \033[92mOK  \033[0m {label}" + (f"   {detail}" if detail else ""))


def warn(label, detail=""):
    WARN.append(label)
    print(f"  \033[93mWARN\033[0m {label}" + (f"   {detail}" if detail else ""))


def fail(label, detail=""):
    FAIL.append(label)
    print(f"  \033[91mFAIL\033[0m {label}" + (f"   {detail}" if detail else ""))


# ── 1. 실행 위치 ─────────────────────────────────────────────────
def check_cwd():
    print("\n[1] 실행 위치")
    cwd = os.getcwd()
    if os.path.abspath(cwd) != ROOT:
        fail("프로젝트 루트에서 실행할 것",
             f"현재 {cwd} · 필요 {ROOT}")
        print("       logs/ · data/ · config.json 경로가 실행 위치 기준 상대경로다")
        return False
    ok("프로젝트 루트에서 실행 중", cwd)
    return True


# ── 2. Python 버전 ───────────────────────────────────────────────
def check_python():
    print("\n[2] Python")
    v = sys.version_info
    s = f"{v.major}.{v.minor}.{v.micro}"
    if v < (3, 7):
        fail("Python 3.7 이상 필요 (dataclasses)", s)
    else:
        ok("Python 버전", s)


# ── 3. 의존 패키지 ───────────────────────────────────────────────
def check_deps():
    print("\n[3] 의존 패키지")
    required = [
        ('serial', 'pyserial', True),
        ('influxdb_client', 'influxdb-client', True),
        ('pandas', 'pandas', True),
        ('pyarrow', 'pyarrow', False),      # 없어도 CSV 로 동작
    ]
    for mod, pkg, critical in required:
        try:
            m = importlib.import_module(mod)
            ver = getattr(m, '__version__', '')
            ok(f"{pkg}", ver)
        except ImportError:
            if critical:
                fail(f"{pkg} 없음", f"pip3 install {pkg}")
            else:
                warn(f"{pkg} 없음 (Parquet 변환 불가)",
                     "config.json 의 data_logging.format 을 \"csv\" 로 둘 것")


# ── 4. 설정 파일 ─────────────────────────────────────────────────
PLACEHOLDERS = ('PASTE_YOUR', 'INFLUXDB_HOST', 'YOUR_TOKEN', 'CHANGE_ME')


def check_config():
    print("\n[4] config.json")
    p = os.path.join(ROOT, 'config.json')
    if not os.path.exists(p):
        fail("config.json 없음",
             "cp config.template.json config.json 후 url·token 입력")
        print("       ⚠ 이 파일이 없어도 프로그램은 죽지 않는다. "
              "InfluxDB 만 조용히 실패해 Grafana 가 빈다.")
        return
    try:
        c = json.load(open(p, encoding='utf-8'))
    except Exception as e:
        fail("config.json 파싱 실패", str(e))
        return
    ok("config.json 읽기")

    inf = c.get('influxdb', {})
    url, token = str(inf.get('url', '')), str(inf.get('token', ''))
    if any(ph in url for ph in PLACEHOLDERS) or not url:
        fail("influxdb.url 미설정", url or '(비어 있음)')
    else:
        ok("influxdb.url", url)
    if any(ph in token for ph in PLACEHOLDERS) or not token:
        fail("influxdb.token 미설정", "템플릿 값이 그대로다")
    else:
        ok("influxdb.token 설정됨", f"{len(token)}자")
    for k in ('org', 'bucket'):
        v = inf.get(k)
        (ok if v else fail)(f"influxdb.{k}", str(v))

    port = c.get('uart', {}).get('port', '')
    ok("uart.port", port) if port else fail("uart.port 미설정")

    fmt = c.get('data_logging', {}).get('format', 'both')
    if fmt in ('both', 'parquet'):
        try:
            importlib.import_module('pyarrow')
        except ImportError:
            warn(f"data_logging.format=\"{fmt}\" 인데 pyarrow 없음",
                 "\"csv\" 로 바꾸는 것을 권함")
    return c


# ── 5. 데이터 파일 ───────────────────────────────────────────────
def check_model():
    print("\n[5] 예측 모델")
    p = os.path.join(ROOT, 'config', 'forecast_model.json')
    if not os.path.exists(p):
        warn("config/forecast_model.json 없음",
             "예측이 자동 비활성된다 (예측선 안 나옴). 나머지는 정상 동작")
        return
    try:
        m = json.load(open(p, encoding='utf-8'))
        n_in = len(m['features']) * len(m['lags'])
        if m.get('version') == 4:
            bad = []
            for hk, h in m['horizons'].items():
                if len(h['norm_mean']) != n_in or len(h['norm_std']) != n_in:
                    bad.append(f"{hk}s 정규화")
                bad += [f"{hk}s {t}" for t, c in h['targets'].items()
                        if len(c['coefficients']) != n_in + 1]
            if bad:
                fail("모델 계수 길이 불일치", str(bad))
            else:
                ok("예측 모델 v4", f"지평 {'/'.join(m['horizons'])}s · 타깃 {len(m['targets'])}개 · "
                                   f"입력 {n_in}개 · 비행모드 {m.get('gate_flight_modes')}")
        else:
            expect = n_in + 1
            bad = [t for t, c in m['coefficients'].items() if len(c) != expect]
            if bad:
                fail("모델 계수 길이 불일치", str(bad))
            else:
                ok("예측 모델 v3", f"지평 {m['horizon_samples']/100:.1f}s · "
                                   f"타깃 {len(m['targets'])}개 · 계수 {expect}개")
    except Exception as e:
        fail("모델 파일 오류", f"{type(e).__name__}: {e}")


# ── 5-1. 경로 이탈 감지 ──────────────────────────────────────────
def check_route(cfg):
    print("\n[5-1] 경로 이탈 감지 (웨이포인트)")
    rm = (cfg or {}).get('route_monitor')
    if rm is None:
        ok("route_monitor 설정 없음 — 기본값 사용", "20 m · 1.0s · FC 회신 차단")
        rm = {}
    if rm.get('enabled', True) is False:
        warn("route_monitor.enabled = false", "경로 이탈 판정 안 함")
        return
    er = (cfg or {}).get('error_reporting', {})
    to_fc = er.get('send_to_fc', False) and er.get('auto_send', {}).get('route', False)
    ok("판정 기준", f"{rm.get('threshold_m', 20.0)} m · {rm.get('trigger_s', 5.0)}s · "
                    f"모드 {rm.get('mode', 'progress')} · 비행모드 {rm.get('flight_modes', [1])} · "
                    f"FC Byte9 {'자동 송신' if to_fc else '차단'}")
    p = os.path.join(ROOT, rm.get('mission_file', 'mission.json'))
    if not os.path.exists(p):
        ok("미션 파일 없음 — FC 0x18 수신 대기", os.path.basename(p))
        return
    try:
        m = json.load(open(p, encoding='utf-8'))
        wps = m['waypoints']
        if not wps:
            warn("미션 파일에 웨이포인트가 비어 있음", p)
            return
        bad = [i for i, w in enumerate(wps)
               if not (-90 <= float(w['lat']) <= 90 and -180 <= float(w['lon']) <= 180)
               or (float(w['lat']) == 0 and float(w['lon']) == 0)]
        if bad:
            fail("미션 파일 좌표 오류", f"index {bad}")
        else:
            ok("미션 파일 폴백", f"웨이포인트 {len(wps)}개 — FC 0x18 수신 시 교체")
    except Exception as e:
        fail("미션 파일 오류", str(e))


# ── 5-2. FC 에러 송신 ────────────────────────────────────────────
def check_error_reporting(cfg):
    print("\n[5-2] FC 에러 송신")
    er = (cfg or {}).get('error_reporting', {})
    master = er.get('send_to_fc', False)
    auto = er.get('auto_send', {})
    on = [k for k, v in auto.items() if v]
    if not master or not on:
        ok("자동 송신 차단", "감지·로그·Grafana 만 동작. 수동 송신(tools/fc_error.py)은 가능")
    else:
        warn(f"자동 송신 활성: {on}",
             f"방식 {er.get('send_mode', 'pulse')} — FC 반응을 지상에서 확인했는지 점검")
    if master and not on:
        warn("send_to_fc=true 인데 auto_send 가 모두 false", "아무 판정도 자동 송신되지 않는다")
    baud = (cfg or {}).get('uart', {}).get('baudrate', 115200)
    if baud < 230400:
        warn(f"uart.baudrate={baud}",
             "10 ms × 8종 송신(16,000 B/s)에는 230400 이상 필요 — FC 설정과 맞출 것")


# ── 6. 시리얼 포트 ───────────────────────────────────────────────
def check_serial(cfg):
    print("\n[6] 시리얼 포트")
    port = (cfg or {}).get('uart', {}).get('port', '/dev/ttyTHS1')
    if os.name != 'posix':
        warn("POSIX 아님 — 시리얼 점검 생략", f"{os.name}")
        return
    if not os.path.exists(port):
        fail(f"{port} 없음", "포트명 확인 또는 하드웨어 연결 확인")
        return
    ok(f"{port} 존재")

    try:
        import serial
        s = serial.Serial(port=port, baudrate=cfg['uart'].get('baudrate', 115200),
                          timeout=0.1)
        s.close()
        ok("포트 열기 성공 (권한·점유 문제 없음)")
    except PermissionError:
        fail("포트 권한 없음",
             "sudo usermod -aG dialout $USER 후 재로그인")
    except Exception as e:
        msg = str(e)
        if 'busy' in msg.lower() or 'resource' in msg.lower():
            fail("포트가 사용 중", "다른 프로세스 확인. Jetson 은 nvgetty 가 "
                                  "ttyTHS1 을 콘솔로 점유할 수 있다")
        else:
            warn("포트 열기 실패", msg)


# ── 7. 쓰기 권한 ─────────────────────────────────────────────────
def check_dirs():
    print("\n[7] 디렉터리 쓰기 권한")
    for d in ('logs', 'data'):
        p = os.path.join(ROOT, d)
        try:
            os.makedirs(p, exist_ok=True)
            t = os.path.join(p, '.preflight_test')
            with open(t, 'w') as f:
                f.write('x')
            os.remove(t)
            ok(f"{d}/ 생성·쓰기 가능")
        except Exception as e:
            fail(f"{d}/ 쓰기 불가", str(e))


# ── 8. 프로젝트 모듈 ─────────────────────────────────────────────
def check_modules():
    print("\n[8] 프로젝트 모듈 임포트")
    sys.path.insert(0, ROOT)
    mods = [
        'config.system_config', 'config.field_definitions', 'config.error_config',
        'protocol.data_structures', 'protocol.checksum', 'parsers.universal_parser',
        'communication.receiver', 'communication.error_sender',
        'influx_writer.batch_writer', 'data_logger.data_logger',
        'error_detection.system_monitor', 'error_detection.freeze_monitor',
        'error_detection.observation_monitor', 'error_detection.route_monitor',
        'prediction.forecast_engine', 'monitoring.display_monitor',
    ]
    bad = []
    for m in mods:
        try:
            importlib.import_module(m)
        except Exception as e:
            bad.append((m, f"{type(e).__name__}: {e}"))
    if bad:
        for m, e in bad:
            fail(f"임포트 실패 {m}", e)
    else:
        ok(f"{len(mods)}개 모듈 전부 임포트", "경로 이탈 모듈 포함")


# ── 9. InfluxDB 도달성 (선택) ────────────────────────────────────
def check_influx(cfg):
    print("\n[9] InfluxDB 도달성")
    url = (cfg or {}).get('influxdb', {}).get('url')
    if not url or any(ph in url for ph in PLACEHOLDERS):
        warn("url 미설정 — 점검 생략")
        return
    try:
        import urllib.request
        r = urllib.request.urlopen(url.rstrip('/') + '/health', timeout=5)
        ok("서버 응답", f"HTTP {r.status}")
    except Exception as e:
        warn("서버 도달 불가", f"{type(e).__name__} — 방화벽·서버 가동 확인. "
                              f"수신·로컬저장은 영향 없음")


# ══════════════════════════════════════════════════════════════
if __name__ == '__main__':
    print("=" * 66)
    print("failsafe 배포 전 환경 점검")
    print("=" * 66)

    if not check_cwd():
        print("\n실행 위치를 먼저 고치십시오.")
        sys.exit(1)

    check_python()
    check_deps()
    cfg = check_config()
    check_model()
    check_route(cfg)
    check_error_reporting(cfg)
    check_serial(cfg)
    check_dirs()
    check_modules()
    check_influx(cfg)

    print("\n" + "=" * 66)
    print(f"통과 {len(OK)} · 경고 {len(WARN)} · 실패 {len(FAIL)}")
    if FAIL:
        print("\n치명적 문제:")
        for f in FAIL:
            print(f"  · {f}")
    if WARN:
        print("\n경고 (동작은 하지만 기능 제한):")
        for w in WARN:
            print(f"  · {w}")
    if not FAIL:
        print("\n실행 준비 완료:  python3 main.py")
    print("=" * 66)
    sys.exit(1 if FAIL else 0)
