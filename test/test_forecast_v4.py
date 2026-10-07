#!/usr/bin/env python3
"""
test/test_forecast_v4.py
예측 모델 v4 — 실시간 엔진 재생 검증 (합성 test 분할 비행 · 10 ms)

  1) 모델 구조: 지평 1 s · 2 s, 타깃 5, 신뢰구간, 비행 단위 분할(겹침 없음)
  2) 엔진 재생: test 분할 비행을 실제 엔진(on_telemetry)으로 흘려 예측·구간·잔차 기록 확인
  3) 정확도·구간: 지평 시각의 실측이 [lo, hi] 안에 드는 비율(포함률) — 목표 95 %, 허용 ≥ 85 %
  4) 게이트: Emergency(2)·디스암 구간에서는 예측하지 않음 (예측선 끊김 = forecast_valid 0)
실행:  python3 test/test_forecast_v4.py   (CSV: FLIGHT_CSV_DIR 또는 ../미션추가 프로토콜 적용 및 로그 파일/*_CSV)
"""
import os
import glob
import sys
import csv
import json
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from protocol.data_structures import FCTelemetryData        # noqa: E402
from prediction.forecast_engine import ForecastEngine, ForecastEngineV4   # noqa: E402

PASS = FAIL = 0


def check(label, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1; print(f"  PASS  {label}" + (f"   {detail}" if detail else ""))
    else:
        FAIL += 1; print(f"  FAIL  {label}" + (f"   {detail}" if detail else ""))


def find_csv():
    env = os.environ.get('FLIGHT_CSV_DIR')
    for p in ([env] if env else []) + sorted(glob.glob(os.path.join(ROOT, '..', '미션추가 프로토콜 적용 및 로그 파일', '*_CSV'))):
        if p and os.path.isdir(p):
            return os.path.normpath(p)
    return None


def main():
    print("=" * 74); print("예측 모델 v4 — 실시간 엔진 재생"); print("=" * 74)
    mp = os.path.join(ROOT, 'config', 'forecast_model.json')
    model = json.load(open(mp, encoding='utf-8'))
    print("\n[1] 모델 구조")
    check("version 4", model.get('version') == 4)
    check("지평 1 s · 2 s", sorted(model['horizons']) == ['1.0', '2.0'])
    check("타깃 5개 (위치 N·E · 고도 · 롤 · 피치)", len(model['targets']) == 5, ', '.join(model['targets']))
    check("자이로 피처 포함", all(g in model['features'] for g in ('gyro_x', 'gyro_y', 'gyro_z')))
    sp = model['split']
    allf = sp['train'] + sp['val'] + sp['test']
    check("비행 단위 분할 18/6/6 · 겹침 없음", (len(sp['train']), len(sp['val']), len(sp['test'])) == (18, 6, 6)
          and len(set(allf)) == len(allf))
    eng = ForecastEngine(mp)
    check("엔진이 v4 로 로드", isinstance(eng, ForecastEngineV4) and eng.enabled)
    check("트리거 0x14 · 게이트 Auto(1)", eng.trigger_message_id == 0x14 and eng.allowed_flight_modes == (1,))

    base = find_csv()
    if base is None:
        print("\n  SKIP  CSV 없음 — 재생 검증 생략")
    else:
        from tools.train_forecast_v4 import COL
        print(f"\n[2] 엔진 재생 — test 분할 {len(sp['test'])} 비행")
        cov = defaultdict(lambda: [0, 0]); mae = defaultdict(list)
        n_pred = n_gate_bad = 0
        order_ok = True
        for fid in sp['test']:
            path = os.path.join(base, f'비행_{fid}_값.csv')
            e = ForecastEngine(mp)
            writes = []
            e.set_write_sink(writes.append)
            rows = list(csv.DictReader(open(path, encoding='utf-8-sig')))
            tel = FCTelemetryData()
            truth = {}
            for i, r in enumerate(rows):
                t = i * 0.01
                for k, c in COL.items():
                    setattr(tel, k, float(r[c]) if r[c] != '' else 0.0)
                truth[i] = {k: getattr(tel, k) for k in model['targets']}
                truth[i]['mode'] = tel.flight_mode
                before = e.stats['predictions']
                e.on_telemetry(tel, 0x14, now=t)
                if e.stats['predictions'] > before and tel.flight_mode != 1:
                    n_gate_bad += 1
            for w in writes:
                if w['measurement'] != 'fc_forecast':
                    continue
                n_pred += 1
                k = round(w['time'] / 1e7)                  # 지평 시각의 틱
                if k not in truth or truth[k]['mode'] != 1:
                    continue
                for tg in model['targets']:
                    lo, pv, hi = w['fields'][f'pred_{tg}_lo'], w['fields'][f'pred_{tg}'], w['fields'][f'pred_{tg}_hi']
                    order_ok &= lo <= pv <= hi
                    y = truth[k][tg]
                    c = cov[(w['horizon_s'], tg)]
                    c[0] += lo <= y <= hi; c[1] += 1
                    mae[(w['horizon_s'], tg)].append(abs(y - pv))
        check("예측 기록 발생", n_pred > 1000, f"{n_pred}건")
        check("lo ≤ 예측 ≤ hi", order_ok)
        check("Emergency·디스암 구간에서는 예측 안 함", n_gate_bad == 0, f"{n_gate_bad}건")
        print("\n[3] 실시간 재생 정확도 · 신뢰구간 포함률 (목표 95 %)")
        for (h, tg), (a, n) in sorted(cov.items()):
            m = sum(mae[(h, tg)]) / len(mae[(h, tg)])
            check(f"{h:g}s {tg:15s} 포함률 ≥ 85 %", a / n >= 0.85, f"{a / n:.1%} · MAE {m:.3f} {model['units'][tg]}")
        print("\n[4] 게이트 — Emergency 로 바뀌면 예측선이 끊긴다")
        e = ForecastEngine(mp); w = []; e.set_write_sink(w.append)
        t1 = FCTelemetryData(); t1.mot_1, t1.flight_mode = 1500, 1
        for i in range(100):
            e.on_telemetry(t1, 0x14, now=i * 0.01)
        v_auto = e.valid
        t1.flight_mode = 2
        e.on_telemetry(t1, 0x14, now=1.0)
        check("Auto 0.4 s 이후 forecast_valid=1 → Emergency 즉시 0", v_auto and not e.valid)
    print("\n" + "=" * 74)
    print(f"결과: {PASS}/{PASS + FAIL} PASS" + ("  — 전부 통과" if FAIL == 0 else f"  — {FAIL} 실패"))
    print("=" * 74)
    return 1 if FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
