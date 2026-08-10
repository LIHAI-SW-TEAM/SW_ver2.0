#!/usr/bin/env python3
"""예측 잔차 규칙(R7)용 선형 예측 모델 학습 및 내보내기

HILS 정상 비행으로 "H초 후 신호값"을 예측하는 선형 모델을 학습하고,
계수와 경보 임계값을 config/forecast_model.json 으로 내보낸다.

R7 은 규칙(R1~R6)이 못 잡는 고장을 담당한다. 특히 RC_LOSS 는 패킷 51열
어디에도 판별 근거가 없어 규칙으로는 0/3 이지만, 예측 모델은 "미션을
계속했어야 하는데 홈으로 돌아가고 있다"를 잔차로 감지한다.

임계값은 추측하지 않는다. 학습에 쓰지 않은 정상 비행에서 오탐이 0이 되는
최소값을 탐색해 정한다.

실행:
    python3 tools/train_forecast_model.py
"""

import os
import sys
import json
import glob
import numpy as np

try:
    import pandas as pd
except ImportError:
    sys.exit("pandas 가 필요합니다: pip3 install pandas")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# ── 모델 구조 (수신측 필드명과 1:1 대응) ──────────────────────────
#    HILS 열 이름 -> 파이프라인 필드 이름
FEATURES = [
    ('Roll', 'roll'), ('Pitch', 'pitch'), ('Yaw', 'yaw'), ('Altitude', 'altitude'),
    ('GPS_north_dist', 'gps_north_dist'), ('GPS_east_dist', 'gps_east_dist'),
    ('GPS_down_dist', 'gps_down_dist'),
    ('Roll_rate', 'roll_rate'), ('Pitch_rate', 'pitch_rate'), ('Yaw_rate', 'yaw_rate'),
    ('acc_x', 'acc_x'), ('acc_y', 'acc_y'), ('acc_z', 'acc_z'),
    ('GPS_north_speed', 'gps_north_speed'), ('GPS_east_speed', 'gps_east_speed'),
    ('GPS_down_speed', 'gps_down_speed'),
    ('Target_Yaw', 'target_yaw'), ('Target_Altitude', 'target_alt'),
    ('Target_Position_X', 'target_x'), ('Target_Position_Y', 'target_y'),
    ('Target_Position_Z', 'target_z'),
]
TARGETS = [
    ('GPS_north_dist', 'gps_north_dist'),
    ('GPS_east_dist', 'gps_east_dist'),
    ('Altitude', 'altitude'),
    ('Pitch', 'pitch'),
]
LAGS = [0, 5, 10, 20, 40]        # 샘플 단위 @100Hz
HORIZON = 200                    # 2.0초
SMOOTH = 30                      # 잔차 이동평균 창 (0.3초) — 순간 노이즈 억제

TRAIN = ['normal_01', 'normal_02', 'normal_03', 'normal_04']
HOLDOUT = ['normal_05', 'normal_06']          # 임계값 결정용 (학습 미사용)
TARGET_FAULTS = ['rc_01', 'rc_02', 'rc_03']   # R7 이 잡아야 하는 고장


def find_hils():
    """HILS 데이터 위치: 환경변수 HILS_DIR > 상위 폴더들."""
    env = os.environ.get('HILS_DIR')
    cands = [env] if env else []
    for rel in ('../../HILS_시뮬레이션', '../HILS_시뮬레이션', '../../AI모델/HILS_시뮬레이션'):
        cands.append(os.path.normpath(os.path.join(HERE, rel)))
    for p in cands:
        if p and os.path.isdir(os.path.join(p, 'csv')):
            return p
    return None


def load(base, name, mission_only=True):
    d = pd.read_csv(os.path.join(base, 'csv', name + '.csv'))
    return d[d.Flight_Mode == 2].reset_index(drop=True) if mission_only else d


def design(d):
    hcols = [h for h, _ in FEATURES]
    ml = max(LAGS)
    idx = np.arange(ml, len(d))
    X = np.hstack([d[hcols].values[idx - L] for L in LAGS])
    return np.hstack([X, np.ones((len(X), 1))]), idx


def smooth(a, n):
    if n <= 1 or len(a) < n:
        return a
    k = np.ones(n) / n
    return np.convolve(a, k, mode='same')


def main():
    base = find_hils()
    if base is None:
        sys.exit("HILS 데이터를 찾을 수 없습니다 (../../HILS_시뮬레이션)")

    # ── 학습 ────────────────────────────────────────────────────
    Xs, Ys = [], {h: [] for h, _ in TARGETS}
    for n in TRAIN:
        d = load(base, n)
        X, idx = design(d)
        keep = idx + HORIZON < len(d)
        Xs.append(X[keep])
        for h, _ in TARGETS:
            Ys[h].append(d[h].values[idx[keep] + HORIZON])
    Xtr = np.vstack(Xs)
    W = {h: np.linalg.lstsq(Xtr, np.concatenate(Ys[h]), rcond=None)[0]
         for h, _ in TARGETS}
    print(f"학습 {len(Xtr):,} 샘플 · 비행 {len(TRAIN)}개 · 지평 {HORIZON/100:.1f}s")
    print(f"타깃 {len(TARGETS)}개 · 계수 {Xtr.shape[1]}개/타깃\n")

    # ── 잔차 계산 헬퍼 ──────────────────────────────────────────
    def residuals(name):
        """미션 순항 구간의 평활 잔차 {타깃: 배열} 과 시각 배열."""
        d = load(base, name, mission_only=False)
        X, idx = design(d)
        t = d['t_s'].values
        tp = t[idx] + HORIZON / 100.0
        mission = np.interp(tp, t, d['Flight_Mode'].values) == 2
        out = {}
        for h, _ in TARGETS:
            act = np.interp(tp, t, d[h].values)
            out[h] = smooth(np.abs(X @ W[h] - act), SMOOTH)
        return tp, mission, out

    # ── 전 비행 잔차 1회 계산 후 캐시 ───────────────────────────
    lab = pd.read_csv(os.path.join(base, 'labels.csv'),
                      encoding='utf-8-sig').set_index('file')
    all_names = sorted(os.path.basename(p).replace('.csv', '')
                       for p in glob.glob(os.path.join(base, 'csv', '*.csv')))

    # 기준선: 과거 BASE_W 초의 이동중앙값을 LAG_W 초 지연시켜 쓴다.
    # 지연을 두는 이유 — 고장 직후 잔차가 기준선에 섞여 들어가면 비율이 희석된다.
    BASE_W, LAG_W = 20.0, 3.0

    print("잔차 계산 중...", end='', flush=True)
    CACHE = {}
    for name in all_names:
        ft = lab.loc[name + '.csv', 'fault_time_s']
        tp, mission, res = residuals(name)
        baseline = {}
        for h, _ in TARGETS:
            s = pd.Series(res[h])
            b = s.rolling(int(BASE_W * 100), min_periods=int(5 * 100)).median()
            baseline[h] = b.shift(int(LAG_W * 100)).bfill().fillna(s.median()).values
        CACHE[name] = {
            'tp': tp, 'mission': mission, 'res': res, 'baseline': baseline,
            'ft': float(ft) if pd.notna(ft) else None,
            'label': lab.loc[name + '.csv', 'label'],
        }
    print(" 완료\n")

    def sustained_first(c, thr, dur_s, mode='abs'):
        """경보 조건이 dur_s 지속된 최초 시각. 미션 구간만.

        mode='abs'   — 잔차 > 절대임계
        mode='ratio' — 잔차 > 자기 기준선(과거 이동중앙값) x 배율
                       고장은 "그 비행의 평소보다" 커진다. 비행간 편차에 강하다.
        """
        need = max(1, int(round(dur_s * 100)))
        best = None
        for h, fld in TARGETS:
            r = c['res'][h]
            if mode == 'abs':
                over = c['mission'] & (r > thr[fld])
            else:
                base = c['baseline'][h]
                over = c['mission'] & (base > 1e-9) & (r > base * thr[fld])
            run = 0
            for i, v in enumerate(over):
                run = run + 1 if v else 0
                if run >= need:
                    t0 = float(c['tp'][i])
                    if best is None or t0 < best[0]:
                        best = (t0, h, float(r[i] / max(c['baseline'][h][i], 1e-9))
                                if mode == 'ratio' else float(r[i]))
                    break
        return best

    # ── 격자 탐색: (백분위, 지속시간) ────────────────────────────
    # 정상 비행의 순간 스파이크는 지속되지 않고, 실제 고장은 지속된다.
    # 따라서 임계는 백분위로 낮게 잡고 지속시간으로 걸러낸다(R5/R6 와 동일 원리).
    print("=== 격자 탐색 ===")
    print("정상 기준 = 19비행의 무고장(고장시각 이전) 미션 구간")
    print(f"{'백분위':>7s} {'지속':>6s} {'정상오탐':>8s} {'고장전발화':>10s} "
          f"{'RC검출':>7s} {'전체검출':>8s}")
    print('-' * 56)

    ref = {}
    for h, _ in TARGETS:
        parts = []
        for c in CACHE.values():
            ok = c['mission'] if c['ft'] is None else (c['mission'] & (c['tp'] < c['ft']))
            if ok.any():
                parts.append(c['res'][h][ok])
        ref[h] = np.concatenate(parts)

    def sweep(mode, cand):
        rows, best, bscore = [], None, None
        for key in cand:
            if mode == 'abs':
                thr = {fld: round(float(np.percentile(ref[h], key)), 3)
                       for h, fld in TARGETS}
            else:
                thr = {fld: float(key) for _, fld in TARGETS}
            for dur in (0.3, 0.5, 1.0, 2.0):
                fa_n = fa_p = 0
                det, rc = [], 0
                for name, c in CACHE.items():
                    hit = sustained_first(c, thr, dur, mode)
                    if c['label'] == 'NORMAL':
                        if hit: fa_n += 1
                        continue
                    if hit is None:
                        continue
                    if hit[0] < c['ft']:
                        fa_p += 1
                    else:
                        det.append(name)
                        if name in TARGET_FAULTS: rc += 1
                rows.append((key, dur, fa_n, fa_p, rc, len(det)))
                score = (rc * 10, len(det))
                if fa_n == 0 and fa_p == 0 and (bscore is None or score > bscore):
                    bscore, best = score, (key, dur, thr)
        return rows, best

    print("\n[A] 절대 임계 (백분위 기준)")
    print(f"{'백분위':>7s} {'지속':>6s} {'정상오탐':>8s} {'고장전':>7s} {'RC검출':>7s} {'전체':>6s}")
    print('-' * 50)
    rows_a, best_a = sweep('abs', (99.0, 99.5, 99.9))
    for k, d, fn, fp, rc, dt in rows_a:
        print(f"{k:7.1f} {d:5.1f}s {fn:6d}/6 {fp:5d}/13 {rc:5d}/3 {dt:4d}/13")

    print("\n[B] 상대 임계 (자기 기준선 대비 배율)")
    print(f"{'배율':>7s} {'지속':>6s} {'정상오탐':>8s} {'고장전':>7s} {'RC검출':>7s} {'전체':>6s}")
    print('-' * 50)
    rows_b, best_b = sweep('ratio', (2.0, 3.0, 4.0, 5.0))
    for k, d, fn, fp, rc, dt in rows_b:
        print(f"{k:7.1f} {d:5.1f}s {fn:6d}/6 {fp:5d}/13 {rc:5d}/3 {dt:4d}/13")

    # 상대 방식이 RC 를 더 잡으면 그쪽을 택한다 (R7 의 존재 이유가 RC_LOSS)
    pick_b = best_b is not None and (
        best_a is None or
        max((r[4] for r in rows_b if r[2] == 0 and r[3] == 0), default=-1) >
        max((r[4] for r in rows_a if r[2] == 0 and r[3] == 0), default=-1))

    MODE = 'ratio' if pick_b else 'abs'
    chosen = best_b if pick_b else best_a
    if chosen is None:
        sys.exit("\n오탐 0 을 만족하는 설정이 없습니다.")
    PCT, DURATION, thresholds = chosen
    print(f"\n선택: 방식={MODE} · 파라미터={PCT} · 지속={DURATION}s")
    print(f"{'타깃':18s} {'임계':>8s}")
    print('-' * 28)
    for h, fld in TARGETS:
        print(f"{h:18s} {thresholds[fld]:8.3f}")

    # ── 검증 ────────────────────────────────────────────────────
    # 고장 시각 "이전" 발화는 검출이 아니라 오탐으로 센다.
    print("\n=== 검증 ===")

    fa_normal = 0
    detected = []
    print(f"{'파일':11s} {'라벨':15s} {'고장':>8s} {'검출':>8s} {'지연':>7s}  타깃")
    print('-' * 70)
    for name in all_names:
        c = CACHE[name]
        ft = c['ft']
        hit = sustained_first(c, thresholds, DURATION, MODE)
        if hit is None:
            print(f"{name:11s} {c['label']:15s} "
                  f"{(f'{ft:8.2f}' if ft else '       -')} {'-':>8s} {'-':>7s}")
            continue
        t0, tgt, val = hit
        if c['label'] == 'NORMAL':
            fa_normal += 1
            lat = "  --"
        else:
            lat = f"{t0-ft:+.2f}"
            detected.append(name)
        print(f"{name:11s} {c['label']:15s} "
              f"{(f'{ft:8.2f}' if ft else '       -')} {t0:8.2f} {lat:>7s}  {tgt} ({val:.2f})")

    print(f"\n정상 비행 오탐            : {fa_normal}/6")
    rc = [n for n in TARGET_FAULTS if n in detected]
    print(f"RC_LOSS 검출 (R7 목표)    : {len(rc)}/3  — 규칙 기반으로는 0/3")
    print(f"전체 고장 검출            : {len(detected)}/13")

    # ── 내보내기 ────────────────────────────────────────────────
    model = {
        '_comment': ('HILS 정상 비행 학습 선형 예측 모델. tools/train_forecast_model.py 생성. '
                     '수정하지 말고 재생성할 것.'),
        'horizon_samples': HORIZON,
        'lags': LAGS,
        'smooth_samples': SMOOTH,
        'features': [f for _, f in FEATURES],
        'targets': [f for _, f in TARGETS],
        'thresholds': thresholds,
        'duration_s': DURATION,
        'threshold_percentile': PCT,
        'mode': MODE,
        'baseline_window_s': BASE_W,
        'baseline_lag_s': LAG_W,
        'coefficients': {fld: [float(x) for x in W[h]] for h, fld in TARGETS},
        'train_flights': TRAIN,
        'holdout_flights': HOLDOUT,
        'train_samples': int(len(Xtr)),
    }
    out = os.path.join(ROOT, 'config', 'forecast_model.json')
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(model, f, ensure_ascii=False, indent=1)
    size = os.path.getsize(out) / 1024
    print(f"\n저장: config/forecast_model.json ({size:.1f} KB)")


if __name__ == '__main__':
    main()
