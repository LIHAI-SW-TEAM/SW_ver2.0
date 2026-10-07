#!/usr/bin/env python3
"""
tools/make_dashboard_v4.py
운영 Grafana 대시보드(grafana.json 내보내기)에 v4 변경을 적용한 새 JSON 을 만든다.

사용:
    python3 tools/make_dashboard_v4.py <운영에서 내보낸.json> [출력.json] [--config config.json]
    예) python3 tools/make_dashboard_v4.py ../grafana.json dashboards/grafana_v4.json

원본 패널(배터리·자세·센서 등)은 그대로 두고 다음만 바꾼다. uid 를 유지하므로 가져오기(덮어쓰기)하면
운영 대시보드가 그 자리에서 갱신된다.

  ① 기존 지도 "Drone Position & Flight Path" — 배경 CARTO(API 키 없으면 "API KEY REQUIRED"로 타일을 못
     불러옴) → OpenStreetMap. 점만 찍던 것을 궤적 선 + 현재 위치 마커로, 집계 1 s.
  ② "Flight Mode" 표시 — 0 Manual · 1 Auto · 2 Emergency (기존 2=GUIDED, 3=RTL 은 FC 의미와 다름)
  ③ 예측 row 교체 — v4 모델: 위치 N·E · 고도 · 피치에 1 s · 2 s 예측선 + 2 s 신뢰구간 띠(95 %),
     예측 유효(forecast_valid) 표시. 기존 예측 패널은 지평 구분이 없어 1 s·2 s 가 섞여 보인다.
  ④ 신규 row "감지 · FC 송신" — 가속도 끊김 · IMU 진동(표준편차·2.5 기준선) · SOC(15/20 % 기준선) ·
     FC 자동 송신 상태 · FC 로 실제 보낸 패킷 이력(fc_error_tx) · 센서 동결(연속 필드)
  ⑤ 신규 row "웨이포인트 경로 감시" — tools/add_route_panels.py (다음 WP 번호·거리 포함, 기준 config)
  ⑥ 기존 "센서 동결 경보" 타임라인 제거 → ④ 의 연속 필드 패널로 대체(경보가 없을 때
     "Data does not have a time field" 가 뜨던 문제)
"""
import os
import sys
import json
import copy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import add_route_panels as R          # noqa: E402

DS = R.DS
PV = R.PLUGIN_VER
B = R.BUCKET
DRONE = R.DRONE

ROW_FORECAST = "🔮 예측선 v4 (실측 vs 1 s · 2 s 후, 95 % 구간)"
ROW_DETECT = "🛡 감지 · FC 송신 (v4)"
OLD_FORECAST_TITLES = {"🔮 예측선 (실측 vs 2초 후)", "위치 북(N) — 실측 vs 예측", "위치 동(E) — 실측 vs 예측",
                       "고도 — 실측 vs 예측", "예측 잔차 |실측 − 예측| (평활 0.3s)", "센서 동결 경보 (R5) — GPS / IMU"}


def base(meas, rng="range(start: v.timeRangeStart, stop: v.timeRangeStop)"):
    return (f'from(bucket: "{B}")\n  |> {rng}\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{meas}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n')


def q_fields(meas, fields, every="200ms", fn="last", rng=None):
    cond = " or ".join(f'r["_field"] == "{f}"' for f in fields)
    return (base(meas, rng) if rng else base(meas)) + \
        f'  |> filter(fn: (r) => {cond})\n  |> aggregateWindow(every: {every}, fn: {fn}, createEmpty: false)'


def q_pred(tgt, horizon, band):
    fs = [f'pred_{tgt}'] + ([f'pred_{tgt}_lo', f'pred_{tgt}_hi'] if band else [])
    cond = " or ".join(f'r["_field"] == "{f}"' for f in fs)
    return (base('fc_forecast') + f'  |> filter(fn: (r) => r["horizon_s"] == "{horizon}")\n'
            f'  |> filter(fn: (r) => {cond})\n'
            f'  |> aggregateWindow(every: 200ms, fn: last, createEmpty: false)\n'
            f'  |> map(fn: (r) => ({{r with _field: r._field + "_{horizon.replace(".", "_")}s"}}))')


TS = {"drawStyle": "line", "lineWidth": 2, "fillOpacity": 0, "showPoints": "never", "spanNulls": 1000,
      "lineInterpolation": "linear", "axisPlacement": "auto",
      "hideFrom": {"legend": False, "tooltip": False, "viz": False}, "thresholdsStyle": {"mode": "off"}}


def ov(name, props):
    return {"matcher": {"id": "byName", "options": name}, "properties": props}
