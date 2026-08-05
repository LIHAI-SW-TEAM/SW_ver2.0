#!/usr/bin/env python3
"""
tools/make_forecast_dashboard.py
예측선 + 센서동결 Grafana 대시보드 생성

dashboards/fc_forecast.json 을 만든다. 기존 대시보드의 규약을 따른다
(datasource uid, bucket, drone_id 필터, aggregateWindow 방식).

■ 이 대시보드의 핵심 — 시간 범위가 미래까지 열려 있다

    "time": { "from": "now-5m", "to": "now+10s" }

  예측값은 InfluxDB 에 **미래 시각**으로 기록된다(t 시점에 t+2초 값을 기록).
  기존 대시보드처럼 "to": "now" 로 두면 예측점이 범위 밖이라 화면에 안 나온다.
  이것이 가장 흔히 놓치는 지점이다.

실행:
    python3 tools/make_forecast_dashboard.py
"""

import os
import json

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

DS = {"type": "influxdb", "uid": "aey7zmx46hse8f"}
BUCKET = "fc-data"
DRONE = "drone_001"
HORIZON_S = 2.0

ACTUAL_M = "fc_telemetry"
FORECAST_M = "fc_forecast"
EVAL_M = "fc_forecast_eval"
ALERT_M = "fc_alerts"

_id = [0]


def nid():
    _id[0] += 1
    return _id[0]


def flux(measurement, fields, every="200ms", fn="last", extra=""):
    cond = " or ".join(f'r["_field"] == "{f}"' for f in fields)
    return (f'from(bucket: "{BUCKET}")\n'
            f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{measurement}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n'
            f'  |> filter(fn: (r) => {cond})\n'
            f'{extra}'
            f'  |> aggregateWindow(every: {every}, fn: {fn}, createEmpty: false)\n'
            f'  |> keep(columns: ["_time", "_value", "_field"])')


def target(ref, measurement, fields, **kw):
    return {"refId": ref, "datasource": DS, "query": flux(measurement, fields, **kw),
            "resultFormat": "time_series"}


def dashed(names):
    """예측 계열만 점선 + 반투명으로."""
    return [{
        "matcher": {"id": "byName", "options": n},
        "properties": [
            {"id": "custom.lineStyle",
             "value": {"fill": "dash", "dash": [10, 6]}},
            {"id": "custom.lineWidth", "value": 2},
            {"id": "color", "value": {"mode": "fixed", "fixedColor": "orange"}},
            {"id": "displayName", "value": f"예측 (+{HORIZON_S:g}s)"},
        ],
    } for n in names]


def ts_panel(title, x, y, w, h, targets, unit, overrides=(), desc=""):
    return {
        "id": nid(), "type": "timeseries", "title": title, "description": desc,
        "datasource": DS, "gridPos": {"x": x, "y": y, "w": w, "h": h},
        "targets": list(targets),
        "fieldConfig": {
            "defaults": {
                "unit": unit,
                "color": {"mode": "palette-classic"},
                "custom": {
                    "drawStyle": "line", "lineInterpolation": "linear",
                    "lineWidth": 2, "fillOpacity": 0, "showPoints": "never",
                    "spanNulls": True, "axisSoftMin": None,
                },
                "mappings": [],
            },
            "overrides": list(overrides),
        },
        "options": {
            "legend": {"displayMode": "list", "placement": "bottom",
                       "showLegend": True, "calcs": []},
            "tooltip": {"mode": "multi", "sort": "none"},
        },
    }


def row(title, y):
    return {"id": nid(), "type": "row", "title": title, "collapsed": False,
            "gridPos": {"x": 0, "y": y, "w": 24, "h": 1}, "panels": []}


def build():
    panels = []

    # ── 예측선 ────────────────────────────────────────────────
    panels.append(row("🔮 예측선 (실측 vs 2초 후 예측)", 0))

    specs = [
        ("위치 북 (N) — 실측 vs 2초 예측", "gps_north_dist", "lengthm", 0, 1,
         "2초 예측 오차 실측 0.48m. 두 선이 벌어지면 이상 신호."),
        ("위치 동 (E) — 실측 vs 2초 예측", "gps_east_dist", "lengthm", 12, 1,
         "2초 예측 오차 실측 0.15m."),
        ("고도 — 실측 vs 2초 예측", "altitude", "lengthm", 0, 9,
         "NED 기준이므로 음수가 상승. 2초 예측 오차 실측 0.11m."),
    ]
    for title, fld, unit, x, y, desc in specs:
        panels.append(ts_panel(
            title, x, y, 12, 8,
            [target("A", ACTUAL_M, [fld]),
             target("B", FORECAST_M, [f"pred_{fld}"])],
            unit,
            overrides=dashed([f"pred_{fld}"]) + [{
                "matcher": {"id": "byName", "options": fld},
                "properties": [{"id": "displayName", "value": "실측"}],
            }],
            desc=desc))

    # ── 잔차 ──────────────────────────────────────────────────
    panels.append(ts_panel(
        "예측 잔차 |실측 − 예측| (평활 0.3s)", 12, 9, 12, 8,
        [target("A", EVAL_M, [f"resid_{f}_smooth" for f in
                              ("gps_north_dist", "gps_east_dist", "altitude", "pitch")])],
        "none",
        desc=("사람이 보는 참고 지표. 자동 경보를 걸지 않는다 — "
              "잔차 임계 경보는 격자탐색으로 검증했으나 실패했다"
              "(오탐 0 설정에서 검출 1/13). 경보는 룰 모니터가 담당.")))

    # ── 자세 (예측 지평이 짧은 신호) ────────────────────────────
    panels.append(row("📐 자세 — 예측 신뢰 구간이 짧다 (0.3초)", 17))
    panels.append(ts_panel(
        "기울기 Pitch — 실측 vs 2초 예측 (참고용)", 0, 18, 12, 7,
        [target("A", ACTUAL_M, ["pitch"]),
         target("B", FORECAST_M, ["pred_pitch"])],
        "degree",
        overrides=dashed(["pred_pitch"]) + [{
            "matcher": {"id": "byName", "options": "pitch"},
            "properties": [{"id": "displayName", "value": "실측"}],
        }],
        desc=("자세는 0.3초까지만 신뢰할 수 있다(2초 오차 1.5°). "
              "고주파 변동은 예측선이 따라가지 못하는 것이 정상.")))

    # ── 센서 동결 경보 ─────────────────────────────────────────
    panels.append({
        "id": nid(), "type": "state-timeline",
        "title": "센서 동결 경보 (R5) — GPS / IMU",
        "description": ("HILS 실측: GPS 상실 검출 0.00초(FC 1.00초), "
                        "센서 동결 0.19초(FC 0.34초), 정상비행 오탐 0/6."),
        "datasource": DS, "gridPos": {"x": 12, "y": 18, "w": 12, "h": 7},
        "targets": [{
            "refId": "A", "datasource": DS, "resultFormat": "time_series",
            "query": (f'from(bucket: "{BUCKET}")\n'
                      f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
                      f'  |> filter(fn: (r) => r["_measurement"] == "{ALERT_M}")\n'
                      f'  |> filter(fn: (r) => r["_field"] == "active")\n'
                      f'  |> filter(fn: (r) => r["alert_type"] =~ /^sensor_freeze/)\n'
                      f'  |> aggregateWindow(every: 1s, fn: max, createEmpty: false)\n'
                      f'  |> keep(columns: ["_time", "_value", "alert_type"])'),
        }],
        "fieldConfig": {
            "defaults": {
                "color": {"mode": "thresholds"},
                "custom": {"lineWidth": 0, "fillOpacity": 80},
                "mappings": [
                    {"type": "value", "options": {
                        "0": {"text": "정상", "color": "green", "index": 0},
                        "1": {"text": "동결 감지", "color": "red", "index": 1}}},
                ],
                "thresholds": {"mode": "absolute", "steps": [
                    {"color": "green", "value": None},
                    {"color": "red", "value": 1},
                ]},
            },
            "overrides": [],
        },
        "options": {"showValue": "never", "rowHeight": 0.9,
                    "legend": {"displayMode": "list", "placement": "bottom",
                               "showLegend": True}},
    })

    return {
        "uid": "fc-forecast-anomaly",
        "title": "FC Forecast & Anomaly — 실측 vs 예측선",
        "description": ("실측선과 N초 후 예측선을 겹쳐 표시한다. 예측값은 미래 시각으로 "
                        "기록되므로 시간 범위가 now+10s 까지 열려 있어야 한다."),
        "tags": ["fc", "telemetry", "forecast", "anomaly"],
        "schemaVersion": 41,
        "version": 1,
        "editable": True,
        "graphTooltip": 1,               # 패널 간 커서 동기화
        "refresh": "1s",
        # ⚠ 반드시 미래까지 — 예측점이 now 이후에 있다
        "time": {"from": "now-5m", "to": "now+10s"},
        "timepicker": {
            "refresh_intervals": ["1s", "2s", "5s", "10s", "30s"],
            "nowDelay": "",
        },
        "timezone": "browser",
        "panels": panels,
        "annotations": {"list": [{
            "name": "안전 경보",
            "datasource": DS,
            "enable": True,
            "iconColor": "red",
            "target": {
                "query": (f'from(bucket: "{BUCKET}")\n'
                          f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
                          f'  |> filter(fn: (r) => r["_measurement"] == "{ALERT_M}")\n'
                          f'  |> filter(fn: (r) => r["_field"] == "active")\n'
                          f'  |> filter(fn: (r) => r["_value"] == 1)'),
            },
        }]},
    }


if __name__ == '__main__':
    out = os.path.join(ROOT, 'dashboards', 'fc_forecast.json')
    d = build()
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(d, f, ensure_ascii=False, indent=2)
    print(f"생성: dashboards/fc_forecast.json")
    print(f"  패널 {len([p for p in d['panels'] if p['type'] != 'row'])}개 "
          f"(+ row {len([p for p in d['panels'] if p['type'] == 'row'])}개)")
    print(f"  시간 범위: {d['time']['from']} ~ {d['time']['to']}   <- 미래까지 열림")
    print(f"  갱신: {d['refresh']}")
