#!/usr/bin/env python3
"""
tools/add_forecast_panels.py
운영 중인 Grafana 대시보드 JSON 에 예측선 + 센서동결 패널을 주입한다.

원본을 수정하지 않고 새 파일로 출력한다. uid 를 유지하므로 Grafana 에서
임포트하면 기존 대시보드가 그 자리에서 갱신된다(version 이 올라간다).

사용:
    python3 tools/add_forecast_panels.py <입력.json> [출력.json]

    # 예: 운영 대시보드를 내려받아 저장한 뒤
    python3 tools/add_forecast_panels.py dashboards/fc_live.json

기존 패널·레이아웃·쿼리를 건드리지 않는다. 하는 일은 두 가지뿐이다.

  ① 맨 아래(기존 최대 y 아래)에 row 1개 + 패널 5개 추가
  ② time.to 를 "now+10s" 로 변경          <- 없으면 예측선이 안 보인다

■ 예측 패널만 쿼리 스타일이 다른 이유

  기존 패널들은 range(start: -2m) 을 쓴다. Flux 에서 stop 을 생략하면
  암묵적으로 now 이므로, **미래 시각에 기록된 예측값이 쿼리에서 걸러진다.**
  예측 패널은 range(start: v.timeRangeStart, stop: v.timeRangeStop) 을 써서
  대시보드 시간 범위(now+10s)를 그대로 따라야 한다.

■ 멱등성

  이미 주입된 대시보드에 다시 실행하면 기존 예측 패널을 교체한다(중복 생성 안 함).
  MARKER 태그로 식별한다.
"""

import os
import sys
import json
import copy

MARKER = "__forecast_panel__"          # 재실행 시 식별용
BUCKET = "fc-data"
DRONE = "drone_001"
MEAS_ACTUAL = "fc_telemetry"
MEAS_FORECAST = "fc_forecast"
MEAS_EVAL = "fc_forecast_eval"
MEAS_ALERT = "fc_alerts"
HORIZON = 2.0

# ⚠ Grafana 단위 ID 주의
#   "m"       = 분(minutes)  ← 미터가 아니다. 쓰면 y축이 시간으로 표시된다.
#   "lengthm" = 미터
#   "degree"  = 도(°)
#   "none"    = 단위 없음
# 기존 대시보드의 시계열 패널들은 단위를 아예 지정하지 않아 이 문제가 없었다.
UNIT_METER = "lengthm"
PLUGIN_VER = "12.1.1"


def ds():
    return {"type": "influxdb", "uid": "aey7zmx46hse8f"}


# ── 쿼리 ──────────────────────────────────────────────────────────
def q_actual(field, every="500ms"):
    """실측 — 예측과 같은 시간축을 써야 겹쳐 보인다."""
    return (f'from(bucket: "{BUCKET}")\n'
            f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{MEAS_ACTUAL}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n'
            f'  |> filter(fn: (r) => r["_field"] == "{field}")\n'
            f'  |> aggregateWindow(every: {every}, fn: last, createEmpty: false)')


def q_forecast(field, every="500ms"):
    """예측 — stop 을 v.timeRangeStop 으로 두어야 미래 점이 포함된다."""
    return (f'from(bucket: "{BUCKET}")\n'
            f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{MEAS_FORECAST}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n'
            f'  |> filter(fn: (r) => r["_field"] == "pred_{field}")\n'
            f'  |> aggregateWindow(every: {every}, fn: last, createEmpty: false)')


def q_resid():
    fields = ("gps_north_dist", "gps_east_dist", "altitude", "pitch")
    pat = "|".join(f"resid_{f}_smooth" for f in fields)
    return (f'from(bucket: "{BUCKET}")\n'
            f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{MEAS_EVAL}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n'
            f'  |> filter(fn: (r) => r["_field"] =~ /^({pat})$/)\n'
            f'  |> aggregateWindow(every: 1s, fn: max, createEmpty: false)')


def q_freeze():
    return (f'from(bucket: "{BUCKET}")\n'
            f'  |> range(start: v.timeRangeStart, stop: v.timeRangeStop)\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{MEAS_ALERT}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n'
            f'  |> filter(fn: (r) => r["_field"] == "active")\n'
            f'  |> filter(fn: (r) => r["alert_type"] =~ /^sensor_freeze/)\n'
            f'  |> aggregateWindow(every: 1s, fn: max, createEmpty: false)')


# ── 패널 조각 ─────────────────────────────────────────────────────
TS_CUSTOM = {
    "axisBorderShow": False, "axisCenteredZero": False, "axisColorMode": "text",
    "axisLabel": "", "axisPlacement": "auto", "barAlignment": 0,
    "barWidthFactor": 0.6, "drawStyle": "line", "fillOpacity": 0,
    "gradientMode": "none",
    "hideFrom": {"legend": False, "tooltip": False, "viz": False},
    "insertNulls": False, "lineInterpolation": "linear", "lineWidth": 2,
    "pointSize": 5, "scaleDistribution": {"type": "linear"},
    "showPoints": "never", "spanNulls": True,
    "stacking": {"group": "A", "mode": "none"},
    "thresholdsStyle": {"mode": "off"},
}
THRESH = {"mode": "absolute", "steps": [{"color": "green", "value": 0}]}


def pred_override(field):
    """예측 계열만 주황 점선으로."""
    return {
        "matcher": {"id": "byName", "options": f"pred_{field}"},
        "properties": [
            {"id": "custom.lineStyle", "value": {"fill": "dash", "dash": [10, 6]}},
            {"id": "custom.lineWidth", "value": 2},
            {"id": "color", "value": {"mode": "fixed", "fixedColor": "orange"}},
            {"id": "displayName", "value": f"예측 (+{HORIZON:g}s)"},
        ],
    }


def actual_override(field):
    return {
        "matcher": {"id": "byName", "options": field},
        "properties": [
            {"id": "color", "value": {"mode": "fixed", "fixedColor": "text"}},
            {"id": "displayName", "value": "실측"},
        ],
    }


def ts_panel(pid, title, desc, x, y, w, h, targets, unit, overrides):
    return {
        "id": pid, "type": "timeseries", "title": title, "description": desc,
        MARKER: True,
        "datasource": ds(), "pluginVersion": PLUGIN_VER,
        "gridPos": {"h": h, "w": w, "x": x, "y": y},
        "targets": targets,
        "fieldConfig": {
            "defaults": {
                "color": {"mode": "palette-classic"},
                "custom": copy.deepcopy(TS_CUSTOM),
                "mappings": [], "thresholds": copy.deepcopy(THRESH),
                "unit": unit,
            },
            "overrides": overrides,
        },
        "options": {
            "legend": {"calcs": ["lastNotNull"], "displayMode": "list",
                       "placement": "bottom", "showLegend": True},
            "tooltip": {"hideZeros": False, "mode": "multi", "sort": "none"},
        },
    }


def build_panels(start_id, start_y):
    pid = start_id
    y = start_y
    out = []

    def nid():
        nonlocal pid
        pid += 1
        return pid - 1

    # ── row 헤더
    out.append({
        "id": nid(), "type": "row", "title": f"🔮 예측선 (실측 vs {HORIZON:g}초 후)",
        MARKER: True, "collapsed": False, "panels": [],
        "gridPos": {"h": 1, "w": 24, "x": 0, "y": y},
    })
    y += 1

    # ── 실측 vs 예측 3개
    specs = [
        ("위치 북(N) — 실측 vs 예측", "gps_north_dist", "lengthm", 0, 12,
         "2초 예측 오차 실측 0.48m(검증비행). 두 선이 벌어지면 이상 신호. "
         "예측선은 미션 구간에서만 그려진다."),
        ("위치 동(E) — 실측 vs 예측", "gps_east_dist", "lengthm", 12, 12,
         "2초 예측 오차 실측 0.15m."),
        ("고도 — 실측 vs 예측", "altitude", "lengthm", 0, 12,
         "NED 기준이므로 음수가 상승. 2초 예측 오차 실측 0.11m."),
    ]
    for i, (title, fld, unit, x, w, desc) in enumerate(specs):
        out.append(ts_panel(
            nid(), title, desc, x, y, w, 8,
            [{"refId": "A", "query": q_actual(fld)},
             {"refId": "B", "hide": False, "query": q_forecast(fld)}],
            unit, [pred_override(fld), actual_override(fld)]))
        if i == 1:
            y += 8            # 두 개 나란히 배치한 뒤 다음 줄로

    # ── 잔차 (고도 패널 옆)
    out.append(ts_panel(
        nid(), "예측 잔차 |실측 − 예측| (평활 0.3s)",
        "사람이 보는 참고 지표. 자동 경보는 걸지 않는다 — 잔차 임계 경보는 "
        "격자탐색으로 검증했으나 실패했다(오탐 0 설정에서 검출 1/13). "
        "경보는 룰 모니터가 담당한다.",
        12, y, 12, 8,
        [{"refId": "A", "query": q_resid()}], "none", []))
    y += 8

    # ── 센서 동결 타임라인
    out.append({
        "id": nid(), "type": "state-timeline", MARKER: True,
        "title": "센서 동결 경보 (R5) — GPS / IMU",
        "description": ("HILS 실측: GPS 상실 검출 0.00초(기존 FC 1.00초), "
                        "센서 동결 0.19초(기존 FC 0.34초), 정상비행 오탐 0/6. "
                        "measurement=fc_alerts, alert_type=sensor_freeze_*"),
        "datasource": ds(), "pluginVersion": PLUGIN_VER,
        "gridPos": {"h": 6, "w": 24, "x": 0, "y": y},
        "targets": [{"refId": "A", "query": q_freeze()}],
        "fieldConfig": {
            "defaults": {
                "color": {"mode": "thresholds"},
                "custom": {"fillOpacity": 80, "lineWidth": 0,
                           "hideFrom": {"legend": False, "tooltip": False, "viz": False},
                           "insertNulls": False, "spanNulls": False},
                "mappings": [{"type": "value", "options": {
                    "0": {"color": "green", "index": 0, "text": "정상"},
                    "1": {"color": "red", "index": 1, "text": "동결 감지"}}}],
                "thresholds": {"mode": "absolute", "steps": [
                    {"color": "green", "value": 0},
                    {"color": "red", "value": 1}]},
            },
            "overrides": [],
        },
        "options": {
            "alignValue": "left", "mergeValues": True, "rowHeight": 0.9,
            "showValue": "never",
            "legend": {"displayMode": "list", "placement": "bottom",
                       "showLegend": True},
            "tooltip": {"hideZeros": False, "mode": "single", "sort": "none"},
        },
    })
    return out


# ── 주입 ──────────────────────────────────────────────────────────
def collect_ids(panels):
    ids = []
    for p in panels:
        if isinstance(p.get('id'), int):
            ids.append(p['id'])
        ids.extend(collect_ids(p.get('panels', []) or []))
    return ids
