#!/usr/bin/env python3
"""
tools/add_route_panels.py
Grafana 대시보드 JSON 에 "웨이포인트 경로 감시" row 를 주입한다.

원본은 수정하지 않고 새 파일로 출력한다. uid 를 유지하므로 Grafana 에서 임포트(덮어쓰기)하면
기존 대시보드가 그 자리에서 갱신된다.

사용:
    python3 tools/add_route_panels.py <입력.json> [출력.json] [--config config.json]

    python3 tools/add_route_panels.py dashboards/fc_telemetry_live_with_forecast.json \\
                                      dashboards/fc_telemetry_live_with_forecast_route.json

추가 내용 (기존 패널 아래 = 최대 y 아래)
  row  🧭 웨이포인트 경로 감시
  stat 6개   경로 이탈 · 경로 편차(현재) · 판정 상태 · 미션 수신 · 웨이포인트 수 · 현재 구간
  timeseries 경로 편차 [m] — 15 m(해제)·20 m(경보) 기준선
  geomap     계획 경로(fc_route_plan) vs 실제 궤적(fc_telemetry 위경도)
  state-timeline 경로 이탈 경보 이력 (fc_alerts, alert_type=route_deviation)

데이터 출처 (failsafe_v3 main.py 가 기록)
  fc_telemetry   : error_route_deviation, route_xtrack_m, route_gate, route_segment,
                   route_wp_count, route_mission_state, latitude, longitude
  fc_alerts      : alert_type=route_deviation, field active / value
  fc_route_plan  : tag wp(000~), kind(home|wp) · field lat, lon, wp_index(순서), wp_no(WP 번호 1~, 홈 0),
                   mission_id (경로가 바뀌면 즉시, 이후 10 s 마다 묶음으로 재기록)

■ 주의
  - route_xtrack_m 는 판정하지 않을 때(route_gate=0) 0 으로 기록된다. "경로 위(0 m)"와 구별하기 위해
    편차 그래프·현재 편차는 route_gate=1 인 시점만 쓴다.
  - Grafana 단위 "m" 는 분(minutes)이다. 미터는 "lengthm".
  - 기준값(20 m 등)은 config.json 의 route_monitor 에서 읽는다(--config 경로 지정 가능). 바꿨으면 재생성할 것.
  - 기존 패널 중 IMU |acc| 를 3.0(g 가정)과 비교하는 것은 29.42 m/s² 로 보정해 출력한다(실데이터가 m/s²).
  - 재실행하면 이 도구가 넣은 row·패널(아래 ROUTE_TITLES)을 지우고 새로 넣는다(중복 생성 안 함).
    Grafana 가 저장 시 임의 키를 버려도 식별되도록 **제목**으로 찾는다.
"""

import os
import sys
import json
import copy

BUCKET = "fc-data"
DRONE = "drone_001"
DS = {"type": "influxdb", "uid": "aey7zmx46hse8f"}
PLUGIN_VER = "12.1.1"
UNIT_METER = "suffix: m"      # lengthm 은 1 m 미만을 mm 로 바꿔 표시해 헷갈린다 → 항상 m
# 판정 기준 — main() 이 config.json 의 route_monitor 값으로 덮어쓴다(--config). 아래는 기본값.
THRESHOLD_M = 20.0          # route_monitor.threshold_m
CLEAR_M = 15.0              # route_monitor.clear_m
TRIGGER_S = 5.0             # route_monitor.trigger_s (v4 기본 5 s)
CLEAR_S = 2.0               # route_monitor.clear_s

ROW_PREFIX = "🧭 웨이포인트 경로 감시"
T_DEV = "🧭 경로 이탈"
T_XT = "📏 경로 편차 (현재)"
T_GATE = "⏱ 판정 상태"
T_MISSION = "📥 미션 수신"
T_WPN = "📍 웨이포인트 수"
T_SEG = "➡️ 현재 구간"
T_NWP = "🎯 다음 WP"
T_NWD = "📐 다음 WP 거리"
XTS_PREFIX = "경로 편차 [m]"
T_MAP = "계획 경로 vs 실제 궤적"
T_HIST = "경로 이탈 경보 이력"
OLD_TITLES = {"경로 이탈 경보 이력 (fc_alerts)"}       # 이전 생성본 제목 (재실행 시 교체용)
ROUTE_TITLES = {T_DEV, T_XT, T_GATE, T_MISSION, T_WPN, T_SEG, T_NWP, T_NWD, T_MAP, T_HIST} | OLD_TITLES


def is_route_panel(p) -> bool:
    """이 도구가 넣은 패널인가 — 제목으로 판별(Grafana 가 저장 시 임의 키를 버려도 동작)."""
    t = p.get('title') or ''
    return t in ROUTE_TITLES or t.startswith(ROW_PREFIX) or t.startswith(XTS_PREFIX)


# ── Flux ─────────────────────────────────────────────────────────
def _base(meas, rng="range(start: v.timeRangeStart, stop: v.timeRangeStop)"):
    return (f'from(bucket: "{BUCKET}")\n'
            f'  |> {rng}\n'
            f'  |> filter(fn: (r) => r["_measurement"] == "{meas}")\n'
            f'  |> filter(fn: (r) => r["drone_id"] == "{DRONE}")\n')


def q_last(field):
    """stat 용 최신값 (기존 stat 패널과 같은 -10s 창)."""
    return (_base("fc_telemetry", "range(start: -10s)")
            + f'  |> filter(fn: (r) => r["_field"] == "{field}")\n'
            + '  |> last()')


def q_xtrack_now():
    """판정 중(route_gate=1)일 때의 최신 편차. 판정 안 하면 결과 없음 → noValue 표시."""
    return (_base("fc_telemetry", "range(start: -10s)")
            + '  |> filter(fn: (r) => r["_field"] == "route_xtrack_m" or r["_field"] == "route_gate")\n'
            + '  |> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")\n'
            + '  |> filter(fn: (r) => exists r.route_gate and exists r.route_xtrack_m and r.route_gate == 1.0)\n'
            + '  |> group()\n'
            + '  |> sort(columns: ["_time"])\n'
            + '  |> last(column: "route_xtrack_m")\n'
            + '  |> map(fn: (r) => ({_time: r._time, _value: r.route_xtrack_m}))')


def q_xtrack_series():
    """편차 시계열 — 판정 중인 구간만. 같은 시각 두 필드를 pivot 으로 맞춘다."""
    return (_base("fc_telemetry")
            + '  |> filter(fn: (r) => r["_field"] == "route_xtrack_m" or r["_field"] == "route_gate")\n'
            + '  |> aggregateWindow(every: 500ms, fn: max, createEmpty: false)\n'
            + '  |> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")\n'
            + '  |> filter(fn: (r) => exists r.route_gate and exists r.route_xtrack_m and r.route_gate == 1.0)\n'
            + '  |> group()\n'
            + '  |> sort(columns: ["_time"])\n'
            + '  |> map(fn: (r) => ({_time: r._time, _value: r.route_xtrack_m}))')


def q_track():
    """실제 궤적 — 기존 지도 패널과 같은 방식(1 s 간격)."""
    return (_base("fc_telemetry")
            + '  |> filter(fn: (r) => r["_field"] == "latitude" or r["_field"] == "longitude")\n'
            + '  |> aggregateWindow(every: 1s, fn: last, createEmpty: false)\n'
            + '  |> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")\n'
            + '  |> filter(fn: (r) => exists r.latitude and exists r.longitude)\n'
            + '  |> filter(fn: (r) => r.latitude != 0.0 and r.longitude != 0.0)\n'
            + '  |> group()\n'
            + '  |> sort(columns: ["_time"])\n'
            + '  |> map(fn: (r) => ({_time: r._time, latitude: r.latitude, longitude: r.longitude}))')


def q_plan():
    """계획 경로 — **가장 최근 기록 묶음**만 쓴다(대시보드 시간 범위와 무관, 최근 1분).

    Jetson 은 경로가 바뀌면 즉시, 이후 10 s 마다 경로 전체를 한 묶음으로 다시 쓴다.
    한 묶음의 점들은 time 이 base, base+1ns, base+2ns … 이므로
      ① 최근 1분 중 가장 늦은 time(t_last) 을 구하고
      ② t_last − 1 ms 이후의 점만 남기면 마지막 묶음만 남는다(이전 미션·홈 설정 전 기록 제외).
    시간 정렬 = 경로 순서. 이름: 홈 = H, 웨이포인트 = WP{wp_no} (항상 WP1 부터 — 홈 유무와 무관).
    """
    return ('import "date"\n'
            + 'plan = ' + _base("fc_route_plan", "range(start: -1m)")
            + '  |> filter(fn: (r) => r["_field"] == "lat" or r["_field"] == "lon" or r["_field"] == "wp_no")\n'
            + '  |> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")\n'
            + '  |> group()\n'
            + 't_last = (plan |> max(column: "_time") |> findRecord(fn: (key) => true, idx: 0))._time\n'
            + 'plan\n'
            + '  |> filter(fn: (r) => r._time >= date.sub(d: 1ms, from: t_last))\n'
            + '  |> sort(columns: ["_time"])\n'
            + '  |> map(fn: (r) => ({_time: r._time, latitude: r.lat, longitude: r.lon,\n'
            + '                      name: if r.kind == "home" then "H" else "WP" + string(v: int(v: r.wp_no))}))')


def q_hist():
    """경보 상태 이력 — fc_telemetry 의 error_route_deviation(10 Hz 연속 기록)을 쓴다.

    fc_alerts 는 발생·해제 순간에만 기록되므로, 조회 시작 전에 시작돼 이어지는 경보는
    시간 범위 안에 레코드가 없어 빈칸이 된다(codex 검토 지적). 연속 필드는 그런 문제가 없다.
    """
    return (_base("fc_telemetry")
            + '  |> filter(fn: (r) => r["_field"] == "error_route_deviation")\n'
            + '  |> aggregateWindow(every: 1s, fn: max, createEmpty: false)')


# ── 패널 ─────────────────────────────────────────────────────────
def _stat(pid, title, desc, x, y, query, mappings, steps, unit="none", no_value=None,
          decimals=None):
    defaults = {
        "color": {"mode": "thresholds"},
        "mappings": mappings,
        "thresholds": {"mode": "absolute", "steps": steps},
        "unit": unit,
    }
    if no_value is not None:
        defaults["noValue"] = no_value
    if decimals is not None:
        defaults["decimals"] = decimals
    return {
        "id": pid, "type": "stat", "title": title, "description": desc,
        "datasource": DS, "pluginVersion": PLUGIN_VER,
        "gridPos": {"h": 5, "w": 3, "x": x, "y": y},
        "targets": [{"refId": "A", "datasource": DS, "query": query}],
        "fieldConfig": {"defaults": defaults, "overrides": []},
        "options": {
            "colorMode": "background", "graphMode": "none", "justifyMode": "center",
            "orientation": "auto", "textMode": "value", "wideLayout": True,
            "showPercentChange": False,
            "reduceOptions": {"calcs": ["lastNotNull"], "fields": "", "values": False},
        },
    }


def _vm(pairs):
    """{값: (텍스트, 색)} → value mapping 1개."""
    return [{"type": "value", "options": {
        str(k): {"text": t, "color": c, "index": i} for i, (k, (t, c)) in enumerate(pairs.items())}}]


def build_panels(start_id, y0):
    ids = iter(range(start_id, start_id + 100))
    P = []
    P.append({"id": next(ids), "type": "row", "collapsed": False,
              "title": f"{ROW_PREFIX} (이탈 {THRESHOLD_M:g} m · {TRIGGER_S:g} s)",
              "panels": [], "gridPos": {"h": 1, "w": 24, "x": 0, "y": y0}})
    y = y0 + 1

    P.append(_stat(next(ids), T_DEV,
                   f"경로(홈→WP1→…→WPn)에서 {THRESHOLD_M:g} m 초과가 {TRIGGER_S:g} s 지속되면 1, "
                   f"{CLEAR_M:g} m 미만이 {CLEAR_S:g} s 지속되면 0. field=error_route_deviation. "
                   "FC 회신은 기본 차단(route_monitor.send_to_fc=false).",
                   0, y, q_last("error_route_deviation"),
                   _vm({0: ("✅ 경로 정상", "green"), 1: ("🚨 경로 이탈", "red")}),
                   [{"color": "green", "value": None}, {"color": "red", "value": 1}]))
    P.append(_stat(next(ids), T_XT,
                   "판정 중(route_gate=1)일 때 현재 위치 ~ 경로 최단거리. 판정하지 않을 때는 '판정 안 함'.",
                   3, y, q_xtrack_now(), [],
                   [{"color": "green", "value": None}, {"color": "yellow", "value": CLEAR_M},
                    {"color": "red", "value": THRESHOLD_M}],
                   unit=UNIT_METER, no_value="판정 안 함", decimals=1))
    P[-1]["fieldConfig"]["defaults"]["displayName"] = "경로 편차"
    P.append(_stat(next(ids), T_GATE,
                   "1 = 판정 중. 0 = 판정 안 함(경로 없음 · 디스암 · 위성<6 · 비행모드가 Auto(1)가 아님 · "
                   "미션 진입 직후 2 s · GPS 수신 중단). field=route_gate",
                   6, y, q_last("route_gate"),
                   _vm({0: ("대기", "text"), 1: ("판정 중", "blue")}),
                   [{"color": "text", "value": None}, {"color": "blue", "value": 1}]))
    P.append(_stat(next(ids), T_MISSION,
                   "0 미수신 · 1 수신 중(누락 대기) · 2 경로 준비됨 · 3 수신 오류(CRC·충돌 — 이전 경로로도 판정 안 함). "
                   "field=route_mission_state",
                   9, y, q_last("route_mission_state"),
                   _vm({0: ("미수신", "text"), 1: ("수신 중", "yellow"),
                        2: ("준비됨", "green"), 3: ("수신 오류", "red")}),
                   [{"color": "text", "value": None}, {"color": "yellow", "value": 1},
                    {"color": "green", "value": 2}, {"color": "red", "value": 3}]))
    P.append(_stat(next(ids), T_WPN,
                   "FC 0x18 또는 mission.json 으로 받은 웨이포인트 수(홈 제외). field=route_wp_count",
                   12, y, q_last("route_wp_count"),
                   _vm({0: ("없음", "text")}),
                   [{"color": "text", "value": None}, {"color": "green", "value": 1}], decimals=0))
    P.append(_stat(next(ids), T_SEG,
                   "progress 모드의 현재 구간 번호. 0 = 홈→WP1, 1 = WP1→WP2 … -1 = 판정 안 함. field=route_segment",
                   15, y, q_last("route_segment"),
                   _vm({-1: ("-", "text")}),
                   [{"color": "text", "value": None}, {"color": "blue", "value": 0}], decimals=0))
    P.append(_stat(next(ids), T_NWP,
                   "지금 향하는 웨이포인트 번호(홈 제외 1 부터). 0 = 판정 안 함. field=route_next_wp_no",
                   18, y, q_last("route_next_wp_no"), _vm({0: ("-", "text")}),
                   [{"color": "text", "value": None}, {"color": "blue", "value": 1}], decimals=0))
    P[-1]["fieldConfig"]["defaults"]["mappings"][0]["options"]["0"]["text"] = "-"
    P.append(_stat(next(ids), T_NWD,
                   "현재 위치 → 다음 웨이포인트 수평거리. 웨이포인트에 가까워지면 줄어든다. field=route_next_wp_m",
                   21, y, q_last("route_next_wp_m"), [],
                   [{"color": "blue", "value": None}], unit=UNIT_METER, decimals=1))
    y += 5

    # 편차 시계열
    P.append({
        "id": next(ids), "type": "timeseries",
        "title": f"{XTS_PREFIX} — {CLEAR_M:g} m 해제 · {THRESHOLD_M:g} m 경보",
        "description": ("판정 중인 구간만 그린다(route_gate=1). 노랑 = 해제 기준 "
                        f"{CLEAR_M:g} m, 빨강 = 경보 기준 {THRESHOLD_M:g} m ({TRIGGER_S:g} s 지속 시 경보)."),
        "datasource": DS, "pluginVersion": PLUGIN_VER,
        "gridPos": {"h": 10, "w": 12, "x": 0, "y": y},
        "targets": [{"refId": "A", "datasource": DS, "query": q_xtrack_series()}],
        "fieldConfig": {
            "defaults": {
                "color": {"mode": "fixed", "fixedColor": "text"},
                "custom": {
                    "drawStyle": "line", "lineWidth": 2, "fillOpacity": 0,
                    "showPoints": "never", "spanNulls": 2000, "lineInterpolation": "linear",
                    "axisSoftMin": 0, "axisSoftMax": THRESHOLD_M * 1.5,
                    "thresholdsStyle": {"mode": "line+area"},
                    "hideFrom": {"legend": False, "tooltip": False, "viz": False},
                },
                "thresholds": {"mode": "absolute", "steps": [
                    {"color": "transparent", "value": None},
                    {"color": "#FADE2A33", "value": CLEAR_M},
                    {"color": "#F2495C55", "value": THRESHOLD_M}]},
                "unit": UNIT_METER, "decimals": 1, "min": 0,
                "displayName": "경로 편차",
            },
            "overrides": [],
        },
        "options": {
            "legend": {"calcs": ["lastNotNull", "max"], "displayMode": "list",
                       "placement": "bottom", "showLegend": True},
            "tooltip": {"mode": "single", "sort": "none"},
        },
    })

    # 지도
    P.append({
        "id": next(ids), "type": "geomap", "title": T_MAP,
        "description": ("파랑 선·점 = 계획 경로(H = 홈, WP0~ = 웨이포인트, fc_route_plan). "
                        "주황 = 실제 궤적(fc_telemetry 위경도, 1 s 간격). 계획 경로는 Jetson 이 10 s 마다 재기록한다."),
        "datasource": DS, "pluginVersion": PLUGIN_VER,
        "gridPos": {"h": 10, "w": 12, "x": 12, "y": y},
        "targets": [
            {"refId": "A", "datasource": DS, "query": q_track()},
            {"refId": "B", "datasource": DS, "query": q_plan()},
        ],
        "fieldConfig": {
            "defaults": {
                "color": {"mode": "thresholds"},
                "custom": {"hideFrom": {"legend": False, "tooltip": False, "viz": False}},
                "mappings": [],
                "thresholds": {"mode": "absolute", "steps": [{"color": "green", "value": None}]},
            },
            "overrides": [],
        },
        "options": {
            # 기본(CARTO) 지도는 API 키 없이 "API KEY REQUIRED" 워터마크가 뜬다 → OpenStreetMap
            "basemap": {"config": {}, "name": "OpenStreetMap", "type": "osm-standard"},
            "controls": {"mouseWheelZoom": True, "showAttribution": True, "showDebug": False,
                         "showMeasure": True, "showScale": True, "showZoom": True},
            "layers": [
                {
                    "type": "route", "name": "계획 경로 (선)",
                    "filterData": {"id": "byRefId", "options": "B"},
                    "location": {"mode": "coords", "latitude": "latitude", "longitude": "longitude"},
                    "config": {"arrow": 1, "style": {
                        "color": {"fixed": "blue"}, "lineWidth": 3, "opacity": 0.9,
                        "size": {"fixed": 3, "min": 2, "max": 15}}},
                    "opacity": 0.9, "tooltip": False,
                },
                {
                    "type": "markers", "name": "웨이포인트",
                    "filterData": {"id": "byRefId", "options": "B"},
                    "location": {"mode": "coords", "latitude": "latitude", "longitude": "longitude"},
                    "config": {"showLegend": False, "style": {
                        "color": {"fixed": "blue"}, "opacity": 0.9,
                        "size": {"fixed": 8, "min": 2, "max": 15},
                        "symbol": {"fixed": "img/icons/marker/circle.svg", "mode": "fixed"},
                        "text": {"field": "name", "fixed": "", "mode": "field"},
                        "textConfig": {"fontSize": 12, "offsetX": 0, "offsetY": -14,
                                       "textAlign": "center", "textBaseline": "middle"}}},
                    "opacity": 1, "tooltip": True,
                },
                {
                    "type": "route", "name": "실제 궤적",
                    "filterData": {"id": "byRefId", "options": "A"},
                    "location": {"mode": "coords", "latitude": "latitude", "longitude": "longitude"},
                    "config": {"arrow": 0, "style": {
                        "color": {"fixed": "orange"}, "lineWidth": 2, "opacity": 0.9,
                        "size": {"fixed": 2, "min": 2, "max": 15}}},
                    "opacity": 0.9, "tooltip": True,
                },
            ],
            "tooltip": {"mode": "details"},
            "view": {"allLayers": True, "id": "fit", "lat": 0, "lon": 0, "zoom": 17},
        },
    })
    y += 10

    # 경보 이력
    P.append({
        "id": next(ids), "type": "state-timeline", "title": T_HIST,
        "description": ("경로 이탈 경보 상태 이력 (fc_telemetry.error_route_deviation, 1 s 최대값). "
                        "발생·해제 이벤트 원본은 fc_alerts(alert_type=route_deviation)에 있다."),
        "datasource": DS, "pluginVersion": PLUGIN_VER,
        "gridPos": {"h": 5, "w": 24, "x": 0, "y": y},
        "targets": [{"refId": "A", "datasource": DS, "query": q_hist()}],
        "fieldConfig": {
            "defaults": {
                "color": {"mode": "thresholds"},
                "custom": {"fillOpacity": 80, "lineWidth": 0, "insertNulls": False, "spanNulls": False,
                           "hideFrom": {"legend": False, "tooltip": False, "viz": False}},
                "mappings": _vm({0: ("정상", "green"), 1: ("경로 이탈", "red")}),
                "displayName": "경로 이탈",
                "thresholds": {"mode": "absolute", "steps": [
                    {"color": "green", "value": None}, {"color": "red", "value": 1}]},
            },
            "overrides": [],
        },
        "options": {
            "alignValue": "left", "mergeValues": True, "rowHeight": 0.9, "showValue": "never",
            "legend": {"displayMode": "list", "placement": "bottom", "showLegend": True},
            "tooltip": {"mode": "single", "sort": "none"},
        },
    })
    return P


# ── 주입 ─────────────────────────────────────────────────────────
def collect_ids(panels):
    out = []
    for p in panels:
        if isinstance(p.get('id'), int):
            out.append(p['id'])
        out += collect_ids(p.get('panels') or [])
    return out


def bottom_y(panels):
    b = 0
    for p in panels:
        g = p.get('gridPos') or {}
        b = max(b, int(g.get('y', 0)) + int(g.get('h', 0)))
        for c in p.get('panels') or []:
            g2 = c.get('gridPos') or {}
            b = max(b, int(g2.get('y', 0)) + int(g2.get('h', 0)))
    return b


def inject(dash):
    d = copy.deepcopy(dash)
    panels = d.get('panels', [])
    removed = [p for p in panels if is_route_panel(p)]
    panels = [p for p in panels if not is_route_panel(p)]
    imu_fixed = fix_imu_threshold(panels)
    start_id = max(collect_ids(panels) + [0]) + 1
    y0 = bottom_y(panels)
    new = build_panels(start_id, y0)
    d['panels'] = panels + new
    # graphTooltip 은 원본 값을 유지한다(명시적 0 도 보존)
    tags = d.get('tags') or []
    if 'route-monitor' not in tags:
        d['tags'] = tags + ['route-monitor']
    return d, {'removed': len(removed), 'added': len(new), 'start_id': start_id, 'y0': y0,
               'imu_fixed': imu_fixed}


# ── 기존 대시보드의 알려진 오류 보정 ─────────────────────────────
ACC_G = 9.80665
IMU_LIMIT_MS2 = round(3.0 * ACC_G, 2)        # 29.42 — config/error_config.py IMU_ERROR 와 동일


def fix_imu_threshold(panels):
    """IMU |acc| 를 3.0(g 가정)과 비교하는 패널을 m/s² 기준(29.42)으로 고친다.

    실기·HILS 가속도는 m/s² 다(정지 |acc| = 9.82). 3.0 과 비교하면 정지 상태에서도 항상
    이상으로 표시된다. 판정 코드(error_config.py)는 이미 29.42 m/s² 로 보정되어 있다.
    """
    fixed = []
    pat = "r.acc_z * r.acc_z) > 3.0"
    for p in panels:
        changed = False
        for t in p.get('targets') or []:
            q = t.get('query') or ''
            if pat in q:
                t['query'] = q.replace(pat, f"r.acc_z * r.acc_z) > {IMU_LIMIT_MS2}")
                changed = True
        desc = p.get('description') or ''
        fc = (p.get('fieldConfig') or {}).get('defaults') or {}
        if 'IMU |acc| (g)' in (p.get('title') or ''):          # 크기 표시 stat
            p['title'] = p['title'].replace('(g)', '(m/s²)')
            fc['unit'] = 'accMS2'
            fc['displayName'] = 'IMU |acc| (m/s²)'
            fc['thresholds'] = {"mode": "absolute", "steps": [
                {"color": "green", "value": None},
                {"color": "orange", "value": round(2.5 * ACC_G, 2)},
                {"color": "red", "value": IMU_LIMIT_MS2}]}
            p['description'] = (f"IMU 가속도 크기 sqrt(ax²+ay²+az²) [m/s²]. 정지 시 약 9.8. "
                                f"{IMU_LIMIT_MS2} m/s²(3 g) 초과 시 빨강.")
            changed = True
        elif changed and '3.0g' in desc:
            p['description'] = desc.replace('> 3.0g', f'> {IMU_LIMIT_MS2} m/s² (3 g)')
        if changed:
            fixed.append(p.get('title'))
    return fixed


def load_thresholds(config_path):
    global THRESHOLD_M, CLEAR_M, TRIGGER_S, CLEAR_S
    if not config_path or not os.path.exists(config_path):
        return False
    with open(config_path, encoding='utf-8') as f:
        rm = (json.load(f).get('route_monitor') or {})
    THRESHOLD_M = float(rm.get('threshold_m', THRESHOLD_M))
    CLEAR_M = min(float(rm.get('clear_m', CLEAR_M)), THRESHOLD_M)
    TRIGGER_S = float(rm.get('trigger_s', TRIGGER_S))
    CLEAR_S = float(rm.get('clear_s', CLEAR_S))
    return True


def main():
    args = [a for a in sys.argv[1:]]
    cfg = None
    if '--config' in args:
        i = args.index('--config')
        cfg = args[i + 1]
        del args[i:i + 2]
    if not args:
        sys.exit(__doc__)
    src = args[0]
    dst = args[1] if len(args) > 1 else os.path.splitext(src)[0] + '_route.json'
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    cfg = cfg or os.path.join(root, 'config.json')
    used = load_thresholds(cfg)
    print(f"기준값: 이탈 {THRESHOLD_M:g} m/{TRIGGER_S:g} s · 해제 {CLEAR_M:g} m/{CLEAR_S:g} s "
          f"({'config: ' + cfg if used else '기본값 (config.json 없음)'})")
    with open(src, encoding='utf-8') as f:
        dash = json.load(f)
    out, info = inject(dash)
    with open(dst, 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
        f.write('\n')
    ids = collect_ids(out['panels'])
    print(f"입력 : {src}  (uid={dash.get('uid')}, 패널 {len(dash.get('panels', []))}개)")
    print(f"출력 : {dst}  (패널 {len(out['panels'])}개 · 추가 {info['added']} · 교체 {info['removed']})")
    print(f"       신규 id {info['start_id']}~{max(ids)} · y {info['y0']} 부터 · "
          f"id 중복 {'없음' if len(ids) == len(set(ids)) else '있음!'}")
    if info['imu_fixed']:
        print(f"       기존 패널 IMU 임계 3.0(g) → {IMU_LIMIT_MS2} m/s² 보정: {info['imu_fixed']}")


if __name__ == '__main__':
    main()
