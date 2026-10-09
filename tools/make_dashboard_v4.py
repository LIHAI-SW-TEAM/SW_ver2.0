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


def ts_panel(pid, title, desc, x, y, w, h, targets, unit, overrides=(), thresholds=None, tstyle="off",
             max_points=800):
    custom = dict(TS); custom["thresholdsStyle"] = {"mode": tstyle}
    return {"id": pid, "type": "timeseries", "title": title, "description": desc,
            "datasource": DS, "pluginVersion": PV, "maxDataPoints": max_points,
            "gridPos": {"h": h, "w": w, "x": x, "y": y},
            "targets": [dict(t, datasource=DS) for t in targets],
            "fieldConfig": {"defaults": {"color": {"mode": "palette-classic"}, "custom": custom,
                                         "unit": unit, "thresholds": thresholds or
                                         {"mode": "absolute", "steps": [{"color": "green", "value": None}]}},
                            "overrides": list(overrides)},
            "options": {"legend": {"calcs": ["lastNotNull"], "displayMode": "list", "placement": "bottom",
                                   "showLegend": True},
                        "tooltip": {"mode": "multi", "sort": "none"}}}


def forecast_panel(pid, title, tgt, unit, x, y):
    """실측(흰 실선) · 1 s 예측(하늘 점선) · 2 s 예측(주황 점선) + 2 s 95 % 구간 띠."""
    disp = {"gps_north_dist": "위치 N", "gps_east_dist": "위치 E", "altitude": "고도(NED)", "pitch": "피치"}[tgt]
    targets = [{"refId": "A", "query": q_fields('fc_telemetry', [tgt])},
               {"refId": "B", "query": q_pred(tgt, "1.0", False)},
               {"refId": "C", "query": q_pred(tgt, "2.0", True)}]
    hi, lo = f'pred_{tgt}_hi_2_0s', f'pred_{tgt}_lo_2_0s'
    ovs = [ov(tgt, [{"id": "displayName", "value": f"{disp} 실측"},
                    {"id": "color", "value": {"mode": "fixed", "fixedColor": "text"}}]),
           ov(f'pred_{tgt}_1_0s', [{"id": "displayName", "value": "예측 +1 s"},
                                    {"id": "color", "value": {"mode": "fixed", "fixedColor": "light-blue"}},
                                    {"id": "custom.lineStyle", "value": {"fill": "dash", "dash": [4, 4]}}]),
           ov(f'pred_{tgt}_2_0s', [{"id": "displayName", "value": "예측 +2 s"},
                                    {"id": "color", "value": {"mode": "fixed", "fixedColor": "orange"}},
                                    {"id": "custom.lineStyle", "value": {"fill": "dash", "dash": [10, 6]}}]),
           ov(hi, [{"id": "displayName", "value": "+2 s 95% 상한"}, {"id": "custom.lineWidth", "value": 0},
                   {"id": "color", "value": {"mode": "fixed", "fixedColor": "orange"}},
                   {"id": "custom.fillBelowTo", "value": lo}, {"id": "custom.fillOpacity", "value": 18},
                   {"id": "custom.hideFrom", "value": {"legend": True, "tooltip": False, "viz": False}}]),
           ov(lo, [{"id": "displayName", "value": "+2 s 95% 하한"}, {"id": "custom.lineWidth", "value": 0},
                   {"id": "color", "value": {"mode": "fixed", "fixedColor": "orange"}},
                   {"id": "custom.hideFrom", "value": {"legend": True, "tooltip": False, "viz": False}}])]
    return ts_panel(pid, title,
                    "예측은 Auto(1) 비행 중에만 그린다(이·착륙·Emergency 에서는 끊김). 띠 = 2 s 예측의 95 % 구간"
                    "(검증 비행 잔차 분위수). 참고 지표 — 자동 경보 없음. 모델 성능: docs/예측모델_v4_평가.md",
                    x, y, 12, 8, targets, unit, ovs)


def stat(pid, title, desc, x, y, w, query, mapping, steps, unit="none", no_value=None, decimals=None):
    p = R._stat(pid, title, desc, x, y, query, mapping, steps, unit=unit, no_value=no_value, decimals=decimals)
    p["gridPos"]["w"] = w
    return p


def detect_row(start_id, y0):
    ids = iter(range(start_id, start_id + 100))
    P = [{"id": next(ids), "type": "row", "title": ROW_DETECT, "collapsed": False, "panels": [],
          "gridPos": {"h": 1, "w": 24, "x": 0, "y": y0}}]
    y = y0 + 1
    vm = R._vm
    P.append(stat(next(ids), "🚦 FC 자동 송신",
                  "error_fc_send_disabled — 1 = 자동 송신 차단(기본). 켜기: config.json error_reporting.send_to_fc"
                  " + auto_send.<판정>. 수동 송신은 tools/fc_error.py", 0, y, 4,
                  R.q_last("error_fc_send_disabled"), vm({0: ("송신 켜짐", "orange"), 1: ("차단 (감지만)", "blue")}),
                  [{"color": "blue", "value": None}]))
    P.append(stat(next(ids), "🧊 가속도 끊김", "가속도 3축이 0.2 s 이상 같은 값(0 포함) — IMU Byte5. field=error_acc_dropout",
                  4, y, 4, R.q_last("error_acc_dropout"), vm({0: ("정상", "green"), 1: ("끊김", "red")}),
                  [{"color": "green", "value": None}, {"color": "red", "value": 1}]))
    P.append(stat(next(ids), "〰️ IMU 진동", "|acc| 0.5 s 표준편차 > 2.5 m/s² 가 0.2 s (Auto 구간) — IMU Byte5. "
                  "field=error_vibration", 8, y, 4, R.q_last("error_vibration"),
                  vm({0: ("정상", "green"), 1: ("진동", "red")}), [{"color": "green", "value": None},
                                                               {"color": "red", "value": 1}]))
    soc_q = (R._base("fc_telemetry", "range(start: -10s)") +
             '  |> filter(fn: (r) => r["_field"] == "error_soc_low" or r["_field"] == "error_soc_critical" or '
             'r["_field"] == "error_soc_drop")\n  |> last()\n  |> group()\n'
             '  |> reduce(identity: {v: 0.0}, fn: (r, accumulator) => ({v: accumulator.v + '
             '(if r._field == "error_soc_low" then float(v: r._value) else float(v: r._value) * 2.0)}))\n'
             '  |> map(fn: (r) => ({_value: if r.v >= 2.0 then 2.0 else r.v}))')
    P.append(stat(next(ids), "🔋 SOC 판정", "SOC < 20 % 1 s = 저하, < 15 % 1 s 또는 5 s 내 20 %p 급락 = 위험 — Bat Byte3",
                  12, y, 4, soc_q, vm({0: ("정상", "green"), 1: ("저하 (<20%)", "orange"), 2: ("위험", "red")}),
                  [{"color": "green", "value": None}, {"color": "orange", "value": 1}, {"color": "red", "value": 2}]))
    P.append(stat(next(ids), "🔮 예측 유효", "forecast_valid — 1 = Auto 비행 중 예측선 표시, 0 = 예측 안 함",
                  16, y, 4, R.q_last("forecast_valid"), vm({0: ("예측 안 함", "text"), 1: ("예측 중", "blue")}),
                  [{"color": "text", "value": None}, {"color": "blue", "value": 1}]))
    P.append(stat(next(ids), "📨 FC 송신 대기", "아직 FC 로 못 보낸 패킷 수(정상 패킷 100 ms 대기 · 포트 끊김 재전송). "
                  "계속 0 이 아니면 UART 확인. field=fc_tx_pending", 20, y, 4, R.q_last("fc_tx_pending"),
                  vm({0: ("없음", "green")}), [{"color": "green", "value": None}, {"color": "orange", "value": 1}],
                  decimals=0))
    y += 5
    P.append(ts_panel(next(ids), "IMU 진동 — |acc| 0.5 s 표준편차 [m/s²]",
                      "빨간 선 = 기준 2.5 m/s². 정상 비행(Auto) 최대 약 2.3(합성) · 1.1(HILS 실측).",
                      0, y, 8, 8, [{"refId": "A", "query": q_fields('fc_telemetry', ['vib_acc_sd'], '200ms', 'max')}],
                      "accMS2", [ov('vib_acc_sd', [{"id": "displayName", "value": "진동 표준편차"}])],
                      {"mode": "absolute", "steps": [{"color": "transparent", "value": None},
                                                     {"color": "red", "value": 2.5}]}, "line"))
    P.append(ts_panel(next(ids), "SOC [%]", "주황 = 20 % 저하, 빨강 = 15 % 위험(FC 와 같은 기준).",
                      8, y, 8, 8, [{"refId": "A", "query": q_fields('fc_telemetry', ['soc'], '1s')}], "percent",
                      [ov('soc', [{"id": "displayName", "value": "SOC"}])],
                      {"mode": "absolute", "steps": [{"color": "red", "value": None}, {"color": "orange", "value": 15},
                                                     {"color": "transparent", "value": 20}]}, "line+area"))
    st_q = q_fields('fc_telemetry', ['error_acc_dropout', 'error_vibration', 'error_sensor_freeze',
                                     'error_soc_critical', 'error_route_deviation', 'error_gps_weak'], '500ms', 'max')
    names = {'error_acc_dropout': '가속도 끊김', 'error_vibration': 'IMU 진동', 'error_sensor_freeze': '센서 동결',
             'error_soc_critical': 'SOC 위험', 'error_route_deviation': '경로 이탈', 'error_gps_weak': 'GPS 위성'}
    P.append({"id": next(ids), "type": "state-timeline", "title": "감지 이력 (판정 상태)",
              "description": "판정이 켜져 있던 구간(빨강). FC 로 보냈는지는 오른쪽 'FC 송신 이력'.",
              "datasource": DS, "pluginVersion": PV, "maxDataPoints": 600,
              "gridPos": {"h": 8, "w": 8, "x": 16, "y": y},
              "targets": [{"refId": "A", "datasource": DS, "query": st_q}],
              "fieldConfig": {"defaults": {"color": {"mode": "thresholds"},
                                           "custom": {"fillOpacity": 80, "lineWidth": 0,
                                                      "hideFrom": {"legend": False, "tooltip": False, "viz": False}},
                                           "mappings": vm({0: ("정상", "green"), 1: ("감지", "red")}),
                                           "thresholds": {"mode": "absolute", "steps": [
                                               {"color": "green", "value": None}, {"color": "red", "value": 1}]}},
                              "overrides": [ov(k, [{"id": "displayName", "value": v}]) for k, v in names.items()]},
              "options": {"mergeValues": True, "rowHeight": 0.85, "showValue": "never", "alignValue": "left",
                          "legend": {"displayMode": "list", "placement": "bottom", "showLegend": False},
                          "tooltip": {"mode": "single", "sort": "none"}}})
    y += 8
    tx_q = (base('fc_error_tx') +
            '  |> filter(fn: (r) => r["_field"] =~ /^tx_/)\n'
            '  |> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")\n'
            '  |> group()\n  |> sort(columns: ["_time"], desc: true)\n  |> limit(n: 30)\n'
            '  |> map(fn: (r) => ({_time: r._time, "종류": if r.kind == "error" then "에러" else if r.kind == "normal" '
            'then "정상" else if r.kind == "clear" then "전체 해제" else r.kind, "판정": r.source,\n'
            '      "Bat(3)": r.tx_bat, "GPS(4)": r.tx_gps, "IMU(5)": r.tx_imu, "Baro(6)": r.tx_baro, "RC(7)": r.tx_rc,'
            ' "Angle(8)": r.tx_angle, "Pos(9)": r.tx_pos}))')
    P.append({"id": next(ids), "type": "table", "title": "FC 송신 이력 (최근 30건)",
              "description": "Jetson 이 FC 로 실제 보낸 패킷(각 3회 반복). 펄스 = '에러' 다음 100 ms 뒤 '정상'. "
                             "판정: gps·imu·battery·sensor_freeze·vibration·route·manual(수동)·clear. measurement=fc_error_tx",
              "datasource": DS, "pluginVersion": PV,
              "gridPos": {"h": 9, "w": 24, "x": 0, "y": y},
              "targets": [{"refId": "A", "datasource": DS, "query": tx_q}],
              "fieldConfig": {"defaults": {"custom": {"align": "center", "cellOptions": {"type": "color-text"}},
                                           "mappings": vm({0: ("·", "text"), 1: ("1", "red")}),
                                           "thresholds": {"mode": "absolute", "steps": [{"color": "text", "value": None}]}},
                              "overrides": [ov("_time", [{"id": "displayName", "value": "시각"},
                                                         {"id": "unit", "value": "dateTimeAsIso"}]),
                                            ov("종류", [{"id": "mappings", "value": vm({"에러": ("에러", "red"),
                                                                                      "정상": ("정상", "green")})}])]},
              "options": {"showHeader": True, "cellHeight": "sm", "footer": {"show": False}},
              # Flux 결과의 열 순서가 보장되지 않아 표시 순서를 고정한다
              "transformations": [{"id": "organize", "options": {"indexByName": {
                  "_time": 0, "종류": 1, "판정": 2, "Bat(3)": 3, "GPS(4)": 4, "IMU(5)": 5, "Baro(6)": 6,
                  "RC(7)": 7, "Angle(8)": 8, "Pos(9)": 9}}}]})
    y += 9
    return P, y


def forecast_row(start_id, y0):
    ids = iter(range(start_id, start_id + 50))
    P = [{"id": next(ids), "type": "row", "title": ROW_FORECAST, "collapsed": False, "panels": [],
          "gridPos": {"h": 1, "w": 24, "x": 0, "y": y0}}]
    y = y0 + 1
    P.append(forecast_panel(next(ids), "위치 북(N) — 실측 vs 예측", "gps_north_dist", "lengthm", 0, y))
    P.append(forecast_panel(next(ids), "위치 동(E) — 실측 vs 예측", "gps_east_dist", "lengthm", 12, y))
    y += 8
    P.append(forecast_panel(next(ids), "고도(NED, 상승=음수) — 실측 vs 예측", "altitude", "lengthm", 0, y))
    P.append(forecast_panel(next(ids), "피치 — 실측 vs 예측", "pitch", "degree", 12, y))
    y += 8
    return P, y


def fix_map(p):
    """기존 지도: CARTO → OSM, 궤적 선 + 현재 위치."""
    p = copy.deepcopy(p)
    p["targets"] = [{"refId": "A", "datasource": DS, "query": R.q_track()},
                    {"refId": "B", "datasource": DS, "query":
                        R._base("fc_telemetry", "range(start: -30s)") +
                        '  |> filter(fn: (r) => r["_field"] == "latitude" or r["_field"] == "longitude")\n'
                        '  |> last()\n  |> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")\n'
                        '  |> filter(fn: (r) => r.latitude != 0.0 and r.longitude != 0.0)\n  |> group()\n'
                        '  |> map(fn: (r) => ({_time: r._time, latitude: r.latitude, longitude: r.longitude}))'}]
    p["maxDataPoints"] = 1500
    p["description"] = ("드론 궤적(선, 1 s 간격) + 현재 위치(비행기). 배경 OpenStreetMap — 보는 PC 가 "
                        "tile.openstreetmap.org 에 접속할 수 있어야 한다(폐쇄망은 내부 XYZ 타일 서버 필요).")
    o = p["options"]
    o["basemap"] = {"config": {}, "name": "OpenStreetMap", "type": "osm-standard"}
    o["controls"].update({"showScale": True, "showMeasure": True})
    o["layers"] = [
        {"type": "route", "name": "궤적", "filterData": {"id": "byRefId", "options": "A"},
         "location": {"mode": "coords", "latitude": "latitude", "longitude": "longitude"},
         "config": {"arrow": 0, "style": {"color": {"fixed": "orange"}, "lineWidth": 2, "opacity": 0.9,
                                          "size": {"fixed": 2, "min": 2, "max": 15}}}, "opacity": 0.9, "tooltip": True},
        {"type": "markers", "name": "현재 위치", "filterData": {"id": "byRefId", "options": "B"},
         "location": {"mode": "coords", "latitude": "latitude", "longitude": "longitude"},
         "config": {"showLegend": False, "style": {"color": {"fixed": "dark-green"}, "opacity": 1,
                                                   "size": {"fixed": 14, "min": 2, "max": 15},
                                                   "symbol": {"fixed": "img/icons/marker/plane.svg", "mode": "fixed"}}},
         "opacity": 1, "tooltip": True}]
    o["view"] = {"allLayers": True, "id": "fit", "lat": 0, "lon": 0, "zoom": 17}
    return p


def fix_flight_mode(p):
    p = copy.deepcopy(p)
    d = p["fieldConfig"]["defaults"]
    d["mappings"] = R._vm({0: ("Manual", "blue"), 1: ("Auto", "green"), 2: ("Emergency", "red")})
    d["thresholds"] = {"mode": "absolute", "steps": [{"color": "blue", "value": None}, {"color": "green", "value": 1},
                                                     {"color": "red", "value": 2}]}
    p["description"] = "0x16 Byte5 — 0 Manual · 1 Auto(미션) · 2 Emergency(FC 가 이상 감지 → 그 자리 착륙)"
    return p


def build(dash):
    d = copy.deepcopy(dash)
    panels = []
    changed = []
    for p in d["panels"]:
        t = p.get("title") or ""
        if t in OLD_FORECAST_TITLES or R.is_route_panel(p) or t.startswith(ROW_DETECT) or t.startswith("🔮 예측선 v4") \
                or (p.get("type") != "row" and t in ("IMU 진동 — |acc| 0.5 s 표준편차 [m/s²]", "SOC [%]",
                                                     "감지 이력 (판정 상태)", "FC 송신 이력 (최근 30건)") ) \
                or t in ("🚦 FC 자동 송신", "🧊 가속도 끊김", "〰️ IMU 진동", "🔋 SOC 판정", "🔮 예측 유효", "📨 FC 송신 대기") \
                or t in ("위치 북(N) — 실측 vs 예측", "위치 동(E) — 실측 vs 예측", "고도(NED, 상승=음수) — 실측 vs 예측",
                         "피치 — 실측 vs 예측"):
            changed.append(f"제거/교체: {t}")
            continue
        if p.get("type") == "geomap" and t == "Drone Position & Flight Path":
            p = fix_map(p); changed.append("지도 수정: Drone Position & Flight Path (OSM · 궤적 선)")
        if t == "Flight Mode":
            p = fix_flight_mode(p); changed.append("비행모드 표시: Manual/Auto/Emergency")
        panels.append(p)
    ids = R.collect_ids(panels)
    nid = max(ids + [0]) + 1
    y = R.bottom_y(panels)
    fr, y = forecast_row(nid, y); nid += 20
    dr, y = detect_row(nid, y); nid += 30
    rr = R.build_panels(nid, y)
    d["panels"] = panels + fr + dr + rr
    d["time"] = {"from": "now-5m", "to": "now+10s"}             # 예측(미래 시각)이 보이도록
    tags = d.get("tags") or []
    for t in ("route-monitor", "failsafe-v4"):
        if t not in tags:
            tags.append(t)
    d["tags"] = tags
    return d, changed


def main():
    args = list(sys.argv[1:])
    cfg = None
    if '--config' in args:
        i = args.index('--config'); cfg = args[i + 1]; del args[i:i + 2]
    if not args:
        sys.exit(__doc__)
    src = args[0]
    dst = args[1] if len(args) > 1 else os.path.join(os.path.dirname(HERE), 'dashboards', 'grafana_v4.json')
    used = R.load_thresholds(cfg or os.path.join(os.path.dirname(HERE), 'config.json'))
    dash = json.load(open(src, encoding='utf-8'))
    out, changed = build(dash)
    with open(dst, 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=2); f.write('\n')
    ids = R.collect_ids(out['panels'])
    print(f"입력 {src} (uid={dash.get('uid')}, 패널 {len(dash['panels'])}) → 출력 {dst} (패널 {len(out['panels'])})")
    print(f"경로 기준 {R.THRESHOLD_M:g} m / {R.TRIGGER_S:g} s ({'config' if used else '기본값'}) · "
          f"id 중복 {'없음' if len(ids) == len(set(ids)) else '있음!'}")
    for c in changed:
        print("  ·", c)


if __name__ == '__main__':
    main()
