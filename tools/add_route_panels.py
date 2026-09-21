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
