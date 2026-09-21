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
