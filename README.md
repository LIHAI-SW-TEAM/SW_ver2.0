# FC 텔레메트리 Failsafe — v4

Jetson에서 FC(비행제어기)의 UART 텔레메트리를 받아 **기록 · 이상감지 · 예측 · FC 에러 송신**을 하는 프로그램이다.
v4는 새 프로토콜(항전 통신 센서 프로토콜.xlsx 2026-10 정식본, 송신 주기 10 ms)에 맞춘 버전이다.

- 처음 이식한다면 → [docs/배포가이드_v4.md](docs/배포가이드_v4.md)
- 변경·검증 결과 · 한계 → [docs/검토보고서_v4.md](docs/검토보고서_v4.md)
- 수신 프로토콜(FC→Jetson) → [docs/FC_수신프로토콜_v4.xlsx](docs/FC_수신프로토콜_v4.xlsx)
- 송신 프로토콜(Jetson→FC, 펄스 순서·수동 명령) → [docs/FC_송신프로토콜_v4.xlsx](docs/FC_송신프로토콜_v4.xlsx)
- FC 측 전달용 송신 패킷(패킷 목록·128 조합·시나리오·계산기·확인 요청) → [docs/FC_송신패킷_전달용_v4.xlsx](docs/FC_송신패킷_전달용_v4.xlsx)
- 예측 모델 평가 → [docs/예측모델_v4_평가.md](docs/예측모델_v4_평가.md)
- Grafana 대시보드 → [dashboards/grafana_v4.json](dashboards/grafana_v4.json) (화면 예시 `docs/grafana/`)

## v4 변경점

| 구분 | 내용 |
|---|---|
| 프로토콜 | 자이로 0x13 → **0x14 Byte 9~14**(deg/s ×0.01) · 0x13 은 속도만 · 0x16 Byte5 **Flight Mode 0 Manual / 1 Auto / 2 Emergency** · 0x18 MISSION_WP 정식 · 주기 10 ms |
| FC 송신 | **펄스 방식**: 이상 발생 시 에러 패킷 ×3 → (에러 송신 성공 후) 100 ms 뒤 정상 패킷 ×3. 100 ms 안의 다른 비트는 병합, 같은 비트는 2 s 안에 재펄스 안 함. `latch`(v3 방식) 선택 가능 |
| FC 송신 | **자동 송신 전부 기본 차단.** 판정별 스위치 `auto_send.<판정>` + 주 스위치 `send_to_fc` 둘 다 true 인 것만 나감 |
| 감지 신규 | 가속도 끊김(acc 3축 0.2 s 동일 → Byte5) · IMU 진동(|acc| 0.5 s 표준편차 > 2.5, Auto 중 → Byte5) · SOC(< 20 % / < 15 % 1 s, 5 s 내 20 %p 급락 → Byte3) |
| 감지 수정 | GPS·IMU·배터리 판정을 **시간 기준**으로(10 ms 주기에서도 같은 의미). 샘플 공백 > 50 ms 면 타이머 리셋. 동결 감지 시계 오류 수정 |
| 경로 이탈 | 기준 **20 m · 5 s**, Auto(1) 중에만 판정 → 경보 · Grafana · FC **Byte9 Position_Control_Error**(auto_send.route). 다음 WP 번호·거리 표시 |
| 예측 v4 | 1 s · 2 s 두 지평, 자이로·yaw(sin/cos) 입력 추가, 95 % 예측 구간, 합성 30비행으로 학습 — 1 s 위치 MAE 0.08 m(v3 대비 대폭 개선) |
| Grafana | `grafana_v4.json` 신규: **지도 수정**(OSM 배경 + 경로 + 현재 위치), 비행모드 이름 표시, 예측 row(1 s/2 s·구간), 감지 row(진동·SOC·감지 이력·FC 송신 이력), 경로 row |
| 문서 | 수신·송신 프로토콜 엑셀 2종, 배포가이드·검토보고서 v4 |

## 구조

```
failsafe_v4/
├── main.py                       메인 — 수신 콜백에서 로깅·감지·예측·InfluxDB 전송·FC 송신
├── config.json                   설정 (자동 송신 전부 차단 상태로 제공)
├── config.template.json          설정 템플릿
├── mission.example.json          웨이포인트 폴백 파일 예시
├── config/                       필드 정의 · 임계값 · 설정 로더 · 예측 모델(forecast_model.json, v4)
├── protocol/ parsers/ utils/     20 B 프레임 · 파서 · 원형 버퍼
├── communication/                UART 수신 · FC 에러 송신(펄스/래치) · 수동 명령
├── error_detection/              GPS · IMU · 진동 · 배터리/SOC · 동결 · 경로 이탈
├── prediction/                   예측선 (Grafana 표시용, 자동 경보 없음)
├── influx_writer/ data_logger/   InfluxDB 배치 전송 · CSV/Parquet 전체 기록
├── monitoring/                   터미널 화면
├── deploy/                       systemd 템플릿 · 설치 스크립트 · 배포 전 점검
├── tools/                        수동 에러 송신(fc_error.py) · 대시보드 생성 · 예측 모델 학습
├── dashboards/                   Grafana 대시보드 JSON (grafana_v4.json 사용)
├── test/                         검증 하네스
└── docs/                         프로토콜 엑셀 · 가이드 · 보고서 · 화면 예시 · history(v3 문서)
```

