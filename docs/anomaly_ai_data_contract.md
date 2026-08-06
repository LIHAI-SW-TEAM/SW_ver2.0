# 이상감지/예측 AI — 데이터 계약 (Data Contract)

- 버전: v0.1 (DRAFT)
- 작성일: 2026-07-15
- 상태: 오프라인 계약 + Tier0 + **shadow mode** 범위는 착수 가능 / **FC 폐루프 회신은 blocked**
- 검증: 병렬 설계(모델/입력/출력) → 종합 → 적대적 비판(고 2 · 중 6 · 저 3, 전부 반영). 모든 file:line 근거는 실제 코드와 대조 확인됨.

> 이 문서는 "이상감지·예측 AI가 **무엇을 받고**(입력) **무엇을 보낼지**(출력)"를 확정하기 위한 계약서다. AI 모델 종류는 **미정**이므로, 계약은 **모델-불문(model-agnostic)** 형태(고정 Δt 다변량 슬라이딩 윈도우 텐서)로 정의하고, 모델은 이 계약 위에서 교체 가능하게 둔다.

---

## 0. 목적 · 범위 · 책임 경계

- **목적**: 드론 비행 텔레메트리에 대한 이상 **감지(detection)** + **예측(prediction, lead-time)**.
- **책임 경계** (제약: "정상 비행 time-series는 별도 채널로 확보"):
  - *별도 채널* = 원시 정상신호(비행 time-series) 수집 담당(가정).
  - *이 시스템(Jetson)이 반드시 제공* = ① 시각 정렬된 **정답 라벨**, ② 히스테리시스 **확정 이벤트 상태**, ③ 채널별 **freshness/age + 결측 마스크**, ④ 재현 가능한 **파생 피처 산출 규약**, ⑤ (선택) **엣지 실시간 추론·출력·통합**.
  - ⚠️ 별도 채널 데이터의 **스키마 · 시각 원천 · 라벨 포함 여부**가 미확정이면 두 소스 조인이 불가 → §7 선행조건.

---

## 1. 아키텍처 개요

```
FC ──UART 20B(0x10~0x18)──▶ FCReceiver 파싱 ──▶ 공유 FCTelemetryData 갱신
                                                    │ add_data_callback 팬아웃 (receiver.py:36-38,179-181)
        ┌───────────────────────────────────────────┼───────────────┬───────────────┐
        ▼                     ▼                       ▼               ▼
  BatchWriter(InfluxDB)  DataLogger(CSV/Parquet)  SystemMonitor   [신규] AnomalyConsumer
                                                                    │ (수신스레드 인라인 금지 → 큐+워커 오프로드)
                                                                    ▼
                                        anomaly_score/level/attribution/pred
                                                    │
                        ┌───────────────────────────┼──────────────────────────┐
                        ▼                            ▼                          ▼
              InfluxDB 'fc_anomaly'          Grafana 신규 패널        [BLOCKED] FC 폐루프 회신
              (batch_writer 재사용)                                   (전용 플래그·중재·검증 선행)
```

- **학습**: 오프라인에서 `data/*.parquet`(wide, full-rate, `session_id`/`timestamp_ns`) → 스케일러/모델 fit → (엣지 배포 시) ONNX/TensorRT(FP16).
- **추론**: (모드에 따라) 엣지 실시간 or 오프라인 배치. 엣지면 **수신 콜백에서 인라인 추론 금지**(UART 드레인 차단) → **큐 + 워커 스레드**로 오프로드.
- **롤아웃**: **shadow mode**(로그·대시보드만, FC 회신 OFF) 선검증 → 게이팅된 회신은 blocked 해제 후.

---

## 2. 입력 데이터 계약 (AI가 "받는" 것)

### 2.1 원시 피처 (이미 파싱됨 — `config/field_definitions.py`, `protocol/data_structures.py`)

| 그룹 | 필드 | 비고 |
|---|---|---|
| 자세(0x10) | roll, pitch, yaw, altitude, target_roll, target_pitch, target_yaw, target_alt | scale 파싱 시 적용됨 |
| 각속도·가속도(0x12) | roll_rate, pitch_rate, yaw_rate, acc_x, acc_y, acc_z | acc는 g 단위(acc_z에 중력 ~1.0g 포함) |
| 자이로(0x13) | gyro_x, gyro_y, gyro_z | |
| GPS 상대·상태(0x11) | gps_north_dist, gps_east_dist, gps_down_dist, gps_num_sv | **절대 lat/lon은 비정상성 → 피처 제외**(상대 dist만) |
| 속도(0x13, 파생 복사) | gps_north_speed, gps_east_speed, gps_down_speed (= vel_n/e/d) | `data_structures.py:83-88` 단순 복사. **0x13=속도 확정** |
| 목표위치(0x14) | target_x, target_y, target_z | 좌표계 미확정(§7) |
| 배터리(0x15) | voltage, current, soc, temperature, soh | 실비행 채움 여부 확인 필요 |
| 모터(0x17) | mot_1 ~ mot_6 | PWM 명령(µs) — 실측 RPM 아님 |
| 상태(0x16, 범주형) | gcs_status, rc_status, flight_mode, **Fail-safe(0/1/2)** | Fail-safe/Flight Mode는 **FC 정정 후 가용**(§확장) |

### 2.2 파생 피처 (오프라인 산출 — 규약 §2.6)

- `acc_magnitude = √(acc_x²+acc_y²+acc_z²)` (임계 3g와 정합, `imu_monitor.py:28`)
- 자세-목표 추종오차: `roll-target_roll`, `pitch-target_pitch`, `yaw-target_yaw`(**wrap 필수**), `altitude-target_alt`
- PWM 불균형: `max(mot)-min(mot)`, 모터별 평균편차 (임계 100µs, `error_config`)
- 전압 기울기 `dV/dt`, 순간 sag = 공칭전압-voltage, soc
- 속도 크기: 수평 `√(vel_n²+vel_e²)`, 3D
- 수평편차(cross-track 근사): `√((gps_north_dist-target_x)²+(gps_east_dist-target_y)²)` (임계 50m, `safety_monitor.py:114-127` — **좌표계 미확정**)
- `comms_ok = gcs_status OR rc_status`
- 채널별 `age` = 각 message_id 그룹 마지막 갱신 후 경과시간

### 2.3 라벨 / 이벤트 — ⚠️ **현재 사실상 0개**

- `error_gps_weak/battery_critical/rc_disconnected/motor_imbalance`는 **`test/mock_fc_data.py`에만** 존재하는 동적 속성이며 `FCTelemetryData` 미선언 → **`DataLogger`가 학습 CSV에 기록 못함**(`data_logger.py`의 `fields(FCTelemetryData)` 기반). 게다가 mock은 `main.py`에서 비활성.
- 즉 **실비행에서 이 시스템이 만들 수 있는 정답 라벨 = 0.** 남는 후보는 룰/`fc_alerts` 파생뿐 → **약라벨(weak label)**, 순환(label leakage) 주의: "룰이 놓치는 이상"을 룰 출력으로 평가하면 신규 이상 성능을 측정 불가.
- **필수**: 실이상 라벨 확보 경로(HIL 결함주입/과거 사고 로그/시드 이상)를 §7 선행조건으로 승격.

### 2.4 메타데이터

`session_id`(시퀀스 경계), `timestamp_ns`+`timestamp_iso`, `message_id`(갱신된 그룹), `drone_id`, `location`, `flight_mode`/phase, **채널별 last-update + age/mask**, `model_version`.

### 2.5 윈도우 / 샘플링 / 정규화 / 결측

- **재정렬 선행**: `DataLogger`는 message_id별 1행 기록 → 실제로는 **dense-but-stale**(공유 객체가 last-value 이월). 필요한 건 재정렬이 아니라 **채널별 age/mask**. `session_id` 단위로 **고정 Δt 그리드**로 리샘플.
- **리샘플 Hz**: 가장 느린 필수 채널(GPS/배터리 ~10Hz) 기준으로 하향 결정 — 과도한 고레이트는 **stale 반복 지배**로 모델이 물리가 아닌 "갱신 주기"를 학습.
- **윈도우**: 슬라이딩(예 5~10s, 50% overlap), `session_id`로 시퀀스 경계 절단.
- **텐서 형태**: 재구성/예측/Transformer = `(batch, W, n_features)`; IsolationForest/OCSVM = 윈도우 통계 flatten `(batch, n_features)`.
- **정규화**: 이질 스케일(PWM 800~1800µs, 전압 72~100V, 각도 ±180°) → yaw는 **sin/cos**, 나머지는 **정상 학습셋에서만 fit**한 z-score/robust. 엣지에 파라미터 고정 배포.
- **결측 sentinel**: 모든 필드 default `0.0` → "실제 0"과 "미수신" 구분 불가 → **NaN 또는 별도 mask 신호**를 계약에 포함.

### 2.6 파생 피처 산출 규약 (버전드) — *확정 필요*

정확 공식 · 단위 · 기준 좌표계 · 각도 wrap 방식 · 중력 포함 여부 · 윈도우 길이를 이 문서 부록에 고정해 **학습/추론 재현성** 보장. (현재 파생값은 저장 안 됨 → 오프라인 산출 명시)

---

## 3. 출력 데이터 계약 (AI가 "보내는" 것)

| 출력 | 타입 | 목적지 | 목적 |
|---|---|---|---|
| `anomaly_score` | float(0~1 또는 잔차) | `fc_anomaly`(InfluxDB) + Grafana timeseries | 연속 이상도, 임계 캘리브레이션 |
| `anomaly_level` (0/1/2), `anomaly_flag` (0/1) | **int** | `fc_anomaly` + Grafana state-timeline + (게이팅 후) FC | 운영 경보/회신 트리거 |
| 서브시스템 귀인 `score_imu/gps/batt/motor/ctrl/comms`, `top_subsystem` | float / int | `fc_anomaly`(+ tag) + Grafana bargauge | 원인 지목 |
| 예측 `ttf_seconds`, `pred_event_code`, 다음스텝 잔차 | float / int | `fc_anomaly` + Grafana gauge + 운영자 자문 | 선제 경고(lead-time) |
| `confidence`, `data_quality`, `model_ok` | float / int | `fc_anomaly`(+ tags model_version/drone_id) | 오경보 게이트, 드리프트 추적 |
| 고심각 운영자 경보 | (`_emit_alert` 형식) | 기존 `fc_alerts` 이중 기록 | 룰 failsafe와 상관 분석 |

- **인코딩 필수**: `batch_writer._to_line_protocol`이 **bool을 스킵**하므로 모든 플래그/레벨은 **int**로. 카테고리 문자열은 **tag**로만.
- **쓰기 경로**: 기존 `batch_writer.write_data` 재사용(`_emit_alert`의 `fc_alerts` 선례와 동일). **예측 전체 시퀀스 ŷ는 기록 금지**(필드 폭발) → 요약(ttf/next-step 잔차/event_code)만. `fc_anomaly` 전용 쓰기 rate 상한 지정.
- **InfluxDB 미연결 시**: `write_data`가 조용히 drop(`batch_writer.py`) → 이상 출력 **로컬 폴백 보존** 필요(§7).

---

## 4. 🔴 안전 규정 (필수)

**AI 출력을 기존 `ErrorType`(IMU/GPS/BATTERY) 플래그에 배선해 FC로 회신하지 말 것.**
- 룰 모니터(gps/imu/battery_monitor)가 **같은 `error_sender`·같은 `current_errors`·같은 플래그 비트**를 소유(`system_monitor.py:17-22`). AI가 같은 플래그에 `set_error`하면 **두 생산자가 한 비트를 두고 충돌** → 룰=정상/AI=이상 엇갈릴 때 **플래핑**(전환마다 20B×3 전송) → FC는 **AI 오탐 1비트를 실측 하드고장과 구별 불가** → 강제 failsafe(RTL/착륙).
- FC 플래그는 서브시스템당 1비트라 confidence/level 전달 불가.

**규정**:
1. 초기 롤아웃은 **shadow mode**(FC 회신 OFF, 로그·대시보드만).
2. 폐루프는 **① FC 예약 바이트(10-18)에 전용 anomaly 플래그+레벨 신설, ② 룰/AI 중재·우선순위 정책, ③ 실이상 라벨로 오탐률 검증**을 선행한 뒤에만.

---

## 5. 권장 모델 (계약은 model-agnostic 유지)

1. **Tier0 (즉시, 무학습)**: 실측-목표 추종오차·acc_magnitude의 EWMA/robust z-score + 롤링 Mahalanobis. 물리적 의미 신호 + 룰 보강 + ML 임계 캘리브레이션 기준선.
2. **주 모델 (비지도, 감지+예측)**: **TCN forecaster + 잔차** — 잔차=감지, 다중스텝 ŷ=예측(lead-time). causal conv라 엣지 저지연·TensorRT 친화. 라벨 희소·정상 지배에 적합.
3. **보조**: 1D-Conv-AE/VAE(신규 형태 이상), IsolationForest(경량 1차 가드, CPU 상시).
4. **오프라인 상한/교사**: Transformer(Anomaly Transformer/PatchTST) — 캘리브레이션·지식증류.
- **런타임**: torch/sklearn/onnx/tensorrt **미설치**(`requirements.txt`엔 pandas/pyarrow/pyserial/influxdb-client만) → 신규 도입 전제.

---

## 6. InfluxDB `fc_anomaly` 스키마 (제안)

- measurement: `fc_anomaly`
- tags: `drone_id`, `location`, `model_version`, `subsystem`(귀인 시)
- fields(int/float): `anomaly_score`, `anomaly_level`, `anomaly_flag`, `score_imu`, `score_gps`, `score_batt`, `score_motor`, `ttf_seconds`, `confidence`, `model_ok`
- time: ns

---

## 7. 선행조건 / Blocker

1. **실이상 라벨** (HIL 결함주입 / 과거 사고 로그 / 시드 이상) — 없으면 신규 이상 탐지 성능 검증 불가(룰 라벨은 순환).
2. **실비행 로그** — 현재 `data/` 비어 있고 mock ≠ 실분포(이월 없음·상수 필드). 스케일러/윈도우는 실데이터로만 fit.
3. **신뢰 가능한 시각 기준** — 현재 `timestamp` = 호스트 `time.time()`(`data_structures.py:88`), FC 하드웨어 타임스탬프 없음 → 지터·비단조 위험. `time.monotonic_ns` 병행 + FC 타임스탬프 필드 협의.
4. **로깅 계약 확장** — 라벨 · 채널별 age/freshness · 결측 mask 컬럼 신규 저장(현재 미저장).
5. **별도 비행데이터 스펙** — 스키마 · 시각 원천 · 라벨 포함 여부 + 두 소스 조인 키.
6. **동시성-안전 스냅샷** — 콜백이 공유 가변 `self.telemetry` 전달(`receiver.py:180`) → 수신 스레드에서 스칼라 copy-on-enqueue + 고정크기 큐 + 워커 지연 시 drop 백프레셔.
7. **저장/추론 예산** — full-rate(`downsample_hz=0`) 시 세션당 수백 MB, `_convert_to_parquet`가 파일 전체 RAM 적재(OOM 위험) → 청크/증분 변환. 리샘플 Hz·윈도우 W·예측 지평 h·탐지 지연(lead-time) 수치 확정.

---

## 8. 확정 필요한 결정 (권장 기본값)

| # | 결정 | 권장 기본값 |
|---|---|---|
| D1 | 추론·회신 모드 | **하이브리드 + shadow 우선** (엣지 추론, FC 회신 OFF) |
| D2 | 별도 비행데이터 성격 | 확인 필요 — 원시만이면 **비지도** 확정 |
| D3 | 라벨 전략 | 실라벨 확보 전 **완전 비지도**, 룰=약라벨(평가 제외) |
| D4 | 이상 정의 범위 | 센서고장 / 기체거동 / 통신두절 우선순위 |
| D5 | 리샘플 Hz·W·h·lead-time | 실수신 Hz 실측 후 확정(가장 느린 채널 기준) |
| D6 | FC 전용 anomaly 플래그 수용 | FC 스펙 협의(예약 바이트 10-18) |
| D7 | 대시보드 | `fc_telemetry_failsafe`에 신규 row vs 별도 대시보드 |

---

## 9. 착수 가능 (blocker 없음) — 권고 순서

1. 본 계약 문서 확정(파생 피처 규약 §2.6 부록 채우기)
2. **Tier0 베이스라인**(무학습) + **shadow 출력**(`fc_anomaly` + Grafana 패널) — FC 회신 없이
3. 로깅 계약 확장(라벨/age/mask 컬럼) + sparse→고정Δt 재정렬 전처리 모듈
4. 실비행 로그·실이상 라벨 확보 → 비지도 모델 학습 → 검증(라벨-프리 KPI: 시간당 오탐 상한, 시드 이상 재현율·lead-time)
5. (검증 통과 후) 전용 FC 플래그 + 중재 정책으로 폐루프 활성화

---

### 부록 A. 파생 피처 정의 (규약) — *채울 것*
(공식/단위/좌표계/wrap/중력/윈도우 확정 후 기입)

### 부록 B. 검증 요약
적대적 비판에서 확인된 핵심: (1) 폐루프의 플래그 공유 안전 결함 → §4로 격리, (2) 실라벨 부재 → §7-1 승격, (3) 호스트 시계 리샘플 위험 → §7-3. 종합 판정: **오프라인 계약 + Tier0 + shadow 범위는 구현 가능, 명세된 형태의 폐루프 failsafe는 그대로 활성화 불가.**
