# FC Telemetry V2 — 개발 작업 내역

- 작성일: 2026-07-01
- 대상 시스템: FC(비행제어기) → UART(120B 패킷) → 파싱 → InfluxDB 실시간 전송, 단일 드론
- 실행 환경: NVIDIA Jetson (`/dev/ttyTHS1`, 115200bps) / InfluxDB

---

## 개요

이번 작업의 목표는 세 가지였다.
1. **"데이터가 쌓이는데 값이 안 바뀌는" 현상의 근본 원인 진단 및 수정**
2. **LSTM/Autoencoder 학습용 전체 데이터 저장 기능(CSV/Parquet) 추가**
3. **전체 코드 정확성 검증 및 안전 모니터링 기능 설계**

결과: 핵심 버그 수정 완료, 데이터 로깅 기능 추가 완료, 총 **48개 검증 항목 전부 통과**.
안전 모니터링 기능은 설계 문서화까지 진행(구현은 펌웨어 패킷 포맷 확정 후 예정).

---

## 1. 문제 진단 — 큐 오버플로우로 인한 데이터 손실

### 증상
- InfluxDB에 데이터는 계속 쌓이는데 값이 갱신되지 않음
- 콘솔에 "데이터가 쌓였다"는 오류

### 로그 분석 (`logs/fc_telemetry_v2.log`, 107건)
| 패턴 | 횟수 | 의미 |
|------|------|------|
| 큐 오버플로우 - 데이터 손실 | 97건 | 유입 > 배출로 큐가 넘쳐 데이터 폐기 |
| 배치 쓰기 에러 | 0건 | InfluxDB write 자체는 실패하지 않음 → **처리량** 문제 |
| `NoneType has no len()` | 2건 | 수신 루프 크래시 |
| Ping/연결 실패 | ~8건 | 서버 연결 불안정, 재연결 로직 없음 |

### 근본 원인
정지(벤치) 상태에서 **40ms(25Hz)마다 6포인트씩(=150 pts/s)** 큐에 넣는데, 동기(`SYNCHRONOUS`)
write가 네트워크 왕복에 묶여 배출을 못 따라감. 큐가 가득 차면 `get_nowait()`로 **가장 오래된
데이터를 폐기** → InfluxDB에는 띄엄띄엄·지연된 값만 도달 → "값이 안 바뀌는" 것처럼 보임.

---

## 2. 버그 수정

### 2-1. InfluxDB 전송 파이프라인 재구성 (`main/influxdb_handler_v2.py`, 재작성)
- **동기 write → 클라이언트 내장 비동기 배치 write 전환**
  - `write_api(write_options=SYNCHRONOUS)` → `WriteOptions(batch_size=500, flush_interval=1000ms,
    jitter_interval=200, retry_interval=5000, max_retries=5, max_retry_delay=30000)`
  - 자체 구현 `queue.Queue` + 배치 쓰기 스레드 **제거** → 클라이언트 내부 스레드가 버퍼링·재시도·플러시 담당
  - `write_telemetry_data_v2()`는 논블로킹 `write_api.write()` 호출로 단순화
- **success/error/retry 콜백 기반 통계**: `points_submitted`, `batches_written`, `write_errors`, `retries`
- **자동 재연결** `_try_reconnect()`: `connected=False`일 때 시간 기반 쓰로틀(`reconnect_interval`)로 재연결 시도
- **타임스탬프 정밀도** `WritePrecision.MS → NS` (동일 measurement+tag ms 충돌로 인한 덮어쓰기 예방)
- 종료 시 `write_api.close()` + `client.close()`로 잔여 버퍼 플러시 보장

### 2-2. 전송 빈도·위치 조정 (`main/fc_telemetry_receiver_v2.py`)
- 메시지마다 전송하던 로직을 **`process_packet()` 끝에서 패킷 단위 1회 전송**으로 이동
- 전송 주기를 config화 (`performance.influx_write_hz`, 기본 10Hz) → 유입 150→60 pts/s로 감소

### 2-3. 메시지 ID 기반 파싱 (`fc_telemetry_receiver_v2.py`)
- 기존: `process_packet`이 **위치(position)**만으로 파서를 선택 (FC 메시지 순서 가정에 의존)
- 변경: `parse_message`가 **`data[2]`의 실제 메시지 ID**(0x10/0x12/0x13/0x14/0x11/0x17)로 디스패치
- 효과: 스트림 정렬이 한 칸 밀려도 엉뚱한 필드가 오염되지 않음. 미지 ID는 `sync_errors` 카운트 후 폐기

### 2-4. 수신 루프 크래시 수정 (`receive_loop`)
- `peek()`가 `None`을 반환할 수 있는 지점(버퍼 잔량 부족·`discard` 후)에 `if packet_data is None: break` 가드 추가
- `NoneType has no len()` 크래시 제거

---

## 3. 전체 데이터 저장 기능 추가 (LSTM/Autoencoder 학습용)

### 3-1. 신규 모듈 `main/data_logger_v2.py` (`DataLoggerV2`)
InfluxDB 전송(10Hz throttle)과 **완전히 독립**적으로, 수신되는 **모든 패킷을 full rate로** 저장.

**ML 설계 반영:**
- **Wide format** (한 행 = 한 시점, 39개 컬럼) → `df[features].values → (timesteps, features)` 바로 사용
- **정밀 타임스탬프** `timestamp_ns` + `timestamp_iso` (등간격 리샘플링용)
- **`session_id`** (실행 1회 = 1세션, LSTM 시퀀스 경계 구분)
- **`valid_msg_count`** (패킷 내 유효 메시지 수 → stale 값 필터용 품질 지표)
- `FCTelemetryDataV2`의 모든 필드를 `dataclasses.fields`로 자동 추출(유지보수성)

**동작:**
- 실행 시 `data/fc_data_{YYYYMMDD_HHMMSS}.csv` 생성, 헤더 1회
- 메모리 버퍼 + 주기적 flush(1초)로 receiver 스레드 블로킹 없이 크래시 손실 최소화
- 세션 종료 시 CSV → **Parquet 자동 변환**(pandas+pyarrow, 미설치 시 graceful skip)
- `downsample_hz` 옵션(0=전부)

### 3-2. 통합
- `receiver.process_packet()`에서 매 패킷 `data_logger.log(telemetry, valid_msg_count)` 호출
- `jetson_main_v2.py`에서 config 기반 생성·시작·종료, `print_status`에 로깅 현황 표시

---

## 4. 서버 다운 복원력 수정 (전체 코드 분석 중 발견)

### 발견한 결함
`jetson_main_v2.py:start_services()`에서 InfluxDB 연결 실패 시 `return False`로 **프로그램 전체가
시작조차 못 하고 종료**됨. → 서버가 죽으면 데이터 수신·CSV 로깅도 전혀 안 됨 (데이터 무손실 의도 위반).

### 수정
InfluxDB 초기 연결 실패를 **치명적이지 않게** 처리(경고 후 계속). 이제:
- 서버가 죽어도 **수신·로컬 저장은 계속**
- 서버 복구 시 `_try_reconnect()`가 **자동 재연결**
- 수신기(UART) 시작 실패만 치명적으로 처리

---

## 5. 안전 모니터링 & 패킷 확장 설계 (문서화 — 미구현)

별도 문서 [`docs/safety_and_packet_design.md`](./safety_and_packet_design.md)에 정리.

- **위치·경로 기반 안전 모니터링**: 경로 이탈(cross-track)·지오펜스·통신/GPS 이상·이상 비행 감지,
  콘솔·로그 + InfluxDB(`fc_alerts_v2`) 경보. 규칙 엔진 + 히스테리시스 구조.
- **패킷 확장 권장안**: 현재 120B 패킷에 약 30B 여유가 있어 크기 증가 없이
  배터리·비행모드·failsafe·목표 웨이포인트·xtrack_error·GPS품질을 추가 수용 가능(펌웨어 협의 필요).

---

## 6. 검증 결과 — 총 48/48 PASS

실제 코드 모듈을 import 해 알려진 값의 더미 패킷을 주입하는 하네스로 검증.

| 하네스 | 항목 | 결과 |
|--------|------|------|
| `fc_verify.py` | 파싱 정확성·누락·헤더동기화·성능·InfluxDB·빈도제한 | **24/24** |
| `fc_verify2.py` | 데이터로거 CSV/Parquet·컬럼·값·LSTM 배열화 | **14/14** |
| `fc_verify3.py` | 서버다운 시 로깅지속·체크섬실패·미지ID·로거None | **10/10** |

**주요 실증:**
- 5,000패킷(30,000메시지) 누락 0, 체크섬/sync 에러 0
- 헤더 동기화(쓰레기 바이트 후 복구), 체크섬 실패 시 해당 메시지만 스킵
- **서버 다운에도 CSV 정상 기록** (4번 수정 실증)
- 파싱+로깅 처리량 **32,780 pkt/s** — 실제 UART 부하(96 pkt/s)의 약 **340배 여유**(렉 없음)
- Parquet: float dtype 보존, `(N, features)` 배열화 확인

---

## 7. 변경/추가 파일

| 파일 | 상태 | 내용 |
|------|------|------|
| `main/influxdb_handler_v2.py` | 재작성 | 배치 write·재연결·NS·콜백 통계 |
| `main/fc_telemetry_receiver_v2.py` | 수정 | 패킷단위 전송·ID 기반 파싱·NoneType 가드·로거 연동 |
| `main/data_logger_v2.py` | 신규 | 전체 데이터 CSV/Parquet 로거 |
| `main/jetson_main_v2.py` | 수정 | 로거 연동·서버다운 non-fatal·상태 출력 |
| `config/config.json` | 수정 | InfluxDB/성능/데이터로깅 키 |
| `requirements.txt` | 수정 | `pandas`, `pyarrow` 추가 |
| `docs/safety_and_packet_design.md` | 신규 | 안전 모니터링·패킷 확장 설계서 |
| `docs/development_log_2026-07.md` | 신규 | 본 문서 |

### config.json 주요 변경
```jsonc
"influxdb": { "batch_size": 500, "flush_interval": 1000, "reconnect_interval": 5.0 },  // flush_interval 단위: ms
"performance": { "influx_write_hz": 10 },
"data_logging": { "enabled": true, "directory": "data", "format": "both",
                  "downsample_hz": 0, "flush_interval_s": 1.0 }
```

---

## 8. 남은 과제 / 주의사항

1. **InfluxDB 서버 도달 불가** (2026-07-01 기준 InfluxDB 서버 health 체크 실패). 코드와 무관한
   인프라 문제 — 서버 가동·네트워크·방화벽 확인 필요. 실전송 검증은 서버 복구 후.
2. **더미 패킷 기반 검증** — 실제 FC의 체크섬 방식·메시지 순서·바이트 오프셋이 코드 가정과
   일치하는지 실기 확인 필요. 특히 GPS `gps_num_sv` 오프셋(`data[15]`)은 펌웨어 명세와 대조 권장.
3. **성능은 x86 WSL 측정값** — Jetson(ARM)에서 재확인 권장(여유가 커 렉 가능성은 낮음).
4. **Jetson 의존성 설치**: `pip3 install -r requirements.txt`. `pyarrow` 빌드가 어려우면
   `data_logging.format`을 `"csv"`로 두면 Parquet 없이도 정상 동작.
5. **디스크 용량**: full rate 저장은 패킷 rate에 비례해 커짐. 장시간 비행 시 `downsample_hz`
   조정 또는 오래된 파일 정리 필요.

### 실기 최종 확인 절차 (Jetson)
```bash
pip3 install -r requirements.txt
python3 utils/connection_test_v2.py    # InfluxDB 실연결 (서버 가동 선행)
python3 main/jetson_main_v2.py         # 콘솔: 수신율·체크섬 성공률·전송 points 증가·에러 0,
                                       #       "데이터 로깅: N rows" 증가, data/ 에 파일 생성 확인
```
