#!/usr/bin/env python3
"""
monitoring/display_monitor.py
실시간 화면 표시 - 모든 텔레메트리 데이터 표시
"""

from config.field_definitions import FLIGHT_MODE_NAMES
import os
import sys
import time
import threading
import logging
from typing import Optional
from protocol.data_structures import FCTelemetryData, PerformanceStats

class Color:
    """터미널 색상"""
    RED = '\033[91m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    CYAN = '\033[96m'
    WHITE = '\033[97m'
    MAGENTA = '\033[95m'
    BOLD = '\033[1m'
    END = '\033[0m'

class DisplayMonitor:
    """실시간 화면 모니터"""

    def __init__(self):
        self.telemetry: Optional[FCTelemetryData] = None
        self.stats: Optional[PerformanceStats] = None
        self.influx_stats = {"written": 0, "errors": 0}
        self.route_stats: Optional[dict] = None
        self.running = False
        self.display_thread: Optional[threading.Thread] = None
        self.start_time = time.time()
        self.logger = logging.getLogger(__name__)
        self._lock = threading.Lock()  # Race Condition 방지

    def start(self):
        """화면 표시 시작.

        터미널(TTY)이 아닐 때는 시작하지 않는다 — systemd 서비스로 실행하는 경우다.

        이 루프는 1초마다 os.system('clear') 로 화면을 지우고 전체를 다시 출력한다.
        TTY 가 없으면 clear 는 아무 효과가 없고, ANSI 색상 코드가 섞인 화면 전체가
        매초 journald 로 흘러들어가 로그를 가득 채운다. 게다가 1초마다 셸 프로세스를
        새로 띄우는 낭비가 생긴다.

        headless 로도 화면 출력을 보려면 FC_FORCE_DISPLAY=1 환경변수를 준다.
        """
        if not (sys.stdout.isatty() or os.environ.get('FC_FORCE_DISPLAY') == '1'):
            self.logger.info(
                "화면 모니터 생략 (TTY 아님 — systemd 등). "
                "상태는 로그로 확인하십시오. 강제 출력: FC_FORCE_DISPLAY=1")
            return

        self.running = True
        self.display_thread = threading.Thread(target=self._display_loop, daemon=True)
        self.display_thread.start()
        self.logger.info("화면 모니터 시작")

    def stop(self):
        """화면 표시 중지"""
        self.running = False
        if self.display_thread:
            self.display_thread.join(timeout=1.0)

    def update_telemetry(self, telemetry: FCTelemetryData, message_id: int):
        """텔레메트리 데이터 업데이트"""
        with self._lock:
            self.telemetry = telemetry

    def update_stats(self, stats: PerformanceStats):
        """성능 통계 업데이트"""
        with self._lock:
            self.stats = stats

    def update_route(self, stats: dict):
        """경로 이탈 모니터 상태 (route_monitor.get_stats())"""
        with self._lock:
            self.route_stats = dict(stats)

    def update_influx_stats(self, written: int, errors: int):
        """InfluxDB 통계 업데이트"""
        with self._lock:
            self.influx_stats = {"written": written, "errors": errors}

    def _clear_screen(self):
        """화면 지우기"""
        os.system('clear' if os.name == 'posix' else 'cls')

    def _display_loop(self):
        """화면 표시 루프"""
        while self.running:
            try:
                self._display_telemetry()
                time.sleep(1.0)
            except Exception as e:
                self.logger.error(f"화면 표시 에러: {e}")
                time.sleep(1.0)

    def _safe_format(self, value, format_type="float", precision=2):
        """안전한 값 포맷팅"""
        try:
            if format_type == "int":
                return int(value)
            elif format_type == "float":
                return round(float(value), precision)
            else:
                return value
        except (ValueError, TypeError):
            return 0

    def _display_telemetry(self):
        """텔레메트리 표시 - 모든 데이터"""
        with self._lock:
            telemetry = self.telemetry
            stats = self.stats
            influx_stats = self.influx_stats.copy()
            route = dict(self.route_stats) if self.route_stats else None

        self._clear_screen()

        # 헤더
        elapsed = time.time() - self.start_time
        print(f"{Color.BOLD}{Color.CYAN}FC 텔레메트리 실시간 모니터 (전체 데이터){Color.END}")
        print("=" * 100)
        print(f"실행시간: {elapsed:.1f}초 | 업데이트: {time.strftime('%H:%M:%S')}")
        print("=" * 100)

        if not telemetry:
            print(f"{Color.RED}텔레메트리 데이터 없음{Color.END}")
            return

        data = telemetry

        # 시스템 상태
        if stats:
            print(f"{Color.BOLD}시스템 상태{Color.END}")
            print(f"   수신율: {Color.GREEN}{stats.data_rate:5.1f} msg/s{Color.END} | "
                  f"총 수신: {Color.CYAN}{stats.total_received:6d}{Color.END} | "
                  f"체크섬 에러: {Color.RED}{stats.checksum_errors}{Color.END}")
            print(f"   처리된 메시지: {Color.CYAN}{stats.total_processed}{Color.END} | "
                  f"파싱 에러: {Color.RED}{stats.parse_errors}{Color.END}")
            print(f"   InfluxDB: 저장={Color.GREEN}{influx_stats['written']}{Color.END} | "
                  f"에러={Color.RED}{influx_stats['errors']}{Color.END}")
            print()

        # GPS 상태 (0x11 메시지)
        print(f"{Color.BOLD}GPS 상태 (0x11){Color.END}")
        gps_color = Color.GREEN if self._safe_format(data.gps_num_sv, "int") >= 6 else Color.RED
        print(f"   위성 수: {gps_color}{self._safe_format(data.gps_num_sv, 'int'):2d}개{Color.END}")
        print(f"   위도: {Color.CYAN}{self._safe_format(data.latitude, 'float', 7):12.7f}°{Color.END} | "
              f"경도: {Color.CYAN}{self._safe_format(data.longitude, 'float', 7):12.7f}°{Color.END}")
        print(f"   거리편차 - 북쪽: {Color.WHITE}{self._safe_format(data.gps_north_dist, 'float'):+7.2f}m{Color.END} | "
              f"동쪽: {Color.WHITE}{self._safe_format(data.gps_east_dist, 'float'):+7.2f}m{Color.END} | "
              f"하향: {Color.WHITE}{self._safe_format(data.gps_down_dist, 'float'):+7.2f}m{Color.END}")
        print()

        # 자세각 - 현재 vs 목표 (0x10 메시지)
        print(f"{Color.BOLD}자세각 (0x10) - 현재 vs 목표{Color.END}")
        print(f"   Roll:  {Color.WHITE}{self._safe_format(data.roll, 'float'):+7.2f}°{Color.END} | "
              f"목표: {Color.YELLOW}{self._safe_format(data.target_roll, 'float'):+7.2f}°{Color.END}")
        print(f"   Pitch: {Color.WHITE}{self._safe_format(data.pitch, 'float'):+7.2f}°{Color.END} | "
              f"목표: {Color.YELLOW}{self._safe_format(data.target_pitch, 'float'):+7.2f}°{Color.END}")
        print(f"   Yaw:   {Color.WHITE}{self._safe_format(data.yaw, 'float'):+7.2f}°{Color.END} | "
              f"목표: {Color.YELLOW}{self._safe_format(data.target_yaw, 'float'):+7.2f}°{Color.END}")
        print(f"   고도:  {Color.WHITE}{self._safe_format(data.altitude, 'float'):7.1f}m{Color.END} | "
              f"목표: {Color.YELLOW}{self._safe_format(data.target_alt, 'float'):7.1f}m{Color.END}")
        print()

        # 각속도 및 가속도 (0x12 메시지)
        print(f"{Color.BOLD}각속도 및 가속도 (0x12){Color.END}")
        print(f"   각속도 - Roll: {Color.GREEN}{self._safe_format(data.roll_rate, 'float'):+7.2f}°/s{Color.END} | "
              f"Pitch: {Color.GREEN}{self._safe_format(data.pitch_rate, 'float'):+7.2f}°/s{Color.END} | "
              f"Yaw: {Color.GREEN}{self._safe_format(data.yaw_rate, 'float'):+7.2f}°/s{Color.END}")

        acc_x = self._safe_format(data.acc_x, 'float')
        acc_y = self._safe_format(data.acc_y, 'float')
        acc_z = self._safe_format(data.acc_z, 'float')
        acc_mag = (acc_x**2 + acc_y**2 + acc_z**2)**0.5
        acc_color = Color.RED if acc_mag > 29.42 else Color.GREEN     # 3 g (m/s²) — IMU 판정 기준과 동일

        print(f"   가속도 - X: {Color.WHITE}{acc_x:+7.2f}m/s²{Color.END} | "
              f"Y: {Color.WHITE}{acc_y:+7.2f}m/s²{Color.END} | "
              f"Z: {Color.WHITE}{acc_z:+7.2f}m/s²{Color.END} | "
              f"크기: {acc_color}{acc_mag:7.2f}m/s²{Color.END}")
        print()

        # GPS 속도 (0x13) · 자이로 (0x14 Byte 9~14)
        print(f"{Color.BOLD}GPS 속도 (0x13) · 자이로 (0x14){Color.END}")
        print(f"   GPS속도 - 북쪽: {Color.BLUE}{self._safe_format(data.gps_north_speed, 'float'):+7.2f}m/s{Color.END} | "
              f"동쪽: {Color.BLUE}{self._safe_format(data.gps_east_speed, 'float'):+7.2f}m/s{Color.END} | "
              f"하향: {Color.BLUE}{self._safe_format(data.gps_down_speed, 'float'):+7.2f}m/s{Color.END}")
        print(f"   자이로 - X: {Color.MAGENTA}{self._safe_format(data.gyro_x, 'float'):+7.2f}°/s{Color.END} | "
              f"Y: {Color.MAGENTA}{self._safe_format(data.gyro_y, 'float'):+7.2f}°/s{Color.END} | "
              f"Z: {Color.MAGENTA}{self._safe_format(data.gyro_z, 'float'):+7.2f}°/s{Color.END}")
        print()

        # 목표 위치 (0x14 메시지)
        print(f"{Color.BOLD}목표 위치 (0x14){Color.END}")
        print(f"   X: {Color.YELLOW}{self._safe_format(data.target_x, 'float'):+7.2f}m{Color.END} | "
              f"Y: {Color.YELLOW}{self._safe_format(data.target_y, 'float'):+7.2f}m{Color.END} | "
              f"Z: {Color.YELLOW}{self._safe_format(data.target_z, 'float'):+7.2f}m{Color.END}")
        print()

        # 배터리 (0x15 메시지)
        # hasattr 불필요 - dataclass에 항상 필드 존재
        # 전압 또는 전류가 0이 아닌 경우에만 표시 (FC에서 0x15 메시지 수신 시)
        if data.voltage != 0.0 or data.current != 0.0:
            voltage = self._safe_format(data.voltage, 'float')
            current = self._safe_format(data.current, 'float')
            soc = self._safe_format(data.soc, 'float')
            temperature = self._safe_format(data.temperature, 'float')
            soh = self._safe_format(data.soh, 'float')

            soc_color = Color.GREEN if soc >= 30.0 else Color.RED
            volt_color = Color.GREEN if voltage >= 14.0 else Color.RED  # 4S 기준 3.5V/cell

            print(f"{Color.BOLD}배터리 (0x15){Color.END}")
            print(f"   전압: {volt_color}{voltage:6.2f}V{Color.END} | "
                  f"전류: {Color.GREEN}{current:6.2f}A{Color.END} | "
                  f"SOC: {soc_color}{soc:5.1f}%{Color.END}")
            print(f"   온도: {Color.WHITE}{temperature:5.1f}°C{Color.END} | "
                  f"SOH: {Color.WHITE}{soh:5.1f}%{Color.END}")
            print()
        else:
            print(f"{Color.BOLD}배터리 (0x15){Color.END}")
            print(f"   {Color.YELLOW}데이터 없음 (FC 미송신){Color.END}")
            print()

        # 시스템 상태 (0x16 메시지)
        # GCS 연결, RC 연결, 비행모드 중 하나라도 0이 아니면 표시
        if data.gcs_status != 0 or data.rc_status != 0 or data.flight_mode != 0:
            gcs_color = Color.GREEN if self._safe_format(data.gcs_status, 'int') == 1 else Color.RED
            rc_color = Color.GREEN if self._safe_format(data.rc_status, 'int') == 1 else Color.RED
            print(f"{Color.BOLD}시스템 상태 (0x16){Color.END}")
            print(f"   GCS 연결: {gcs_color}{self._safe_format(data.gcs_status, 'int')}{Color.END} | "
                  f"RC 연결: {rc_color}{self._safe_format(data.rc_status, 'int')}{Color.END} | "
                  f"비행모드: {Color.CYAN}{FLIGHT_MODE_NAMES.get(int(data.flight_mode or 0), data.flight_mode)}{Color.END}")
            print()
        else:
            print(f"{Color.BOLD}시스템 상태 (0x16){Color.END}")
            print(f"   {Color.YELLOW}데이터 없음 (FC 미송신){Color.END}")
            print()

        # 모터 PWM (0x17 메시지) - 6개 모터 모두 표시
        print(f"{Color.BOLD}모터 PWM (0x17){Color.END}")
        print(f"   M1: {Color.CYAN}{self._safe_format(data.mot_1, 'int'):4d}µs{Color.END} | "
              f"M2: {Color.CYAN}{self._safe_format(data.mot_2, 'int'):4d}µs{Color.END} | "
              f"M3: {Color.CYAN}{self._safe_format(data.mot_3, 'int'):4d}µs{Color.END}")
        print(f"   M4: {Color.CYAN}{self._safe_format(data.mot_4, 'int'):4d}µs{Color.END} | "
              f"M5: {Color.CYAN}{self._safe_format(data.mot_5, 'int'):4d}µs{Color.END} | "
              f"M6: {Color.CYAN}{self._safe_format(data.mot_6, 'int'):4d}µs{Color.END}")
        print()

        # 계산된 속도 벡터 (vel_n, vel_e, vel_d)
        print(f"{Color.BOLD}계산된 속도 벡터{Color.END}")
        vel_n = self._safe_format(data.vel_n, 'float')
        vel_e = self._safe_format(data.vel_e, 'float')
        vel_d = self._safe_format(data.vel_d, 'float')
        ground_speed = (vel_n**2 + vel_e**2)**0.5
        total_speed = (vel_n**2 + vel_e**2 + vel_d**2)**0.5

        print(f"   속도 - 북쪽: {Color.BLUE}{vel_n:+7.2f}m/s{Color.END} | "
              f"동쪽: {Color.BLUE}{vel_e:+7.2f}m/s{Color.END} | "
              f"하향: {Color.BLUE}{vel_d:+7.2f}m/s{Color.END}")
        print(f"   지상속도: {Color.GREEN}{ground_speed:7.2f}m/s{Color.END} | "
              f"전체속도: {Color.GREEN}{total_speed:7.2f}m/s{Color.END}")
        print()

        # 메시지 통계
        if stats and stats.message_counts:
            print(f"{Color.BOLD}메시지 통계{Color.END}")
            msg_stats = []
            for msg_id, count in sorted(stats.message_counts.items()):
                msg_stats.append(f"0x{msg_id:02X}: {count}")
            print(f"   {' | '.join(msg_stats)}")
            print()

        # 경로 이탈 감지
        if route is not None and route.get('enabled'):
            print(f"{Color.BOLD}경로 이탈 감지 (웨이포인트){Color.END}")
            if not route.get('waypoints'):
                miss = route.get('missing') or []
                print(f"   {Color.YELLOW}경로 없음 — FC 0x18 대기"
                      f"{f' (누락 {miss[:10]})' if miss else ''}{Color.END}")
            else:
                col = Color.RED if route.get('active') else Color.GREEN
                print(f"   미션 id={route.get('mission_id')} [{route.get('source')}] "
                      f"WP {route.get('waypoints')}개 | 편차: {col}{route.get('xtrack_m', 0):5.1f} m{Color.END} "
                      f"(최대 {route.get('max_xtrack_m', 0):.1f} m) | "
                      f"{col}{'이탈!' if route.get('active') else '정상'}{Color.END} | 경보 {route.get('alerts', 0)}회")
            print()

        # 시스템 정보
        print(f"{Color.BOLD}시스템 정보{Color.END}")
        print(f"   타임스탬프: {Color.WHITE}{data.timestamp:.3f}{Color.END} | "
              f"업타임: {Color.GREEN}{elapsed:.1f}초{Color.END}")

        print()
        print(f"{Color.CYAN}Ctrl+C로 종료{Color.END}")
