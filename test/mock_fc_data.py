#!/usr/bin/env python3
"""
test/mock_fc_data.py
FC 텔레메트리 모의 데이터 생성기 (배터리 데이터 + 주기적 오류 포함)
"""

import time
import math
import random
import threading
from typing import List, Callable
from protocol.data_structures import FCTelemetryData, PerformanceStats


class ErrorScenarioManager:
    """주기적 오류 발생 관리"""
    
    def __init__(self):
        self.time_counter = 0
        self.error_patterns = {
            'gps_weak': {'interval': 30, 'duration': 5, 'last_trigger': -100},
            'battery_critical': {'interval': 45, 'duration': 3, 'last_trigger': -100},
            'rc_disconnected': {'interval': 60, 'duration': 4, 'last_trigger': -100},
            'motor_imbalance': {'interval': 50, 'duration': 6, 'last_trigger': -100},
        }
        
    def update(self, dt: float = 0.01):
        self.time_counter += dt
        
    def should_trigger(self, error_type: str) -> bool:
        if error_type not in self.error_patterns:
            return False
        pattern = self.error_patterns[error_type]
        time_since_last = self.time_counter - pattern['last_trigger']
        
        if time_since_last >= pattern['interval']:
            pattern['last_trigger'] = self.time_counter
            return True
        if time_since_last < pattern['duration']:
            return True
        return False


class MockFCReceiver:
    """모의 FC 수신기 (실제 FC 대신 사용)"""

    def __init__(self):
        self.data_callbacks: List[Callable] = []
        self.running = False
        self.thread = None
        self.sim_time = 0.0

        # 실제 FCReceiver와 동일한 속성 추가
        self.stats = PerformanceStats()
        self.telemetry = FCTelemetryData()

        # 모의 통계 카운터
        self.message_count = 0

        # 배터리 시뮬레이션 상태
        self.battery_start_voltage = 100.8  # 24S 만충전 전압
        self.battery_discharge_rate = 0.02  # 초당 전압 감소율
        self.flight_started = False
        self.low_voltage_triggered = False
        self.critical_voltage_triggered = False
        
        # 오류 시나리오 매니저 추가
        self.error_manager = ErrorScenarioManager()

    def add_data_callback(self, callback):
        """데이터 콜백 추가"""
        self.data_callbacks.append(callback)

    def start_receiving(self) -> bool:
        """모의 수신 시작"""
        print("모의 FC 데이터 생성 시작 (100Hz) - 배터리 + 주기적 오류 포함")
        self.running = True
        self.thread = threading.Thread(target=self._generate_loop, daemon=True)
        self.thread.start()
        return True

    def stop_receiving(self):
        """모의 수신 중지"""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)

    def _generate_loop(self):
        """데이터 생성 루프"""
        last_stats_time = time.time()

        while self.running:
            try:
                # 오류 매니저 시간 업데이트
                self.error_manager.update(0.01)
                
                # 모의 데이터 생성
                telemetry = self._generate_realistic_data()
                self.telemetry = telemetry

                # 통계 업데이트
                self.message_count += 1
                self.stats.total_received += 1
                self.stats.total_processed += 1

                # 메시지 타입별 순환 (더 현실적인 주기)
                cycle_time = self.sim_time % 1.0  # 1초 주기

                if cycle_time < 0.1:  # 0-100ms: AHRS (10Hz)
                    message_id = 0x10
                elif cycle_time < 0.2:  # 100-200ms: GPS1 (10Hz)
                    message_id = 0x11
                elif cycle_time < 0.3:  # 200-300ms: IMU (100Hz 중 일부)
                    message_id = 0x12
                elif cycle_time < 0.4:  # 300-400ms: GPS2 (10Hz)
                    message_id = 0x13
                elif cycle_time < 0.5:  # 400-500ms: AHRS2 (10Hz)
                    message_id = 0x14
                elif cycle_time < 0.6:  # 500-600ms: 배터리 (10Hz)
                    message_id = 0x15
                else:  # 600ms-1s: PWM (50Hz 중 일부)
                    message_id = 0x17

                # 메시지 카운트 업데이트
                self.stats.message_counts[message_id] = self.stats.message_counts.get(message_id, 0) + 1

                # 데이터 레이트 계산 (1초마다)
                current_time = time.time()
                if current_time - last_stats_time >= 1.0:
                    self.stats.data_rate = self.message_count / (current_time - last_stats_time)
                    self.message_count = 0
                    last_stats_time = current_time

                # 콜백 호출
                for callback in self.data_callbacks:
                    callback(telemetry, message_id)

                # 100Hz = 10ms 간격
                time.sleep(0.01)

            except Exception as e:
                print(f"모의 데이터 생성 에러: {e}")
                self.stats.parse_errors += 1
                time.sleep(0.1)

    def _generate_realistic_data(self) -> FCTelemetryData:
        """실제와 유사한 데이터 생성 (배터리 + 오류 포함)"""
        self.sim_time += 0.01
        telemetry = FCTelemetryData()

        # 비행 단계 결정
        if self.sim_time < 10:
            phase = "ground"
        elif self.sim_time < 30:
            phase = "takeoff"
            if not self.flight_started:
                self.flight_started = True
                print(f"[{self.sim_time:.1f}s] 이륙 시작 - 배터리 방전 시작")
        elif self.sim_time < 300:  # 5분 비행
            phase = "cruise"
        elif self.sim_time < 350:
            phase = "landing"
        else:
            phase = "landed"

        # === 오류 플래그 초기화 ===
        telemetry.error_battery_critical = 0
        telemetry.error_gps_weak = 0
        telemetry.error_rc_disconnected = 0
        telemetry.error_motor_imbalance = 0

        # 배터리 전압 시뮬레이션 (24S 리튬 배터리)
        if phase == "ground" and not self.flight_started:
            # 지상에서는 전압 변화 없음
            telemetry.voltage = self.battery_start_voltage + random.uniform(-0.2, 0.2)
            telemetry.current = random.uniform(0.5, 2.0)  # 대기 전류
        else:
            # 비행 중 배터리 방전
            discharge_time = self.sim_time - 10  # 이륙 시점부터
            base_voltage = self.battery_start_voltage - (discharge_time * self.battery_discharge_rate)

            # 부하에 따른 전압 변동
            if phase == "takeoff" or phase == "landing":
                load_drop = random.uniform(1.0, 3.0)  # 높은 부하
                telemetry.current = random.uniform(25.0, 40.0)
            elif phase == "cruise":
                load_drop = random.uniform(0.5, 1.5)  # 중간 부하
                telemetry.current = random.uniform(15.0, 25.0)
            else:
                load_drop = random.uniform(0.2, 0.8)  # 낮은 부하
                telemetry.current = random.uniform(8.0, 15.0)

            telemetry.voltage = base_voltage - load_drop + random.uniform(-0.3, 0.3)

            # === 배터리 Critical 오류 시나리오 ===
            if self.error_manager.should_trigger('battery_critical'):
                telemetry.voltage = random.uniform(68.0, 71.5)  # 72V 이하 강제
                telemetry.error_battery_critical = 1
                print(f"[{self.sim_time:.1f}s] 🔴 배터리 Critical 오류! 전압: {telemetry.voltage:.1f}V")

            # 전압 하한 제한 (72V 이하로는 떨어지지 않음 - 오류 모드 제외)
            if telemetry.error_battery_critical == 0:
                telemetry.voltage = max(72.0, telemetry.voltage)

            # 저전압/위험전압 로그 (자연스러운 방전)
            if telemetry.voltage < 79.2 and not self.low_voltage_triggered and telemetry.error_battery_critical == 0:
                self.low_voltage_triggered = True
                print(f"[{self.sim_time:.1f}s] 🟡 배터리 저전압 감지: {telemetry.voltage:.1f}V")

            if telemetry.voltage < 76.8 and not self.critical_voltage_triggered and telemetry.error_battery_critical == 0:
                self.critical_voltage_triggered = True
                print(f"[{self.sim_time:.1f}s] 🔴 배터리 위험전압 감지: {telemetry.voltage:.1f}V")

        # SOC 계산 (전압 기반 추정)
        if telemetry.voltage >= 100.8:
            telemetry.soc = 100.0
        elif telemetry.voltage >= 84.0:
            telemetry.soc = 40.0 + (telemetry.voltage - 84.0) / (100.8 - 84.0) * 60.0
        elif telemetry.voltage >= 79.2:
            telemetry.soc = 20.0 + (telemetry.voltage - 79.2) / (84.0 - 79.2) * 20.0
        elif telemetry.voltage >= 76.8:
            telemetry.soc = 10.0 + (telemetry.voltage - 76.8) / (79.2 - 76.8) * 10.0
        else:
            telemetry.soc = max(0.0, (telemetry.voltage - 60.0) / (76.8 - 60.0) * 10.0)

        # 배터리 온도 (전류에 따라 상승)
        base_temp = 25.0  # 실온
        current_heat = (telemetry.current - 10.0) * 0.5  # 전류당 온도 상승
        telemetry.temperature = base_temp + current_heat + random.uniform(-2.0, 2.0)
        telemetry.temperature = max(15.0, min(60.0, telemetry.temperature))  # 15-60도 제한

        # 배터리 수명 (SOH)
        telemetry.soh = 95.0 + random.uniform(-1.0, 1.0)

        # 자세각 생성 (비행 단계별)
        if phase == "ground" or phase == "landed":
            telemetry.roll = random.uniform(-2, 2)
            telemetry.pitch = random.uniform(-2, 2)
            telemetry.yaw = random.uniform(-5, 5)
            telemetry.altitude = random.uniform(0, 0.5)
        elif phase == "takeoff":
            telemetry.roll = random.uniform(-5, 5)
            telemetry.pitch = random.uniform(-10, 5)  # 상승 자세
            telemetry.yaw = random.uniform(0, 360)
            telemetry.altitude = (self.sim_time - 10) * 2.5  # 2.5m/s 상승
        elif phase == "cruise":
            telemetry.roll = random.uniform(-8, 8) + math.sin(self.sim_time * 0.1) * 3
            telemetry.pitch = random.uniform(-5, 5)
            telemetry.yaw = (self.sim_time * 2) % 360  # 천천히 회전
            telemetry.altitude = 50 + random.uniform(-3, 3)
        elif phase == "landing":
            telemetry.roll = random.uniform(-5, 5)
            telemetry.pitch = random.uniform(-8, 8)
            telemetry.yaw = random.uniform(0, 360)
            landing_time = self.sim_time - 300
            telemetry.altitude = max(0, 50 - landing_time * 1.0)  # 1m/s 하강
        else:  # landed
            telemetry.roll = random.uniform(-1, 1)
            telemetry.pitch = random.uniform(-1, 1)
            telemetry.yaw = random.uniform(-2, 2)
            telemetry.altitude = 0.0

        # 목표값
        telemetry.target_roll = 0.0
        telemetry.target_pitch = 0.0 if phase != "takeoff" else -5.0
        telemetry.target_yaw = telemetry.yaw
        if phase == "cruise":
            telemetry.target_alt = 50.0
        elif phase == "takeoff":
            telemetry.target_alt = 50.0
        else:
            telemetry.target_alt = 0.0

        # GPS 데이터
        base_lat = 37.123456
        base_lon = 127.987654

        if phase == "cruise":
            # 순항 중에는 경로 비행
            telemetry.latitude = base_lat + math.sin(self.sim_time * 0.01) * 0.001
            telemetry.longitude = base_lon + math.cos(self.sim_time * 0.01) * 0.001
        else:
            telemetry.latitude = base_lat + random.uniform(-0.0001, 0.0001)
            telemetry.longitude = base_lon + random.uniform(-0.0001, 0.0001)

        # === GPS 위성 오류 시나리오 ===
        if self.error_manager.should_trigger('gps_weak'):
            telemetry.gps_num_sv = random.randint(2, 5)  # 6개 이하 강제
            telemetry.error_gps_weak = 1
            print(f"[{self.sim_time:.1f}s] 🛰️ GPS 오류 발생! 위성 개수: {telemetry.gps_num_sv}")
        elif random.random() < 0.03:  # 3% 확률로 위성 부족 (기존 로직)
            telemetry.gps_num_sv = random.randint(3, 5)
            if telemetry.gps_num_sv < 6:
                telemetry.error_gps_weak = 1
                print(f"[{self.sim_time:.1f}s] 🛰️ GPS 위성 부족: {telemetry.gps_num_sv}개")
        else:
            telemetry.gps_num_sv = random.randint(8, 15)

        # GPS 거리 및 속도
        telemetry.gps_north_dist = random.uniform(-50, 50)
        telemetry.gps_east_dist = random.uniform(-50, 50)
        telemetry.gps_down_dist = random.uniform(-5, 5)

        if phase == "cruise":
            telemetry.gps_north_speed = 5.0 + random.uniform(-1, 1)
            telemetry.gps_east_speed = 2.0 + random.uniform(-1, 1)
        elif phase == "takeoff":
            telemetry.gps_north_speed = random.uniform(-0.5, 0.5)
            telemetry.gps_east_speed = random.uniform(-0.5, 0.5)
            telemetry.gps_down_speed = -2.5  # 상승
        elif phase == "landing":
            telemetry.gps_north_speed = random.uniform(-1, 1)
            telemetry.gps_east_speed = random.uniform(-1, 1)
            telemetry.gps_down_speed = 1.0  # 하강
        else:
            telemetry.gps_north_speed = random.uniform(-0.5, 0.5)
            telemetry.gps_east_speed = random.uniform(-0.5, 0.5)
            telemetry.gps_down_speed = random.uniform(-0.2, 0.2)

        # 각속도
        if phase == "cruise":
            telemetry.roll_rate = random.uniform(-10, 10)
            telemetry.pitch_rate = random.uniform(-8, 8)
            telemetry.yaw_rate = random.uniform(-5, 5)
        else:
            telemetry.roll_rate = random.uniform(-20, 20)
            telemetry.pitch_rate = random.uniform(-15, 15)
            telemetry.yaw_rate = random.uniform(-10, 10)

        # 가속도 (때때로 높게 설정하여 IMU 에러 테스트)
        if random.random() < 0.015:  # 1.5% 확률로 높은 가속도
            telemetry.acc_x = random.uniform(-4, 4)
            telemetry.acc_y = random.uniform(-4, 4)
            telemetry.acc_z = random.uniform(-4, 4)
            print(f"[{self.sim_time:.1f}s] ⚡ IMU 높은 가속도: {math.sqrt(telemetry.acc_x**2 + telemetry.acc_y**2 + telemetry.acc_z**2):.1f}g")
        else:
            telemetry.acc_x = random.uniform(-1, 1)
            telemetry.acc_y = random.uniform(-1, 1)
            telemetry.acc_z = 1.0 + random.uniform(-0.1, 0.1)  # 중력

        # 자이로
        telemetry.gyro_x = telemetry.roll_rate + random.uniform(-5, 5)
        telemetry.gyro_y = telemetry.pitch_rate + random.uniform(-5, 5)
        telemetry.gyro_z = telemetry.yaw_rate + random.uniform(-3, 3)

        # 목표 위치
        telemetry.target_x = random.uniform(-10, 10)
        telemetry.target_y = random.uniform(-10, 10)
        telemetry.target_z = telemetry.target_alt

        # 모터 출력 (전압에 따라 조정)
        if phase == "ground" or phase == "landed":
            base_pwm = random.randint(800, 900)  # 대기
        elif phase == "takeoff":
            base_pwm = random.randint(1600, 1800)  # 최대 출력
        elif phase == "cruise":
            base_pwm = random.randint(1400, 1600)  # 순항
        else:  # landing
            base_pwm = random.randint(1300, 1500)  # 착륙

        # 전압이 낮을수록 모터 효율 감소
        voltage_factor = min(1.0, telemetry.voltage / 88.8)  # 공칭전압 기준
        base_pwm = int(base_pwm * voltage_factor)

        # === 모터 불균형 오류 시나리오 ===
        if self.error_manager.should_trigger('motor_imbalance'):
            faulty_motor = random.randint(1, 6)
            motor_values = [
                base_pwm + random.randint(-50, 50),
                base_pwm + random.randint(-50, 50),
                base_pwm + random.randint(-50, 50),
                base_pwm + random.randint(-50, 50),
                base_pwm + random.randint(-50, 50),
                base_pwm + random.randint(-50, 50)
            ]
            motor_values[faulty_motor - 1] = base_pwm + 800  # 30% 이상 차이
            telemetry.mot_1, telemetry.mot_2, telemetry.mot_3 = motor_values[0], motor_values[1], motor_values[2]
            telemetry.mot_4, telemetry.mot_5, telemetry.mot_6 = motor_values[3], motor_values[4], motor_values[5]
            telemetry.error_motor_imbalance = 1
            print(f"[{self.sim_time:.1f}s] ⚙️ 모터 불균형! Motor {faulty_motor}: {motor_values[faulty_motor-1]}")
        else:
            telemetry.mot_1 = base_pwm + random.randint(-50, 50)
            telemetry.mot_2 = base_pwm + random.randint(-50, 50)
            telemetry.mot_3 = base_pwm + random.randint(-50, 50)
            telemetry.mot_4 = base_pwm + random.randint(-50, 50)
            telemetry.mot_5 = base_pwm + random.randint(-50, 50)
            telemetry.mot_6 = base_pwm + random.randint(-50, 50)

        # === RC 연결 상태 ===
        if self.error_manager.should_trigger('rc_disconnected'):
            telemetry.rc_status = 0  # 연결 끊김
            telemetry.error_rc_disconnected = 1
            print(f"[{self.sim_time:.1f}s] 📡 RC 연결 끊김!")
        else:
            telemetry.rc_status = 1  # 정상 연결

        # GCS 상태 (항상 연결)
        telemetry.gcs_status = 1
        
        # Flight mode
        telemetry.flight_mode = 1  # AUTO

        # 계산 필드 업데이트
        telemetry.update_calculated_fields()

        return telemetry

    def get_simulation_status(self) -> dict:
        """시뮬레이션 상태 반환"""
        return {
            "sim_time": self.sim_time,
            "battery_voltage": getattr(self.telemetry, 'voltage', 0),
            "battery_soc": getattr(self.telemetry, 'soc', 0),
            "phase": self._get_current_phase(),
            "low_voltage_triggered": self.low_voltage_triggered,
            "critical_voltage_triggered": self.critical_voltage_triggered
        }

    def _get_current_phase(self) -> str:
        """현재 비행 단계 반환"""
        if self.sim_time < 10:
            return "ground"
        elif self.sim_time < 30:
            return "takeoff"
        elif self.sim_time < 300:
            return "cruise"
        elif self.sim_time < 350:
            return "landing"
        else:
            return "landed"
