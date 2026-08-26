#!/usr/bin/env python3
"""
main.py
FC 텔레메트리 시스템 메인
"""

import os
import sys
import json
import signal
import time
import logging
import threading
from communication.receiver import FCReceiver
from influx_writer.batch_writer import BatchWriter
from error_detection.system_monitor import SystemMonitor
from monitoring.display_monitor import DisplayMonitor
from data_logger.data_logger import DataLogger
from prediction.forecast_engine import ForecastEngine
from communication.manual_error_command import ManualErrorCommand
from config.system_config import system_config
#from test.mock_fc_data import MockFCReceiver

class FCTelemetrySystem:
    """FC 텔레메트리 시스템"""
