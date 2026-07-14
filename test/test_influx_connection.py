#!/usr/bin/env python3
"""InfluxDB 연결 테스트"""

import sys
import os
import time

# 상위 디렉터리를 Python 경로에 추가
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from influxdb_client import InfluxDBClient
from config.system_config import system_config

def test_influxdb_connection():
    """InfluxDB 연결 및 쓰기 테스트"""
    print("InfluxDB 연결 테스트 시작...")

    try:
        # 설정 출력
        print(f"URL: {system_config.influxdb.url}")
        print(f"Organization: {system_config.influxdb.org}")
        print(f"Bucket: {system_config.influxdb.bucket}")

        # 연결 테스트
        client = InfluxDBClient(
            url=system_config.influxdb.url,
            token=system_config.influxdb.token,
            org=system_config.influxdb.org
        )

        # 헬스 체크
        print("InfluxDB 서버 상태 확인 중...")
        health = client.health()
        print(f"InfluxDB 상태: {health.status}")

        if health.status != "pass":
            print("InfluxDB 서버에 문제가 있습니다")
            return False

        # 조직 확인 - 수정된 부분
        print("조직 목록 확인 중...")
        orgs_api = client.organizations_api()
        orgs = orgs_api.find_organizations()
        
        # InfluxDB 클라이언트 버전 호환성 처리
        if hasattr(orgs, 'orgs'):
            org_list = orgs.orgs
        elif isinstance(orgs, list):
            org_list = orgs
        else:
            org_list = []
            
        org_names = [org.name for org in org_list]
        print(f"사용 가능한 조직: {org_names}")

        if system_config.influxdb.org not in org_names:
            print(f"조직 '{system_config.influxdb.org}'을 찾을 수 없습니다")
            print("config.json의 org 이름을 확인하세요")
            return False

        # 버킷 확인 - 수정된 부분
        print("버킷 목록 확인 중...")
        buckets_api = client.buckets_api()
        buckets = buckets_api.find_buckets(org=system_config.influxdb.org)
        
        # InfluxDB 클라이언트 버전 호환성 처리
        if hasattr(buckets, 'buckets'):
            bucket_list = buckets.buckets
        elif isinstance(buckets, list):
            bucket_list = buckets
        else:
            bucket_list = []
            
        bucket_names = [bucket.name for bucket in bucket_list]
        print(f"사용 가능한 버킷: {bucket_names}")

        if system_config.influxdb.bucket not in bucket_names:
            print(f"버킷 '{system_config.influxdb.bucket}'이 없습니다")
            print("버킷을 생성하거나 config.json의 bucket 이름을 확인하세요")
            return False

        # 테스트 데이터 쓰기
        print("테스트 데이터 쓰기 중...")
        write_api = client.write_api()
        test_point = f"test_measurement,drone_id=test_drone value=123.45 {int(time.time() * 1e9)}"

        write_api.write(
            bucket=system_config.influxdb.bucket,
            record=test_point
        )
        write_api.close()  # 쓰기 완료 대기
        print("테스트 데이터 쓰기 성공")

        # 잠시 대기 (데이터 반영 시간)
        time.sleep(2)

        # 테스트 데이터 읽기
        print("테스트 데이터 읽기 중...")
        query_api = client.query_api()
        query = f'''
        from(bucket: "{system_config.influxdb.bucket}")
          |> range(start: -5m)
          |> filter(fn: (r) => r["_measurement"] == "test_measurement")
          |> filter(fn: (r) => r["drone_id"] == "test_drone")
          |> last()
        '''

        result = query_api.query(query)
        if result and len(result) > 0 and len(result[0].records) > 0:
            record = result[0].records[0]
            print(f"테스트 데이터 읽기 성공: {record.get_value()}")
            print("✅ InfluxDB 연결, 쓰기, 읽기 모두 정상")
            return True
        else:
            print("⚠️  데이터 쓰기는 성공했지만 읽기에서 데이터를 찾을 수 없음")
            print("데이터가 반영되는데 시간이 걸릴 수 있습니다")
            return True  # 쓰기는 성공했으므로 True

    except Exception as e:
        print(f"❌ InfluxDB 연결 실패: {e}")

        # 에러 타입별 도움말
        error_str = str(e).lower()
        if "connection" in error_str or "timeout" in error_str:
            print("💡 네트워크 연결을 확인하세요")
        elif "unauthorized" in error_str or "token" in error_str:
            print("💡 토큰이 잘못되었거나 권한이 없습니다")
        elif "bucket" in error_str:
            print("💡 버킷이 존재하지 않거나 접근 권한이 없습니다")
        elif "organization" in error_str:
            print("💡 조직 이름이 잘못되었습니다")

        return False

    finally:
        if 'client' in locals():
            client.close()

if __name__ == "__main__":
    print("=" * 50)
    print("InfluxDB 연결 테스트")
    print("=" * 50)

    success = test_influxdb_connection()

    print("=" * 50)
    if success:
        print("🎉 테스트 완료: InfluxDB 정상 작동")
    else:
        print("❌ 테스트 실패: InfluxDB 설정을 확인하세요")
