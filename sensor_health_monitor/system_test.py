import csv
import time
import math
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from std_msgs.msg import String
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import SetParameters


class SystemTest(Node):

    def __init__(self):
        super().__init__('system_test')

        self.sensor_status = None
        self.robot_state = None
        self.robot_speed = None

        self.sensor_time = 0.0
        self.state_time = 0.0
        self.speed_time = 0.0

        self.results = []

        # Sensor durumunu dinle
        self.create_subscription(
            String,
            '/sensor_status',
            self.sensor_callback,
            10
        )

        # Robot durumunu dinle
        self.create_subscription(
            String,
            '/robot_state',
            self.state_callback,
            10
        )

        # Robotun hiz komutunu dinle
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.velocity_callback,
            10
        )

        # Sensorun ariza modunu degistirmek icin servis
        self.parameter_client = self.create_client(
            SetParameters,
            '/virtual_lidar/set_parameters'
        )

    def sensor_callback(self, msg):
        self.sensor_status = msg.data
        self.sensor_time = time.monotonic()

    def state_callback(self, msg):
        self.robot_state = msg.data
        self.state_time = time.monotonic()

    def velocity_callback(self, msg):
        self.robot_speed = msg.linear.x
        self.speed_time = time.monotonic()

    # Sensor modunu degistir
    def change_mode(self, mode):

        request = SetParameters.Request()

        parameter = Parameter(
            'fault_mode',
            value=mode
        )

        request.parameters = [
            parameter.to_parameter_msg()
        ]

        future = self.parameter_client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=3.0
        )

        if not future.done():
            future.cancel()
            return False

        try:
            response = future.result()

            return bool(response.results) and all(
                result.successful
                for result in response.results
            )

        except Exception:
            return False

    # Beklenen sensor, robot ve hiz degerlerini kontrol et
    def wait_for_result(
        self,
        expected_sensor,
        expected_state,
        expected_speed,
        start_time,
        timeout=5.0
    ):

        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:

            rclpy.spin_once(
                self,
                timeout_sec=0.02
            )

            # Onceki testten kalan eski mesajlari kullanma
            fresh_data = (
                self.sensor_time >= start_time
                and self.state_time >= start_time
                and self.speed_time >= start_time
            )

            speed_correct = (
                self.robot_speed is not None
                and math.isclose(
                    self.robot_speed,
                    expected_speed,
                    abs_tol=0.001
                )
            )

            if (
                fresh_data
                and self.sensor_status == expected_sensor
                and self.robot_state == expected_state
                and speed_correct
            ):
                return True

        return False

    # Bir test senaryosunu calistir
    def run_test(
        self,
        test_id,
        name,
        mode,
        expected_sensor,
        expected_state,
        expected_speed
    ):

        print(f'\n[{test_id}] {name}')

        start_time = time.monotonic()

        success = True

        if mode is not None:
            success = self.change_mode(mode)

        if success:

            success = self.wait_for_result(
                expected_sensor,
                expected_state,
                expected_speed,
                start_time
            )

        elapsed_ms = (
            time.monotonic() - start_time
        ) * 1000

        result = 'PASS' if success else 'FAIL'

        print(f'  Sensor: {self.sensor_status}')
        print(f'  Robot : {self.robot_state}')
        print(f'  Hiz   : {self.robot_speed} m/s')
        print(f'  Sure  : {elapsed_ms:.2f} ms')
        print(f'  Sonuc : {result}')

        self.results.append({
            'test_id': test_id,
            'test_name': name,
            'expected_sensor': expected_sensor,
            'actual_sensor': self.sensor_status,
            'expected_state': expected_state,
            'actual_state': self.robot_state,
            'expected_speed': expected_speed,
            'actual_speed': self.robot_speed,
            'response_time_ms': round(elapsed_ms, 2),
            'result': result
        })

        return success

    # Test sonuclarini CSV dosyasina kaydet
    def save_results(self):

        if not self.results:
            return

        output_dir = Path('test_results')

        output_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        timestamp = datetime.now().strftime(
            '%Y%m%d_%H%M%S'
        )

        file_path = (
            output_dir
            / f'system_test_{timestamp}.csv'
        )

        with file_path.open(
            'w',
            newline='',
            encoding='utf-8'
        ) as file:

            writer = csv.DictWriter(
                file,
                fieldnames=list(
                    self.results[0].keys()
                )
            )

            writer.writeheader()
            writer.writerows(self.results)

        print(f'\nCSV raporu: {file_path.resolve()}')

    # Butun testleri sirayla calistir
    def run_all_tests(self):

        print('=' * 50)
        print('    ROS 2 SENSOR HEALTH MONITOR')
        print('         SYSTEM TEST SUITE')
        print('=' * 50)

        if not self.parameter_client.wait_for_service(
            timeout_sec=5.0
        ):

            print('HATA: Sanal LiDAR servisine ulasilamadi.')
            return False

        tests = [
            (
                'T01', 'Normal operation',
                'normal', 'NORMAL', 'NORMAL', 0.40
            ),
            (
                'T02', 'Noise detection',
                'noise', 'NOISE', 'WARNING', 0.15
            ),
            (
                'T03', 'Spike detection',
                'spike', 'SPIKE', 'FAULT', 0.00
            ),
            (
                'T04', 'Frozen sensor detection',
                'frozen', 'FROZEN', 'FAULT', 0.00
            ),
            (
                'T05', 'Sensor dropout',
                'dropout', 'DROPOUT', 'FAULT', 0.00
            ),
            (
                'T06', 'Recovery mechanism',
                'normal', 'NORMAL', 'RECOVERY', 0.00
            ),
            (
                'T07', 'Normal speed restoration',
                None, 'NORMAL', 'NORMAL', 0.40
            )
        ]

        for test in tests:

            self.run_test(*test)

        passed = sum(
            item['result'] == 'PASS'
            for item in self.results
        )

        failed = len(self.results) - passed

        print('\n' + '=' * 50)
        print('              TEST SUMMARY')
        print('=' * 50)

        print(f'Total tests : {len(self.results)}')
        print(f'Passed      : {passed}')
        print(f'Failed      : {failed}')

        success_rate = (
            passed / len(self.results)
        ) * 100

        print(f'Success rate: %{success_rate:.1f}')

        print('=' * 50)

        self.save_results()

        return failed == 0


def main(args=None):

    rclpy.init(args=args)

    node = SystemTest()

    success = False

    try:

        success = node.run_all_tests()

    except KeyboardInterrupt:

        print('\nTest durduruldu.')

    finally:

        if (
            rclpy.ok()
            and node.parameter_client.service_is_ready()
        ):
            node.change_mode('normal')

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())