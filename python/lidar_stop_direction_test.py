#!/usr/bin/env python3
"""Stationary LiDAR direction/stop-signal test. No motor nodes are started."""

import math
import select
import sys
import termios
import tty

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from lidar_perception_pkg.lidar_obstacle_detector_node import (
    END_ANGLE_DEG,
    MIN_OBSTACLE_POINTS,
    ObjectDetection,
    RANGE_MAX_M,
    RANGE_MIN_M,
    START_ANGLE_DEG,
)
from lidar_perception_pkg.lidar_processor_node import (
    LidarSensorDataProcessor,
)
from lidar_perception_pkg.lidar_publisher_node import (
    LidarSensorDataPublisher,
)


WINDOW_SCANS = 8


class DirectionProbe(Node):
    """Aggregate fragmented scans and show where nearby objects appear."""

    def __init__(self):
        super().__init__("lidar_stop_direction_test")
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.create_subscription(
            LaserScan,
            "lidar_processed",
            self.scan_callback,
            qos_profile,
        )
        self.create_subscription(
            Bool,
            "lidar_obstacle_info",
            self.stop_callback,
            qos_profile,
        )
        self.minimum_ranges = [math.inf] * 360
        self.scan_count = 0
        self.stop_signal = False
        self.last_snapshot = None
        self.baseline = None
        self.phase = "LIVE"

    def stop_callback(self, msg):
        self.stop_signal = bool(msg.data)

    def scan_callback(self, msg):
        self.scan_count += 1
        for index, value in enumerate(msg.ranges[:360]):
            if math.isfinite(value) and RANGE_MIN_M <= value <= RANGE_MAX_M:
                self.minimum_ranges[index] = min(
                    self.minimum_ranges[index], float(value)
                )

        if self.scan_count < WINDOW_SCANS:
            return

        self.last_snapshot = tuple(self.minimum_ranges)
        self.print_snapshot()
        self.minimum_ranges = [math.inf] * 360
        self.scan_count = 0

    @staticmethod
    def clusters(snapshot):
        groups = []
        current = []
        for angle, distance in enumerate(snapshot):
            if math.isfinite(distance):
                current.append((angle, distance))
            elif current:
                if len(current) >= 2:
                    groups.append(current)
                current = []
        if len(current) >= 2:
            groups.append(current)
        return groups

    @staticmethod
    def cluster_text(groups):
        if not groups:
            return "none"
        return ", ".join(
            f"{group[0][0]}-{group[-1][0]}deg/"
            f"{min(distance for _, distance in group):.2f}m"
            for group in groups
        )

    def new_angles_from_baseline(self, snapshot):
        if self.baseline is None:
            return []
        new_angles = []
        for angle, distance in enumerate(snapshot):
            baseline_distance = self.baseline[angle]
            if not math.isfinite(distance):
                continue
            if (
                not math.isfinite(baseline_distance)
                or distance < baseline_distance - 0.10
            ):
                new_angles.append(angle)
        return new_angles

    def print_snapshot(self):
        snapshot = self.last_snapshot
        groups = self.clusters(snapshot)
        sector_angles = [
            angle
            for angle in range(START_ANGLE_DEG, END_ANGLE_DEG + 1)
            if math.isfinite(snapshot[angle])
        ]
        new_angles = self.new_angles_from_baseline(snapshot)
        new_text = (
            f"{min(new_angles)}-{max(new_angles)}deg"
            if new_angles
            else "none"
        )
        print(
            f"[{self.phase}] STOP_SIGNAL={self.stop_signal} | "
            f"sector={START_ANGLE_DEG}-{END_ANGLE_DEG}deg "
            f"dots={len(sector_angles)} "
            f"(threshold={MIN_OBSTACLE_POINTS}) | "
            f"new_vs_baseline={new_text}\n"
            f"  clusters: {self.cluster_text(groups)}",
            flush=True,
        )

    def mark_phase(self, phase):
        if self.last_snapshot is None:
            print("아직 스캔 데이터가 없습니다.", flush=True)
            return
        self.phase = phase
        if phase == "BASELINE":
            self.baseline = self.last_snapshot
        print(f"\n--- {phase} 상태 기록 ---", flush=True)
        self.print_snapshot()


class TerminalMode:
    def __init__(self):
        self.settings = None

    def __enter__(self):
        if sys.stdin.isatty():
            self.settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        if self.settings is not None:
            termios.tcsetattr(
                sys.stdin, termios.TCSADRAIN, self.settings
            )


def read_key():
    readable, _, _ = select.select([sys.stdin], [], [], 0.0)
    return sys.stdin.read(1).lower() if readable else None


def stop_lidar_hardware(publisher):
    lidar = getattr(publisher, "lidar", None)
    if lidar is None:
        return
    for operation in (lidar.stop, lidar.stop_motor, lidar.disconnect):
        try:
            operation()
        except Exception:
            pass
    publisher.lidar = None
    publisher.lidar_sensor_data_generator = None


def main(args=None):
    rclpy.init(args=args)
    publisher = LidarSensorDataPublisher()
    processor = LidarSensorDataProcessor()
    detector = ObjectDetection()
    probe = DirectionProbe()
    for node in (publisher, processor, detector):
        node.get_logger().set_level(LoggingSeverity.ERROR)
    nodes = (publisher, processor, detector, probe)

    executor = MultiThreadedExecutor(num_threads=4)
    for node in nodes:
        executor.add_node(node)

    print(
        "\n[정지 상태 LiDAR 방향 테스트 - 모터 노드 미실행]\n"
        "b: 장애물 없는 기준 기록 | l: 왼쪽 배치 기록 | "
        "r: 오른쪽 배치 기록 | q: 종료\n"
        f"판정 설정: {START_ANGLE_DEG}-{END_ANGLE_DEG}deg, "
        f"{RANGE_MIN_M:.1f}-{RANGE_MAX_M:.1f}m\n",
        flush=True,
    )

    try:
        with TerminalMode():
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
                key = read_key()
                if key == "b":
                    probe.mark_phase("BASELINE")
                elif key == "l":
                    probe.mark_phase("LEFT")
                elif key == "r":
                    probe.mark_phase("RIGHT")
                elif key == "q":
                    break
    except KeyboardInterrupt:
        pass
    finally:
        stop_lidar_hardware(publisher)
        executor.shutdown(timeout_sec=1.0)
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[종료] LiDAR 테스트 노드를 모두 정지했습니다.", flush=True)


if __name__ == "__main__":
    main()
