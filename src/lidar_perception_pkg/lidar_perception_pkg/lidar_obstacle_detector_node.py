import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


SUB_TOPIC_NAME = "lidar_processed"
PUB_TOPIC_NAME = "lidar_obstacle_info"

# 차량 전방 장애물 검사 영역.
# 정지 상태 실측 결과: 왼쪽 1차선 모형 차량은 약 210~227도에 나타난다.
START_ANGLE_DEG = 205
END_ANGLE_DEG = 235
RANGE_MIN_M = 0.2
# 1.3 m 설정의 실차 정지가 목표보다 일러 약 20 cm 더 진행하도록 조정한다.
RANGE_MAX_M = 1.1

# RPLidar의 한 회전이 여러 조각으로 전달되므로, 검사 영역에 실제 측정점이
# 없는 프레임은 clear 판정에 사용하지 않는다.
MIN_VALID_POINTS = 3
MIN_OBSTACLE_POINTS = 2
DETECTION_WINDOW_SCANS = 5
DETECTION_REQUIRED_SCANS = 2
CLEAR_CONFIRM_SCANS = 8
LOG_PERIOD_SEC = 1.0


class ObjectDetection(Node):
    """Obstacle detector with coverage-aware asymmetric debounce."""

    def __init__(self):
        super().__init__("lidar_obstacle_detector_node")

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.subscriber = self.create_subscription(
            LaserScan,
            SUB_TOPIC_NAME,
            self.lidar_callback,
            qos_profile,
        )
        self.publisher = self.create_publisher(
            Bool,
            PUB_TOPIC_NAME,
            qos_profile,
        )

        self.obstacle_detected = False
        self.detection_history = deque(maxlen=DETECTION_WINDOW_SCANS)
        self.clear_streak = 0
        self.last_log_ns = 0

    @staticmethod
    def angle_to_index(angle_deg, reading_count):
        return int(round(angle_deg * reading_count / 360.0)) % reading_count

    def sector_values(self, ranges):
        reading_count = len(ranges)
        if reading_count == 0:
            return []

        start = self.angle_to_index(START_ANGLE_DEG, reading_count)
        end = self.angle_to_index(END_ANGLE_DEG, reading_count)
        if start <= end:
            indices = range(start, end + 1)
        else:
            indices = list(range(start, reading_count)) + list(
                range(0, end + 1)
            )
        return [float(ranges[index]) for index in indices]

    def update_state(self, valid_count, obstacle_count):
        # 검사 영역이 이번 scan 조각에 포함되지 않았다. 상태를 바꾸지 않는다.
        if valid_count < MIN_VALID_POINTS:
            return False

        detected_now = obstacle_count >= MIN_OBSTACLE_POINTS
        self.detection_history.append(detected_now)
        if sum(self.detection_history) >= DETECTION_REQUIRED_SCANS:
            self.clear_streak = 0
            self.obstacle_detected = True
        else:
            self.clear_streak += 1
            if self.clear_streak >= CLEAR_CONFIRM_SCANS:
                self.obstacle_detected = False
        return True

    def lidar_callback(self, msg):
        sector = self.sector_values(msg.ranges)
        valid = [value for value in sector if math.isfinite(value)]
        obstacle_count = sum(
            RANGE_MIN_M <= value <= RANGE_MAX_M for value in valid
        )

        previous_state = self.obstacle_detected
        used_scan = self.update_state(len(valid), obstacle_count)

        detection_msg = Bool()
        detection_msg.data = self.obstacle_detected
        self.publisher.publish(detection_msg)

        now_ns = self.get_clock().now().nanoseconds
        state_changed = previous_state != self.obstacle_detected
        periodic_log = now_ns - self.last_log_ns >= int(
            LOG_PERIOD_SEC * 1e9
        )
        if state_changed or periodic_log:
            self.last_log_ns = now_ns
            self.get_logger().info(
                "obstacle=%s valid=%d near=%d scan=%s"
                % (
                    self.obstacle_detected,
                    len(valid),
                    obstacle_count,
                    "used" if used_scan else "held",
                )
            )


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
