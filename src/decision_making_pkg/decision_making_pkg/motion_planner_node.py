import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from interfaces_pkg.msg import MotionCommand, PathPlanningResult
from std_msgs.msg import Bool, String


SUB_PATH_TOPIC_NAME = "path_planning_result"
SUB_TRAFFIC_LIGHT_TOPIC_NAME = "yolov8_traffic_light_info"
SUB_LIDAR_OBSTACLE_TOPIC_NAME = "lidar_obstacle_info"
PUB_TOPIC_NAME = "topic_control_signal"

TIMER_PERIOD = 0.1

# 버드아이 좌표계: x=320이 차량 중심, y가 작을수록 먼 전방이다.
LANE_CENTER_X = 320.0
LATERAL_ERR_Y = 105.0
# 너무 먼 경로를 보고 조향을 일찍 시작하지 않도록 프리뷰 거리를 줄인다.
PREVIEW_MID_Y = 80.0
PREVIEW_FAR_Y = 45.0
CAR_Y = 179.0
LATERAL_NORM_PX = 150.0

# 기존 횡오차 + 기울기 + 프리뷰 제어 게인.
KP_LATERAL = 4.0
KH_SLOPE = 0.06
KP_PREVIEW = 0.5
LEFT_STEERING_GAIN = 0.70
DEADBAND = 0.6

# 이번 Pure Pursuit 시험에서 확인된 경로 좌우 튐을 억제하는 평활화값.
EMA_ALPHA = 0.25
EMA_ALPHA_PREVIEW = 0.30
MAX_STEERING_STEP_CHANGE = 1

# S자 방향 전환에서만 과거 코너의 EMA/조향 이력을 빠르게 지운다.
REVERSAL_PREVIEW_THRESHOLD_PX = 25.0
REVERSAL_EMA_ALPHA = 0.70
REVERSAL_PREVIEW_GAIN = 3.0
REVERSAL_STEP_CHANGE = 2
REVERSAL_BOOST_CYCLES = 12
PREVIEW_DIRECTION_CONFIRM_CYCLES = 3

# 좌->우 전환은 안쪽 실선을 자르지 않도록 우->좌 전환보다 완만하게 한다.
RIGHT_REVERSAL_PREVIEW_GAIN = 2.0
RIGHT_REVERSAL_STEP_CHANGE = 1

# 기본 좌회전 성능은 유지하고, 부족했던 우회전 범위만 확장한다.
MAX_LEFT_STEERING_COMMAND = 5
MAX_RIGHT_STEERING_COMMAND = 6
STRONG_RIGHT_PREVIEW_THRESHOLD_PX = 25.0
STRONG_RIGHT_GAIN = 1.05

# 우회전 프리뷰가 정점을 지난 뒤에도 최대 조향이 유지되어 안쪽 실선을
# 자르는 현상을 막는다. 진입 시 +6은 허용하고 탈출 구간만 +5로 제한한다.
RIGHT_RELEASE_DROP_PX = 12.0
RIGHT_RELEASE_MAX_COMMAND = 5

# 직진 시 왼쪽으로 쏠리는 실차 편차 보정. 양수는 오른쪽 조향이다.
STEERING_TRIM = 1

# 조향 요구가 커질수록 MIN_SPEED까지 감속한다.
BASE_SPEED = 240
MIN_SPEED = 140
SPEED_REDUCTION_PER_STEP = 12.0
MAX_SPEED_STEP_CHANGE = 40
PREVIEW_SPEED_PX_PER_STEP = 10.0

# 안전 조건.
PATH_TIMEOUT = 0.5
PATH_RECOVERY_CONFIRM_MSGS = 10
PATH_RECOVERY_STABLE_TIME = 1.5
GREEN_CONFIRM_MSGS = 3
TRAFFIC_STOP_CONFIRM_MSGS = 3
LIDAR_ARM_CLEAR_TIME = 1.0

# 풀트랙 주행: 최초 Green 확인을 출발 승인 트리거로 사용한다.
DEBUG_BYPASS_GREEN = True

# 디버깅 전용. True면 LiDAR 감지값은 기록하되 정지 판단에는 사용하지 않는다.
# 실제 주행/대회에서는 반드시 False로 되돌릴 것.
DEBUG_BYPASS_LIDAR = True

# S자 테스트 종료용. 신호등 객체가 연속 검출되면 차량을 정지 고정한다.
# 풀트랙 주행/대회에서는 반드시 False로 되돌릴 것.
DEBUG_STOP_ON_TRAFFIC_LIGHT = False


class MotionPlanningNode(Node):
    """Smoothed pixel-path controller with traffic and obstacle stops."""

    def __init__(self):
        super().__init__("motion_planner_node")

        self.sub_path_topic = self.declare_parameter(
            "sub_lane_topic", SUB_PATH_TOPIC_NAME
        ).value
        self.sub_traffic_light_topic = self.declare_parameter(
            "sub_traffic_light_topic", SUB_TRAFFIC_LIGHT_TOPIC_NAME
        ).value
        self.sub_lidar_obstacle_topic = self.declare_parameter(
            "sub_lidar_obstacle_topic", SUB_LIDAR_OBSTACLE_TOPIC_NAME
        ).value
        self.pub_topic = self.declare_parameter(
            "pub_topic", PUB_TOPIC_NAME
        ).value
        self.timer_period = float(
            self.declare_parameter("timer", TIMER_PERIOD).value
        )

        self.kp_lateral = float(
            self.declare_parameter("kp_lateral", KP_LATERAL).value
        )
        self.kh_slope = float(
            self.declare_parameter("kh_slope", KH_SLOPE).value
        )
        self.kp_preview = float(
            self.declare_parameter("kp_preview", KP_PREVIEW).value
        )
        self.left_steering_gain = float(
            self.declare_parameter(
                "left_steering_gain", LEFT_STEERING_GAIN
            ).value
        )
        self.deadband = float(
            self.declare_parameter("deadband", DEADBAND).value
        )
        self.ema_alpha = float(
            self.declare_parameter("ema_alpha", EMA_ALPHA).value
        )
        self.ema_alpha_preview = float(
            self.declare_parameter(
                "ema_alpha_preview", EMA_ALPHA_PREVIEW
            ).value
        )
        self.max_steering_step_change = int(
            self.declare_parameter(
                "max_steering_step_change", MAX_STEERING_STEP_CHANGE
            ).value
        )
        self.reversal_preview_threshold_px = float(
            self.declare_parameter(
                "reversal_preview_threshold_px",
                REVERSAL_PREVIEW_THRESHOLD_PX,
            ).value
        )
        self.reversal_ema_alpha = float(
            self.declare_parameter(
                "reversal_ema_alpha", REVERSAL_EMA_ALPHA
            ).value
        )
        self.reversal_preview_gain = float(
            self.declare_parameter(
                "reversal_preview_gain", REVERSAL_PREVIEW_GAIN
            ).value
        )
        self.reversal_step_change = int(
            self.declare_parameter(
                "reversal_step_change", REVERSAL_STEP_CHANGE
            ).value
        )
        self.reversal_boost_cycles = int(
            self.declare_parameter(
                "reversal_boost_cycles", REVERSAL_BOOST_CYCLES
            ).value
        )
        self.preview_direction_confirm_cycles = int(
            self.declare_parameter(
                "preview_direction_confirm_cycles",
                PREVIEW_DIRECTION_CONFIRM_CYCLES,
            ).value
        )
        self.right_reversal_preview_gain = float(
            self.declare_parameter(
                "right_reversal_preview_gain",
                RIGHT_REVERSAL_PREVIEW_GAIN,
            ).value
        )
        self.right_reversal_step_change = int(
            self.declare_parameter(
                "right_reversal_step_change",
                RIGHT_REVERSAL_STEP_CHANGE,
            ).value
        )
        self.max_left_steering_command = int(
            self.declare_parameter(
                "max_left_steering_command",
                MAX_LEFT_STEERING_COMMAND,
            ).value
        )
        self.max_right_steering_command = int(
            self.declare_parameter(
                "max_right_steering_command",
                MAX_RIGHT_STEERING_COMMAND,
            ).value
        )
        self.strong_right_preview_threshold_px = float(
            self.declare_parameter(
                "strong_right_preview_threshold_px",
                STRONG_RIGHT_PREVIEW_THRESHOLD_PX,
            ).value
        )
        self.strong_right_gain = float(
            self.declare_parameter(
                "strong_right_gain", STRONG_RIGHT_GAIN
            ).value
        )
        self.right_release_drop_px = float(
            self.declare_parameter(
                "right_release_drop_px", RIGHT_RELEASE_DROP_PX
            ).value
        )
        self.right_release_max_command = int(
            self.declare_parameter(
                "right_release_max_command",
                RIGHT_RELEASE_MAX_COMMAND,
            ).value
        )
        self.steering_trim = int(
            self.declare_parameter("steering_trim", STEERING_TRIM).value
        )
        self.base_speed = int(
            self.declare_parameter("base_speed", BASE_SPEED).value
        )
        self.min_speed = int(
            self.declare_parameter("min_speed", MIN_SPEED).value
        )
        self.speed_reduction_per_step = float(
            self.declare_parameter(
                "speed_reduction_per_step", SPEED_REDUCTION_PER_STEP
            ).value
        )
        self.max_speed_step_change = int(
            self.declare_parameter(
                "max_speed_step_change", MAX_SPEED_STEP_CHANGE
            ).value
        )
        self.preview_speed_px_per_step = float(
            self.declare_parameter(
                "preview_speed_px_per_step",
                PREVIEW_SPEED_PX_PER_STEP,
            ).value
        )
        self.path_timeout = float(
            self.declare_parameter("path_timeout", PATH_TIMEOUT).value
        )
        self.path_recovery_confirm_msgs = int(
            self.declare_parameter(
                "path_recovery_confirm_msgs",
                PATH_RECOVERY_CONFIRM_MSGS,
            ).value
        )
        self.path_recovery_stable_time = float(
            self.declare_parameter(
                "path_recovery_stable_time",
                PATH_RECOVERY_STABLE_TIME,
            ).value
        )
        self.green_confirm_msgs = int(
            self.declare_parameter(
                "green_confirm_msgs", GREEN_CONFIRM_MSGS
            ).value
        )
        self.traffic_stop_confirm_msgs = int(
            self.declare_parameter(
                "traffic_stop_confirm_msgs", TRAFFIC_STOP_CONFIRM_MSGS
            ).value
        )
        self.lidar_arm_clear_time = float(
            self.declare_parameter(
                "lidar_arm_clear_time", LIDAR_ARM_CLEAR_TIME
            ).value
        )
        self.debug_bypass_green = bool(
            self.declare_parameter(
                "debug_bypass_green", DEBUG_BYPASS_GREEN
            ).value
        )
        self.debug_bypass_lidar = bool(
            self.declare_parameter(
                "debug_bypass_lidar", DEBUG_BYPASS_LIDAR
            ).value
        )
        self.debug_stop_on_traffic_light = bool(
            self.declare_parameter(
                "debug_stop_on_traffic_light",
                DEBUG_STOP_ON_TRAFFIC_LIGHT,
            ).value
        )
        self._validate_parameters()

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )

        self.path_data = None
        self.path_received_time = None
        self.path_valid_streak = 0
        self.path_candidate_started_time = None
        self.path_candidate_received_time = None
        self.path_invalid_active = True
        self.lidar_obstacle = False
        self.lidar_stop_latched = False
        self.lidar_stop_armed = False
        self.lidar_clear_started_time = None
        self.drive_started = False
        self.green_latched = self.debug_bypass_green
        self.green_streak = 0
        self.traffic_stop_streak = 0
        self.traffic_stop_latched = False

        self.ema_lateral_error = None
        self.ema_slope = None
        self.ema_preview = None
        self.previous_steering_command = 0
        self.raw_steering_demand = 0.0
        self.raw_preview_bend = 0.0
        self.reversal_boost_remaining = 0
        self.reversal_active = False
        self.reversal_target_direction = 0
        self.stable_preview_direction = 0
        self.preview_candidate_direction = 0
        self.preview_candidate_count = 0
        self.strong_right_active = False
        self.right_preview_peak = 0.0
        self.right_release_active = False

        self.steering_command = 0
        self.left_speed_command = 0
        self.right_speed_command = 0
        self.last_state = None
        self.control_log_counter = 0

        self.path_sub = self.create_subscription(
            PathPlanningResult,
            self.sub_path_topic,
            self.path_callback,
            qos_profile,
        )
        self.traffic_light_sub = self.create_subscription(
            String,
            self.sub_traffic_light_topic,
            self.traffic_light_callback,
            qos_profile,
        )
        self.lidar_sub = self.create_subscription(
            Bool,
            self.sub_lidar_obstacle_topic,
            self.lidar_callback,
            qos_profile,
        )
        self.publisher = self.create_publisher(
            MotionCommand, self.pub_topic, qos_profile
        )
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        if self.debug_bypass_green:
            self.get_logger().warn(
                "DEBUG_BYPASS_GREEN=True: 신호등을 무시하고 주행합니다."
            )
        if self.debug_bypass_lidar:
            self.get_logger().warn(
                "DEBUG_BYPASS_LIDAR=True: LiDAR 정지를 무시하고 주행합니다."
            )
        if self.debug_stop_on_traffic_light:
            self.get_logger().warn(
                "DEBUG_STOP_ON_TRAFFIC_LIGHT=True: 신호등 감지 시 정지합니다."
            )

    def _validate_parameters(self):
        if self.timer_period <= 0.0 or self.path_timeout <= 0.0:
            raise ValueError("timer and path_timeout must be positive")
        if not 0.0 < self.ema_alpha <= 1.0:
            raise ValueError("ema_alpha must be in (0, 1]")
        if not 0.0 < self.ema_alpha_preview <= 1.0:
            raise ValueError("ema_alpha_preview must be in (0, 1]")
        if not 0.0 < self.left_steering_gain <= 1.0:
            raise ValueError("left_steering_gain must be in (0, 1]")
        if self.max_left_steering_command <= 0:
            raise ValueError("max_left_steering_command must be positive")
        if self.max_right_steering_command <= 0:
            raise ValueError("max_right_steering_command must be positive")
        if self.strong_right_preview_threshold_px <= 0.0:
            raise ValueError(
                "strong_right_preview_threshold_px must be positive"
            )
        if self.strong_right_gain < 1.0:
            raise ValueError("strong_right_gain must be at least 1.0")
        if self.right_release_drop_px <= 0.0:
            raise ValueError("right_release_drop_px must be positive")
        if not (
            0 < self.right_release_max_command
            < self.max_right_steering_command
        ):
            raise ValueError(
                "right_release_max_command must be below the right limit"
            )
        if self.max_steering_step_change <= 0:
            raise ValueError("max_steering_step_change must be positive")
        if not 0.0 < self.reversal_ema_alpha <= 1.0:
            raise ValueError("reversal_ema_alpha must be in (0, 1]")
        if self.reversal_preview_gain < self.kp_preview:
            raise ValueError(
                "reversal_preview_gain must be at least kp_preview"
            )
        if self.reversal_preview_threshold_px <= 0.0:
            raise ValueError("reversal_preview_threshold_px must be positive")
        if self.reversal_step_change <= 0:
            raise ValueError("reversal_step_change must be positive")
        if self.right_reversal_preview_gain < self.kp_preview:
            raise ValueError(
                "right_reversal_preview_gain must be at least kp_preview"
            )
        if self.right_reversal_step_change <= 0:
            raise ValueError("right_reversal_step_change must be positive")
        if self.reversal_boost_cycles <= 0:
            raise ValueError("reversal_boost_cycles must be positive")
        if self.preview_direction_confirm_cycles <= 0:
            raise ValueError(
                "preview_direction_confirm_cycles must be positive"
            )
        if not (
            -self.max_left_steering_command
            <= self.steering_trim
            <= self.max_right_steering_command
        ):
            raise ValueError("steering_trim is outside the steering range")
        if not 0 <= self.min_speed <= self.base_speed <= 255:
            raise ValueError("speed must satisfy 0 <= min <= base <= 255")
        if self.speed_reduction_per_step < 0.0:
            raise ValueError("speed_reduction_per_step must be non-negative")
        if self.max_speed_step_change <= 0:
            raise ValueError("max_speed_step_change must be positive")
        if self.preview_speed_px_per_step <= 0.0:
            raise ValueError("preview_speed_px_per_step must be positive")
        if self.path_recovery_confirm_msgs <= 0:
            raise ValueError("path_recovery_confirm_msgs must be positive")
        if self.path_recovery_stable_time <= 0.0:
            raise ValueError("path_recovery_stable_time must be positive")
        if self.green_confirm_msgs <= 0:
            raise ValueError("green_confirm_msgs must be positive")
        if self.traffic_stop_confirm_msgs <= 0:
            raise ValueError("traffic_stop_confirm_msgs must be positive")
        if self.lidar_arm_clear_time < 0.0:
            raise ValueError("lidar_arm_clear_time must be non-negative")

    # ---------------- Inputs ----------------

    def path_callback(self, msg: PathPlanningResult):
        if len(msg.x_points) != len(msg.y_points) or len(msg.x_points) < 2:
            self.invalidate_path("Invalid path size")
            return

        path = []
        for x, y in zip(msg.x_points, msg.y_points):
            point = (float(x), float(y))
            if not all(math.isfinite(value) for value in point):
                self.invalidate_path("Non-finite path point")
                return
            path.append(point)

        path.sort(key=lambda point: point[1])
        now = self.get_clock().now()
        if self.path_data is None:
            if self.path_valid_streak == 0:
                self.path_candidate_started_time = now
            self.path_valid_streak += 1
            self.path_candidate_received_time = now
            recovery_age = (
                now - self.path_candidate_started_time
            ).nanoseconds / 1e9
            if (
                self.path_valid_streak < self.path_recovery_confirm_msgs
                or recovery_age < self.path_recovery_stable_time
            ):
                return

        self.path_data = path
        self.path_received_time = now
        self.path_candidate_started_time = None
        self.path_candidate_received_time = None
        if self.path_invalid_active:
            self.get_logger().info(
                "Path recovered after "
                f"{self.path_valid_streak} consecutive valid messages"
            )
        self.path_invalid_active = False
        self.path_valid_streak = self.path_recovery_confirm_msgs

    def invalidate_path(self, reason):
        should_log = not self.path_invalid_active
        self.path_data = None
        self.path_received_time = None
        self.path_valid_streak = 0
        self.path_candidate_started_time = None
        self.path_candidate_received_time = None
        self.path_invalid_active = True
        if should_log:
            self.get_logger().warn(f"{reason}; vehicle will stop")

    def traffic_light_callback(self, msg: String):
        if self.debug_stop_on_traffic_light:
            if msg.data != "None":
                self.traffic_stop_streak += 1
                if (
                    self.traffic_stop_streak
                    >= self.traffic_stop_confirm_msgs
                ):
                    if not self.traffic_stop_latched:
                        self.get_logger().info(
                            f"Traffic light detected ({msg.data}); stopping"
                        )
                    self.traffic_stop_latched = True
            else:
                self.traffic_stop_streak = 0
            return

        if self.green_latched:
            return
        if msg.data == "Green":
            self.green_streak += 1
            if self.green_streak >= self.green_confirm_msgs:
                self.green_latched = True
                self.get_logger().info("Green confirmed; driving is allowed")
        else:
            self.green_streak = 0

    def lidar_callback(self, msg: Bool):
        self.lidar_obstacle = bool(msg.data)

    def update_lidar_stop_arming(self):
        if (
            self.debug_bypass_lidar
            or not self.green_latched
            or not self.drive_started
            or self.lidar_stop_armed
        ):
            return

        if self.lidar_obstacle:
            self.lidar_clear_started_time = None
            return

        now = self.get_clock().now()
        if self.lidar_clear_started_time is None:
            self.lidar_clear_started_time = now
            return

        clear_time = (now - self.lidar_clear_started_time).nanoseconds / 1e9
        if clear_time >= self.lidar_arm_clear_time:
            self.lidar_stop_armed = True
            self.get_logger().info("LiDAR finish stop is armed")

    # ---------------- Path controller ----------------

    def path_is_fresh(self):
        if self.path_data is None or self.path_received_time is None:
            return False
        age_seconds = (
            self.get_clock().now() - self.path_received_time
        ).nanoseconds / 1e9
        return 0.0 <= age_seconds <= self.path_timeout

    def path_x_at_y(self, y_query):
        if not self.path_data:
            return None
        y_values = np.asarray(
            [point[1] for point in self.path_data], dtype=float
        )
        x_values = np.asarray(
            [point[0] for point in self.path_data], dtype=float
        )
        return float(np.interp(float(y_query), y_values, x_values))

    @staticmethod
    def update_ema(previous, current, alpha):
        if previous is None:
            return float(current)
        return alpha * float(current) + (1.0 - alpha) * previous

    def update_preview_direction_state(self, preview_bend):
        if preview_bend >= self.reversal_preview_threshold_px:
            direction = 1
        elif preview_bend <= -self.reversal_preview_threshold_px:
            direction = -1
        else:
            direction = 0

        if direction == 0 or direction == self.stable_preview_direction:
            self.preview_candidate_direction = 0
            self.preview_candidate_count = 0
            return

        if direction == self.preview_candidate_direction:
            self.preview_candidate_count += 1
        else:
            self.preview_candidate_direction = direction
            self.preview_candidate_count = 1

        if (
            self.preview_candidate_count
            < self.preview_direction_confirm_cycles
        ):
            return

        previous_direction = self.stable_preview_direction
        self.stable_preview_direction = direction
        self.preview_candidate_direction = 0
        self.preview_candidate_count = 0

        # 조향값이 이미 0으로 풀렸더라도 프리뷰 방향 이력으로 S자 반전을 잡는다.
        if previous_direction != 0 and previous_direction != direction:
            self.reversal_target_direction = direction
            self.reversal_boost_remaining = self.reversal_boost_cycles

    def compute_steering(self):
        x_near = self.path_x_at_y(LATERAL_ERR_Y)
        x_mid = self.path_x_at_y(PREVIEW_MID_Y)
        x_far = self.path_x_at_y(PREVIEW_FAR_Y)
        if x_near is None or x_mid is None or x_far is None:
            return None

        # y=105는 실제 차선 검출점이므로 spline 중간 overshoot 영향을 피한다.
        lateral_error = float(
            np.clip(x_near - LANE_CENTER_X, -150.0, 150.0)
        )
        slope_deg = math.degrees(
            math.atan2(x_near - LANE_CENTER_X, CAR_Y - LATERAL_ERR_Y)
        )
        slope_deg = float(np.clip(slope_deg, -45.0, 45.0))

        # 먼 두 점이 가까운 점보다 얼마나 휘었는지만 프리뷰로 사용한다.
        preview_bend = (x_mid - x_near) + (x_far - x_near)
        preview_bend = float(np.clip(preview_bend, -200.0, 200.0))
        self.raw_preview_bend = preview_bend

        self.update_preview_direction_state(preview_bend)
        if self.stable_preview_direction > 0 and preview_bend > 0.0:
            self.right_preview_peak = max(
                self.right_preview_peak, preview_bend
            )
            self.right_release_active = (
                self.right_preview_peak
                - preview_bend
                >= self.right_release_drop_px
            )
        else:
            self.right_preview_peak = 0.0
            self.right_release_active = False

        self.reversal_active = (
            self.reversal_target_direction != 0
            and self.reversal_boost_remaining > 0
        )
        ema_alpha = (
            self.reversal_ema_alpha
            if self.reversal_active
            else self.ema_alpha
        )
        preview_alpha = (
            self.reversal_ema_alpha
            if self.reversal_active
            else self.ema_alpha_preview
        )

        self.ema_lateral_error = self.update_ema(
            self.ema_lateral_error, lateral_error, ema_alpha
        )
        self.ema_slope = self.update_ema(
            self.ema_slope, slope_deg, ema_alpha
        )
        self.ema_preview = self.update_ema(
            self.ema_preview,
            preview_bend,
            preview_alpha,
        )

        if self.reversal_active:
            preview_gain = (
                self.right_reversal_preview_gain
                if self.reversal_target_direction > 0
                else self.reversal_preview_gain
            )
        else:
            preview_gain = self.kp_preview
        steering_demand = (
            self.kp_lateral
            * (self.ema_lateral_error / LATERAL_NORM_PX)
            + self.kh_slope * self.ema_slope
            + preview_gain * (self.ema_preview / LATERAL_NORM_PX)
        )
        # 실차에서 좌회전 조향이 오래 유지되는 비대칭을 완화한다.
        if steering_demand < 0.0:
            steering_demand *= self.left_steering_gain
        self.strong_right_active = (
            steering_demand > 0.0
            and preview_bend >= self.strong_right_preview_threshold_px
        )
        if self.strong_right_active:
            steering_demand *= self.strong_right_gain
        self.raw_steering_demand = float(steering_demand)

        if abs(steering_demand) < self.deadband:
            target_command = 0
        else:
            target_command = int(round(steering_demand))

        target_command += self.steering_trim
        target_command = max(
            -self.max_left_steering_command,
            min(self.max_right_steering_command, target_command),
        )
        if self.right_release_active:
            target_command = min(
                target_command, self.right_release_max_command
            )

        delta = target_command - self.previous_steering_command
        if self.reversal_active:
            step_change = (
                self.right_reversal_step_change
                if self.reversal_target_direction > 0
                else self.reversal_step_change
            )
        else:
            step_change = self.max_steering_step_change
        delta = max(
            -step_change,
            min(step_change, delta),
        )
        command = self.previous_steering_command + delta
        self.previous_steering_command = int(command)
        if (
            self.reversal_active
            and command * self.reversal_target_direction >= 2
        ):
            self.reversal_boost_remaining = 0
            self.reversal_target_direction = 0
        elif self.reversal_boost_remaining > 0:
            self.reversal_boost_remaining -= 1
            if self.reversal_boost_remaining == 0:
                self.reversal_target_direction = 0
        return int(command)

    def compute_speed(self, steering_command):
        steering_limit = (
            self.max_right_steering_command
            if self.raw_steering_demand >= 0.0
            else self.max_left_steering_command
        )
        demand = max(
            abs(steering_command),
            min(steering_limit, abs(self.raw_steering_demand)),
            min(
                steering_limit,
                abs(self.raw_preview_bend)
                / self.preview_speed_px_per_step,
            ),
        )
        speed = self.base_speed - self.speed_reduction_per_step * demand
        return int(round(max(self.min_speed, speed)))

    # ---------------- Decision and output ----------------

    def reset_controller(self):
        self.ema_lateral_error = None
        self.ema_slope = None
        self.ema_preview = None
        self.previous_steering_command = 0
        self.raw_steering_demand = 0.0
        self.raw_preview_bend = 0.0
        self.reversal_boost_remaining = 0
        self.reversal_active = False
        self.reversal_target_direction = 0
        self.stable_preview_direction = 0
        self.preview_candidate_direction = 0
        self.preview_candidate_count = 0
        self.strong_right_active = False
        self.right_preview_peak = 0.0
        self.right_release_active = False

    def stop_vehicle(self, reset_controller=False):
        self.steering_command = 0
        self.left_speed_command = 0
        self.right_speed_command = 0
        self.previous_steering_command = 0
        if reset_controller:
            self.reset_controller()

    def follow_path(self):
        steering = self.compute_steering()
        if steering is None:
            self.stop_vehicle(reset_controller=True)
            return False

        target_speed = self.compute_speed(steering)
        # 고속 설정에서도 출발 가속은 단계적으로, 감속과 정지는 즉시 적용한다.
        speed = min(
            target_speed,
            self.left_speed_command + self.max_speed_step_change,
        )
        self.steering_command = steering
        self.left_speed_command = speed
        self.right_speed_command = speed

        self.control_log_counter = (self.control_log_counter + 1) % 10
        if self.control_log_counter == 0:
            self.get_logger().info(
                "control: "
                f"lat={self.ema_lateral_error:.1f}px, "
                f"preview={self.ema_preview:.1f}px, "
                f"preview_raw={self.raw_preview_bend:.1f}px, "
                f"raw={self.raw_steering_demand:.2f}, "
                f"trim={self.steering_trim}, "
                f"out={steering}, speed={speed}, "
                f"reversal={self.reversal_active}, "
                f"preview_dir={self.stable_preview_direction}, "
                f"strong_right={self.strong_right_active}, "
                f"right_release={self.right_release_active}"
            )
        return True

    def set_state(self, state):
        if state != self.last_state:
            self.get_logger().info(f"motion state: {state}")
            self.last_state = state

    def timer_callback(self):
        self.update_lidar_stop_arming()
        if self.lidar_obstacle and self.lidar_stop_armed:
            self.lidar_stop_latched = True

        if self.traffic_stop_latched:
            self.stop_vehicle()
            self.set_state("STOP_TRAFFIC_LIGHT_LATCHED")
        elif self.lidar_stop_latched:
            self.stop_vehicle()
            self.set_state("STOP_LIDAR_LATCHED")
        elif not self.green_latched:
            self.stop_vehicle(reset_controller=True)
            self.set_state(
                f"WAIT_GREEN({self.green_streak}/{self.green_confirm_msgs})"
            )
        elif not self.path_is_fresh():
            candidate_is_fresh = False
            if self.path_candidate_received_time is not None:
                candidate_age = (
                    self.get_clock().now()
                    - self.path_candidate_received_time
                ).nanoseconds / 1e9
                candidate_is_fresh = (
                    0.0 <= candidate_age <= self.path_timeout
                )
            if not candidate_is_fresh:
                self.invalidate_path("Path timeout")
            self.stop_vehicle(reset_controller=True)
            self.set_state("STOP_PATH_TIMEOUT")
        elif self.follow_path():
            if not self.drive_started:
                self.drive_started = True
                self.lidar_clear_started_time = None
                self.get_logger().info(
                    "Driving started; LiDAR arming timer can begin"
                )
            self.set_state("FOLLOW_PATH")
        else:
            self.set_state("STOP_INVALID_PATH")

        self.publish_motion_command()

    def publish_motion_command(self):
        message = MotionCommand()
        message.steering = int(self.steering_command)
        message.left_speed = int(self.left_speed_command)
        message.right_speed = int(self.right_speed_command)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = MotionPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_vehicle(reset_controller=True)
            node.publish_motion_command()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
