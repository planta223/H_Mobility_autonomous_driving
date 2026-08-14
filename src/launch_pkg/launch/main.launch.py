from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('base_speed', default_value='240'),
        DeclareLaunchArgument('min_speed', default_value='140'),
        DeclareLaunchArgument('s_curve_speed_cap', default_value='170'),
        DeclareLaunchArgument(
            's_curve_left_steering_gain', default_value='0.70'
        ),
        DeclareLaunchArgument(
            's_curve_max_left_steering_command', default_value='5'
        ),
        DeclareLaunchArgument(
            'left_reversal_min_command', default_value='3'
        ),
        DeclareLaunchArgument(
            'left_reversal_preview_threshold_px', default_value='35.0'
        ),
        DeclareLaunchArgument(
            'left_reversal_boost_cycles', default_value='10'
        ),
        Node(
            package='camera_perception_pkg',
            executable='image_publisher_node',
            name='image_publisher_node',
            output='screen'
        ),
        Node(
            package='camera_perception_pkg',
            executable='yolov8_node',
            name='yolov8_node',
            output='screen'
        ),
        Node(
            package='camera_perception_pkg',
            executable='lane_info_extractor_node',
            name='lane_info_extractor_node',
            output='screen'
        ),
        # 신호등 색을 'Red'/'Yellow'/'Green'/'Unknown'/'None' 문자열로 발행하는 노드.
        # motion_planner는 Red를 연속 확인한 동안만 차량을 정지한다.
        Node(
            package='camera_perception_pkg',
            executable='traffic_light_detector_node',
            name='traffic_light_detector_node',
            output='screen'
        ),
        # 라이다 3노드. lidar_publisher -> lidar_processor -> lidar_obstacle_detector_node.
        Node(
            package='lidar_perception_pkg',
            executable='lidar_publisher_node',
            name='lidar_publisher_node',
            output='screen'
        ),
        Node(
            package='lidar_perception_pkg',
            executable='lidar_processor_node',
            name='lidar_processor_node',
            output='screen'
        ),
        Node(
            package='lidar_perception_pkg',
            executable='lidar_obstacle_detector_node',
            name='lidar_obstacle_detector_node',
            output='screen'
        ),
        Node(
            package='decision_making_pkg',
            executable='motion_planner_node',
            name='motion_planner_node',
            output='screen',
            parameters=[{
                'base_speed': ParameterValue(
                    LaunchConfiguration('base_speed'), value_type=int
                ),
                'min_speed': ParameterValue(
                    LaunchConfiguration('min_speed'), value_type=int
                ),
                's_curve_speed_cap': ParameterValue(
                    LaunchConfiguration('s_curve_speed_cap'), value_type=int
                ),
                's_curve_left_steering_gain': ParameterValue(
                    LaunchConfiguration('s_curve_left_steering_gain'),
                    value_type=float
                ),
                's_curve_max_left_steering_command': ParameterValue(
                    LaunchConfiguration('s_curve_max_left_steering_command'),
                    value_type=int
                ),
                'left_reversal_min_command': ParameterValue(
                    LaunchConfiguration('left_reversal_min_command'),
                    value_type=int
                ),
                'left_reversal_preview_threshold_px': ParameterValue(
                    LaunchConfiguration(
                        'left_reversal_preview_threshold_px'
                    ),
                    value_type=float
                ),
                'left_reversal_boost_cycles': ParameterValue(
                    LaunchConfiguration('left_reversal_boost_cycles'),
                    value_type=int
                ),
            }]
        ),
        Node(
            package='decision_making_pkg',
            executable='path_planner_node',
            name='path_planner_node',
            output='screen'
        ),
        # 아두이노로 조향/속도 명령을 내보내는 노드.
        # 아두이노가 연결되어 있지 않으면(/dev/ttyACM0 없음) 이 노드는 실행 즉시 죽는다.
        Node(
            package='serial_communication_pkg',
            executable='serial_sender_node',
            name='serial_sender_node',
            output='screen'
        ),
    ])
