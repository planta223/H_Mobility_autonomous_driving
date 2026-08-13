from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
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
        # motion_planner 의 초록불 latch 가 이 토픽에 의존하므로 반드시 켜야 한다.
        # 이 노드가 없으면 traffic_light_data 가 계속 None 이라 차가 영영 출발하지 않는다.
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
            output='screen'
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