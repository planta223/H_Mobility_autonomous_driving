# H-Mobility ROS 2 Autonomous Driving

비전과 LiDAR를 이용해 H-Mobility 실습 트랙을 주행하는 ROS 2 프로젝트입니다. 이 저장소의 `full-track-demo` 브랜치는 2026 심화과정 코드에서 출발해 차선 추종, S자 조향, 신호등 및 장애물 정지 정책을 실차 주행에 맞게 조정한 최종 시연 상태를 보존합니다.

카메라 노드는 차선과 신호등을 인식하고, RPLidar 노드는 전방 장애물을 감지합니다. Motion Planner가 이 정보를 종합해 속도와 조향 명령을 만들며, Serial 노드가 Arduino로 전달합니다. 차량은 Red 신호가 확인되거나 LiDAR가 현재 장애물을 감지할 때 정지하고, 경로가 일정 시간 유실돼도 안전 정지합니다.

## 실행 환경

- Ubuntu 22.04 / ROS 2 Humble
- Logitech 카메라: `/dev/video2`
- RPLidar: `/dev/ttyUSB0`
- Arduino: `/dev/ttyACM0`
- YOLO 모델: `/home/user/ros2_ws/best_200.pt`

`best_200.pt`는 실행에 필요하지만 저장소에는 포함하지 않았습니다. 모델을 위 경로에 별도로 배치하고 카메라·LiDAR·Arduino 장치 번호와 권한을 확인하세요.

## 빌드 및 실행

```bash
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch launch_pkg main.launch.py
```

주요 주행 파라미터는 launch 인자로 임시 조정할 수 있습니다.

```bash
ros2 launch launch_pkg main.launch.py \
  s_curve_left_steering_gain:=0.70 \
  s_curve_speed_cap:=170
```

실차 실행 전에는 조향 중심, 비상 정지, 센서 토픽과 직렬 통신을 먼저 점검하고 안전한 공간에서 테스트하세요.

## 출처

본 프로젝트는 [SKKUAutoLab H-Mobility Autonomous Advanced Course](https://github.com/SKKUAutoLab/H-Mobility-Autonomous-Advanced-Course)의 `2026` 브랜치를 기반으로 합니다. 원본 저작권과 [GPL-3.0 License](LICENSE)를 따릅니다.
