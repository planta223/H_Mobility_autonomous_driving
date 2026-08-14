# H-Mobility ROS 2 Autonomous Driving

비전과 LiDAR를 이용해 H-Mobility 실습 트랙을 주행하는 ROS 2 프로젝트입니다. 이 저장소의 `full-track-demo` 브랜치는 2026 심화과정 코드에서 출발해 차선 추종, S자 조향, 신호등 및 장애물 정지 정책을 실차 주행에 맞게 조정한 최종 시연 상태를 보존합니다.

카메라 노드는 차선과 신호등을 인식하고, RPLidar 노드는 전방 장애물을 감지합니다. Motion Planner가 이 정보를 종합해 속도와 조향 명령을 만들며, Serial 노드가 Arduino로 전달합니다. 차량은 Red 신호가 확인되거나 LiDAR가 현재 장애물을 감지할 때 정지하고, 경로가 일정 시간 유실돼도 안전 정지합니다.

## 실행 환경

- Ubuntu 22.04 / ROS 2 Humble
- Logitech 카메라: `/dev/video2`
- RPLidar: `/dev/ttyUSB0`
- Arduino: `/dev/ttyACM0`
- YOLO 모델: `/home/user/ros2_ws/best_200.pt`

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

## 브랜치
- checkpoint/perfect-fulltrack-20260813: 초기 안정 주행 버전
- checkpoint/fast-perfect-fulltrack-20260813: 중기 고속 주행 버전
- full-track-demo: 최종 주행 버전 (default)

## 미션
- 초기 신호등 RED->GREEN 전환시 출발
- 직선 및 곡선 트랙 추종하며 2바퀴 2차로 주행.
- 2바퀴 도착하면 1차로 장애물 감지 후 정지.

## 결과
- 2분 10초 완주
- 마지막 커브에서 2회 점선 침범

## 출처

본 프로젝트는 [SKKUAutoLab H-Mobility Autonomous Advanced Course](https://github.com/SKKUAutoLab/H-Mobility-Autonomous-Advanced-Course)의 `2026` 브랜치를 기반으로 합니다. 원본 저작권과 [GPL-3.0 License](LICENSE)를 따릅니다.
