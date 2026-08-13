import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSReliabilityPolicy

from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from interfaces_pkg.msg import TargetPoint, LaneInfo, DetectionArray, BoundingBox2D, Detection
from .lib import camera_perception_func_lib as CPFL
# [수정 2026-08-13] lib/__init__.py 가 .pyc 를 직접 로드하므로 원본 .py 수정은 반영되지 않는다.
# get_lane_center 만 수정본으로 교체한다. 나머지 함수는 계속 원본 .pyc 것을 쓴다.
from .lib.lane_center_fix import get_lane_center_fixed

#---------------Variable Setting---------------
# Subscribe할 토픽 이름
SUB_TOPIC_NAME = "detections"

# Publish할 토픽 이름
PUB_TOPIC_NAME = "yolov8_lane_info"
ROI_IMAGE_TOPIC_NAME = "roi_image"  # 추가: ROI 이미지 퍼블리시 토픽

# 화면에 이미지를 처리하는 과정을 띄울것인지 여부: True, 또는 False 중 택1하여 입력
SHOW_IMAGE = True

# [수정 2026-08-13] 아래 두 상수 신설
# 버드아이 상에서의 차선 폭(픽셀). 기존 코드는 300 을 하드코딩했으나,
# pic_data 직진 프레임 69개 실측 결과 중앙값 278 px (표준편차 10) 이었다.
# 이 값은 (1) 단일선/양선 판정 임계(/3) (2) 단일선 모드 오프셋(/2) 두 곳에 쓰인다.
# [재확인 2026-08-13 2차] 행별 실측 중앙값 y=105:280 / y=55:276 / y=5:270 으로
#   행에 따른 차이가 10px 이내였다. 행별로 나눌 필요 없이 278 하나로 유지한다.
LANE_WIDTH = 278

# 차선 검출 실패 시 목표점으로 되돌릴 x (= 차량 중심선의 버드아이 x, 직진).
# path_planner 의 CAR_CENTER_POINT[0] / motion_planner 의 LANE_CENTER_X 와 같은 값이어야 한다.
CAR_CENTER_X = 320

# [수정 2026-08-13 2차] 목표점 y 를 '가까운 곳 -> 먼 곳' 순으로 푼다.
#
# 기존: range(5, 155, 50) -> [5, 55, 105]  (먼 곳부터)
# 변경: [105, 55, 5]                        (가까운 곳부터)
#
# 이유: 단일선 모드에서 "검출된 선이 좌측 경계인가 우측 경계인가" 를 판정하려면 기준점이 필요하다.
#   차량 중심(320)은 가까운 행에서만 타당한 기준이다. 원거리 행(y=5)은 코너에서 차선 전체가
#   화면 중앙을 벗어나므로 320 기준 판정이 뒤집힌다 — pic_data 실측 95.2% 오판.
#   가까운 행부터 풀면 직전 행의 결과를 기준으로 쓸 수 있고, 이 오판이 사라진다.
#
# 발행 순서는 무관하다. path_planner_node 가 y 로 정렬한 뒤 스플라인을 만든다.
TARGET_YS_NEAR_TO_FAR = [105, 55, 5]

# 목표점 사이의 y 간격(px). 위 목록이 등간격이므로 선형 외삽에 그대로 쓴다.
TARGET_Y_STEP = 50
#----------------------------------------------


class Yolov8InfoExtractor(Node):
    def __init__(self):
        super().__init__('lane_info_extractor_node')

        self.sub_topic = self.declare_parameter('sub_detection_topic', SUB_TOPIC_NAME).value
        self.pub_topic = self.declare_parameter('pub_topic', PUB_TOPIC_NAME).value
        self.show_image = self.declare_parameter('show_image', SHOW_IMAGE).value

        self.cv_bridge = CvBridge()

        # QoS settings
        self.qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1
        )

        self.subscriber = self.create_subscription(DetectionArray, self.sub_topic, self.yolov8_detections_callback, self.qos_profile)
        self.publisher = self.create_publisher(LaneInfo, self.pub_topic, self.qos_profile)

        # ROI 이미지 퍼블리셔 추가
        self.roi_image_publisher = self.create_publisher(Image, ROI_IMAGE_TOPIC_NAME, self.qos_profile)

    def yolov8_detections_callback(self, detection_msg: DetectionArray):
        if len(detection_msg.detections) == 0:
            return

        lane2_edge_image = CPFL.draw_edges(detection_msg, cls_name='lane2', color=255)

        (h, w) = (lane2_edge_image.shape[0], lane2_edge_image.shape[1]) #(480, 640)
        dst_mat = [[round(w * 0.3), round(h * 0.0)], [round(w * 0.7), round(h * 0.0)], [round(w * 0.7), h], [round(w * 0.3), h]]
        src_mat = [[238, 316],[402, 313], [501, 476], [155, 476]]

        lane2_bird_image = CPFL.bird_convert(lane2_edge_image, srcmat=src_mat, dstmat=dst_mat)
        roi_image = CPFL.roi_rectangle_below(lane2_bird_image, cutting_idx=300)

        if self.show_image:
            cv2.imshow('lane2_edge_image', lane2_edge_image)
            cv2.imshow('lane2_bird_img', lane2_bird_image)
            cv2.imshow('roi_img', roi_image)
            cv2.waitKey(1)

        # roi_image를 uint8 형식으로 변환
        roi_image = cv2.convertScaleAbs(roi_image)  # 64FC1 -> uint8로 변환

        # roi_image를 ROS Image 메시지로 변환
        try:
            roi_image_msg = self.cv_bridge.cv2_to_imgmsg(roi_image, encoding="mono8")
            # ROI 이미지를 퍼블리시
            self.roi_image_publisher.publish(roi_image_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to convert and publish ROI image: {e}")

        grad = CPFL.dominant_gradient(roi_image, theta_limit=70)

        target_points = []
        # [수정 2026-08-13 2차] 가까운 행부터 풀고, 직전 결과를 단일선 방향 판정 기준으로 넘긴다.
        prev_x = None       # 직전(더 가까운) 행의 결과
        prev_prev_x = None  # 그 전 행의 결과
        for target_point_y in TARGET_YS_NEAR_TO_FAR:
            # 이 행의 예상 x. 두 행이 쌓이면 선형 외삽까지 해서 코너 진행 방향을 반영한다.
            if prev_x is None:
                reference_x = None                      # 가장 가까운 행 -> 차량 중심(320) 기준
            elif prev_prev_x is None:
                reference_x = prev_x                    # 한 점뿐 -> 그대로 유지한다고 가정
            else:
                reference_x = prev_x + (prev_x - prev_prev_x)   # 등간격이므로 1스텝 선형 외삽

            # [수정 2026-08-13] CPFL.get_lane_center -> get_lane_center_fixed
            #   lane_width 를 실측값(278)으로, 검출 실패 폴백을 차량 중심(320)으로
            target_point_x = get_lane_center_fixed(roi_image, detection_height=target_point_y,
                                                detection_thickness=10, road_gradient=grad,
                                                lane_width=LANE_WIDTH, fallback_x=CAR_CENTER_X,
                                                reference_x=reference_x)

            prev_prev_x = prev_x
            prev_x = float(target_point_x)

            target_point = TargetPoint()
            target_point.target_x = round(target_point_x)
            target_point.target_y = round(target_point_y)
            target_points.append(target_point)

        lane = LaneInfo()
        lane.slope = grad
        lane.target_points = target_points

        self.publisher.publish(lane)


def main(args=None):
    rclpy.init(args=args)
    node = Yolov8InfoExtractor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\nshutdown\n\n")
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
