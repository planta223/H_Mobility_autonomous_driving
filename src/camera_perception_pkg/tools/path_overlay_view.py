#!/usr/bin/env python3
"""RGB 원본 영상 위에 목표점 + 경로계획 궤적 + 차량 중심선 + 조향 판단을 한 화면에 겹쳐 본다.

"진짜 차량 중앙으로 경로를 추종하는가" 를 눈으로 확인하기 위한 도구.

내부적으로는 실제 노드들과 동일한 계산을 그대로 돌린다:
    yolov8_node          -> best_100.pt 세그멘테이션
    lane_info_extractor  -> lane2 외곽선 -> 버드아이 -> ROI -> get_lane_center (y=5/55/105)
    path_planner         -> 목표점 3개 + CAR_CENTER_POINT 로 CubicSpline, 100점 샘플
    motion_planner(.dev) -> 횡오차 + 기울기 비례 조향

그 결과(ROI 좌표)를 역투영해서 RGB 원본 위에 그린다.

핵심 사용법:
    c 키로 차량 중심 x 를 320(기존) <-> 354.5(실측) 로 토글하며 비교한다.
    중심값이 맞으면, 차선 정중앙에 세운 상태에서 조향이 0 으로 나와야 한다.

사용법:
    python3 path_overlay_view.py [카메라번호] [중심x]      # 기본 2, 354.5

키:
    c        중심 x 토글 (기존 320 <-> 실측값)
    a / d    중심 x 를 1px 이동   (A / D = 10px)
    p        현재 수치를 터미널에 출력
    v        버드아이/ROI 보조창 토글
    q        종료
"""
import sys

import cv2
import numpy as np
from scipy.interpolate import CubicSpline

sys.path.insert(0, "/home/user/ros2_ws/src/camera_perception_pkg")
sys.path.insert(0, "/home/user/ros2_ws/src/decision_making_pkg")
from camera_perception_pkg.lib import camera_perception_func_lib as CPFL  # noqa: E402
from decision_making_pkg.lib import decision_making_func_lib as DMFL  # noqa: E402
from ultralytics import YOLO  # noqa: E402

CAM = int(sys.argv[1]) if len(sys.argv) > 1 else 2
MEASURED_CENTER = float(sys.argv[2]) if len(sys.argv) > 2 else 354.5
LEGACY_CENTER = 320.0

W, H = 640, 480
MODEL = "/home/user/ros2_ws/best_100.pt"

# lane_info_extractor_node.py 와 동일
DST_MAT = [[round(W * 0.3), 0], [round(W * 0.7), 0], [round(W * 0.7), H], [round(W * 0.3), H]]
SRC_MAT = [[238, 316], [402, 313], [501, 476], [155, 476]]
CUTTING_IDX = 300
TARGET_YS = list(range(5, 155, 50))       # [5, 55, 105]
LANE_WIDTH = 300
CAR_Y = 179                                # path_planner 의 CAR_CENTER_POINT[1]

# motion_planner_node.py.dev 튜닝 상수 (동일하게 유지할 것)
KP_LATERAL, KH_SLOPE = 5.0, 0.08
LATERAL_NORM_PX, DEADBAND = 150.0, 0.6
LEFT_GAIN, MAX_STEER = 1.15, 7
LATERAL_ERR_Y, SLOPE_FAR_Y, SLOPE_NEAR_Y = 105, 105, 179

MINV = cv2.getPerspectiveTransform(np.float32(DST_MAT), np.float32(SRC_MAT))

# 색 (BGR)
C_PATH = (0, 255, 255)      # 노랑  - 계획 경로
C_TARGET = (0, 255, 0)      # 초록  - 목표점
C_CENTER = (255, 0, 255)    # 자홍  - 차량 중심선 (현재 설정)
C_LEGACY = (0, 0, 255)      # 빨강  - 기존값 320
C_ROI = (255, 200, 0)       # 하늘  - 버드아이 영역


def roi_to_raw(x, y_roi):
    """ROI 좌표 -> 버드아이 -> 원본 RGB 좌표"""
    p = MINV @ np.array([float(x), float(y_roi + CUTTING_IDX), 1.0])
    p /= p[2]
    return int(round(p[0])), int(round(p[1]))


def lane_edge_image(res):
    img = np.zeros((H, W))
    if res.masks is None:
        return img, 0
    n = 0
    for poly, cls in zip(res.masks.xy, res.boxes.cls):
        if res.names[int(cls)] != "lane2":
            continue
        pts = np.array([[int(p[0]), int(p[1])] for p in poly])
        if len(pts) >= 2:
            img = cv2.polylines(img, [pts], True, 255, 1, cv2.LINE_AA)
            n += 1
    return img, n


def plan_path(targets, center_x):
    """path_planner_node.py 와 동일: 목표점 + 차량중심점으로 CubicSpline, 100점 샘플."""
    ys = [y for y, _ in targets] + [CAR_Y]
    xs = [x for _, x in targets] + [center_x]
    order = sorted(zip(ys, xs))
    ys = [a for a, _ in order]
    xs = [b for _, b in order]
    if len(set(ys)) < 3:
        return None
    cs = CubicSpline(ys, xs, bc_type="natural")
    y_new = np.linspace(min(ys), max(ys), 100)
    return list(zip(cs(y_new).tolist(), y_new.tolist()))


def path_x_at_y(path, yq):
    ys = np.array([p[1] for p in path])
    xs = np.array([p[0] for p in path])
    return float(np.interp(float(yq), ys, xs))


def compute_steer(path, center_x):
    """motion_planner_node.py.dev 의 조향 산출 (EMA/변화율 제한은 제외한 순간값)."""
    x_err = path_x_at_y(path, LATERAL_ERR_Y)
    x_far = path_x_at_y(path, SLOPE_FAR_Y)
    x_near = path_x_at_y(path, SLOPE_NEAR_Y)
    slope = DMFL.calculate_slope_between_points((x_far, SLOPE_FAR_Y), (x_near, SLOPE_NEAR_Y))
    if not isinstance(slope, (int, float)) or not np.isfinite(slope):
        slope = 0.0
    lat_err = x_err - center_x
    raw = KP_LATERAL * (lat_err / LATERAL_NORM_PX) + KH_SLOPE * float(slope)
    if raw < 0:
        raw = -(abs(raw) * LEFT_GAIN)
    steer = 0 if abs(raw) < DEADBAND else int(max(-MAX_STEER, min(MAX_STEER, round(raw))))
    return lat_err, float(slope), raw, steer


def draw_vline(img, x, color, thick):
    """ROI 상의 세로선을 원본에 역투영해 그린다."""
    p0 = roi_to_raw(x, 0)
    p1 = roi_to_raw(x, H - 1 - CUTTING_IDX)
    cv2.line(img, p0, p1, color, thick)


def main():
    cap = cv2.VideoCapture(CAM)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    if not cap.isOpened():
        print("카메라 %d 를 열 수 없습니다." % CAM)
        return 1

    model = YOLO(MODEL)
    center_x = MEASURED_CENTER
    show_aux = False

    print("=" * 78)
    print(" RGB 위 경로 오버레이   카메라 %d" % CAM)
    print(" 노랑=계획경로  초록=목표점  자홍=차량중심(현재 %.1f)  빨강=기존320  하늘=버드아이영역"
          % center_x)
    print(" c=중심토글  a/d=1px  A/D=10px  p=수치출력  v=보조창  q=종료")
    print("=" * 78)

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        frame = cv2.resize(frame, (W, H))

        res = model.predict(source=frame, conf=0.5, device="cuda:0", verbose=False)[0]
        edge, nlane = lane_edge_image(res)
        bird = CPFL.bird_convert(edge, srcmat=SRC_MAT, dstmat=DST_MAT)
        roi = cv2.convertScaleAbs(CPFL.roi_rectangle_below(bird, cutting_idx=CUTTING_IDX))
        grad = CPFL.dominant_gradient(roi, theta_limit=70)

        targets = []
        for y in TARGET_YS:
            cx = CPFL.get_lane_center(roi, detection_height=y, detection_thickness=10,
                                      road_gradient=grad, lane_width=LANE_WIDTH)
            targets.append((y, float(cx)))

        vis = frame.copy()
        cv2.polylines(vis, [np.array(SRC_MAT, np.int32)], True, C_ROI, 1)
        draw_vline(vis, LEGACY_CENTER, C_LEGACY, 1)
        draw_vline(vis, center_x, C_CENTER, 2)

        path = plan_path(targets, center_x)
        info = ""
        if path is not None:
            pts = np.array([roi_to_raw(x, y) for x, y in path], np.int32)
            cv2.polylines(vis, [pts], False, C_PATH, 2)
            lat, slope, raw, steer = compute_steer(path, center_x)
            info = "lat_err=%+6.1f px  slope=%+5.1f  raw=%+5.2f  STEER=%+d" % (lat, slope, raw, steer)

        for y, x in targets:
            px, py = roi_to_raw(x, y)
            cv2.circle(vis, (px, py), 5, C_TARGET, -1)
            cv2.circle(vis, (px, py), 5, (0, 0, 0), 1)

        # 차량 중심점(CAR_CENTER_POINT) 위치
        cxp, cyp = roi_to_raw(center_x, CAR_Y)
        cv2.drawMarker(vis, (cxp, cyp), C_CENTER, cv2.MARKER_TILTED_CROSS, 14, 2)

        big = cv2.resize(vis, (W * 3 // 2, H * 3 // 2))
        cv2.rectangle(big, (0, 0), (big.shape[1], 58), (0, 0, 0), -1)
        # OpenCV putText 는 한글을 렌더링하지 못하므로 화면 문자열은 ASCII 만 쓴다.
        cv2.putText(big, "center_x=%.1f (vs320 %+.1f)  lane2=%d" % (center_x, center_x - 320, nlane),
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, C_CENTER, 2)
        cv2.putText(big, info if info else "NO PATH (lane2 not detected)",
                    (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255) if info else (0, 0, 255), 2)
        cv2.imshow("path overlay on RGB", big)

        if show_aux:
            aux = cv2.cvtColor(roi, cv2.COLOR_GRAY2BGR)
            if path is not None:
                for x, y in path:
                    cv2.circle(aux, (int(round(x)), int(round(y))), 1, C_PATH, -1)
            for y, x in targets:
                cv2.circle(aux, (int(round(x)), y), 4, C_TARGET, -1)
            cv2.line(aux, (int(center_x), 0), (int(center_x), aux.shape[0]), C_CENTER, 2)
            cv2.line(aux, (int(LEGACY_CENTER), 0), (int(LEGACY_CENTER), aux.shape[0]), C_LEGACY, 1)
            cv2.imshow("roi", aux)
        else:
            try:
                cv2.destroyWindow("roi")
            except cv2.error:
                pass

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        elif k == ord('c'):
            center_x = LEGACY_CENTER if center_x != LEGACY_CENTER else MEASURED_CENTER
            print("  중심 x -> %.1f" % center_x)
        elif k == ord('a'):
            center_x -= 1
        elif k == ord('d'):
            center_x += 1
        elif k == ord('A'):
            center_x -= 10
        elif k == ord('D'):
            center_x += 10
        elif k == ord('v'):
            show_aux = not show_aux
        elif k == ord('p'):
            print("  center_x=%.1f  목표점=%s  %s"
                  % (center_x, [(y, round(x, 1)) for y, x in targets], info))

    cap.release()
    cv2.destroyAllWindows()
    print("\n최종 center_x = %.1f  (320 대비 %+.1f)" % (center_x, center_x - 320))
    return 0


if __name__ == "__main__":
    sys.exit(main())
