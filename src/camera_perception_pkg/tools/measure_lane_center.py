#!/usr/bin/env python3
"""트랙 직선 구간에 차를 '차선 정중앙'에 세워두고, 인식 파이프라인이 계산하는
차선 중앙 x(버드아이 좌표)를 실측한다. 그 값이 곧 LANE_CENTER_X / CAR_CENTER_POINT[0] 다.

원리:
    차가 차선 정중앙에 있으면  '차선 중앙 x' == '차량 중심선 x' 이다.
    lane_info_extractor_node 와 동일한 경로(draw_edges -> bird -> ROI -> get_lane_center)로
    계산하므로, 여기서 읽은 값을 그대로 상수에 넣으면 된다.

준비:
    1. 트랙 직선 구간에 차를 세운다.
    2. 좌/우 바퀴에서 각 차선(바깥 실선 / 안쪽 점선)까지의 거리를 자로 재서 같게 맞춘다.
       ★ 이 정렬 정확도가 곧 측정 정확도다. 눈대중 말고 반드시 자로 잴 것.
    3. 차체가 차선과 평행한지 확인한다 (앞바퀴/뒷바퀴 모두에서 거리가 같아야 함).

사용법:
    python3 measure_lane_center.py [카메라번호] [프레임수]     # 기본 2, 60

키:
    q 종료 / s 현재까지 결과 출력 / r 수집 초기화
"""
import collections
import statistics
import sys

import cv2
import numpy as np

sys.path.insert(0, "/home/user/ros2_ws/src/camera_perception_pkg")
from camera_perception_pkg.lib import camera_perception_func_lib as CPFL  # noqa: E402
from ultralytics import YOLO  # noqa: E402

CAM = int(sys.argv[1]) if len(sys.argv) > 1 else 2
NFRAMES = int(sys.argv[2]) if len(sys.argv) > 2 else 60

W, H = 640, 480
MODEL = "/home/user/ros2_ws/best_100.pt"

# lane_info_extractor_node.py 와 반드시 동일
DST_MAT = [[round(W * 0.3), 0], [round(W * 0.7), 0], [round(W * 0.7), H], [round(W * 0.3), H]]
SRC_MAT = [[238, 316], [402, 313], [501, 476], [155, 476]]
CUTTING_IDX = 300
TARGET_YS = list(range(5, 155, 50))     # [5, 55, 105]
LANE_WIDTH = 300
DETECTION_THICKNESS = 10
THETA_LIMIT = 70
CURRENT_CENTER = 320                    # 현재 코드가 쓰는 값
FALLBACK = LANE_WIDTH / 2               # get_lane_center 가 검출 실패 시 돌려주는 값(150)


def lane_edge_image(result):
    """draw_edges(cls_name='lane2') 와 동일하게 lane2 마스크의 외곽선만 그린다."""
    img = np.zeros((H, W))
    if result.masks is None:
        return img, 0
    n = 0
    for poly, cls in zip(result.masks.xy, result.boxes.cls):
        if result.names[int(cls)] != "lane2":
            continue
        pts = np.array([[int(p[0]), int(p[1])] for p in poly])
        if len(pts) >= 2:
            img = cv2.polylines(img, [pts], isClosed=True, color=255,
                                thickness=1, lineType=cv2.LINE_AA)
            n += 1
    return img, n


def main():
    cap = cv2.VideoCapture(CAM)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    if not cap.isOpened():
        print("카메라 %d 를 열 수 없습니다." % CAM)
        return 1

    model = YOLO(MODEL)
    samples = {y: collections.deque(maxlen=NFRAMES) for y in TARGET_YS}
    fallbacks = {y: 0 for y in TARGET_YS}
    nodet = 0

    print("=" * 78)
    print(" 차선 중앙 x 실측  (카메라 %d, 최근 %d프레임 집계)" % (CAM, NFRAMES))
    print(" 차를 차선 정중앙에 세우고, 좌우 바퀴~차선 거리를 자로 재서 같게 맞추세요.")
    print(" q 종료 / s 결과출력 / r 초기화")
    print("=" * 78)

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        frame = cv2.resize(frame, (W, H))

        res = model.predict(source=frame, conf=0.5, device="cuda:0", verbose=False)[0]
        edge, nlane = lane_edge_image(res)
        if nlane == 0:
            nodet += 1

        bird = CPFL.bird_convert(edge, srcmat=SRC_MAT, dstmat=DST_MAT)
        roi = CPFL.roi_rectangle_below(bird, cutting_idx=CUTTING_IDX)
        roi = cv2.convertScaleAbs(roi)
        grad = CPFL.dominant_gradient(roi, theta_limit=THETA_LIMIT)

        vis = cv2.cvtColor(roi, cv2.COLOR_GRAY2BGR)
        for y in TARGET_YS:
            cx = CPFL.get_lane_center(roi, detection_height=y,
                                      detection_thickness=DETECTION_THICKNESS,
                                      road_gradient=grad, lane_width=LANE_WIDTH)
            if abs(cx - FALLBACK) < 1e-6:
                fallbacks[y] += 1          # 검출 실패 폴백값은 통계에서 제외
            else:
                samples[y].append(float(cx))
            cv2.circle(vis, (int(round(cx)), y), 4, (0, 255, 0), -1)
            cv2.putText(vis, "y=%d x=%d" % (y, round(cx)), (8, y + 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)

        cv2.line(vis, (CURRENT_CENTER, 0), (CURRENT_CENTER, vis.shape[0]), (0, 0, 255), 1)
        allv = [v for y in TARGET_YS for v in samples[y]]
        if allv:
            med = statistics.median(allv)
            cv2.line(vis, (int(round(med)), 0), (int(round(med)), vis.shape[0]), (255, 0, 255), 2)
            cv2.putText(vis, "median x=%.1f (%+.1f)" % (med, med - CURRENT_CENTER),
                        (8, vis.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)

        cv2.imshow("roi  (green=목표점, red=현재값320, magenta=측정 중앙값)", vis)
        cv2.imshow("edge (lane2 외곽선)", cv2.convertScaleAbs(edge))

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        elif k == ord('r'):
            for y in TARGET_YS:
                samples[y].clear()
                fallbacks[y] = 0
            nodet = 0
            print("  수집 초기화")
        elif k == ord('s'):
            report(samples, fallbacks, nodet, final=False)

    cap.release()
    cv2.destroyAllWindows()
    report(samples, fallbacks, nodet, final=True)
    return 0


def report(samples, fallbacks, nodet, final):
    print("\n" + "=" * 78)
    print(" %-6s %10s %10s %8s %10s" % ("y", "중앙값", "표준편차", "샘플", "검출실패"))
    print(" " + "-" * 52)
    allv = []
    for y in TARGET_YS:
        v = list(samples[y])
        allv += v
        if not v:
            print(" %-6d %10s %10s %8d %10d" % (y, "-", "-", 0, fallbacks[y]))
            continue
        sd = statistics.pstdev(v) if len(v) > 1 else 0.0
        print(" %-6d %10.1f %10.2f %8d %10d"
              % (y, statistics.median(v), sd, len(v), fallbacks[y]))

    if not allv:
        print("\n 유효 샘플이 없습니다. lane2 가 검출되는지 edge 창을 확인하세요.")
        print("=" * 78)
        return

    med = statistics.median(allv)
    off = med - CURRENT_CENTER
    ys_med = [statistics.median(samples[y]) for y in TARGET_YS if samples[y]]
    spread = max(ys_med) - min(ys_med) if len(ys_med) > 1 else 0.0

    print("\n 전체 중앙값 = %.1f   (현재값 320 대비 %+.1f px)" % (med, off))
    print(" y별 중앙값 편차 = %.1f px" % spread)

    if spread > 15:
        print("  !! y별 편차가 큽니다. 차가 차선과 평행하지 않거나 직선 구간이 아닐 수 있습니다.")
        print("     앞바퀴/뒷바퀴에서 차선까지 거리를 각각 재서 평행을 맞춘 뒤 다시 재세요.")
    if nodet:
        print("  ** lane2 미검출 프레임 %d개 (조명/각도 확인)" % nodet)

    if final:
        print("\n 반영할 값 (두 곳이 반드시 같아야 함):")
        print("   1) motion_planner_node.py.dev : LANE_CENTER_X       = %.1f" % med)
        print("   2) path_planner_node.py       : CAR_CENTER_POINT    = (%d, 179)" % round(med))
        if abs(off) < 5:
            print("\n -> 320 과의 차이가 5px 미만입니다. 수정하지 않아도 무방합니다.")
        else:
            side = "왼쪽" if off < 0 else "오른쪽"
            print("\n -> 차선 중앙이 이미지 중앙보다 %s 으로 %.1f px 치우쳐 보입니다." % (side, abs(off)))
            print("    반차선(150px) 대비 %.1f%% 에 해당하는 상시 편향입니다." % (abs(off) / 150 * 100))
    print("=" * 78)


if __name__ == "__main__":
    sys.exit(main())
