#!/usr/bin/env python3
"""차량 중심선의 버드아이 x 좌표(LANE_CENTER_X / CAR_CENTER_POINT[0])를 실측한다.

배경:
    현재 코드는 LANE_CENTER_X = 320.0, CAR_CENTER_POINT = (320, 179) 로
    "카메라 광학 중심 = 차량 중심선" 을 가정한다.
    카메라가 차량 중심보다 좌/우로 치우쳐 장착되면 이 가정이 깨지고,
    차는 차선 중앙이 아니라 '카메라가 중앙이라고 믿는 선' 을 따라간다.
    (= 항상 한쪽으로 치우쳐 주행)

측정 방법:
    1. 바닥에 직선 테이프를 붙이고, 차량의 앞/뒤 차축 중심이 그 테이프 위에 오도록 차를 세운다.
       (테이프는 차 앞쪽으로 2~3 m 이상 뻗어 있어야 한다)
    2. 이 스크립트를 실행한다.
    3. 'bird' 창에서 초록 세로선을 바닥 테이프와 겹치도록 좌우로 옮긴다.
       - 마우스 왼쪽 클릭: 그 위치로 즉시 이동
       - a / d : 1 px 이동,  A / D (Shift) : 10 px 이동
    4. 겹쳤을 때 출력되는 x 값이 곧 차량 중심선의 버드아이 x 다.
    5. q 로 종료하면 최종값과 반영할 파일 위치를 출력한다.

사용법:
    python3 find_car_center.py [카메라번호]      # 기본 2
"""
import sys

import cv2
import numpy as np

CAM = int(sys.argv[1]) if len(sys.argv) > 1 else 2
W, H = 640, 480

# lane_info_extractor_node.py 와 반드시 동일해야 하는 값들
SRC_MAT = np.float32([[238, 316], [402, 313], [501, 476], [155, 476]])
DST_MAT = np.float32([[round(W * 0.3), 0], [round(W * 0.7), 0],
                      [round(W * 0.7), H], [round(W * 0.3), H]])
CUTTING_IDX = 300          # ROI = bird[300:]
DEFAULT_CENTER = 320       # 현재 코드가 쓰는 값

M = cv2.getPerspectiveTransform(SRC_MAT, DST_MAT)
MINV = cv2.getPerspectiveTransform(DST_MAT, SRC_MAT)

state = {"x": DEFAULT_CENTER}


def on_mouse(event, mx, my, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        state["x"] = int(np.clip(mx, 0, W - 1))


def bird_to_raw(x, y):
    p = MINV @ np.array([float(x), float(y), 1.0])
    p /= p[2]
    return int(round(p[0])), int(round(p[1]))


def main():
    cap = cv2.VideoCapture(CAM)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    if not cap.isOpened():
        print("카메라 %d 를 열 수 없습니다. ls /dev/video* 로 확인하세요." % CAM)
        return 1

    cv2.namedWindow("bird")
    cv2.setMouseCallback("bird", on_mouse)

    print("=" * 74)
    print(" 차량 중심선 버드아이 x 실측   (카메라 %d)" % CAM)
    print(" 마우스 클릭 = 그 위치로 이동 | a/d = 1px | A/D = 10px | r = 320 복귀 | q = 종료")
    print("=" * 74)

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        frame = cv2.resize(frame, (W, H))

        bird = cv2.warpPerspective(frame, M, (W, H))
        x = state["x"]

        # --- raw: 버드뷰 세로선을 원본으로 역투영해서 그린다 (바닥 테이프와 눈으로 맞추기 위함) ---
        raw = frame.copy()
        cv2.polylines(raw, [SRC_MAT.astype(np.int32)], True, (255, 200, 0), 1)   # 버드아이 변환 영역
        p_far = bird_to_raw(x, CUTTING_IDX)
        p_near = bird_to_raw(x, H - 1)
        cv2.line(raw, p_far, p_near, (0, 255, 0), 2)
        c_far = bird_to_raw(DEFAULT_CENTER, CUTTING_IDX)
        c_near = bird_to_raw(DEFAULT_CENTER, H - 1)
        cv2.line(raw, c_far, c_near, (0, 0, 255), 1)                            # 기존 가정(320) 참고선

        # --- bird: 측정선(초록) + 기존값(빨강) ---
        b = bird.copy()
        cv2.line(b, (DEFAULT_CENTER, 0), (DEFAULT_CENTER, H), (0, 0, 255), 1)
        cv2.line(b, (x, 0), (x, H), (0, 255, 0), 2)
        cv2.line(b, (0, CUTTING_IDX), (W, CUTTING_IDX), (255, 255, 0), 1)       # ROI 시작선
        cv2.putText(b, "x=%d  (offset %+d px from 320)" % (x, x - DEFAULT_CENTER),
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(b, "ROI starts here", (10, CUTTING_IDX - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

        # --- roi: 실제로 제어가 보는 영역 ---
        roi = bird[CUTTING_IDX:].copy()
        cv2.line(roi, (DEFAULT_CENTER, 0), (DEFAULT_CENTER, roi.shape[0]), (0, 0, 255), 1)
        cv2.line(roi, (x, 0), (x, roi.shape[0]), (0, 255, 0), 2)

        cv2.imshow("raw (green=측정선, red=현재값320, blue=버드아이영역)", raw)
        cv2.imshow("bird", b)
        cv2.imshow("roi (제어가 보는 영역)", roi)

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        elif k == ord('a'):
            state["x"] = max(0, x - 1)
        elif k == ord('d'):
            state["x"] = min(W - 1, x + 1)
        elif k == ord('A'):
            state["x"] = max(0, x - 10)
        elif k == ord('D'):
            state["x"] = min(W - 1, x + 10)
        elif k == ord('r'):
            state["x"] = DEFAULT_CENTER

    cap.release()
    cv2.destroyAllWindows()

    x = state["x"]
    off = x - DEFAULT_CENTER
    print("\n" + "=" * 74)
    print(" 측정 결과: 차량 중심선 버드아이 x = %d   (기존 320 대비 %+d px)" % (x, off))
    if off == 0:
        print(" -> 기존값과 동일. 수정 불필요.")
    else:
        side = "왼쪽" if off < 0 else "오른쪽"
        cam_side = "오른쪽" if off < 0 else "왼쪽"
        print(" -> 차량 중심선이 이미지 중앙보다 %s 에 있다." % side)
        print("    = 카메라가 차량 중심보다 %s 으로 치우쳐 장착되어 있다는 뜻." % cam_side)
        print()
        print(" 반영할 곳 (두 군데 값이 반드시 같아야 한다):")
        print("   1) decision_making_pkg/motion_planner_node.py.dev : LANE_CENTER_X = %.1f" % x)
        print("   2) decision_making_pkg/path_planner_node.py       : CAR_CENTER_POINT = (%d, 179)" % x)
    print("=" * 74)
    return 0


if __name__ == "__main__":
    sys.exit(main())
