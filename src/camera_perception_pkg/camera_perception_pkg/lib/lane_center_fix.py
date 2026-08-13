"""get_lane_center() 수정본  (2026-08-13)

[왜 별도 파일인가]
    lib/__init__.py 는 camera_perception_func_lib.py 가 아니라
    camera_perception_func_lib.cpython-310.pyc 를 marshal 로 직접 로드한다.

        camera_perception_func_lib = get_pyc("camera_perception_func_lib.cpython-310.pyc")

    따라서 같은 폴더의 .py 를 고쳐도 실행에 전혀 반영되지 않는다.
    벤더가 배포한 .pyc 를 건드리지 않기 위해, 수정이 필요한 함수만 여기에 다시 구현하고
    호출 지점(lane_info_extractor_node.py)에서 이 함수를 쓰도록 바꿨다.
    나머지 함수(bird_convert, dominant_gradient 등)는 계속 원본 .pyc 것을 쓴다.

[원본 대비 수정 3건]
    1. 검출 실패 폴백값
       원본: return lane_width/2            -> 300/2 = 150. ROI 폭 640 에서 극좌측.
             차선을 못 찾으면 "왼쪽으로 170px 치우쳤다" 는 잘못된 신호가 되어 좌조향했다.
       수정: return fallback_x              -> 차량 중심(직진)으로 폴백.

    2. 단일선 모드의 좌/우 방향 결정
       원본: road_gradient > 0 ? +lane_width/2 : -lane_width/2
             pic_data 계측 결과 단일선 모드 진입이 11~14% 이고 그 전부가 -(좌측) 을 탔다.
             dominant_gradient 는 직진 프레임에서도 표준편차 15.35 로 노이즈가 크고
             음수로 치우쳐 있어 방향 판정 근거로 쓸 수 없다.
       수정: 검출된 선이 차량 중심의 어느 쪽에 있는지로 판정.
             선이 중심보다 왼쪽 -> 그 선은 좌측 경계 -> 차선 중앙은 오른쪽(+)
             선이 중심보다 오른쪽 -> 우측 경계 -> 차선 중앙은 왼쪽(-)
             기하로 결정되므로 gradient 노이즈에 영향받지 않는다.

    3. 클램프 상한
       원본: if x > (lane_width - 1): x = lane_width - 1     -> 299
             ROI 폭이 640 인데 299 로 잘라, 단일선 모드가 우측 절반에 도달 불가였다.
       수정: 이미지 폭 기준으로 클램프.

[수정 4 — 2026-08-13 2차, 코너 대응]  reference_x 신설
    수정 2 의 "차량 중심(320) 기준" 판정은 **가까운 행에서만 옳다.**
    원거리 행(y=5)은 코너에서 차선 자체가 화면 중앙을 크게 벗어나므로,
    좌코너에서 검출된 선이 사실은 '우측 경계'인데도 x<320 이라는 이유만으로
    '좌측 경계'로 오판한다. 그러면 목표점이 반대편으로 lane_width(278px) 통째로 튄다.

    pic_data 461 프레임 실측:
        y=5 가 단일선이고 y=55/105 는 양선인 프레임 104 장 중
        **99 장(95.2%)** 에서 320 기준 규칙이 연속성과 반대 방향을 골랐다.
        그 프레임의 56.6% 가 코너(|label|>=5) 였다.

    수정: 호출자가 '이 행의 예상 x'(= 더 가까운 행들에서 외삽한 값)를 reference_x 로
          넘겨주면, 두 후보(line_x ± lane_width/2) 중 그쪽에 가까운 것을 고른다.
          reference_x=None 이면 기존 fallback_x 기준 동작(하위 호환).

    효과 실측 (|label|>=3 프레임에서 원거리 목표점 부호가 라벨과 일치하는 비율):
        320 기준   54.7%  ->  연속성 기준  82.4%   (근거리 y=105 의 83.1% 와 동급)
"""
import numpy as np


def get_lane_center_fixed(cv_image: np.array, detection_height: int, detection_thickness: int,
                          road_gradient: float, lane_width: int, fallback_x: float,
                          reference_x: float = None) -> float:
    """차선 중앙의 x 픽셀을 돌려준다. 검출 실패 시 fallback_x(차량 중심).

    road_gradient 는 원본과의 인터페이스 호환을 위해 받지만 방향 판정에는 쓰지 않는다.

    reference_x : 단일선 모드에서 방향을 판정할 기준 x.
        더 가까운(=신뢰도 높은) 행에서 외삽한 '이 행의 예상 위치'를 넘긴다.
        None 이면 fallback_x(차량 중심)를 기준으로 판정한다 — 가장 가까운 행 전용.
    """
    image_width = cv_image.shape[1]

    upper = detection_height - int(detection_thickness / 2)
    lower = detection_height + int(detection_thickness / 2)

    detected_x_coords = np.sort(np.where(cv_image[upper:lower, :] != 0)[1])

    # --- 수정 1: 검출 실패 폴백 ---
    if detected_x_coords.shape[0] < 5:
        return float(fallback_x)

    cut = detected_x_coords[1:-1]
    if cut.shape[0] < 2:
        return float(fallback_x)

    diff = cut[1:] - cut[:-1]
    i = int(np.argmax(diff))
    left_val = float(cut[i])
    right_val = float(cut[i + 1])

    # 두 경계가 충분히 벌어져 있으면 정상(양선) 모드
    if abs(left_val - right_val) >= (lane_width / 3):
        return (left_val + right_val) / 2.0

    # --- 단일선 모드 ---
    line_x = float(cut[round(cut.shape[0] / 2)])

    if reference_x is None:
        # --- 수정 2: 방향을 gradient 부호가 아니라 선의 위치로 결정 (가장 가까운 행) ---
        if line_x < fallback_x:
            target = line_x + (lane_width / 2.0)
        else:
            target = line_x - (lane_width / 2.0)
    else:
        # --- 수정 4: 더 가까운 행에서 외삽한 예상 위치에 가까운 쪽을 고른다 ---
        #     코너에서 차선이 화면 중앙을 벗어나도 방향을 뒤집지 않는다.
        cand_right = line_x + (lane_width / 2.0)   # 검출선이 좌측 경계라면
        cand_left = line_x - (lane_width / 2.0)    # 검출선이 우측 경계라면
        if abs(cand_right - reference_x) <= abs(cand_left - reference_x):
            target = cand_right
        else:
            target = cand_left

    # --- 수정 3: 이미지 폭 기준 클램프 ---
    if target > (image_width - 1):
        target = float(image_width - 1)
    elif target < 0:
        target = 0.0

    return target
