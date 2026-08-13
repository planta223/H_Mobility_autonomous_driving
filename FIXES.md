# 2026-08-13 수정 내역 — 경로가 왼쪽으로 쏠리는 문제

트랙 주행 테스트 직전에 반영한 수정 전부. 원본은 모두 같은 폴더에 `<파일>.ori` 로 보존했다.

---

## ⚠️ 먼저 알아야 할 것 — `.py` 를 고쳐도 반영되지 않는다

`src/camera_perception_pkg/camera_perception_pkg/lib/__init__.py` 는 `.py` 가 아니라
**컴파일된 `.pyc` 를 marshal 로 직접 로드**한다.

```python
# lib/__init__.py:10-19
def get_pyc(module_file):
    file_path = get_path(module_file)
    print('\n파일명:', file_path, '\n\n')
    pyc = open(file_path, 'rb').read()
    code = marshal.loads(pyc[16:])
    module = types.ModuleType('module_name')
    exec(code, module.__dict__)
    return module

camera_perception_func_lib = get_pyc("camera_perception_func_lib.cpython-310.pyc")
```

즉 `camera_perception_func_lib.py` 를 아무리 고쳐도 **실행에는 전혀 반영되지 않는다.**
`decision_making_pkg/lib` 도 같은 구조다 (`decision_making_func_lib.cpython-310.pyc` 를 로드하며,
같은 폴더의 소스 파일명은 `decision_making_function_lib.py` 로 이름조차 다르다).

이 사실을 몰라서 처음에 `camera_perception_func_lib.py` 를 직접 수정했고, 반영되지 않는 것을
확인한 뒤 `.ori` 로 원복했다. **현재 `camera_perception_func_lib.py` 는 원본과 동일하다.**

→ 그래서 수정이 필요한 함수만 새 모듈에 다시 구현하고, 호출 지점을 바꾸는 방식을 택했다.
   벤더가 배포한 `.pyc` 는 건드리지 않았다.

---

## 원인 1 — 버드아이 호모그래피가 지면 정사영이 아니다  ❌ 미수정

### 근거

`pic_data` 프레임에서 버드뷰 차선 경계를 측정한 결과, 경계가 수직이 아니고 폭이 일정하지 않다.

```
좌경계 x 변화 (y=5→105) :  -9.0 px
우경계 x 변화 (y=5→105) : +22.0 px
차선폭                   : y=5 → 270 px,  y=105 → 283 px  (5% 증가)
```

`src_mat = [[238,316],[402,313],[501,476],[155,476]]` 이 실제 카메라 기하와 맞지 않는다.
직선 구간이라면 두 변화량이 0 에 가깝고 폭이 일정해야 한다.

이 왜곡은 `run1`(데이터 수집 당시) 프레임에도 이미 존재한다. 카메라를 옮겨서 생긴 것이 아니라
원래부터 틀려 있었다.

### 왜 안 고쳤는가

**바닥에 치수를 아는 직사각형을 놓고 4점을 다시 잡는 물리 캘리브레이션이 필요하다.**
코드만으로 해결할 수 없어 이번 반영에서 제외했다.

### 처음 세운 가설이 틀렸던 부분 (기록용)

`dominant_gradient` 평균이 -14.43 으로 나와서 "상시 -1단 좌측 편향" 이 여기서 온다고 판단했으나,
그 -14.43 은 급코너 프레임이 섞인 값이었다. **직진 프레임(`_s+0/±1`) 70장만 다시 재니 중앙값 -1.00** 으로
편향은 거의 없었다. 따라서 기울기 편향 보정 상수는 넣지 않았다.

```
직진 프레임 70장 중 grad!=0 인 62장
  dominant_gradient  중앙값 -1.00  평균 -4.92  표준편차 15.35
  음수 비율 61%
```

다만 **표준편차 15.35** 는 크다. `KH_SLOPE=0.08` 과 곱하면 ±1.2 의 조향 원값 흔들림이 되어
±1단 지터를 만든다. 이건 `motion_planner` 의 EMA 평활화(`EMA_ALPHA=0.4`)가 흡수한다.

### 남은 할 일

호모그래피를 재캘리브레이션하면 아래가 함께 해결된다.

- 직진에서 `dominant_gradient` 노이즈 감소
- y별 목표점 편차(실측 9.5 px) 소멸 → `LANE_CENTER_X` 를 상수 하나로 확정 가능
- px ↔ mm 환산 확보 → `LANE_WIDTH` 와 최소 회전 반경을 실단위로 정리

---

## 원인 2 — 단일선 모드가 항상 왼쪽으로 점프  ✅ 수정

### 근거

`pic_data` 80프레임 계측 결과, 단일선 모드 진입이 11~14% 이고 **그 전부가 `-150`(좌측)** 을 탔다.

| | run1 (정상주행) | run5 (바깥실선) |
|---|---|---|
| `TWO_LINE` (정상) | 89.2% | 85.8% |
| `SINGLE_LINE` → `-150` | **10.8%** | **14.2%** |
| `SINGLE_LINE` → `+150` | **0%** | **0%** |

원본은 방향을 `road_gradient` 부호로 결정하는데, 그 값은 노이즈가 크고(직진에서도 σ=15.35)
음수로 치우쳐 있어 방향 판정 근거가 될 수 없다.

### 원본 코드

```python
# camera_perception_func_lib.py:170-178  (실제로는 .pyc 안의 같은 로직)
if (road_target_point_x == None) & (line_x_axis_pixel != None):
    if road_gradient > 0:
        road_target_point_x = line_x_axis_pixel + (lane_width/2)
    else:
        road_target_point_x = line_x_axis_pixel - (lane_width/2)
    if road_target_point_x > (lane_width-1):     # 299 — ROI 폭은 640
        road_target_point_x = (lane_width-1)
    elif road_target_point_x < 0:
        road_target_point_x = 0
```

부수적으로 클램프 상한이 `lane_width-1 = 299` 다. ROI 폭이 640 인데 299 로 잘라,
**단일선 모드는 우측 절반(300~639)에 절대 도달할 수 없었다.**

### 수정 코드

새 파일 `src/camera_perception_pkg/camera_perception_pkg/lib/lane_center_fix.py`

```python
    # --- 단일선 모드 ---
    line_x = float(cut[round(cut.shape[0] / 2)])

    # --- 수정 2: 방향을 gradient 부호가 아니라 선의 위치로 결정 ---
    if line_x < fallback_x:
        target = line_x + (lane_width / 2.0)      # 선이 중심보다 왼쪽 → 좌측 경계 → 중앙은 오른쪽
    else:
        target = line_x - (lane_width / 2.0)      # 선이 중심보다 오른쪽 → 우측 경계 → 중앙은 왼쪽

    # --- 수정 3: 이미지 폭 기준 클램프 ---
    if target > (image_width - 1):
        target = float(image_width - 1)
    elif target < 0:
        target = 0.0
```

기하로 결정되므로 `road_gradient` 노이즈에 영향받지 않는다.
`road_gradient` 인자는 인터페이스 호환을 위해 계속 받지만 방향 판정에는 쓰지 않는다.

---

## 원인 3 — 검출 실패 폴백값이 150  ✅ 수정

### 근거

ROI 폭이 640 인데 폴백값이 `lane_width/2 = 150` 이다. 차선을 못 찾으면
"왼쪽으로 170 px 치우쳤다" 는 신호가 되어 좌조향한다.
오늘 중앙값 측정 중에도 `lane2` 미검출이 66프레임 발생했다.

### 원본 코드

```python
if (detected_x_coords.shape[0] < 5):
    line_x_axis_pixel = None
    center_pixel = None
    return lane_width/2          # = 150
...
if (center_pixel == None) & (line_x_axis_pixel == None):
    road_target_point_x = (lane_width/2)     # = 150
```

### 수정 코드

`fallback_x` 파라미터를 추가해 차량 중심(직진)으로 폴백한다.

```python
def get_lane_center_fixed(cv_image, detection_height, detection_thickness,
                          road_gradient, lane_width, fallback_x) -> float:
    ...
    # --- 수정 1: 검출 실패 폴백 ---
    if detected_x_coords.shape[0] < 5:
        return float(fallback_x)

    cut = detected_x_coords[1:-1]
    if cut.shape[0] < 2:
        return float(fallback_x)
```

---

## 원인 4 — `lane_width=300` 이 실측과 다르다  ✅ 수정

### 근거

버드뷰 차선폭을 직진 프레임 69개에서 측정한 결과:

```
중앙값 278 px   평균 278 px   표준편차 10
```

`lane_width` 는 세 곳에 동시에 쓰인다 — 단일선/양선 판정 임계(`/3`), 단일선 오프셋(`/2`), 폴백값(`/2`).

### 수정 코드

`lane_info_extractor_node.py` 상단에 상수 신설

```python
# [수정 2026-08-13] 아래 두 상수 신설
# 버드아이 상에서의 차선 폭(픽셀). 기존 코드는 300 을 하드코딩했으나,
# pic_data 직진 프레임 69개 실측 결과 중앙값 278 px (표준편차 10) 이었다.
LANE_WIDTH = 278

# 차선 검출 실패 시 목표점으로 되돌릴 x (= 차량 중심선의 버드아이 x, 직진).
# path_planner 의 CAR_CENTER_POINT[0] / motion_planner 의 LANE_CENTER_X 와 같은 값이어야 한다.
CAR_CENTER_X = 320
```

호출 지점 변경

```python
from .lib import camera_perception_func_lib as CPFL
# [수정 2026-08-13] lib/__init__.py 가 .pyc 를 직접 로드하므로 원본 .py 수정은 반영되지 않는다.
# get_lane_center 만 수정본으로 교체한다. 나머지 함수는 계속 원본 .pyc 것을 쓴다.
from .lib.lane_center_fix import get_lane_center_fixed

...

            # [수정 2026-08-13] CPFL.get_lane_center -> get_lane_center_fixed
            #   lane_width 를 실측값(278)으로, 검출 실패 폴백을 차량 중심(320)으로
            target_point_x = get_lane_center_fixed(roi_image, detection_height=target_point_y,
                                                detection_thickness=10, road_gradient=grad,
                                                lane_width=LANE_WIDTH, fallback_x=CAR_CENTER_X)
```

---

## 함께 반영한 것 — `motion_planner_node.py`

이전에 작성해 두었던 `.dev` 를 반영했다. 원본은 `motion_planner_node.py.ori`.

### 조향 제어: bang-bang → 비례 제어

원본은 경로 기울기의 **부호만** 보고 조향을 ±7 로 꽂았고 속도는 100 고정이었다.
직선 위빙과 S자 라인 침범의 직접적 원인이다.

```python
# 원본
target_slope = DMFL.calculate_slope_between_points(self.path_data[-10], self.path_data[-1])
if target_slope > 0:   self.steering_command =  7
elif target_slope < 0: self.steering_command = -7
else:                  self.steering_command =  0
self.left_speed_command = 100
self.right_speed_command = 100
```

수정본은 횡오차 + 기울기 비례 조향, 데드밴드, 변화율 제한, EMA 평활화, 속도 스케줄링,
좌향 보상(LEFT_GAIN) + 차동 보조(DIFF_RATIO)를 적용한다. 튜닝 상수는 파일 상단에 모여 있다.

원본이 예측에 쓰던 구간은 `path_data[-10]~[-1]`, 즉 **y≈161~179 의 18 px** 뿐이었다
(ROI 180 px 의 10%). 수정본은 기울기 기준점을 y=105↔179 로 넓혔다.

### 신호등: 초록불 latch

```python
# 원본 — 구멍 2개
elif self.traffic_light_data is not None and self.traffic_light_data.data == 'Red':
    for detection in self.detection_data.detections:      # detection_data 가 None 이면 크래시
        if detection.class_name=='traffic_light':
            ...
            if y_max < 150:                                # 실측 y_max 는 161~171 → 절대 성립 안 함
                self.steering_command = 0
```

- 미검출 시 detector 는 `'None'` 을 발행하는데 `== 'Red'` 가 실패해 else 로 빠져 **빨간불에도 출발**했다
- `y_max` 실측이 **161~171** 로 26장 전부 150 이상이라, `y_max < 150` 정지 조건이 **한 번도 성립하지 않았다**
  → 정지 명령이 실행되지 않고 직전 조향/속도가 그대로 얼어붙은 채 주행

수정본은 **초록불을 확인하기 전에는 무조건 정지**하고, 한 번 확인하면 latch 되어 이후 신호등을 무시한다.
확인 카운트는 타이머 주기가 아니라 **수신 메시지 단위**다 (detector 실측 발행률이 약 1.4 Hz 로
10 Hz 타이머보다 훨씬 낮아, 타이머 기준으로 세면 같은 메시지를 반복해서 센다).

```python
GREEN_CONFIRM_MSGS = 3
REQUIRE_GREEN = True     # 테스트 시 false 로 우회 가능
```

`best_100.pt` 로 `pic_data/run8` 26장 실측: 검출 26/26 (conf 0.91~0.97), 색 판정 26/26 정확
(Green 14 / Red 12, 두 색이 완전 분리).

---

## 함께 반영한 것 — `main.launch.py`

`traffic_light_detector_node` 가 주석 처리되어 있었다. latch 로직은 이 토픽에 의존하므로,
켜지 않으면 `traffic_light_data` 가 계속 `None` 이라 **차가 영영 출발하지 않는다.**

```python
        # 신호등 색을 'Red'/'Yellow'/'Green'/'Unknown'/'None' 문자열로 발행하는 노드.
        # motion_planner 의 초록불 latch 가 이 토픽에 의존하므로 반드시 켜야 한다.
        Node(
            package='camera_perception_pkg',
            executable='traffic_light_detector_node',
            name='traffic_light_detector_node',
            output='screen'
        ),
```

`serial_sender_node` 도 활성화되어 있다. 활성 노드 7개.

---

## 검증 결과

### 원본(.pyc) vs 수정본 — pic_data 90프레임 × 3점 = 270 표본

| | 원본(.pyc) | 수정본 |
|---|---|---|
| 목표점 x 중앙값 | 279.2 | **301.0** |
| 320 대비 편차 | -40.8 | **-19.0** |
| 최소값 | 100 | **147** |
| 좌측 100px+ 이상치 | 98개 | **75개** |

값이 바뀐 표본 23 / 270 (8.5%) — 전부 단일선 모드 케이스이고 **전부 +289 px 우측으로 교정**됐다
(`-150` → `+139`).

### 통합 스모크 테스트

```
=========== A. require_green=True (대회 설정) ===========
/topic_control_signal : steering: 0, left_speed: 0, right_speed: 0
로그: 신호 대기 중 (traffic_light=None, green_streak=0)

=========== B. require_green=false (테스트 설정) ===========
/topic_control_signal : steering: 0, left_speed: 100, right_speed: 100
로그: steering: 2, left_speed: 88, right_speed: 88
```

신호등 latch 6/6, 조향 제어 10/10 단위 테스트 통과.

---

## 변경된 파일

| 파일 | 상태 |
|---|---|
| `camera_perception_pkg/lib/lane_center_fix.py` | **신규** |
| `camera_perception_pkg/lane_info_extractor_node.py` | 수정 (원본: `.ori`) |
| `decision_making_pkg/motion_planner_node.py` | 수정 (원본: `.ori`) |
| `launch_pkg/launch/main.launch.py` | 수정 (원본: `.ori`) |
| `camera_perception_pkg/lib/camera_perception_func_lib.py` | **원본 그대로** (`.pyc` 가 로드되므로 수정 무의미) |
| `camera_perception_pkg/lib/camera_perception_func_lib.cpython-310.pyc` | **손대지 않음** (벤더 배포본) |
| `decision_making_pkg/path_planner_node.py` | **변경 없음** (`CAR_CENTER_POINT = (320, 179)` 유지) |

---

## 주행 방법

```bash
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install        # 이미 빌드해 둠. 코드 더 고치면 다시
ros2 launch launch_pkg main.launch.py
```

**신호등 없이 바로 주행 테스트하려면** `motion_planner_node` 만 따로 띄운다.

```bash
ros2 run decision_making_pkg motion_planner_node --ros-args -p require_green:=false
```

정지는 Ctrl+C (`serial_sender_node` 가 종료 직전 `s0l0r0` 전송).

---

## 주행 후 확인할 것 (우선순위 순)

1. **아직 왼쪽으로 쏠리는가** — 쏠린다면 원인 1(호모그래피)이 남은 몫이다.
   `LANE_CENTER_X` 를 옮겨 덮는 것은 임시방편이며, y에 따라 목표점이 달라져 어떤 상수로도 안 맞는다.
2. **`LANE_CENTER_X` 재측정** — 원인 2·3·4 를 고친 지금은 측정값이 이전보다 신뢰할 수 있다.
   ```bash
   python3 src/camera_perception_pkg/tools/path_overlay_view.py
   ```
   차선 정중앙에 세우고 `STEER=0` 이 되는 x 를 찾는다. 오늘 나온 354.5 는
   원인 2·3 이 살아있는 상태에서 잰 값이라 신뢰할 수 없다 (같은 파이프라인으로 과거 데이터는
   274~297 이 나와 부호가 반대였다).
3. **`lane2` 미검출률** — 오늘 정지 상태에서 66프레임 실패했다. 실주행에서도 높으면
   조명/노출 또는 라벨링 품질 문제다.
4. **조향 튜닝** — `TUNING.md` 의 순서(데드밴드 → Kp → K_SLOW → DIFF_RATIO → LEFT_GAIN)를 따른다.

---

## 관련 문서 / 도구

| 경로 | 내용 |
|---|---|
| `TUNING.md` | 조향·속도 튜닝 절차서 (보드 Mega 2560 확정, 중립 실측 등) |
| `src/camera_perception_pkg/tools/path_overlay_view.py` | RGB 위에 목표점·경로·조향 오버레이 |
| `src/camera_perception_pkg/tools/measure_lane_center.py` | 차선 중앙 x 실측 |
| `src/camera_perception_pkg/tools/find_car_center.py` | 바닥 테이프 기준 차량 중심 실측 |
| `src/control/steering_center_check/` | 조향 중립 가변저항 실측 (스케치 + 판독기) |
| `src/control/driving/driving.ino.dev` | 조향 중립 525 반영본 (미적용) |

---
---

# 2026-08-13 2차 수정 — 코너·S자에서 차선을 밟는 문제

1차 주행 결과: **직선 양호(위빙 없음, 중앙 추종), 신호등 정상.** 코너·S자에서 차선을 밟고 라인이 지저분함.

수정본은 전부 `.dev` 로만 작성했다. **아직 `.py` 에 반영되지 않았다** (아래 "적용 방법" 참고).

---

## 진단 — 게인 부족이 아니라 '예측 정보 부재'

### 근거 1. 실주행 로그 (`~/.ros/log/python3_38468_*.log`, 주행 135.5 s / 1356 샘플)

| 조향 | -7 | -6 | -5 | -4 | -3 | -2 | -1 | 0 | +1 | +2 | +3 | +4 | +5 | +6 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 비율 | 0.5% | 0.2% | 1.5% | 6.2% | 17.7% | 20.7% | 8.7% | 10.0% | 13.6% | 9.1% | 3.7% | 2.4% | 5.0% | 0.6% |

`|steer|=7` 이 **0.5%** 뿐이고, 1 초 이상 지속된 코너 이벤트 17 개의 피크가 대부분 **-3 ~ -5** 였다.
경로 발행률은 워밍업 이후 **26 Hz** 로 충분했고 제어 루프도 정확히 10.0 Hz 였다 — 즉 성능 문제가 아니다.

### 근거 2. 기존 제어는 입력이 **한 점뿐**이었다

`path_planner` 는 `CAR_CENTER_POINT = (320, 179)` 를 경로에 항상 끼워 넣고 CubicSpline 이 그 점을
정확히 통과한다. 따라서 `path_x_at_y(179)` 는 **항상 정확히 320** 이다 (실측 최대 편차 0.0000 px).

```
slope = arctan((x105 - 320) / 74)          # 기울기 항
lat_err = x105 - 320                       # 횡오차 항
```

**두 항이 같은 값의 함수다.** 해석식과 실제 스플라인 기울기의 최대 차이는 0.002° 로, 기울기 항은
새로운 정보를 전혀 담고 있지 않았다. 결국 기존 제어는 `x105` 하나만 보는 순수 P 제어였다.

`x105` 는 앞범퍼에서 **74 px** 앞이다. 예측 거리가 사실상 0 이므로,
**차가 이미 바깥으로 밀린 뒤에야 조향이 커진다.** 그 시점엔 이미 라인을 밟고 있다.
직선에서 잘 도는 이유도 같다 — 직선은 예측이 필요 없다.

### 근거 3. 원거리 목표점은 이미 계산되고 있었다 (그리고 버려지고 있었다)

`lane_info_extractor` 는 y=5 / 55 / 105 **세 점**을 발행하는데 `motion_planner` 는 y=105 만 읽었다.
`path_planner` 도 세 점을 다 받아 스플라인을 만들지만, 제어가 읽는 y=105·y=179 는 둘 다 스플라인의
매듭점이라 **원거리 두 점은 제어에 전혀 영향을 주지 못했다.**

---

## 원인 A — 원거리 목표점의 좌/우 판정이 코너에서 95% 뒤집힌다  ✅ 수정

1차 수정에서 단일선 모드 방향을 "선이 차량 중심(320)의 어느 쪽에 있는가" 로 정했다.
이 규칙은 **가까운 행에서만 옳다.** 원거리 행(y=5)은 코너에서 차선 전체가 화면 중앙을 벗어나므로,
좌코너에서 검출된 선이 사실 '우측 경계'인데도 `x < 320` 이라는 이유로 '좌측 경계'로 오판한다.
그러면 목표점이 반대편으로 **차선 폭 통째(278 px)** 튄다.

`pic_data` 461 프레임 실측:

| | 값 |
|---|---|
| y=5 가 단일선이고 y=55/105 는 양선인 프레임 | 104 장 |
| 그 중 320 기준 규칙이 연속성과 **반대** 방향을 고른 경우 | **99 장 (95.2%)** |
| 그 프레임 중 코너(`\|label\|>=5`) 비율 | 56.6% |

```
run3_f000275_s-7.png  선x=264.0  현재규칙→403.0  연속성→125.0   # 좌코너인데 목표점을 우측으로
run3_f000555_s-7.png  선x=211.0  현재규칙→350.0  연속성→ 72.0
```

> **이 버그는 기존 제어에서는 무해했다** — 제어가 원거리 목표점을 읽지 않았기 때문이다.
> 그러나 아래 원인 B 를 고쳐 원거리 목표점을 쓰기 시작하면 **치명적**이 된다. 먼저 고쳐야 한다.

### 수정 — `lane_center_fix.py` 에 `reference_x` 신설, 가까운 행부터 푼다

`get_lane_center_fixed(..., reference_x=None)` 를 추가했다. 호출자가 '더 가까운 행에서 외삽한
이 행의 예상 x' 를 넘기면, 두 후보(`line_x ± lane_width/2`) 중 그쪽에 가까운 것을 고른다.
`reference_x=None` 이면 기존 동작과 완전히 동일하다(하위 호환).

`lane_info_extractor_node.py` 의 목표점 루프를 `[5, 55, 105]` → **`[105, 55, 5]`**(가까운 곳부터)로
뒤집고, 직전 두 행에서 선형 외삽한 값을 `reference_x` 로 넘긴다.
발행 순서는 무관하다 — `path_planner` 가 y 로 정렬한다.

### 수정 효과 (실제 수정본 함수로 461 프레임 재실행)

| | 기존 | 수정 |
|---|---|---|
| y=5 목표점 부호가 라벨과 일치 (`\|label\|>=3`) | 54.7% | **82.4%** |
| y=105 / y=55 목표점 | 83.1% | **83.1% (변화 없음)** |
| `bend` 부호가 라벨과 일치 | 52.5% | **80.9%** |
| 값이 바뀐 프레임 | — | 99/461. 직진 중 3.2%, **코너 중 32.6%** |

행별 차선폭 실측(중앙값 y=105:280 / y=55:276 / y=5:270)은 10 px 이내라 `LANE_WIDTH=278` 하나로 유지했다.

---

## 원인 B — 제어에 선행(preview) 항이 없다  ✅ 수정

### 수정 — `bend` 항 신설

```python
bend      = (x55 - x105) + (x5 - x105)                    # 경로가 휘는 정도
steer_raw = 기존 항 + KP_PREVIEW * ema(bend) / LATERAL_NORM_PX
```

차가 차선과 **나란히 옆으로만** 밀린 상태(직선 위빙)에서는 세 점이 같이 움직여 `bend = 0` 이 된다.
**따라서 직선 거동은 설계상 변하지 않는다.** 경로 자체가 휠 때만 값이 생긴다.

게인은 실측으로 정했다 — `|bend|` 중앙값이 직진 10.8 / 코너 70.5 이므로 `KP_PREVIEW = 3.0` 에서
직진 추가 조향 중앙 0.21 단(데드밴드에 흡수), 코너 추가 조향 중앙 1.41 단.

함께 바꾼 것 2 가지:

- **감속 기준을 '출력 조향' → '요구 조향(`steer_raw`)'** 으로. 출력 조향은 EMA + 변화율 제한 때문에
  0.3~0.5 s 늦게 커져서, 이미 밀린 뒤에 브레이크가 걸렸다. 상수 추가 없이 감속 시점만 앞당긴다.
- **`MAX_STEP_CHANGE` 2 → 3.** 직선에서는 요구 조향이 ±2 를 넘지 않아 이 제한이 애초에 걸리지 않으므로
  직선 거동에 영향이 없고, 코너 진입과 S자 반전만 빨라진다.

---

## 검증 — 배포본(구) vs `.dev`(신)

`motion_planner_node` 를 스텁 ROS 위에서 **실제 파일 그대로** 구동해 비교했다.

### 정상상태

| 상황 (x105 / x55 / x5) | 구: 조향 / 좌,우속도 | 신: 조향 / 좌,우속도 |
|---|---|---|
| 완전 직진 (320/320/320) | +0 / 100,100 | **+0 / 100,100** |
| 직선 20px 좌 평행이탈 (300/300/300) | -2 / 88,88 | **-2 / 87,87** |
| 직선 30px 우 평행이탈 (350/350/350) | +3 / 82,82 | **+3 / 82,82** |
| 좌코너 진입 초기 (305/285/255) | -2 / 88,88 | **-3 / 72,81** |
| 좌코너 중간 (280/240/190) | -4 / 65,76 | **-7 / 44,58** |
| 우코너 중간 (360/400/450) | +4 / 76,76 | **+6 / 63,63** |
| S자 근거리좌/원거리우 (300/320/370) | -2 / 88,88 | **+0 / 99,99** |

직선 3 케이스는 사실상 동일하다. 코너에서만 조향이 커지고 속도가 떨어진다.
S자 케이스에서 구 버전은 곧 우측으로 꺾일 구간인데 좌조향(-2)을 넣었다 — 이것이 S자를 지저분하게 만든 동작이다.

### 코너 진입 과도응답 (직진 유지 후 좌코너 등장, 0.1 s 간격)

```
구  조향  -2 -3 -3 -4 -4 -4 -4 -4 ...      좌속도 70 미만 진입: 0.4 s
신  조향  -3 -4 -5 -6 -6 -7 -7 -7 ...      좌속도 70 미만 진입: 0.2 s
```

### S자 반전 (좌 최대 → 우 최대)

| | 부호 반전 | +6단 도달 |
|---|---|---|
| 구 | 0.4 s | 0.8 s |
| 신 | **0.3 s** | **0.5 s** |

### 직선 무결성 회귀 — 목표점에 가우시안 노이즈를 넣고 조향 0 이 유지되는가

| 노이즈 σ | 구: 조향≠0 비율 | 신: 조향≠0 비율 |
|---|---|---|
| 3 px | 0.0% | **0.0%** |
| 6 px | 7.0% | **1.0%** |
| 10 px | 25.0% | **10.8%** |

직선이 나빠지지 않을 뿐 아니라 **오히려 좋아졌다.** `bend = x55 + x5 - 2·x105` 에서 `x105` 노이즈가
횡오차 항과 반대 부호로 들어가 부분적으로 상쇄되고, `bend` 에 더 무거운 EMA(0.3)가 걸리기 때문이다.

---

## 변경된 파일 (전부 `.dev`, 미적용)

| 파일 | 상태 |
|---|---|
| `camera_perception_pkg/lib/lane_center_fix.py.dev` | `reference_x` 신설 (기본 None = 기존 동작) |
| `camera_perception_pkg/lane_info_extractor_node.py.dev` | 목표점 루프를 가까운 행부터로 반전, `reference_x` 전달 |
| `decision_making_pkg/motion_planner_node.py.dev` | `bend` 선행 항, 감속 기준 변경, `MAX_STEP_CHANGE` 3, 로그에 `raw`/`bend` 추가 |
| `camera_perception_pkg/lib/lane_center_fix.py.prev1` | 직전본 백업 (생성 시도했으나 권한 차단 — 아래 참고) |

## 적용 방법

```bash
cd /home/user/ros2_ws/src
cp camera_perception_pkg/camera_perception_pkg/lib/lane_center_fix.py \
   camera_perception_pkg/camera_perception_pkg/lib/lane_center_fix.py.prev1
cp camera_perception_pkg/camera_perception_pkg/lib/lane_center_fix.py.dev \
   camera_perception_pkg/camera_perception_pkg/lib/lane_center_fix.py
cp camera_perception_pkg/camera_perception_pkg/lane_info_extractor_node.py.dev \
   camera_perception_pkg/camera_perception_pkg/lane_info_extractor_node.py
cp decision_making_pkg/decision_making_pkg/motion_planner_node.py.dev \
   decision_making_pkg/decision_making_pkg/motion_planner_node.py

cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
colcon build --symlink-install
ros2 launch launch_pkg main.launch.py
```

되돌리려면 `.ori`(1차 이전 원본) 또는 `.prev1` 로 복사하고 다시 빌드한다.

## 주행 후 확인 순서

1. **직선이 여전히 깨끗한가** — 이게 깨지면 `KP_PREVIEW` 를 내린다. 설계상 깨지지 않아야 한다.
2. **코너/S자에서 라인 접촉이 줄었는가** — `TUNING.md` 4-1 단계로 `KP_PREVIEW` 를 조정한다.
3. **로그의 `bend` 값** — 코너에서 0 근처면 원거리 차선 검출 실패다. `KP_PREVIEW` 를 올려도 소용없다.
4. 그 다음에야 5단계 `K_SLOW`, 6단계 `DIFF_RATIO` 로 넘어간다.

## 손대지 않은 것 (근거)

- **`LANE_CENTER_X = 320`** — 1차 주행에서 직선 중앙 추종이 정상이었으므로 320 이 맞다. 354.5 는 폐기.
- **호모그래피 재캘리브레이션** — 1차 문서의 원인 1 그대로 남아 있다. 물리 캘리브레이션이 필요하다.
- **경로 stale 가드** — 워밍업 이후 경로 발행률이 26 Hz 로 안정적이었다. 가드를 넣으면 대회 중
  예기치 않은 정지 위험이 있어 넣지 않았다.
- **`best_200.pt`** — 학습은 되어 있으나 `yolov8_node` 는 여전히 `best_100.pt` 를 쓴다.
  모델 교체는 이번 수정과 독립적인 변수라 함께 바꾸지 않았다. 바꾸려면 **단독으로** 검증할 것.

---
---

# 2026-08-13 3차 — 라이다 방해물 차량 감지 시 급정지

## 확정된 대회 룰

- 1랩 동안은 방해물 차량이 **아예 없다.**
- 1랩이 끝나면 차량이 **1차선(우리 왼쪽 옆 차선)** 으로 들어온다. 우리 차는 2차선을 계속 달린다.
- 그 차량을 감지하면 **그 자리에서 급정지하고 대회 종료.** 재출발 없음.

## 먼저 발견한 것 — 라이다가 아예 돌고 있지 않았다

`main.launch.py` 에서 라이다 3노드가 **전부 주석 처리**되어 있었다.

```
lidar_publisher_node      # 주석
lidar_processor_node      # 주석
lidar_obstacle_detector_node  # 주석
```

`lidar_obstacle_info` 토픽이 발행된 적이 없으므로 `motion_planner` 의 `lidar_data` 는 항상 `None`
이었고, 기존 정지 분기는 **한 번도 실행된 적이 없다.** 3노드를 활성화했다.

## 수정 — 라이다 latch 정지

신호등 latch 와 **정반대 구조**다.

| | 조건 | latch 이후 |
|---|---|---|
| 신호등 | 초록을 볼 때까지 정지 | 영구 주행 |
| 라이다 | 장애물을 볼 때까지 주행 | **영구 정지** |

우선순위는 라이다가 최상위다 — 신호등 대기 중이든 코너 한복판이든 latch 되면 정지한다.

### 급제동은 speed=0 으로 안 된다

`driving.ino` 의 `setLeftMotorSpeed(0)` 은 양쪽 핀을 LOW 로 둔다 = **제동이 아니라 타력주행(coast)**.
그래서 짧은 역회전 펄스를 넣었다. 음수 속도가 끝까지 전달되는 것을 경로 전체에서 확인했다.

```
MotionCommand.left_speed = -100 (int32)
  -> f"s0l-100r-100\n"                       # protocol_convert_func_lib
  -> atoi("-100r-100") = -100                # driving.ino processData
  -> analogWrite(FORWARD_LEFT_2, 100)        # setLeftMotorSpeed 의 speed<0 분기
```

### 신설 파라미터

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `LIDAR_CONFIRM_MSGS` | 2 | 연속 True 메시지 몇 개에 latch 할지 |
| `LIDAR_STOP_LATCH` | True | False = 감지 중에만 정지하고 재출발(테스트용) |
| `BRAKE_PULSE_SEC` | 0.3 | 역회전 펄스 길이. 0 이면 역펄스 없이 speed=0 만 |
| `BRAKE_SPEED` | -100 | 역회전 펄스 세기 |

### 테스트 중 잡은 버그

`elif self.lidar_data.data is True: hold_stop()` 분기에 latch 모드 가드가 없어서,
**latch 모드에서도 확정 전 첫 True 한 개에 즉시 정지**해 버렸다. `LIDAR_CONFIRM_MSGS` 가
무력화되는 상태였다. `not self.lidar_stop_latch` 가드를 추가했다.
방해물 차량은 옆 차선에 있어 충돌 위험이 없으므로 확정될 때까지 주행을 유지하는 쪽이 오검출에 강하다.

### 검증 (스텁 ROS 위에서 실제 파일 구동, 14/14 통과)

```
[PASS] 장애물 없음 -> 정상 주행                     (0, 100, 100)
[PASS] True 1회 -> 아직 정지 안 함 (confirm=2)       (0, 100, 100), streak=1
[PASS] True 1회 후 False -> streak 초기화
[PASS] True 2회 연속 -> latch                       (0, -100, -100)
[PASS] 역회전 펄스 3주기(0.3s) 후 0 유지            [-100, -100, -100, 0, 0, 0, 0]
[PASS] 장애물이 사라져도 계속 정지 (재출발 없음)
[PASS] 신호등 미확인 상태에서도 latch 되고 정지 유지
[PASS] 코너 한복판(-7)에서 감지 -> 조향 0 + 급정지
[PASS] lidar_stop_latch=False -> 사라지면 재출발
```

주행 제어(2차 수정) 회귀 없음을 같은 실행에서 재확인했다.

---

## 요청하신 검토 — `lidar_publisher_node` / `lidar_processor_node` 의 값들

### ❗ 반드시 봐야 하는 것

**1. `flip_lidar_data(msg, pivot_angle=0)` 은 no-op 가 아니다** — `lidar_processor_node.py:48`

```python
new_angle = (2 * pivot_angle - i) % length   # pivot=0 -> (0 - i) % 360 = 360 - i
```

스캔 전체를 좌우 반전한다. 즉 **발행되는 140~180도는 원시 라이다의 180~220도**다.
실측하신 140~180 은 이 반전이 적용된 좌표계 기준이므로 유효하다.
→ **`offset` 과 `pivot_angle` 은 절대 건드리지 말 것.** 바꾸는 순간 실측값이 통째로 무효가 된다.
(`rotate_lidar_data(offset=0)` 쪽은 진짜 no-op 이다.)

**2. `LIDAR_PORT = '/dev/ttyUSB0'` — 조용히 실패한다** — `lidar_publisher_node.py:23`

포트를 못 열면 `initialize_lidar()` 가 `destroy_node()` + `rclpy.shutdown()` 으로 **노드만 죽는다.**
런치의 나머지는 그대로 돌아가고 `lidar_obstacle_info` 만 영영 발행되지 않는다.
즉 **차는 아무 에러 없이 그냥 안 멈춘다.** 매 주행 전 확인할 것.

```bash
ls /dev/ttyUSB*                 # 라이다 (아두이노 ttyACM0 과 다른 장치)
ros2 topic hz /lidar_obstacle_info
```

> 현재 이 PC 에는 `/dev/ttyUSB*` 도 `/dev/ttyACM*` 도 연결되어 있지 않다(확인함).
> `dialout` 그룹은 적용되어 있다 → `TUNING.md` 0-1단계는 완료로 봐도 된다.

**3. 라이다 실효 발행률이 10Hz 가 아니다 — 실측 7.8Hz** — `lidar_publisher_node.py:42`

타이머는 0.1 s 인데 `next(self.lidar_sensor_data_generator)` 가 한 바퀴 스캔이 찰 때까지 블로킹한다.
따라서 발행은 타이머가 아니라 **라이다 회전수**를 따른다. **정지 지연에 직결된다.**

**2026-08-13 실측** (중복 없는 단일 체인, 10초, 헤더 스탬프로 중복 검사):

```
/lidar_raw            7.8 Hz   중복 0%
/lidar_processed      7.7 Hz   중복 0%
/lidar_obstacle_info  7.7 Hz
-------------------------------------
StabilityDetector 5회 연속     0.64 s
LIDAR_CONFIRM_MSGS = 2         0.26 s
감지부터 급제동까지            0.90 s     (confirm:=1 이면 0.77 s)
```

> 처음에 A1 공칭 회전수를 근거로 "약 5.5Hz, 지연 1.3초" 라고 적었으나, 실측 결과 7.8Hz / 0.90초였다.
> 위 값이 맞다.

한 회전당 유효 측정점은 360칸 중 약 99개(각도 해상도 ≈ 3.6도), 140~180도 창에는 41칸 중 약 25칸이
채워진다. 25프레임 연속에서 **창이 통째로 빈 프레임은 0회**였다.

너무 늦다고 판단되면 `lidar_confirm_msgs:=1` 로 내린다. 그 아래는 `StabilityDetector`
자체를 바꿔야 하는데, 아래 5번 함정 때문에 원본 `.py` 수정으로는 반영되지 않는다.

**3-1. ⚠️ 노드 중복 실행에 주의** — 측정 중 실제로 겪은 함정이다.

`ros2 run` 으로 띄운 노드가 남아 있으면 토픽 발행률이 **정수배로 뻥튀기**된다
(processed 가 raw 의 2배, 같은 헤더 스탬프가 50% 중복으로 관측됐다).
그 상태에서는 `StabilityDetector` 의 5회 연속이 실제로는 2.5 스캔 만에 차버려
**오검출 방어가 절반으로 약해진다.** 런치 전에 반드시 정리한다.

```bash
bash src/lidar_perception_pkg/tools/preflight_check.sh --kill
```

**4. `detect_object` 는 광선 1개만 걸려도 True 다** — `lidar_perception_func_lib.py:162-166`

140~180도 41개 광선 중 **단 하나**라도 0.2~1.0 m 에 들어오면 True. 노이즈 광선 하나로도 걸린다.
`StabilityDetector` 5회 연속이 유일한 방어막이다. 아래 도구로 노이즈가 보이면 "최소 N개 광선" 조건
추가를 검토한다.

**5. 라이다 lib 도 카메라와 똑같은 `.pyc` 함정이다** — `lidar_perception_pkg/lib/__init__.py:19`

```python
lidar_perception_func_lib = get_pyc("lidar_perception_func_lib.cpython-310.pyc")
```

`lidar_perception_func_lib.py` 를 아무리 고쳐도 **실행에 반영되지 않는다.**
`detect_object` 나 `StabilityDetector` 를 바꾸려면 카메라 때처럼 별도 모듈에 다시 구현하고
호출 지점을 바꿔야 한다 (`lane_center_fix.py` 와 같은 방식).

### 볼 필요 없는 것 (확인 완료)

| 값 | 판정 |
|---|---|
| `msg.angle_min=0.0` / `angle_max=2π` / `angle_increment=2π/360` | `ranges` 가 정확히 **360개, 인덱스 == 도(度)**. `start_angle/end_angle` 을 도 단위로 써도 되는 근거. 건드릴 필요 없음 |
| `msg.range_min=0.15` / `range_max=12.0` | LaserScan **메타데이터일 뿐**, `detect_object` 는 노드에 하드코딩된 0.2/1.0 을 쓴다. 바꿔도 감지에 아무 영향 없음 |
| `measurement[2] / 1000.0` | mm → m 변환. 따라서 0.2~1.0 의 단위는 **미터**가 맞다 |
| 미측정 각도가 `inf` 로 남는 것 | `detect_object` 의 `range_min <= r <= range_max` 가 `inf` 를 걸러낸다. 안전 |
| `intensities` (= RPLidar quality) | 아무 데서도 쓰지 않음 |
| `tf_broadcaster` / `frame_id` | 시각화용. 감지 로직과 무관 |
| `lidar_raw_cb` 의 `ranges`/`intensities` 지역변수 | 로그용. 무해 |

### 신설 도구 — `src/lidar_perception_pkg/tools/lidar_sector_view.py`

`lidar_processed` 를 구독해 10도 섹터별 최소거리를 실시간 표로 찍는다. 감지 창(`*` 표시) 안에
걸리면 `감지=True` 와 누적 감지율을 같이 보여준다.

```bash
python3 src/lidar_perception_pkg/tools/lidar_sector_view.py
python3 src/lidar_perception_pkg/tools/lidar_sector_view.py --start 130 --end 190 --max 1.2
```

## 주행 전 반드시 할 것 (순서대로)

1. **정지 상태 각도 확인** — 방해물 차량(또는 상자)을 왼쪽 옆 차선 위치에 놓고 위 도구로
   실제 반응 섹터와 거리를 본다. 140~180 / 0.2~1.0 이 맞는지 확정한다.
2. **1랩 오검출 확인** ★ 가장 중요 — `lidar_stop_latch:=false` 로 1랩을 돌면서 로그의
   `lidar:` 값을 본다. 왼쪽 벽/연석 때문에 True 가 한 번이라도 뜨면, **본 주행에서는 그 지점에서
   대회가 끝난다.** 뜨면 `range_max` 를 줄이거나 각도 창을 좁혀야 한다.
   ```bash
   ros2 run decision_making_pkg motion_planner_node --ros-args -p lidar_stop_latch:=false
   ```
3. **역펄스 실측** — 차를 바닥에 놓고 감지시켜 실제 제동 거동을 본다. 뒤로 밀리면
   `brake_pulse_sec` 를 0.05씩 줄인다.
   ```bash
   ros2 run decision_making_pkg motion_planner_node --ros-args -p brake_pulse_sec:=0.2
   ```
4. 그 다음에야 `lidar_stop_latch:=true`(기본값) 로 본 주행.
