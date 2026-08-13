# Stable drive checkpoint

Recorded after the successful 60-second high-speed driving test on 2026-08-13.

## Proven driving configuration

- `BASE_SPEED = 160`
- `MIN_SPEED = 100`
- `SPEED_REDUCTION_PER_STEP = 6.0`
- `KP_LATERAL = 4.0`
- `KH_SLOPE = 0.06`
- `KP_PREVIEW = 0.5`
- `LEFT_STEERING_GAIN = 0.70`
- `MAX_STEERING_COMMAND = 5`
- `MAX_STEERING_STEP_CHANGE = 1`
- `PATH_TIMEOUT = 1.5`
- `DEBUG_BYPASS_LIDAR = True` during controlled tests

## Start-test-only changes

- `DEBUG_BYPASS_GREEN = False`
- `MAX_SPEED_STEP_CHANGE = 40`

Do not change the proven steering constants during the start test. If the
start test regresses normal driving, restore only the two start-test values.
