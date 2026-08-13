#!/usr/bin/env python3
"""직진 중립 가변저항 값(C) 실측 도우미.

steering_center_check.ino 와 짝으로 쓴다.
아두이노가 10 Hz 로 뿌리는 `adc=.. mapped=.. target=..` 를 읽어
중앙값과 기준(547) 대비 편차를 보여주고, 조향 단수를 명령할 수 있게 한다.

사용법:
    python3 read_center.py [포트]        # 기본 /dev/ttyACM0

입력:
    0, 1, -2 ...  조향 단수 명령 (-7 ~ +7). 그 자리를 계속 잡아준다.
    m             현재 값을 C 후보로 기록
    l             기록한 후보 목록 보기
    q             종료 (종료 시 조향 중립 명령 전송)
    (그냥 Enter)  현재 상태 한 줄 출력
"""
import collections
import statistics
import sys
import threading
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
BAUD = 115200

# driving.ino 확정 실측값에서 파생
RES_LEFT = 628
RES_RIGHT = 466
MAX_STEP = 7
NEUTRAL_REF = (RES_LEFT + RES_RIGHT) / 2.0            # 547.0 — 펌웨어가 가정하는 직진 중립
STEP_COUNTS = abs(RES_LEFT - RES_RIGHT) / (2 * MAX_STEP + 1)   # 10.8 counts/단

samples = collections.deque(maxlen=40)   # 최근 4초치
last = {"adc": None, "mapped": None, "target": None}
marks = []
running = True


def reader(ser):
    while running:
        try:
            line = ser.readline().decode("ascii", "ignore").strip()
        except Exception:
            break
        if not line.startswith("adc="):
            continue
        try:
            parts = dict(p.split("=") for p in line.split())
            last["adc"] = int(parts["adc"])
            last["mapped"] = int(parts["mapped"])
            last["target"] = int(parts["target"])
            samples.append(last["adc"])
        except (ValueError, KeyError):
            continue


def status():
    if not samples:
        return "아두이노에서 데이터가 아직 안 옵니다. 스케치가 steering_center_check.ino 인지 확인하세요."
    med = statistics.median(samples)
    dev = med - NEUTRAL_REF
    spread = max(samples) - min(samples)
    return ("adc중앙값=%6.1f  기준 %.0f 대비 %+6.1f counts (= %+.2f 단)  "
            "mapped=%+d target=%+d  변동폭=%d  샘플=%d"
            % (med, NEUTRAL_REF, dev, dev / STEP_COUNTS,
               last["mapped"], last["target"], spread, len(samples)))


def main():
    global running
    try:
        ser = serial.Serial(PORT, BAUD, timeout=1)
    except serial.SerialException as e:
        print("포트를 열 수 없습니다: %s" % e)
        print("  - 아두이노가 꽂혀 있는지: ls /dev/ttyACM*")
        print("  - Arduino IDE 시리얼 모니터가 열려 있으면 닫으세요")
        print("  - 권한 오류면: sudo usermod -aG dialout $USER 후 재로그인")
        return 1

    time.sleep(2)   # 보드 리셋 대기
    ser.reset_input_buffer()

    t = threading.Thread(target=reader, args=(ser,), daemon=True)
    t.start()

    # 첫 데이터가 들어올 때까지 기다린다. 안 오면 스케치가 잘못 올라간 것이므로 즉시 알린다.
    t0 = time.time()
    while not samples and time.time() - t0 < 5.0:
        time.sleep(0.1)
    if not samples:
        print("!! 아두이노에서 데이터가 오지 않습니다.")
        print("   steering_center_check.ino 가 업로드됐는지 확인하세요 "
              "(driving.ino 는 시리얼 출력이 없습니다).")
        ser.close()
        return 1

    print("=" * 78)
    print(" 직진 중립(C) 실측    포트 %s   기준 중립 %.0f   1단 = %.1f counts"
          % (PORT, NEUTRAL_REF, STEP_COUNTS))
    print(" 숫자=조향명령  m=현재값 기록  l=기록보기  q=종료  Enter=현재상태")
    print("=" * 78)
    print("\n먼저 's0' 상태로 잡습니다. 차를 2~3 m 밀어보고 쏠리는 쪽 반대로 1단씩 조정하세요.\n")
    ser.write(b"s0\n")

    try:
        while True:
            cmd = input("> ").strip()

            if cmd == "":
                print("   " + status())
            elif cmd == "q":
                break
            elif cmd == "m":
                if samples:
                    med = statistics.median(samples)
                    marks.append((med, last["target"]))
                    print("   기록: C후보=%.1f (target=%+d) — 기준 대비 %+.1f counts"
                          % (med, last["target"], med - NEUTRAL_REF))
                else:
                    print("   데이터 없음")
            elif cmd == "l":
                if not marks:
                    print("   기록된 후보 없음")
                for i, (v, tg) in enumerate(marks):
                    print("   [%d] C=%.1f  target=%+d  기준대비 %+.1f counts (%+.2f 단)"
                          % (i, v, tg, v - NEUTRAL_REF, (v - NEUTRAL_REF) / STEP_COUNTS))
                if marks:
                    avg = sum(v for v, _ in marks) / len(marks)
                    print("   --> 평균 C = %.1f  (기준 %.0f 대비 %+.1f counts)"
                          % (avg, NEUTRAL_REF, avg - NEUTRAL_REF))
            else:
                try:
                    n = int(cmd)
                except ValueError:
                    print("   -7 ~ +7 정수, 또는 m / l / q / Enter")
                    continue
                n = max(-MAX_STEP, min(MAX_STEP, n))
                ser.write(("s%d\n" % n).encode())
                print("   조향 명령 s%+d 전송 — 자리를 잡을 때까지 1~2초 기다리세요" % n)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        running = False
        try:
            ser.write(b"s0\n")
            time.sleep(0.3)
            ser.close()
        except Exception:
            pass
        print("\n종료. 조향 중립(s0) 명령을 보냈습니다.")
        if marks:
            avg = sum(v for v, _ in marks) / len(marks)
            print("기록한 C 후보 평균 = %.1f (기준 %.0f 대비 %+.1f counts)"
                  % (avg, NEUTRAL_REF, avg - NEUTRAL_REF))
    return 0


if __name__ == "__main__":
    sys.exit(main())
