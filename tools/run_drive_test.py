#!/usr/bin/env python3
"""Run the full driving launch and stop safely when q is pressed."""

import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import serial


WORKSPACE = "/home/user/ros2_ws"
ARDUINO_PORT = "/dev/ttyACM0"
STOP_COMMAND = b"s0l0r0\n"
# 기본 도메인(0)의 외부/잔여 ROS 노드가 제어 토픽에 섞이지 않도록 격리한다.
ROS_DOMAIN_ID = "42"


def send_emergency_stop(retries=5):
    """Send a stop after ROS releases the serial port."""
    for attempt in range(retries):
        try:
            with serial.Serial(ARDUINO_PORT, 115200, timeout=1) as port:
                # Mega는 포트를 열 때 리셋될 수 있으므로 부팅 후 명령을 보낸다.
                time.sleep(1.5)
                port.write(STOP_COMMAND)
                port.flush()
            print("\n[SAFE STOP] Arduino command sent: s0l0r0")
            return True
        except (OSError, serial.SerialException) as error:
            if attempt == retries - 1:
                print(f"\n[WARNING] Direct Arduino stop failed: {error}")
                return False
            time.sleep(0.3)
    return False


def stop_launch(process):
    """Stop the launch process group, forcing it if needed."""
    if process.poll() is not None:
        return

    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=6)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def main():
    if not sys.stdin.isatty():
        print("Run this script in an interactive terminal.")
        return 2

    launch_command = (
        f"export ROS_DOMAIN_ID={ROS_DOMAIN_ID} && "
        "source /opt/ros/humble/setup.bash && "
        f"source {WORKSPACE}/install/setup.bash && "
        "exec ros2 launch launch_pkg main.launch.py"
    )

    send_emergency_stop()
    print("[DRIVE TEST] Starting. Press q at any time to stop.")
    process = subprocess.Popen(
        ["bash", "-lc", launch_command],
        cwd=WORKSPACE,
        stdin=subprocess.DEVNULL,
        start_new_session=True,
    )

    original_terminal = termios.tcgetattr(sys.stdin.fileno())
    tty.setcbreak(sys.stdin.fileno())
    try:
        while process.poll() is None:
            readable, _, _ = select.select([sys.stdin], [], [], 0.1)
            if readable and sys.stdin.read(1).lower() == "q":
                print("\n[DRIVE TEST] q pressed; stopping all nodes...")
                break
    except KeyboardInterrupt:
        print("\n[DRIVE TEST] Ctrl-C pressed; stopping all nodes...")
    finally:
        termios.tcsetattr(
            sys.stdin.fileno(), termios.TCSADRAIN, original_terminal
        )
        stop_launch(process)
        send_emergency_stop()

    return process.returncode or 0


if __name__ == "__main__":
    raise SystemExit(main())
