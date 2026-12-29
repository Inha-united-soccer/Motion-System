#!/usr/bin/env python3
"""BT 대신 /motion_system/goal을 계속 보내는 시험 도구. 켜 둔 채로 값을 바꿀 수 있다.

로봇 확인(docs/check-stage-getup.md의 G-C, G-D)에서 쓴다. `ros2 topic pub`은 값을 바꾸려면 껐다 켜야 하는데,
로봇이 서 있을 때 ros2 프로그램을 새로 켜면 관절 상태가 잠깐 끊겨 로봇이 주저앉을 수 있다. 그래서 이 도구는
**로봇이 비상이거나 힘 없음일 때 한 번만 켜고**, 그 뒤에는 키만 눌러 값을 바꾼다.

  사용 (로봇에서):
    export ROS_LOCALHOST_ONLY=1
    python3 scripts/send_goal.py

  키를 치고 Enter:
    1   일어나도 된다 (angular.x = 1)
    0   일어나지 않는다 (angular.x = 0)
    w   앞으로 걷기 (linear.x = 1). 허락 값은 그대로이다
    s   제자리 (linear.x = 0). 허락 값은 그대로이다
    q   끝내기 (그 뒤 0.5초가 지나면 로봇은 제자리에 서고, 넘어져도 일어나지 않는다)
"""
import os
import sys
import threading

import rclpy
from geometry_msgs.msg import Twist

TOPIC = "/motion_system/goal"
RATE_HZ = 20.0


def main():
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        print("먼저 `export ROS_LOCALHOST_ONLY=1`을 실행하세요. 아니면 Motion-System에 값이 들어가지 않습니다.")
        return 1
    rclpy.init()
    node = rclpy.create_node("motion_system_send_goal")
    publisher = node.create_publisher(Twist, TOPIC, 1)
    state = {"walk": 0.0, "getup": 0.0}
    lock = threading.Lock()

    def publish():
        message = Twist()
        with lock:
            message.linear.x = state["walk"]
            message.angular.x = state["getup"]
        publisher.publish(message)

    node.create_timer(1.0 / RATE_HZ, publish)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def show():
        with lock:
            walk, getup = state["walk"], state["getup"]
        print("보내는 값: %s, 일어나기 허락 %s   (1 허락 켬 / 0 허락 끔 / w 걷기 / s 제자리 / q 끝)"
              % ("앞으로 걷기" if walk else "제자리", "켬" if getup else "끔"), flush=True)

    show()
    for line in sys.stdin:
        key = line.strip().lower()
        with lock:
            if key == "1":
                state["getup"] = 1.0
            elif key == "0":
                state["getup"] = 0.0
            elif key == "w":
                state["walk"] = 1.0
            elif key == "s":
                state["walk"] = 0.0
        if key == "q":
            break
        show()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
