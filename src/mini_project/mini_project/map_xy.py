"""터틀봇의 최신 지도 좌표를 한 번 출력한다."""

import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def main(args=None):
    rclpy.init(args=args)
    node = Node('map_xy')
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)  # 로봇의 TF가 도착하면 버퍼에 저장한다.
    deadline = time.monotonic() + 15.0
    last_error = 'TF 메시지를 기다리는 중'
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            try:
                # Time()은 현재 시각 대신 두 좌표계에서 함께 쓸 수 있는 최신 TF를 요청한다.
                transform = buffer.lookup_transform('map', 'base_link', Time())
            except TransformException as error:
                last_error = str(error)
                continue
            position = transform.transform.translation
            print(f'x={position.x:.3f}, y={position.y:.3f}', flush=True)
            return 0
        print(f'15초 안에 map 좌표를 받지 못했습니다. {last_error}', file=sys.stderr)
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()
