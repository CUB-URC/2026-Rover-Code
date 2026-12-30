"""Exercise one loopback-only image path with deterministic detector outputs.

Use an isolated, hardware-free workspace and the local test domain. The test
creates a synthetic image publisher and four independent output subscriptions.
"""

import os
from types import SimpleNamespace as Obj
import time
from unittest.mock import Mock

import numpy as np


def main():
    """Check delivery, stride, validity and frame identity with real Humble types."""
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
            os.environ.get('ROS_DOMAIN_ID') != '72' or not __debug__):
        raise SystemExit('Use ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=72 and normal Python mode')

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection2D, Detection2DArray

    from perception.yolo_node import YoloNode

    scope = '/fixture_yolo'
    topic = scope + '/camera'
    rclpy.init(args=['--ros-args', '-r', '__ns:=' + scope, '-r', '/image:=' + topic])
    node = YoloNode()
    peer = Node('fixture')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    arrays, bests, health, debug = [], [], [], []

    def until(condition, reason, seconds=5.0):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise AssertionError(reason)
            executor.spin_once(timeout_sec=0.02)

    def send(index):
        frame = node.bridge.cv2_to_imgmsg(np.zeros((80, 100, 3), np.uint8), encoding='bgr8')
        frame.header.frame_id = 'fixture_optical'
        frame.header.stamp.sec = 100 + index
        source.publish(frame)
        until(lambda: node.frame_count == index + 1, 'input missing or duplicated')
        return frame.header

    try:
        assert node.count_publishers(topic) == 0
        source = peer.create_publisher(Image, topic, node.image_qos)
        for kind, name, received, qos in (
            (Detection2DArray, 'perception/detections', arrays, 10),
            (Detection2D, 'mission/object_detection', bests, 10),
            (DiagnosticArray, 'perception/yolo_status', health, 10),
            (Image, 'perception/yolo_debug', debug, node.image_qos),
        ):
            peer.create_subscription(kind, name, received.append, qos)
        pubs = [source, node.detections_pub, node.best_detection_pub,
                node.status_pub, node.debug_pub]
        until(lambda: all(p.get_subscription_count() == 1 for p in pubs),
              'unmatched or unexpected subscriber')
        assert node.count_publishers(topic) == 1
        boxes = [Obj(cls=[0.], conf=[0.72], xyxy=[[1., 2., 13., 20.]]),
                 Obj(cls=[0.], conf=[0.88], xyxy=[[10., 4., 40., 35.]])]
        node.model = Mock(return_value=[Obj(boxes=boxes)])
        send(0)
        send(1)
        assert node.model.call_count == 0
        header = send(2)
        until(lambda: arrays and bests and health and debug, 'missing outputs')
        assert len(arrays[0].detections) == 2
        assert bests[0].results[0].hypothesis.score > 0.87
        assert all(m.header == header for m in [*arrays, *bests, *health, *debug,
                                                 *arrays[0].detections])
        assert debug[0].width == 50
        assert arrays[0].detections[1].bbox.center.position.x == 25.0

        node.model = Mock(return_value=[Obj(boxes=[])])
        send(3)
        send(4)
        header = send(5)
        until(lambda: len(health) >= 2 and len(arrays) >= 2, 'missing empty result')
        assert not arrays[1].detections and arrays[1].header == header
        node.model = None
        for i in range(6, 9):
            send(i)
        until(lambda: len(health) >= 3, 'missing availability result')
        node.model = Mock(side_effect=RuntimeError('injected failure'))
        for i in range(9, 12):
            send(i)
        until(lambda: len(health) >= 4, 'missing failure result')

        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert len(arrays) == 2 and len(bests) == 1 and node.frame_count == 12
        assert [m.status[0].message for m in health] == [
            'processed', 'processed', 'model_unavailable', 'invalid_result']
        print('PASS. 12 images, 2 arrays, 1 best box and 4 expected health events.')
    finally:
        executor.shutdown()
        peer.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
