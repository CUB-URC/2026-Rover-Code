"""Offline callback tests. ROS message classes are real under colcon."""
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock

import numpy as np
from sensor_msgs.msg import Image

from perception.yolo_node import YoloNode


def box(kind=0, score=0.75, xy=(10.5, 15.0, 40.0, 35.0)):
    return Obj(cls=[kind], conf=[score], xyxy=[xy])


class Publication(unittest.TestCase):
    """Probe the processed invocation with inference stubbed and no hardware."""

    def setUp(self):
        self.msg = Image()
        self.msg.header.frame_id = 'fixture_optical'
        self.msg.header.stamp.sec = 34
        self.msg.header.stamp.nanosec = 90
        self.node = Obj(frame_count=2, process_every_n=3, confidence_threshold=0.4,
                        class_names=['hammer', 'other'], bridge=Mock(), model=Mock(),
                        debug_pub=Mock(), detections_pub=Mock(), best_detection_pub=Mock(),
                        status_pub=Mock(), get_logger=Mock())
        n = self.node
        n._report = lambda *args: YoloNode._report(n, *args)
        n.bridge.imgmsg_to_cv2.return_value = np.zeros((80, 100, 3), np.uint8)
        n.bridge.cv2_to_imgmsg.return_value = Image()
        n.debug_pub.get_subscription_count.return_value = 1
        n.model.return_value = [Obj(boxes=[box(), box(1, 0.90)])]

    def process(self):
        YoloNode.listener_callback(self.node, self.msg)

    def result(self, publisher):
        publisher.publish.assert_called_once()
        event = publisher.publish.call_args[0][0]
        self.assertEqual(event.header, self.msg.header)
        return event

    def status(self):
        return self.result(self.node.status_pub).status[0].message

    def test_one_array_best_and_debug_preserve_source(self):
        self.process()
        arr = self.result(self.node.detections_pub)
        self.assertEqual(len(arr.detections), 2)
        for det in arr.detections:
            self.assertEqual(det.header, self.msg.header)
        self.assertEqual(arr.detections[0].bbox.center.position.x, 25.25)
        best = self.result(self.node.best_detection_pub)
        self.assertEqual(best.results[0].hypothesis.class_id, 'other')
        self.result(self.node.debug_pub)
        self.assertEqual(self.status(), 'processed')

    def test_first_equal_score_wins_without_debug(self):
        self.node.debug_pub.get_subscription_count.return_value = 0
        self.node.model.return_value = [Obj(boxes=[box(0), box(1)])]
        self.process()
        best = self.result(self.node.best_detection_pub)
        self.assertEqual(best.results[0].hypothesis.class_id, 'hammer')
        self.node.bridge.cv2_to_imgmsg.assert_not_called()

    def test_attempt_counts_failures_but_not_stride_skips(self):
        self.process()
        self.node.model = None
        for _ in range(3):
            self.process()
        reports = self.node.status_pub.publish.call_args_list
        self.assertEqual(len(reports), 2)
        for i, call in enumerate(reports, start=1):
            status = call.args[0].status[0]
            self.assertEqual({v.key: v.value for v in status.values},
                             {'attempt': str(i), 'stride': '3'})
        self.assertEqual(self.node.best_detection_pub.publish.call_count, 1)

    def test_default_model_class_order(self):
        self.node.declare_parameter = lambda name, value: Obj(value=value)
        YoloNode._setup_parameters(self.node)
        self.node.model.return_value = [Obj(boxes=[box(i) for i in range(3)])]
        self.process()
        arr = self.result(self.node.detections_pub)
        self.assertEqual([d.results[0].hypothesis.class_id for d in arr.detections],
                         ['hammer', 'mallet', 'bottle'])

    def test_invalid_stride_is_rejected(self):
        for stride in (0, -1, True, 1.5):
            with self.subTest(stride=stride):
                def declare(name, value):
                    return Obj(value=stride if name == 'process_every_n' else value)
                node = Obj(declare_parameter=declare)
                with self.assertRaisesRegex(ValueError, 'process_every_n'):
                    YoloNode._setup_parameters(node)

    def test_empty(self):
        self.node.model.return_value = [Obj(boxes=[])]
        self.process()
        self.assertEqual(len(self.result(self.node.detections_pub).detections), 0)
        self.node.best_detection_pub.publish.assert_not_called()
        self.assertEqual(self.status(), 'processed')

    def test_stride(self):
        self.node.frame_count = 0
        self.process()
        self.process()
        self.node.model.assert_not_called()
        self.node.status_pub.publish.assert_not_called()
        self.node.detections_pub.publish.assert_not_called()
        self.process()
        self.result(self.node.detections_pub)

    def expect_failure(self, reason):
        self.process()
        self.assertEqual(self.status(), reason)
        self.node.detections_pub.publish.assert_not_called()
        self.node.best_detection_pub.publish.assert_not_called()

    def test_absent(self):
        self.node.model = None
        self.expect_failure('model_unavailable')

    def test_bad_frame(self):
        self.msg.header.frame_id = ''
        self.expect_failure('missing_frame')

    def test_unstamped(self):
        self.msg.header.stamp.sec = 0
        self.msg.header.stamp.nanosec = 0
        self.expect_failure('missing_stamp')
        self.node.model.assert_not_called()

    def test_batch_copy_and_configured_stride(self):
        self.node.frame_count = 0
        self.node.process_every_n = 1
        boxes = Mock()
        boxes.cpu.return_value.numpy.return_value = [box(), box(1)]
        self.node.model.return_value = [Obj(boxes=boxes)]
        self.process()
        self.assertEqual(len(self.result(self.node.detections_pub).detections), 2)
        boxes.cpu.assert_called_once_with()
        boxes.cpu.return_value.numpy.assert_called_once_with()

    def test_model_error(self):
        self.node.model.side_effect = RuntimeError('fixture')
        self.expect_failure('invalid_result')

    def test_unknown_class_rejects_entire_frame(self):
        self.node.model.return_value = [Obj(boxes=[box(), box(-1)])]
        self.expect_failure('invalid_result')

    def test_nan(self):
        self.node.model.return_value = [Obj(boxes=[box(score=float('nan'))])]
        self.expect_failure('invalid_result')

    def test_outside_image(self):
        self.node.model.return_value = [Obj(boxes=[box(xy=(5, 3, 110, 50))])]
        self.expect_failure('invalid_result')

    def test_does_not_draw_without_subscriber(self):
        self.node.debug_pub.get_subscription_count.return_value = 0
        self.process()
        self.result(self.node.detections_pub)
        self.node.bridge.cv2_to_imgmsg.assert_not_called()

    def test_debug_error_does_not_duplicate_or_hide_detections(self):
        self.node.bridge.cv2_to_imgmsg.side_effect = RuntimeError('fixture')
        self.process()
        self.result(self.node.detections_pub)
        self.assertEqual(self.status(), 'processed')
