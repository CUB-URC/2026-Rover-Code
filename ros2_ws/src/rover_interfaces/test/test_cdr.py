"""Humble wire-format checks that run without initializing a ROS node."""

import pytest
from geometry_msgs.msg import PoseWithCovariance
from rclpy.serialization import deserialize_message, serialize_message

from rover_interfaces.action import ExecuteTask, Manipulate
from rover_interfaces.msg import (
    Decision, Feedback, Intent, MissionState, Observation, TaskEvidence,
)


@pytest.mark.parametrize('kind', [
    Decision, Feedback, Intent, MissionState, Observation, TaskEvidence,
    ExecuteTask.Goal, ExecuteTask.Result, ExecuteTask.Feedback,
    Manipulate.Goal, Manipulate.Result, Manipulate.Feedback,
])
def test_round_trip(kind):
    """Instantiate every public payload, including action results and feedback."""
    message = kind()
    if hasattr(message, 'run_id'):
        message.run_id = 'run-42'
        message.clock_epoch = 2**40
    if hasattr(message, 'header'):
        message.header.stamp.sec = 48
        message.header.stamp.nanosec = 71
        message.header.frame_id = 'fixture_optical'
    if hasattr(message, 'evidence_ids'):
        message.evidence_ids = ['source-1', 'source-2']
    encoded = serialize_message(message)
    decoded = deserialize_message(encoded, kind)
    assert decoded == message
    assert decoded is not message


def test_metric_observation():
    """Verify high sequence values, duration, position and covariance survive CDR."""
    message = Observation()
    message.quality = Observation.METRIC_POSITION
    message.sequence = 2**48 + 5
    message.ttl.nanosec = 200_000_000
    message.estimate = [PoseWithCovariance()]
    message.estimate[0].pose.position.z = 1.25
    message.estimate[0].covariance[14] = 0.0025
    message.observation_id = 'post-019'
    decoded = deserialize_message(serialize_message(message), Observation)
    assert decoded == message
    assert decoded.quality != Observation.METRIC_POSE
    assert decoded.estimate[0].covariance[14] == 0.0025


def test_invalid_defaults():
    """No default-initialized value constitutes a positive decision."""
    assert Observation().quality == Observation.INVALID
    assert Decision().state == Decision.BLOCKED
    assert Feedback().provenance == Feedback.UNKNOWN
    assert not Feedback().valid
    assert not MissionState().arrival_verified
    assert not TaskEvidence().verified
    assert ExecuteTask.Result().outcome == ExecuteTask.Result.BLOCKED
    assert Manipulate.Result().outcome == Manipulate.Result.BLOCKED


def test_image_only_detection():
    box = Observation(quality=Observation.IMAGE_ONLY, class_id='hammer',
                      center_x_px=35.5, center_y_px=21.0, width_px=15.0,
                      height_px=12.0, detection_score=0.875)
    box.header.frame_id = 'camera_optical'
    box.header.stamp.sec = 12
    box.ttl.nanosec = 100_000_000
    decoded = deserialize_message(serialize_message(box), Observation)
    assert decoded == box
    assert not decoded.estimate
    assert not decoded.clock_uncertainty_known and not decoded.pair_skew_known


def test_image_only_omits_metric_payload():
    message = Observation(quality=Observation.IMAGE_ONLY, class_id='hammer',
                          center_x_px=35.5, center_y_px=21.0, width_px=15.0,
                          height_px=12.0, detection_score=0.875)
    image_bytes = len(serialize_message(message))
    message.quality = Observation.METRIC_POSITION
    message.estimate = [PoseWithCovariance()]
    # Seven pose doubles plus a 6x6 covariance, allowing CDR alignment.
    assert len(serialize_message(message)) - image_bytes >= 43 * 8


def test_unknown_ages_are_distinct_from_known_zero():
    decision = Decision()
    assert not decision.source_age_known and not decision.coverage_age_known
    decision.source_age_known = True
    decision.coverage_age_known = True
    decision.coverage_age_upper.sec = 1
    decision.coverage_age_upper.nanosec = 7
    decoded = deserialize_message(serialize_message(decision), Decision)
    assert decoded == decision
    assert decoded.source_age_upper.sec == decoded.source_age_upper.nanosec == 0


@pytest.mark.parametrize('kind,field', [
    (Intent, 'ttl'), (Observation, 'ttl'),
    (ExecuteTask.Goal, 'timeout'), (Manipulate.Goal, 'timeout'),
])
def test_deadlines_share_a_duration_and_generation_stamp(kind, field):
    message = kind()
    assert message.header.stamp.sec == message.header.stamp.nanosec == 0
    duration = getattr(message, field)
    assert duration.sec == duration.nanosec == 0
    message.header.stamp.sec = 36
    duration.sec = 1
    duration.nanosec = 500_000_000
    assert deserialize_message(serialize_message(message), kind) == message
