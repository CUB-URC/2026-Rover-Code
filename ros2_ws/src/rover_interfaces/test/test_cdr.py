"""Humble wire-format checks that run without initializing a ROS node."""

import pytest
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
    message.estimate.pose.position.z = 1.25
    message.estimate.covariance[14] = 0.0025
    message.observation_id = 'post-019'
    decoded = deserialize_message(serialize_message(message), Observation)
    assert decoded == message
    assert decoded.quality != Observation.METRIC_POSE
    assert decoded.estimate.covariance[14] == 0.0025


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
