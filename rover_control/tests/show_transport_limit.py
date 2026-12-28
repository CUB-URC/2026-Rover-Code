"""Counterexample to interpreting receive-time freshness as source freshness.

This exercise uses two in-memory queues only. A motion proposal and a mode
selection reach the same fresh controller state after different queue delays.
The legacy packet format cannot express that difference.
"""

from unittest.mock import Mock, patch

from rover import DriveCmd, Mode, Packet, SetModeCmd, encode
from rover.bridge_core import BridgeCore


def simulate(queued_for):
    generated = 5.0 - queued_for
    frames = [encode(Packet(1, SetModeCmd(Mode.Teleop))),
              encode(Packet(2, DriveCmd(0.25, 0.0)))]
    queue = Mock()
    queue.recv_raw.return_value = [(f, ('fixture', 0)) for f in frames]
    with patch('rover.bridge_core.UdpLink', return_value=queue):
        bridge = BridgeCore()
        # Record the true origin only in the evaluator, outside the bridge.
        result = bridge.step(5.0)
        return dict(generated=generated, received=5.0, eligible=result.drive.enabled,
                    velocity_request=result.linear)


if __name__ == '__main__':
    fresh = simulate(0.02)
    delayed = simulate(2.0)
    print('Fresh fixture', fresh)
    print('Late fixture', delayed)
    if delayed['eligible']:
        print('BLOCKED. The old wire carries no usable source deadline.')
    else:
        print('Investigate the change. Re-evaluate the complete session contract.')
