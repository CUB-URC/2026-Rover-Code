# Rover interface proposals

Type definitions for review by two independent consumers per message. This package creates no nodes. It does not select a controller or change who owns a device.

| Type | Producer and interpretation |
| --- | --- |
| Observation | A sensor adapter offers an observation in the optical or explicitly named frame **at acquisition**. Consumers check role, health, time and calibration. |
| Intent | A source proposes body velocity in m/s and rad/s. A source ID alone confers no authority. |
| Decision | A read-only audit event explains which proposal was evaluated and which evidence was missing. Never use this topic as a device command. |
| Feedback | Preserve the distinction between requested, applied, estimated and measured values. Record unit, uncertainty and calibration for each quantity. |
| MissionState | An observer snapshot for the station. Losing this channel invalidates displayed status. |
| TaskEvidence | Reference an immutable local artifact and relevant source events. The hash and the evidence must be independently checked. |
| ExecuteTask | Ask the executive for an approved, named task with a deadline. Accept only allowed initiators and current profile versions. |
| Manipulate | Request a specific, pre-reviewed skill with target, tool and calibration IDs. The executive retains resource ownership and cancellation responsibility. |

Use one run ID and positive clock epoch, nonzero initialized sequences, an explicit source clock mapping and independent steady-clock expiry. Require strict ordering within each run, epoch and source. Reject unknown enum values, non-finite numbers, missing dimensions and uninitialized or expired leases. No field authorizes a device. Every consumer must enforce its own safety and freshness checks.

For metric observations, use SI units, right-handed axes, optical right/down/forward, body forward/left/up. Position covariance occupies the XYZ submatrix of the standard row-major 6×6 covariance. A position-only observation grants no orientation. Reserve INVALID for failures. An uncalibrated 2D box cannot be a metric pose. Use task-qualified uncertainty and profile-specific limits. The header is source acquisition time. TTL runs from acquisition and includes queueing, clock uncertainty and any transform delay.

A terminal action result is supported by independent evidence. Timeout, cancel, unknown state or a veto require held resources and a verified safe outcome under the subsystem policy. Restart invalidates old authority. Validate interface version, ownership, limits and the deployed graph separately from these tests.

## Isolated checks

From a clean workspace with Humble and package dependencies installed, run

```sh
colcon build --packages-select rover_interfaces --cmake-args -DBUILD_TESTING=ON
. install/setup.sh
colcon test --packages-select rover_interfaces --return-code-on-test-failure
colcon test-result --verbose
```

The C++ tests compile all public types and check their default states. The Python tests exercise serialization of the messages and each public action payload. Neither check starts a node. Run transport, compatibility and consumer tests separately before adopting these contracts. Breaking changes need a versioned migration on both sides.
