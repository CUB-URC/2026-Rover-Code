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

## Event time and expiry

Every header records the event in the producer's ROS clock domain, within a run and positive clock epoch. Preserve this stamp when relaying or transforming. The event is acquisition for Observation, generation for Intent and action goals, evaluation for Decision, the stated quantity event for Feedback, snapshot time for MissionState and evidence event time for TaskEvidence. Frame IDs name the actual coordinate frame and may be empty for nonspatial events.

Use a qualified mapping to receiver steady time. Invalidate pending work on a clock jump or epoch change. Reject zero or unmapped stamps, future events beyond the mapping uncertainty, uninitialized sequences and out-of-order data within a run, epoch and source. Use separate monotonic receipt watchdogs for silence. The existing drive watchdog measures only time since receipt.

All intervals use `builtin_interfaces/Duration` (whole seconds and nanoseconds in [0, 10⁹)). Reject negative or malformed intervals. Zero TTL or goal timeout is invalid. Budget starts at the stamped event, including transport, queueing and transform delay. Expire at equality. If the earliest plausible generation time plus the budget has passed, hold. For example, 120 ms elapsed plus 30 ms of uncertainty exhausts a 150 ms TTL. Recheck on every use. Do not restart the budget on arrival or retry.

A zero age, skew or uncertainty is meaningful only with its matching known flag set. Missing bounds cannot establish freshness. A decision requiring source and coverage ages must stay blocked if either is unknown. Require pair skew only for paired measurements.

## Images and metric frames

For each valid axis-aligned YOLO detection, preserve the source image header and copy the selected hypothesis class ID and score. Copy `bbox.center.position.x/y` and `bbox.size_x/y` to the pixel fields, using the full image before display scaling. Require a nonempty class, finite score in [0, 1] and positive box dimensions inside the source image. Set `IMAGE_ONLY` and leave `estimate` empty. The bounded sequence omits the unused pose and covariance from the wire. For either metric quality, require exactly one estimate and read `estimate[0]`. Reject any mismatch between quality and length. Supply IDs, clock context and lifetime from the adapter. An empty array contains no observations. Never turn missing depth into a zero-range target.

For metric observations use SI units and right-handed axes. Optical axes are right/down/forward and body axes forward/left/up. Preserve the reported ArUco frame (`zed_camera_frame` where configured). Transform to `map` or `odom` only with a valid transform at acquisition, propagating covariance. Never relabel axes. Position covariance occupies the XYZ submatrix of the row-major 6×6 matrix. Position alone grants no orientation. Reject unknown enum values and non-finite data.

## Boundary with legacy drive commands

Intent proposes SI forward speed and left-positive yaw rate in `base_link`. The current unstamped `/drive/cmd_vel` Twist carries normalized effort. There is no direct conversion in this package. Never remap Intent to that topic or treat a received Twist as a fresh stamped Intent.

A future adapter must check authority, source age and frame first. Given a validated effective track width w, the requested side speeds are v − ωw/2 and v + ωw/2. Use a calibrated speed controller to obtain signed normalized side efforts L and R within limits. The existing mixer expects `linear.x = (L + R) / 2` and `angular.z = (R - L) / 2`. Verify sign and reverse support at the drive boundary before enabling this path. The Xbox node forwards right-positive stick X, which needs one sign inversion at input for left-positive yaw. Do not invert again in the mixer. Missing calibration, unsupported direction or expired intent must inhibit motion.

## Action ownership and completion

For both actions the executive owns resources and forwards cancellation to the executing server and child skills. The server must stop work, verify the subsystem's safe state and report evidence before releasing resources. A cancel request alone is insufficient. Keep resources held if verification fails. Terminal status and outcome must agree.

| ROS action status | Result outcome |
| --- | --- |
| Goal rejected before acceptance | No result expected |
| SUCCEEDED | VERIFIED with independent evidence |
| ABORTED | BLOCKED for an unmet precondition, ABORTED for failure, timeout or unverified stop |
| CANCELED | CANCELED after accepted cancellation and verified safe termination |

Treat inconsistent pairs, missing results and unknown status as unverified. Restart invalidates old authority. No message authorizes a device by itself.

## Isolated checks

From a clean workspace with Humble and package dependencies installed, run

```sh
colcon build --packages-select rover_interfaces --cmake-args -DBUILD_TESTING=ON
. install/setup.sh
colcon test --packages-select rover_interfaces --return-code-on-test-failure
colcon test-result --verbose
```

The C++ tests compile all public types and check their default states. The Python tests exercise serialization of the messages and each public action payload. Neither check starts a node. Run transport, compatibility and consumer tests separately before adopting these contracts. Breaking changes need a versioned migration on both sides.
