# comms_bridge (temporary ROS 2 bridge)

Lets `rover-base` on the base-station laptop drive the real rover through the drive team's
`drive_controller`:

```
rover-base (gamepad) --UDP 5005--> comms_bridge_node.py --/drive/cmd_vel--> drive_controller --> motors
                     <--UDP 5006--  (telemetry)
```

Python, using the same C++ safety core (`RoverController`) as everything else. Tested on a
laptop against a fake ROS layer, **not yet on the Jetson**. Long term this becomes a C++ node
in the `comms` package.

## One-time setup on the Jetson

Works on the Jetson itself (ROS 2 Humble installed) or inside the team's `orin` Docker container
(drop `sudo` there). Use the system Python (the one ROS uses), not a venv.

```bash
sudo apt install -y build-essential cmake python3-dev python3-pip
cd rover_control
python3 -m pip install --upgrade pip
python3 -m pip install -e .
```

Give the Jetson's Ethernet port (to the rover Groove radio) the address **10.10.10.5/24**.

## Run

```bash
source /opt/ros/humble/setup.bash
cd rover_control
python3 ros/comms_bridge_node.py                                  # starts at 30% speed
python3 ros/comms_bridge_node.py --ros-args -p max_linear:=0.5 -p max_angular:=0.5
```

On the base-station laptop: `rover-base` (press **A** for Teleop).

**Only one thing may publish `/drive/cmd_vel`.** Don't run `xbox_controller_node` or
`ros2 topic pub /drive/cmd_vel` at the same time.

## Disconnected recovery checks

Keep the drive controller and hardware disconnected during this review. Observe the bridge's output and status topics with simulated inputs.

1. Select Teleop with centered sticks. Interrupt commands for at least 150 ms. Verify zero output and Idle even if heartbeats continue. A required link gap also revokes the mode. The first observed timeout sets the reason, so lost radio traffic may show NoTeleopCmd before the link reports down.
2. After verifying the source, center both sticks and press A or X. In Autonomous the first command gets 500 ms by default. Subsequent commands get 150 ms. A late command needs another explicit selection. The planner cannot rearm itself.
3. An emergency stop latches via B or `/emergency_stop`. START or `--release` requests release to Idle. Confirm release before choosing a mode again. Keep the [same sequence database](../COMMANDS.md#base-station-restarts) across client restarts.
4. A clock fault requires inspection of the local clock. The reset service clears only the time fault, discards previous commands and latches a stop. It never releases the stop. Check both status topics. Restrict service access to authorized operators before any integration.

## Topics, service, parameters

| Name | Type | Notes |
|---|---|---|
| `/drive/cmd_vel` (pub) | `geometry_msgs/Twist` | 50 Hz, `linear.x`, `angular.z` (+ = left), scaled by max_linear/max_angular, exactly 0 when stopped |
| `/comms/estop` (pub) | `std_msgs/Bool` | 5 Hz |
| `/comms/link_ok` (pub) | `std_msgs/Bool` | 5 Hz |
| `/comms/mode` (pub) | `std_msgs/String` | Idle / Teleop / Autonomous / Arrived |
| `/comms/stop_reason` (pub) | `std_msgs/String` | None / EStop / LinkLost / Idle / NoAutonomyCmd / NoTeleopCmd / InvalidInput / InvalidClock |
| `/comms/led` (pub) | `std_msgs/String` | Off / Red / Blue / FlashingGreen |
| `/autonomy/cmd_vel` (sub) | `geometry_msgs/Twist` | Used only in Autonomous mode |
| `/emergency_stop` (srv) | `std_srvs/Trigger` | Engages the e-stop |
| `/comms/reset_clock_fault` (srv) | `std_srvs/Trigger` | Reset a faulty time origin while latching the stop |

Parameters: `port` 5005, `base_port` 5006, `rate_hz` 50, `link_timeout_s` 0.5,
`teleop_timeout_s` 0.15, `autonomy_timeout_s` 0.15, `autonomy_start_timeout_s` 0.5, `max_linear` 0.3, `max_angular` 0.3.

## If the wheels don't move but /drive/cmd_vel looks right

The bridge is doing its job; check the drive side. Known issues in `drive_controller` (Nov 2026):
the goBILDA 2x40A expects 50 Hz servo pulses (1500 µs = stop, 1050–1950 µs = full reverse to
full forward, ~1 s at 1500 µs to arm), but the code outputs a 50 kHz duty cycle; reverse is
dropped by `abs(speed)`; and a clock-type mismatch may crash it on its first loop.
