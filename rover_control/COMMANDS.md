> Local review of receive-time expiry only. Keep this branch disconnected from hardware. See [the command lifetime audit](tests/command_lifetime.md) before running any examples. Historical commissioning examples in this guide do not establish that a device profile is approved.

# Rover Commands & States

Quick reference for the command link: the command functions, the programs you can run,
every button and message, and every state the rover can be in.

---

## 0. Before anything: open a terminal and activate the environment

Every new terminal in VS Code (**View → Terminal**, or **+** for another one):

```powershell
.venv\Scripts\activate          # Windows  (prompt should start with (.venv))
source .venv/bin/activate       # Mac / Linux
```

If PowerShell says scripts are disabled: `Set-ExecutionPolicy -Scope Process RemoteSigned`, then try again.

The virtual rover needs **two terminals**: one runs the rover, the other runs the base station.

---

## 1. Command functions (`CommandClient`)

The core of the commands side. Written in C++ (`include/rover/command_client.hpp`), and
available in Python through pybind11. Anything that needs to command the rover (the gamepad
program, a GUI, a test script, an arm tool) uses these functions.

```python
from rover import connect, Mode

rover = connect("127.0.0.1")       # UDP; default address is the rover PC 10.10.10.5
# rover = connect(serial="COM5")   # or an RFD900 serial modem

rover.set_mode(Mode.Teleop)
rover.drive(0.5, 0.0)              # call ~20 times a second while driving
rover.poll()                       # read whatever the rover sent back
print(rover.telemetry(), rover.link_ok())
rover.estop()
rover.close()
```

| Function | What it does | Sent |
|---|---|---|
| `drive(linear, angular)` | Drive command. `linear` -1 (reverse) … +1 (forward). `angular` -1 (turn right) … +1 (**turn left**). Clamped to ±1; NaN becomes 0. | once |
| `stop()` | Same as `drive(0, 0)` | once |
| `estop()` | Engage the e-stop. Latches on the rover. | 3× |
| `release_estop()` | Release a latched e-stop | 3× |
| `set_mode(mode)` | `Mode.Idle`, `Mode.Teleop`, `Mode.Autonomous`, `Mode.Arrived` | 3× |
| `heartbeat()` | Keep the link alive without driving | once |
| `poll()` | Read everything the rover sent back. Returns how many telemetry packets arrived. | n/a |
| `telemetry()` | Latest rover report (`mode`, `estop`, `linear`, `angular`, `battery_v`), or `None` | n/a |
| `link_ok()` | `True` if telemetry arrived in the last 1 s | n/a |
| `telemetry_age()` | Seconds since the last telemetry, or -1 if none yet | n/a |
| `stats` | `packets_sent`, `telemetry_received`, `corrupt` | n/a |
| `close()` | Close the link | n/a |

**Sign convention:** `linear`/`angular` follow ROS (REP-103), so they map directly onto
`geometry_msgs/Twist` on `/drive/cmd_vel`: `linear` → `linear.x`, `angular` → `angular.z`.
**Positive angular means turn left.**

"Sent 3×" means safety-critical commands are repeated in case the radio drops one. Each copy
has its own sequence number. A repeated mode while active cannot renew a command.

Without a real link (for tests), pass your own send/receive functions:
`CommandClient(send=my_send, recv=my_recv)`. See `tests/test_bindings.py`.

---

## 2. Programs

| Program | Runs on | What it does |
|---|---|---|
| `rover-base` | Base-station PC (or your laptop) | Reads the gamepad (or fake input) and uses `CommandClient` to command the rover 20 times a second |
| `rover-node` | Your laptop (for testing) | **Virtual rover**: receives commands, runs the safety logic, prints the drive command it *would* send to `/drive/cmd_vel` |

On the real rover, a ROS 2 node in the `comms` package will do `rover-node`'s job and publish
to `/drive/cmd_vel` for the drive team's `drive_controller`.

### `rover-base` options

| Option | Default | What it does |
|---|---|---|
| *(none)* | | Real gamepad, sends to the rover PC at `10.10.10.5` |
| `--rover-ip 127.0.0.1` | `10.10.10.5` | Where the rover is. **Use `127.0.0.1` when both run on your laptop.** |
| `--fake` | off | No gamepad needed: scripted stick movement, starts in Teleop |
| `--mode teleop` | Teleop with `--fake` unless releasing, else none | Put the rover in a mode on startup: `idle`, `teleop`, `autonomous`, `arrived` |
| `--release` | off | Request release to Idle. This flag alone never selects a driving mode, even with `--fake`. |
| `--sequence-db` | `~/.rover/sequences.sqlite3` | Reuse the same local file and radio endpoint across restarts. |
| `--print-axes` | off | Print raw gamepad axis/button numbers (to check the mapping) |
| `--serial COM5` | UDP | Send over a serial radio (RFD900) instead of the network |
| `--baud 57600` | `57600` | Serial radio baud rate |
| `--rover-port 5005` | `5005` | Rover's UDP port |
| `--listen-port 5006` | `5006` | Port to receive telemetry on |
| **Ctrl+C** | | Sends an **e-stop** to the rover, then exits |

### `rover-node` options (virtual rover)

| Option | Default | What it does |
|---|---|---|
| *(none)* | | Listen on UDP port 5005 |
| `--timeout 1.0` | `0.5` | Seconds without a packet before the rover stops (`LinkLost`) |
| `--demo-autonomy` | off | Fake autonomy stack: drives forward at 30% while in Autonomous mode |
| `--radio-serial COM4` | UDP | Receive commands from a serial radio (RFD900) instead of the network |
| `--baud 57600` | `57600` | Serial radio baud rate |
| `--port 5005` | `5005` | UDP port to listen on |
| `--base-port 5006` | `5006` | UDP port to send telemetry back to |

Add `--help` to either program to see its options.

### Build & test commands

| Command | When to use it |
|---|---|
| `tools\setup_windows.bat` (double-click) | Set up a new Windows PC from scratch: Python, C++ Build Tools, `.venv`, build, tests |
| `tools\network_setup.bat` (double-click) | Two-PC cable test: static IP (rover 10.10.10.5 / base 10.10.10.4), Private profile, firewall. `network_undo.bat` reverts |
| `python -m pip install -e ".[test]"` | First time, and **after changing any C++ file** (`src\`, `include\`, `python\bindings.cpp`) |
| `python tools\run_cpp_tests.py` | Run the C++ tests |
| `python -m pytest tests` | Run the Python tests |
| `pip install ".[gamepad]"` | Add gamepad support (pygame) |
| `pip install ".[serial]"` | Add serial support (pyserial) for the RFD900 |

Python file changes need no rebuild: just run again.

---

## 3. Gamepad controls

Xbox-style layout. Button numbers vary by controller and OS, so check yours with `rover-base --print-axes`.

| Control | Action | Function called |
|---|---|---|
| Left stick up/down | Forward / reverse | `drive(linear, …)` |
| Right stick left/right | Turn | `drive(…, angular)` |
| **B** | **E-STOP** (latches) | `estop()` |
| START | Release e-stop | `release_estop()` |
| A | Teleop mode | `set_mode(Mode.Teleop)` |
| X | Autonomous mode | `set_mode(Mode.Autonomous)` |
| BACK | Idle mode | `set_mode(Mode.Idle)` |

Stick shaping before sending: 8% deadband, 0.3 expo (finer control near centre), turning scaled to 70%.
There is no button for Arrived; use `--mode arrived`, or let the autonomy stack set it.

The drive team's `xbox_controller_node` turns with the **left** stick instead. Agree on one layout.

---

## 4. Rover modes

The rover is always in exactly one **mode**. The mode decides the LED colour and who is allowed to drive.

| Mode | LED | Who drives | Output | How to enter |
|---|---|---|---|---|
| **Idle** | Off | Nobody | Zero | Rover just started · BACK button · `--mode idle` |
| **Teleop** | Blue | Base-station sticks | Follows the sticks | A button · `--fake` · `--mode teleop` |
| **Autonomous** | Red | Rover's autonomy stack only. **Stick commands are ignored** (URC rule) | Follows autonomy commands | X button · `--mode autonomous` |
| **Arrived** | Flashing green | Nobody | Zero | `--mode arrived` (later: set by autonomy on reaching a target) |

LED colours are the historical URC convention. Check them against the 2027 rules.

Notes:
- **Changing mode** clears old stick/autonomy commands, so the rover never carries motion from one mode into another.
- **Required link loss revokes the selection.** On a command gap or release, verify Idle and check the source. Center both sticks and press A or X again. Only fresh matching input can enable output. The planner cannot grant itself control.
- The first autonomy sample has a bounded startup window (500 ms by default). The output stays zero while waiting. Once a sample arrives, the 150 ms command limit applies. Repeating the current mode before expiry never extends either deadline.

---

## 5. Drive status (what the virtual rover prints)

About 5 times a second the virtual rover prints the command it would publish to `/drive/cmd_vel`:

```
[cmd_vel] linear=+0.40 angular=+0.11 DRIVE                LED=Blue
[cmd_vel] linear=+0.00 angular=+0.00 STOP(EStop)          LED=Off
```

| Status | Meaning | How to get out of it |
|---|---|---|
| `DRIVE` | Commands are passed through to the drive system | n/a |
| `STOP(EStop)` | Software stop latched | A newer in-order release resets to held Idle. Reconnect cannot clear it. |
| `STOP(LinkLost)` | Active selection expired with no valid link | Investigate the loss. Reestablish a qualified session before reselection. |
| `STOP(NoAutonomyCmd)` | Waiting for or missing a fresh autonomy request | Verify source timing and a new selection after expiry. |
| `STOP(NoTeleopCmd)` | Waiting for or missing a fresh operator request | Verify source timing and a new selection after expiry. |
| `STOP(InvalidClock)` | Time moved backwards or became invalid | Verify the local time source, reset the clock fault, then follow stop recovery. |
| `STOP(InvalidInput)` | A non-finite command reached the controller | Diagnose the source before new selection. |
| `STOP(Idle)` | Deliberately held | Verify state and authorization. |

### Which stop wins

A latched software stop has display priority in the controller. The ROS status topic reports a clock fault separately from the stop latch. Time faults remain latched. An active mode is revoked on required link loss or input expiry, whichever is observed first. In a tie, link loss is checked first. Default timeouts let the command expire well before the link. Later heartbeats do not revive the retired mode.

## 6. Stop behavior

Even a reordered stop request takes effect. An in-order release consumes all prior motion requests. The old sequence watermark survives a period of silence. The version 2 wire cannot prove a new session or a fresh human grant after restart. Do not retry release to work around a mismatch. Independent inhibition and physical verification are still required.

### Base station restarts

`rover-base` reserves 128 consecutive sequence numbers at a time in a local SQLite database before sending. After a crash, the next process skips the unused tail. This requires one sender, a stable endpoint (UDP host and port or serial port), and persistent storage. A failed reservation blocks normal sends. Emergency stop requests can still pass the reservation check. Disk latency and transport loss still require measurement.

For Python use `connect(..., sequence_db=path)` with the same path on every invocation. Without this option the caller owns the counter via `ClientConfig.initial_seq` (last reserved number, before increment). Keep each forward gap below 32,768 including skipped reservations. Changing machines, changing endpoints, missing state, upgrading a running legacy sender or a longer gap requires a coordinated restart under independent inhibition. Avoid simultaneous senders. The database provides ordering continuity only.

The binary client sends 9-byte heartbeats instead of 17-byte drive packets until it explicitly selects Teleop, and during Autonomous, Arrived or Idle. This also prevents new stick values from using an old Teleop grant during a fast restart. A mode request is not an acknowledgement. The rover can revoke it independently. The text-only diagnostic still displays stick values.

### Clock recovery

A fault inhibits normal processing. After verifying monotonic time, call `reset_clock_fault(now_s)` on the controller. It discards the link and both motion sources, retains the sequence watermark and latches a stop. Verify the state before a new in-order release, then reselect and provide fresh input. A normal packet cannot reset a clock fault.

## 7. State transitions

```text
Boot -> Idle -> explicit mode selection -> waiting for matching input
         ^                                 |
         |                                 v
         +------ expiry or revoke ------ eligible while fresh
Stop -> latched -> in-order release -> Idle
Invalid clock -> verified clock reset -> latched stop
```

Idle or Arrived selections disable motion. The link and motion watchdogs are separate. This is a receive-side model. It cannot enforce source deadlines outside the controller.

## 8. Local regression checks

Run the [standalone audit](tests/command_lifetime.md) and CTest in a disconnected environment. With the local Python binding built, run `python tests/show_transport_limit.py`. The late fixture demonstrates why this branch still cannot be deployed. The test uses in-memory queues. The Python binding tests restrict UDP endpoints to loopback.

---

## 9. Messages on the wire

What actually travels over the radio. Each one is a small binary packet (9–23 bytes) with a
sequence number and CRC checksum. Protocol version **2**. Full byte layout is in `README.md` → *Wire protocol*.

| # | Message | Direction | Contents | Effect on the rover |
|---|---|---|---|---|
| 1 | `Heartbeat` | base → rover | nothing | Keeps the link alive (resets the 0.5 s timer) |
| 2 | `Drive` | base → rover | linear, angular (-1…1, + angular = left) | New drive command (used in Teleop only). Also keeps the link alive. Sent 20×/s |
| 3 | `EStop` | base → rover | engage / release | Latch or release the e-stop |
| 4 | `SetMode` | base → rover | Idle / Teleop / Autonomous / Arrived | Change mode (clears old commands) |
| 5 | `Telemetry` | rover → base | linear, angular, mode, e-stop, battery V | Status report, 5×/s |

Adding a new command (arm, science, camera switch…): add a message type to `protocol.hpp`/`.cpp`,
a function to `CommandClient`, its binding in `python/bindings.cpp`, and tests.

---

## 10. Timing & default settings

| Setting | Value | Where to change it |
|---|---|---|
| Base station send rate | 20 Hz | `SEND_HZ` in `base_station.py` |
| Virtual rover loop | 50 Hz | `CONTROL_HZ` in `rover_node.py` |
| Telemetry rate | 5 Hz | `TELEMETRY_HZ` in `rover_node.py` |
| Link-loss timeout (rover) | 0.5 s | `rover-node --timeout` / `ControllerConfig.watchdog_timeout_s` |
| Teleop command timeout | 0.15 s | `ControllerConfig.teleop_timeout_s` |
| First autonomy sample window | 0.5 s | `ControllerConfig.autonomy_start_timeout_s` |
| Autonomy command timeout | 0.15 s | `ControllerConfig.autonomy_timeout_s` |
| Telemetry timeout (`link_ok`) | 1.0 s | `ClientConfig.telemetry_timeout_s` |
| Critical-command repeats | 3 | `ClientConfig.critical_repeats` |
| Stick deadband / expo / turn scale | 8% / 0.3 / 70% | `DEADBAND`, `EXPO`, `TURN_SCALE` in `base_station.py` |
| Network | Rover PC `10.10.10.5`, GS PC `10.10.10.4`, UDP 5005/5006 | `python/rover/__init__.py` |

Speed caps and acceleration limits are handled by the drive team's `drive_controller`
(`config/drive/drive_config.yaml` in 2026-Rover-Code).
