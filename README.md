# sts3215_ros2_driver

C++17 driver for Feetech STS3215 serial bus servos (the servos in the SO-101 arm), in two layers:

| Package | Depends on ROS? | What it is |
|---|---|---|
| `sts_servo_sdk` | No (plain CMake) | Packet encoder and parser, Linux serial port, request/reply bus with timeout and retries, driver state machine, in-memory fake servo bus, `sts_cli` tool. Installs a CMake package and builds a `.deb` with CPack. |
| `sts3215_ros2` | Yes (ament_cmake, Jazzy) | `driver_node`: publishes `joint_states`, takes position commands, heartbeat watchdog, e-stop and reset services, `/diagnostics`. |

> **Status: tested against the fake servo bus only.** Nothing here has run on a real STS3215 yet.
> The register map comes from LeRobot's `feetech/tables.py`; timing, echo and error flags of a real
> adapter may differ. Calibration offsets are not applied (tick 2048 = 0 rad).

## Architecture

```
            ~/command  ~/heartbeat  ~/start ~/stop ~/reset ~/estop
                 |          |              |
            +----v----------v--------------v-----+
            |  driver_node (single-threaded)      |  joint_states, ~/state, /diagnostics
            |   loop @ rate_hz:                   +------------------------------------>
            |   read all -> watchdog -> sync_write|
            +----------------+--------------------+
                             | DriverStateMachine (pure, no I/O)
            +----------------v--------------------+
            |  ServoBus: transact(request)        |  flush -> write -> read until deadline
            |   timeout, retries, echo skip, stats|  -> parse -> retry
            +----------------+--------------------+
                             | ByteStream
              +--------------+--------------+
              |                             |
        PosixSerial                    FakeServoBus
   (termios, poll, 1 Mbps 8N1)   (emulated servos, fault injection)
```

### State machine

| From | Event | To | Servo action |
|---|---|---|---|
| IDLE | start | ACTIVE | goal := present position, torque on |
| ACTIVE | stop | IDLE | torque off |
| ACTIVE | heartbeat timeout | FAULT | hold: goal := last read position, torque stays on |
| IDLE / ACTIVE | comm failure (N failed cycles) | FAULT | hold |
| FAULT | reset | IDLE | torque off |
| any but ESTOP | estop | ESTOP | torque off |
| ESTOP | reset | IDLE | none |

Every other event is ignored and reported as such by the service. Commands reach the servos only in ACTIVE.
A fault holds position instead of cutting torque, because an arm with torque off falls under gravity.

## Build and test (Ubuntu 24.04, ROS 2 Jazzy)

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone https://github.com/Alpenj/sts3215_ros2_driver.git
cd ~/ws
rosdep install --from-paths src --ignore-src -y
colcon build
colcon test && colcon test-result --verbose
```

SDK alone, without ROS:

```bash
cmake -S sts_servo_sdk -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
cd build && cpack -G DEB      # libsts-servo-sdk-dev_0.1.0_amd64.deb
```

## Run without hardware

```bash
./build/sts_servo_sdk/sts_cli --fake scan 8
./build/sts_servo_sdk/sts_cli --fake move 1 3000

source install/setup.bash
python3 src/sts3215_ros2_driver/scripts/demo_fake.py   # scripted walkthrough, see below
```

By hand (start the heartbeat first: `ros2 topic pub` can take over a second to begin publishing,
longer than the 1 s watchdog):

```bash
ros2 launch sts3215_ros2 driver.launch.py use_fake_bus:=true
ros2 topic pub -r 10 /sts3215_driver/heartbeat std_msgs/msg/Empty      # second terminal, keep running
ros2 service call /sts3215_driver/start std_srvs/srv/Trigger
ros2 topic pub --once /sts3215_driver/command sensor_msgs/msg/JointState \
  "{name: [shoulder_pan], position: [0.5]}"
ros2 topic echo /joint_states
ros2 service call /sts3215_driver/fake/disconnect std_srvs/srv/SetBool "{data: true}"   # -> FAULT
```

## Verified so far (fake bus, WSL2 Ubuntu 24.04, ROS 2 Jazzy, g++ 13.3)

- `colcon build` with `-Wall -Wextra -Wpedantic -Werror`: both packages build.
- `colcon test`: 26 GoogleTest cases, 0 failures (SDK: 8 protocol/parser, 10 bus, 4 state machine; node: 4 conversion).
  `colcon test-result` reports 27 because it also counts the node's gtest binary once as a CTest entry.
- Mutation check: deleting the echo-skip line in `ServoBus::transact` makes `ServoBus.SkipsEchoOfOwnRequest` fail; restoring it passes again.
- `cpack -G DEB` builds `libsts-servo-sdk-dev_0.1.0_amd64.deb` (headers, `libsts_servo_sdk.a`, CMake config, `sts_cli`).
  A separate CMake project extracted from the `.deb` finds it with `find_package(sts_servo_sdk 0.1)` and links.
- `sts_cli --fake`: scan finds IDs 1..6, read/move/ping work, ping to a missing ID exits 1.
- `scripts/demo_fake.py`, three runs with the same outcome:

```
1) state at launch: IDLE
   call start -> IDLE -> ACTIVE
2) command shoulder_pan -> 0.5 rad
   shoulder_pan = 0.500 rad, state ACTIVE
3) controller stops sending heartbeats
   state FAULT after 0.94 s, shoulder_pan held at 0.500 rad
   call start -> ignored in FAULT
   call reset -> FAULT -> IDLE
4) servos disconnect while ACTIVE
   call start -> IDLE -> ACTIVE
   state FAULT after 1.47 s
   diagnostics: ERROR FAULT (requests=2125, timeouts=108, checksum_errors=0, servo_errors=0, failures=36, consecutive_failed_cycles=5)
   call reset -> FAULT -> IDLE
5) e-stop
   call start -> IDLE -> ACTIVE
   call estop -> ACTIVE -> ESTOP
   call stop  -> ignored in ESTOP
   call reset -> ESTOP -> IDLE
```

Detecting a disconnected bus takes about `comm_fail_threshold x servos x (retries + 1) x reply_timeout`
= 3 x 6 x 3 x 20 ms ≈ 1.1 s plus loop overhead (1.47 s measured). Lower the retries or timeout if that is too slow.

## Run on an SO-101 (not yet verified)

```bash
sts_cli --port /dev/ttyACM0 scan 10
ros2 launch sts3215_ros2 driver.launch.py port:=/dev/ttyACM0
```

The user needs access to the port (`sudo usermod -aG dialout $USER`). Narrow `min_ticks`/`max_ticks`
in `config/so101.yaml` before enabling torque.

## Known limits

- Fake-bus tests only; no hardware-in-the-loop run yet. Real adapter echo, reply latency and error flags are unverified.
- One bus per node, reads servo by servo (no SYNC_READ yet).
- No per-joint calibration, velocity or current control.
- `disable_torque_on_shutdown` (default true) lets the arm drop when the node exits.

License: Apache-2.0
