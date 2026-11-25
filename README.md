# TriDrishti-ControllerNode

The **TriDrishti Controller Node** (`robot_mcu_node`) decides which velocity
command reaches the TriDrishti crawler. It reads joystick input from the
operator UI, mission velocity from the autonomy stack and attitude correction,
merges them based on the active **control mode**, and publishes the final
`/cmd_vel`. It also forwards raster-probe and move-robot requests, and it stops
the robot when the operator UI cannot be reached.

This page is the home page of the Doxygen documentation. It covers:

- `src/main.cpp`: the process entry point and main loop
- `src/managers/i2wManager.cpp`: the node's logic (topics, services, control modes, watchdog)
- every header in `include/`

---

## Source layout

| File | Contents |
|------|----------|
| `src/main.cpp` | `main()`: installs the SIGINT handler, initialises logging, starts the `Robot::Robot` singleton and runs the tick loop. |
| `src/managers/i2wManager.cpp` | Implements `i2wManager` (node lifecycle wrapper) and `i2wNode` (all communication and control logic). |
| `include/managers/i2wManager.hpp` | Declares `i2wManager` and `i2wNode`, including the endpoint members and the `setupClient()` / `advertiseService()` helper templates. |
| `include/robot/robot.hpp` | `Robot::Robot`: the process-wide singleton that owns the `i2wManager`. |
| `include/mcuLogger.hpp` | `mcu::MCULogger`: one-time configuration of the shared file and console logger. |
| `include/mcuSetting.hpp` | `McuSetting`: compile-time feature switches. |
| `config/ecal-network-udp.yaml` | eCAL UDP network profile (**not applied yet**, see Configuration below). |
| `scripts/build.sh` | Build helper script. |
| `documentation/Doxyfile` | Doxygen configuration for these pages. |

---

## Architecture

```
 main()                                   src/main.cpp
   |
   |-- mcu::MCULogger::init("mcu")        logging -> ~/logs/mcu/...
   |-- Robot::Robot::instance().start()
   |       '-- i2wManager::config()       node name "robotMcu", namespace ""
   |           i2wManager::init()         creates the i2wNode
   |           i2wManager::setup()        i2wNode::OnSetup(): creates all
   |                                      topics/services/clients and starts
   |                                      the UI connection-monitor thread
   |
   |-- loop until SIGINT (Ctrl+C):
   |       robot.tick() -> i2wManager::tick() -> i2wNode::OnTick()
   |       sleep 2 ms
   |
   '-- robot.stop() -> i2wManager::dispose()  destroys the node and joins
                                              the monitor thread
```

### Classes

| Class | Role |
|-------|------|
| `Robot::Robot` | Non-copyable Meyers singleton (`instance()`). Exposes `start()`, `tick()`, `stop()` and owns one `i2wManager`. |
| `i2wManager` | Owns the node configuration and the `i2wNode` instance. Each lifecycle step (`config`, `init`, `setup`, `tick`, `dispose`) is a separate call. Its destructor calls `dispose()`. |
| `i2wNode` | The controller itself: subscriptions, publishers, service servers and clients, control-mode state and the UI watchdog thread. |
| `mcu::MCULogger` | Static-only utility that sets up the shared `Logger` once at startup. Cannot be instantiated. |
| `McuSetting` | Compile-time settings (`isWatchDogEnable`). |

### Threads and timing

- **Main thread.** Calls `i2wNode::OnTick()` in a loop. Each pass runs
  `publishCmd_Vel()`, publishes a zero velocity if the UI is not live, sleeps
  **10 ms** inside `OnTick()`, and then sleeps **2 ms** in `main()`. One cycle
  is therefore at least ~12 ms, so `/cmd_vel` is published at **~80 Hz or
  less**. Subscription and service callbacks are dispatched during the tick.
- **Connection-monitor thread.** Started at the end of `OnSetup()`. About once
  per second it runs `isConnected()`, which pings the UI host
  (`ping -c 1 -W 1 192.168.0.211`), and stores the result in the atomic
  `is_ui_live_`. The ping runs here, not in `OnTick()`, so that a slow ping
  cannot block control-mode service replies.

---

## Communication interface

All endpoints are created on the local plane (same-host IPC).

### Subscriptions

| Topic | Message type | Use |
|-------|--------------|-----|
| `/joy` | `crawler_i2w_msgs::JoyMsgs` | Joystick axes and buttons from the operator UI. Ignored while the UI is not live. |
| `/cmd_vel_correction` | `crawler_i2w_msgs::cmd_vel` | Correction velocity, added to the command in **both** modes. |
| `/mission/cmd_vel` | `crawler_i2w_msgs::cmd_vel` | Mission velocity, used in `AutoMission` mode. |

All three use best-effort delivery, a queue depth of 32 and drop-oldest on overflow.

### Publications

| Topic | Message type | Content |
|-------|--------------|---------|
| `/cmd_vel` | `crawler_i2w_msgs::cmd_vel` | Final velocity command for the drive. |
| `/cmd_vel_ui` | `crawler_i2w_msgs::cmd_vel_ui` | Feedback to the UI: the current command every tick, and the maximum-velocity limits whenever the speed factor changes. |

### Service servers

| Service | Request / Response | Behaviour |
|---------|--------------------|-----------|
| `/controller/control_mode` | `ControlModeSwitchingRequest` / `ControlModeSwitchingResponse` | Switches between `ManualJoy` (0) and `AutoMission` (1). See Control modes below. |
| `/controller/control_mode_status` | `ControlModeStatusRequest` / `ControlModeStatusResponse` | Read-only. Returns the active mode, `success = 0` and the message `"control mode query successful"`. |
| `/move_robot_service` | `MoveRobotRequest` / `MoveRobotResponse` | If the UI is live, forwards `{distance, speed}` to `/mcu/move_robot_service` and returns `result = true`. Otherwise it logs a message and returns `result = false`. |

The request/response types are in the `crawler_i2w_services` namespace. Servers
use reliable delivery with a 1000 ms call timeout.

### Service clients

| Service | Used for |
|---------|----------|
| `/mcu/move_robot_service` | Target of the `/move_robot_service` forwarding. |
| `/raster_prob_move_service` | Joystick buttons B and X (raster probe right/left). |
| `/raster_prob_home_service` | Created, but not called (its button code is commented out). |
| `/raster_prob_stop_service` | Created, but not called. |
| `/raster_linearActuator_move_service` | Created, but not called. |
| `/ui_robot_connection_check` | Created, but not called (replaced by the ping watchdog). |

Clients use a 2000 ms call timeout and allow up to 10 outstanding calls. If a
client cannot be created, the node prints an error and keeps running.

---

## Control modes

`i2wNode::ControlModeType` mirrors the `crawler_i2w_services::ControlMode` constants:

| Mode | Value | Velocity source |
|------|-------|-----------------|
| `ManualJoy` (default) | 0 | joystick command + `/cmd_vel_correction` |
| `AutoMission` | 1 | `/mission/cmd_vel` + `/cmd_vel_correction` |

The final `/cmd_vel` is computed every tick in `i2wNode::publishCmd_Vel()`:

```
ManualJoy   : cmd_vel = joystick    + correction
AutoMission : cmd_vel = mission     + correction
```

**`/controller/control_mode` return codes.** Note the inverted convention:

| Request | `success` | `active_mode` |
|---------|-----------|---------------|
| A valid mode that differs from the current one | `0` (switched) | the new mode |
| The current mode again, or an unknown value | `1` (not switched, logged as an error) | unchanged |

Every response also carries `timestamp_ns` (system clock).

---

## Joystick mapping (`/joy`)

The node uses `/joy` only while the UI is live.

| Input | Action |
|-------|--------|
| `axis2` | Linear velocity = `-(axis2 / 32767) * 10` |
| `axis0` | Angular velocity = `-(axis0 / 32767) * (2.5 * speed_factor)` |
| Deadband | Any linear or angular value with magnitude below 1.0 is set to 0. |
| `button4` (Y) | `speed_factor` + 1 (maximum 10). Publishes the new limits on `/cmd_vel_ui`. |
| `button0` (A) | `speed_factor` - 1 (minimum 1). Publishes the new limits on `/cmd_vel_ui`. |
| `button1` (B) | Calls `/raster_prob_move_service` with `{id: -1, direction: true}` (right). |
| `button2` (X) | Calls `/raster_prob_move_service` with `{id: 1, direction: false}` (left). |

`speed_factor` starts at 1, so the angular limit ranges from 2.5 to 25.

---

## Safety: UI watchdog

- `is_ui_live_` is `true` only while the UI host answers ping.
- While the UI is **not** live:
  - `/joy` messages are ignored, so the last joystick command is kept;
  - `/move_robot_service` requests are refused;
  - every tick publishes a **zero** `/cmd_vel` after the normal command.
- The UI host address is hard-coded in `i2wNode::isConnected()` (`192.168.0.211`).
- `McuSetting::isWatchDogEnable` exists, but is currently read only by
  commented-out code. It does **not** switch off the ping watchdog.

---

## Logging

`mcu::MCULogger::init("mcu")` sets up the shared logger once in `main()`:

- level: `DEBUG` and above
- output to the console **and** to a file:
  `~/logs/mcu/<DD_Mon_YYYY>/<YYYYMMDD_HHMMSS>.log`
- if `HOME` is not set, logging goes to the console only

All code then uses the `LOG_INFO(component, message)` / `LOG_ERROR(...)` macros.

---

## Configuration

These values are set in the code:

| Setting | Value | Where |
|---------|-------|-------|
| Node name / namespace | `robotMcu` / `""` | `i2wManager::config()` |
| UI host for the watchdog | `192.168.0.211` | `i2wNode::isConnected()` |
| Joystick linear scale | 10 | `/joy` callback in `i2wNode::OnSetup()` |
| Angular scale | `2.5 * speed_factor` | `/joy` callback in `i2wNode::OnSetup()` |
| Tick sleep | 10 ms (node) + 2 ms (main) | `i2wNode::OnTick()`, `main()` |

`config/ecal-network-udp.yaml` describes a cross-host UDP profile
(registration port 14000, transport port 14002, multicast group `239.0.0.1`).
`main()` prints the profile's path, which is built from the `CONFIG_DIR` compile
definition, but `i2wManager::config()` does not apply it: that assignment is
commented out. **The node currently communicates on the same host only.**

---

## Build and run

### Requirements

- CMake 3.22 or later and a C++20 compiler
- These sibling sources, at the paths `CMakeLists.txt` expects:
  - `../i2w`: the i2w communication library (path can be changed with `-DI2W_SOURCE_DIR=...`)
  - `../crawler-i2w-msgs`: message and service definitions (`-DCRAWLER_I2W_MSGS_SOURCE_DIR=...`)
  - `../../utils/logger`: the logger library

### Build

```bash
./scripts/build.sh                    # Debug build in ./build
BUILD_TYPE=Release ./scripts/build.sh # Release build
```

The script prefers a CMake from `../../sdks/cmake-*-linux-<arch>` if one exists.
It passes the eCAL install from `../i2w/build/third_party/ecal-install` (you can
override this with `I2W_ECAL_INSTALL_DIR`). Set `JOY_I2W_BUILD_DIR` to use a
different build directory.

### Run

```bash
./build/robot_mcu_node
```

Stop it with **Ctrl+C**. On SIGINT the loop exits, the node is disposed and
the monitor thread is joined.

---

## Generating this documentation

```bash
cd documentation
doxygen Doxyfile
xdg-open doc/html/index.html
```

The paths in the Doxyfile are relative to `documentation/`, so run `doxygen`
from that directory. This README is the main page
(`USE_MDFILE_AS_MAINPAGE`). The generated `doc/` directory is git-ignored.

---

## Known issues

- `publishCmd_Vel_Ui()` with `setMaxValue = true` writes `maxAngularValocity`
  twice, so the linear limit is never sent. It also does not set
  `setMaxVelocity`.
- `/cmd_vel` and `/cmd_vel_ui` messages are published with timestamps that are
  not refreshed on every tick.
- The failure message for the `/mcu/move_robot_service` client names
  `/ui_robot_connection_check` instead.
