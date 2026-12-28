# ps2_driver

ROS1 Melodic driver for PS2 controllers on NVIDIA Jetson Nano (Ubuntu 18.04).

This package is strictly scoped to **hardware communication, packet parsing, analog calibration, and ROS topic publishing**. It has **no** dependency on vehicle kinematics, tracked-robot mixing, PID, or motor/Arduino control (`NFR-06`).

---

## 1. Architecture

```text
PS2 Hardware (/dev/input/js0 or Serial UART)
       │
       ▼
  PS2Hardware (IPS2Hardware: LinuxJoyHardware / SerialPS2Hardware)
       │
       ▼
  PS2Parser (Packet validation, mode detection, axis/button mapping)
       │
       ▼
  PS2Calibration (Min/Center/Max normalization to [-1, 1], deadzone, invert)
       │
       ▼
  PS2Controller (Connection state machine, edge detection, auto-reconnect)
       │
       ▼
  PS2ROSNode (ps2_node) ──► /joy (sensor_msgs/Joy @ 50 Hz)
                        ──► /ps2/status (std_msgs/Bool, latched)
```

---

## 2. ROS1 Interface

### Node
- `ps2_node`

### Published Topics
| Topic | Type | Rate | Description |
| :--- | :--- | :--- | :--- |
| `/joy` | `sensor_msgs/Joy` | 50 Hz (configurable) | Normalized axes and button states. **Only published when connected with valid data** (never publishes fake zeros on disconnect). |
| `/ps2/status` | `std_msgs/Bool` | Latched + periodic | `true` when connected and receiving valid data; `false` when disconnected or timed out. |

---

## 3. Standardized `sensor_msgs/Joy` Mapping

### Axes (`axes[0..3]`, range `[-1.0, 1.0]`)
| Index | Name | Description |
| :--- | :--- | :--- |
| `0` | Left Stick X | `-1.0` to `+1.0` |
| `1` | Left Stick Y | `-1.0` to `+1.0` (inverted by default in YAML so up = `+1.0`) |
| `2` | Right Stick X | `-1.0` to `+1.0` |
| `3` | Right Stick Y | `-1.0` to `+1.0` (inverted by default in YAML so up = `+1.0`) |

### Buttons (`buttons[0..15]`, values `0` or `1`)
| Index | Button | Group |
| :--- | :--- | :--- |
| `0` | Cross | Action |
| `1` | Circle | Action |
| `2` | Square | Action |
| `3` | Triangle | Action |
| `4` | L1 | Shoulder |
| `5` | R1 | Shoulder |
| `6` | L2 | Shoulder |
| `7` | R2 | Shoulder |
| `8` | Select | System |
| `9` | Start | System |
| `10` | L3 | Analog |
| `11` | R3 | Analog |
| `12` | Up | Navigation |
| `13` | Down | Navigation |
| `14` | Left | Navigation |
| `15` | Right | Navigation |

> **Note:** USB PS2 adapters vary in hardware button numbering. Use `jstest /dev/input/js0` to verify your adapter's indices and update `parser/button_map` and `parser/axis_map` in [`config/ps2_driver.yaml`](config/ps2_driver.yaml) without modifying code.

---

## 4. Build & Run on Jetson Nano (ROS1 Melodic)

```bash
cd ~/catkin_ws/src
ln -s /home/danhuy/ps2_driver .
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

Launch the driver:
```bash
roslaunch ps2_driver ps2_driver.launch
```

Or specify a custom device path:
```bash
roslaunch ps2_driver ps2_driver.launch device_path:=/dev/input/js1
```

Enable `DEBUG` logging to inspect raw & normalized values:
```bash
rosrun rqt_logger_level rqt_logger_level
# Set /ps2_node logger level to Debug
```

---

## 5. Running Unit Tests

Inside a ROS1 catkin workspace:
```bash
catkin_make run_tests_ps2_driver
```

Or standalone with `g++` and `gtest` (no ROS required for core tests):
```bash
g++ -std=c++14 -Wall -Wextra -Iinclude \
  src/ps2_hardware.cpp src/ps2_parser.cpp src/ps2_calibration.cpp src/ps2_controller.cpp \
  test/test_ps2_driver.cpp -lgtest -lpthread -o /tmp/test_ps2_driver && /tmp/test_ps2_driver
```
