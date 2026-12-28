# ps2_driver

ROS1 Melodic driver for PS2 controllers on NVIDIA Jetson Nano (Ubuntu 18.04).

This package is strictly scoped to **hardware communication, packet parsing, analog calibration, and ROS topic publishing**. It has **no** dependency on vehicle kinematics, tracked-robot mixing, PID, or motor/Arduino control (`NFR-06`).

---

## 1. Prerequisites

- **OS & ROS**: Ubuntu 18.04 with **ROS1 Melodic** (`roscpp`, `sensor_msgs`, `std_msgs`)
- **Build tools**: `catkin`, `g++` (C++14)
- **Optional (recommended for hardware verification)**:
  ```bash
  sudo apt-get update && sudo apt-get install -y joystick
  ```

---

## 2. Download & Build

Clone the repository into your ROS1 catkin workspace and build:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/DanHuyhcmus-embedded/ps2_driver.git

cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

> **Tip:** Add `source ~/catkin_ws/devel/setup.bash` to your `~/.bashrc` so you do not have to source it in every new terminal.

---

## 3. Hardware Setup & Permissions

### Option A: USB PS2 Adapter / 2.4 GHz Wireless Dongle (`linux_joy`)
1. Plug in the USB receiver and check the joystick device path:
   ```bash
   ls -l /dev/input/js*
   ```
2. Test raw button and axis indices with `jstest`:
   ```bash
   jstest /dev/input/js0
   ```
3. If you encounter a permission error opening `/dev/input/js0`, add your user to the `input` group (then log out and log back in):
   ```bash
   sudo usermod -aG input $USER
   ```

### Option B: Serial / MCU-bridged UART (`serial`)
1. Connect your UART bridge (e.g., `/dev/ttyUSB0` or `/dev/ttyTHS1`).
2. Add your user to the `dialout` group (then log out and log back in):
   ```bash
   sudo usermod -aG dialout $USER
   ```
3. Set `hardware.backend: "serial"`, `hardware.device_path`, `hardware.baudrate`, `controller.data_timeout_sec` (e.g., `0.5`), and `calibration` ranges in [`config/ps2_driver.yaml`](config/ps2_driver.yaml).

---

## 4. Usage

### Launch the Driver
Start `ps2_node` with the default configuration (`/dev/input/js0`):
```bash
roslaunch ps2_driver ps2_driver.launch
```

Specify a custom device path:
```bash
roslaunch ps2_driver ps2_driver.launch device_path:=/dev/input/js1
```

Specify a custom YAML configuration file:
```bash
roslaunch ps2_driver ps2_driver.launch config_file:=/path/to/your_ps2_driver.yaml
```

### Verify Published Topics
In another terminal (after sourcing `~/catkin_ws/devel/setup.bash`):
```bash
# Check connection status (true = connected, false = disconnected)
rostopic echo /ps2/status

# View normalized axes and button states (published at 50 Hz when connected)
rostopic echo /joy
```

### Debug Logging
Enable `DEBUG` logging to inspect raw and normalized values:
```bash
rosrun rqt_logger_level rqt_logger_level
# Set /ps2_node logger level to Debug
```

---

## 5. Configuration (`config/ps2_driver.yaml`)

All runtime parameters are defined in [`config/ps2_driver.yaml`](config/ps2_driver.yaml):
- **`publish_rate_hz`**: Publish rate for `/joy` (default: `50.0` Hz).
- **`hardware.backend`**: `"linux_joy"` (USB/wireless dongle) or `"serial"` (UART bridge).
- **`hardware.device_path` / `baudrate`**: Device path (e.g., `/dev/input/js0`, `/dev/ttyUSB0`) and serial baudrate (`115200`).
- **`controller.reconnect_interval_sec` / `data_timeout_sec`**: Auto-reconnect interval and packet timeout (`0.0` for event-driven `linux_joy`; e.g. `0.5` for `serial`).
- **`parser.axis_map` / `button_map` / `dpad_as_axes`**: Map your adapter's raw indices (from `jstest`) to the standardized ROS `Joy` layout without modifying code.
- **`calibration`**: `min`, `center`, `max`, `deadzone`, and `invert` per axis (`-32767..32767` for `linux_joy`; `0..255` with `center: 128` for raw serial bytes).

---

## 6. Architecture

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

## 7. ROS1 Interface

### Node
- `ps2_node`

### Published Topics
| Topic | Type | Rate | Description |
| :--- | :--- | :--- | :--- |
| `/joy` | `sensor_msgs/Joy` | 50 Hz (configurable) | Normalized axes and button states. **Only published when connected with valid data** (never publishes fake zeros on disconnect). |
| `/ps2/status` | `std_msgs/Bool` | Latched + periodic | `true` when connected and receiving valid data; `false` when disconnected or timed out. |

---

## 8. Standardized `sensor_msgs/Joy` Mapping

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

## 9. Running Unit Tests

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
