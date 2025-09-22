# WT901 IMU ROS 2 Package

ROS 2 package for publishing [WitMotion WT901BLECL / WT901BLE] IMU data on the `/imu` topic as [`sensor_msgs/Imu`](https://docs.ros.org/en/api/sensor_msgs/html/msg/Imu.html).

## Features
- Reads WT901 IMU data via serial (USB).
- Publishes `/imu` as `sensor_msgs/Imu` message.
- Orientation output in **quaternion** (from Roll, Pitch, Yaw).
- Angular velocity in **rad/s**, linear acceleration in **m/s²**.
- Configurable frame id, port, and publish rate.
- Built-in **covariance matrices** based on sensor datasheet specs.
- Supports **up to 50 Hz** (WT901BLECL max).

---

## Requirements
- ROS 2 Humble (tested)
- Python 3.8+
- Packages:
  - `rclpy`
  - `sensor_msgs`
  - `pyserial`

Install dependencies if missing:
```bash
sudo apt-get install python3-serial python3-colcon-common-extensions
```
---
## Build

Clone the package into your ROS 2 workspace:
```bash
cd ~/humble_ws/src
git clone <your_repo_url> wt901_imu
cd ~/humble_ws
colcon build --packages-select wt901_imu
source install/setup.bash
```
---
## Run
### Launch node
```bash
ros2 launch wt901_imu imu.launch.py
```
### Echo IMU topic
```bash
ros2 topic echo /imu
```
### Check publishing rate
```bash
ros2 topic hz /imu
```
### Parameters
| Name              | Type   | Default        | Description                             |
| ----------------- | ------ | -------------- | --------------------------------------- |
| `port`            | string | `/dev/ttyUSB0` | Serial port device                      |
| `frame_id`        | string | `imu_link`     | Frame ID for IMU data                   |
| `publish_rate_hz` | double | `50.0`         | Desired publish rate (≤ device max)     |
| `acc_variance`    | double | `9.617e-03`    | Linear acceleration variance (m²/s⁴)    |
| `gyro_variance`   | double | `7.615e-07`    | Angular velocity variance (rad²/s²)     |
| `ori_variance_rp` | double | `7.615e-07`    | Orientation variance (roll/pitch, rad²) |
| `ori_variance_y`  | double | `3.046e-04`    | Orientation variance (yaw, rad²)        |
---
## Sensor Notes

- **Default output rate** is 10 Hz.

- To use higher rates, the node sends commands to configure the WT901:

    - `FF AA 03 08 00` → set 50 Hz

    - `FF AA 00 00 00` → save to flash

- WT901BLECL supports 0.2–50 Hz output.

- Run **accelerometer and magnetometer calibration** for best accuracy (see datasheet).
---
## Example Output
```yaml
header:
  stamp:
    sec: 1758515720
    nanosec: 863656749
  frame_id: imu_link
orientation:
  x: -0.023278557362062434
  y: -0.018807373628148383
  z: 0.6551868890473117
  w: 0.7548738516367208
orientation_covariance:
- 7.615e-07
- 0.0
- 0.0
- 0.0
- 7.615e-07
- 0.0
- 0.0
- 0.0
- 0.0003046
angular_velocity:
  x: 0.0
  y: 0.0
  z: 0.0
angular_velocity_covariance:
- 7.615e-07
- 0.0
- 0.0
- 0.0
- 7.615e-07
- 0.0
- 0.0
- 0.0
- 7.615e-07
linear_acceleration:
  x: -0.0143652099609375
  y: -0.584185205078125
  z: 10.084377392578125
linear_acceleration_covariance:
- 0.009617
- 0.0
- 0.0
- 0.0
- 0.009617
- 0.0
- 0.0
- 0.0
- 0.009617
```
---
## References

- [WT901BLECL Datasheet](docs/WT901BLECL_Datasheet.pdf)

- [WT901BLE User Manual](docs/WT901BLE_User_Manual_V1.pdf)
---

## License

- I do not take any responsibility for using the program on this repository.