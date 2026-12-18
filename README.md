# 3-DOF Gimbal Stabiliser

A small three-axis gimbal that keeps its platform level while the base is moved around. It uses an ESP32, an MPU6050 and three SG90 servos, and is controlled from a PC over USB with ROS 2 (Jazzy).

I kept the ESP32 as dumb as possible: it reads the IMU and drives the servos, nothing else. The filtering and control run in ROS 2 on the PC, which makes the gains easy to tune live and the signals easy to plot.

```mermaid
flowchart LR
    IMU[MPU6050] -- I2C --> ESP[ESP32]
    ESP -- "USB serial: raw IMU, 100 Hz" --> BR[serial_bridge]
    BR -- /imu/raw --> EST[attitude_estimator]
    EST -- /imu/data --> CTRL[gimbal_controller<br/>3x PID]
    CTRL -- /servo_cmd --> BR
    BR -- "USB serial: servo angles" --> ESP
    ESP -- PWM --> SERVOS[3x SG90]
```

## Contents

- [How it works](#how-it-works)
- [Hardware](#hardware)
- [Repository layout](#repository-layout)
- [Setup](#setup)
- [Bring-up](#bring-up)
- [Tuning](#tuning)
- [Known limitations](#known-limitations)
- [Troubleshooting](#troubleshooting)
- [Ideas for later](#ideas-for-later)

## How it works

**Sensing.** The MPU6050 sits on the moving platform. Its raw counts are streamed at 100 Hz as plain text lines, e.g. `I,1234567,120,-30,16380,5,-2,1`.

**Filtering.** Orientation comes from a Mahony complementary filter, which is a 6-axis (gyro + accelerometer) filter working on a quaternion. It is not a Kalman filter. The gyro is integrated every step. The accelerometer gives the direction of gravity, and the cross product between the measured and predicted gravity vectors is fed back into the gyro rate through a PI term:

$$
\omega_{corr} = \omega_{gyro} + K_p\,e + K_i\!\int e\,dt, \qquad e = \hat{a}_{meas} \times \hat{v}_{pred}
$$

Other noise and drift handling:

| Stage | What it does |
|---|---|
| MPU6050 hardware low-pass | DLPF set to about 44 Hz on the sensor itself |
| Gyro bias calibration | average over about 3 s at start-up, must be still |
| Online bias tracking | slow update of the bias only while the platform is nearly motionless |
| Accelerometer gating | accel is ignored when $\left|\,\lvert a\rvert/g - 1\,\right| > 0.15$ (shaking, sudden moves) |
| Yaw deadband | yaw rates below about 0.23 deg/s are treated as zero |
| Servo deadband | servo commands that change by less than 0.3 deg are not sent (reduces buzzing) |

**Control.** Roll, pitch and yaw each have their own PID loop. Because the IMU is on the platform, the loop is closed on the quantity that matters:

$$
e = r - \theta_{meas}, \qquad u = K_p\,e + K_i\!\int e\,dt - K_d\,\dot{\theta}_{gyro}
$$

The derivative term uses the gyro rate directly, so there is no differentiation noise and no kick when the setpoint changes. The servo angle is `center + sign * u + trim`, clamped to the configured limits and with a clamped integrator for anti-windup.

**Safety.** If the PC stops sending commands for 1 s the ESP32 moves the servos back to centre. If `/imu/data` stops, the controller parks the servos at centre as well.

## Hardware

| Part | Notes |
|---|---|
| ESP32 dev board | any 30/38-pin ESP32 DevKit |
| MPU6050 breakout (GY-521) | mounted flat on the platform, **X forward, Y left, Z up** |
| 3x SG90 micro servos | stacked base, yaw, pitch, roll, platform |
| 5 V supply, 2 A or more | for the servos only |
| 470-1000 uF capacitor | across the servo supply |

| Connection | Pin |
|---|---|
| MPU6050 VCC / GND | 3V3 / GND |
| MPU6050 SDA / SCL | GPIO21 / GPIO22 |
| MPU6050 AD0 | GND (I2C address 0x68) |
| Roll servo signal | GPIO25 |
| Pitch servo signal | GPIO26 |
| Yaw servo signal | GPIO27 |
| Servo power | external 5 V, ground shared with the ESP32 |

Do not power the servos from the ESP32 3V3 or USB pin. The brown-outs reset the board and the IMU stream stops.

## Repository layout

```
gimbal_ws/
├── firmware/gimbal_esp32/gimbal_esp32.ino     ESP32 firmware (Arduino)
└── src/gimbal_stabilizer/                     ROS 2 package (ament_python)
    ├── gimbal_stabilizer/
    │   ├── serial_bridge.py                   serial <-> ROS topics
    │   ├── attitude_estimator.py              Mahony filter node
    │   ├── gimbal_controller.py               3x PID node
    │   ├── servo_tester.py                    sine sweep for checking servo directions
    │   ├── math_utils.py                      filter, PID, quaternion helpers (no ROS imports)
    │   └── protocol.py                        serial line format
    ├── launch/gimbal.launch.py
    ├── config/gimbal_params.yaml              all gains and limits
    └── test/test_math_utils.py                offline tests
```

### ROS interfaces

| Node | Subscribes | Publishes | Services |
|---|---|---|---|
| `serial_bridge` | `/servo_cmd` (Float32MultiArray, deg) | `/imu/raw` (Imu) | |
| `attitude_estimator` | `/imu/raw` | `/imu/data` (Imu), `/gimbal/attitude` (Vector3Stamped, deg) | `/gimbal/recalibrate` (Trigger) |
| `gimbal_controller` | `/imu/data`, `/gimbal/setpoint` (Vector3, deg) | `/servo_cmd`, `/gimbal/error` (Vector3Stamped, deg) | `/gimbal/enable` (SetBool) |

## Setup

Tested layout: Ubuntu 24.04, ROS 2 Jazzy, Arduino IDE with the Espressif ESP32 board package.

**1. Flash the ESP32**

1. Install the *esp32 by Espressif* board package and the **ESP32Servo** library.
2. Open `firmware/gimbal_esp32/gimbal_esp32.ino`, select *ESP32 Dev Module* and upload.
3. Open the Serial Monitor at 460800 baud once. You should see `# MPU6050 OK` followed by a stream of `I,...` lines. Close the monitor afterwards, only one program can hold the port.

Servos go to 90 degrees at boot. Assemble the gimbal with every servo at 90 so the platform starts level and straight.

**2. Build the workspace**

```bash
sudo apt install python3-serial python3-colcon-common-extensions
sudo usermod -aG dialout $USER        # log out and in again, once

source /opt/ros/jazzy/setup.bash
cd gimbal_ws
colcon build --symlink-install
source install/setup.bash
```

The maths and protocol tests need no hardware:

```bash
python3 -m pytest src/gimbal_stabilizer/test
```

## Bring-up

**1. Check the IMU stream**

```bash
ros2 launch gimbal_stabilizer gimbal.launch.py port:=/dev/ttyUSB0    # or /dev/ttyACM0
```

Keep the gimbal still until the log says `Calibrated`. In another terminal:

```bash
ros2 topic hz /imu/raw                 # about 100 Hz
ros2 topic echo /gimbal/attitude       # x = roll, y = pitch, z = yaw (degrees)
```

**2. Check the servo directions.** Stop the launch and run these in separate terminals (the controller is not started, so the tester owns the servos):

```bash
ros2 run gimbal_stabilizer serial_bridge --ros-args -p port:=/dev/ttyUSB0
ros2 run gimbal_stabilizer attitude_estimator
ros2 run gimbal_stabilizer servo_tester --ros-args -p axis:=0 -p amplitude:=20.0   # 0 roll, 1 pitch, 2 yaw
```

Watch `/gimbal/attitude`. If a larger servo angle makes the measured angle larger, keep `sign: 1.0` for that axis in `config/gimbal_params.yaml`, otherwise set `-1.0`. Do this for all three axes. A wrong sign sends that axis straight to its end stop once the controller runs.

**3. Stabilise**

```bash
ros2 launch gimbal_stabilizer gimbal.launch.py
```

Hold the base still during calibration, then tilt it. The platform should stay level.

Handy commands:

```bash
# hold 10 degrees of roll
ros2 topic pub --once /gimbal/setpoint geometry_msgs/msg/Vector3 "{x: 10.0, y: 0.0, z: 0.0}"

# re-zero gyro bias and set the current pose as level / yaw 0 (hold still for 3 s)
ros2 service call /gimbal/recalibrate std_srvs/srv/Trigger

# park the servos at centre / resume
ros2 service call /gimbal/enable std_srvs/srv/SetBool "{data: false}"
```

## Tuning

The gains in `config/gimbal_params.yaml` are starting values. Expect to tune them for your servos and your platform weight. They can be changed live:

```bash
ros2 param set /gimbal_controller roll.kp 1.5
ros2 run rqt_plot rqt_plot /gimbal/attitude/vector/x /gimbal/attitude/vector/y /gimbal/error/vector/x
```

1. Set `ki = 0` and `kd = 0`. Raise `kp` until the platform just starts to oscillate, then use about half of that.
2. Add `kd` (0.02 to 0.1) to damp the overshoot.
3. Add `ki` (1 to 3) to remove the leftover offset, and keep `i_limit` small.
4. Buzzing servos: raise `cmd_deadband_deg` or lower `kd`.

Filter gains (`kp`, `ki`, thresholds) are in the `attitude_estimator` section of the same file. A higher `kp` there makes tilt converge faster but lets more vibration through.

## Known limitations

- **Yaw drifts.** The accelerometer cannot observe yaw, so yaw is gyro-only. The bias calibration, bias tracking and deadband slow the drift down but cannot remove it. `/gimbal/recalibrate` resets it. A magnetometer would fix it properly.
- **SG90 servos are coarse.** Limited travel, some backlash and dead zone, so expect a degree or two of residual wobble.
- **MPU6050 gyro bias changes with temperature**, so recalibrate if the board has warmed up a lot since start-up.
- The estimator assumes the IMU axes as described in the hardware section. A different mounting needs either a rotation in the estimator or different servo signs.
- The gains were not tuned on a specific build. Treat them as a starting point.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Cannot open /dev/ttyUSB0` | wrong port (`ls /dev/ttyUSB* /dev/ttyACM*`), user not in `dialout`, or Serial Monitor still open |
| `MPU6050 INIT FAILED` | SDA/SCL swapped, no 3V3, AD0 left floating |
| Never reaches `Calibrated` | gimbal was moving, it retries automatically |
| ESP32 resets when servos move | servos share the ESP32 supply, or the capacitor / common ground is missing |
| Platform runs to an end stop | wrong `sign`, or `kp` far too high |
| Constant small roll/pitch offset | IMU not mounted flat, use `trim` or a setpoint |
| Jitter or buzzing | raise `cmd_deadband_deg`, lower `kd`, check the servo supply |

## Ideas for later

- Add a magnetometer (MPU9250 / QMC5883L) for drift-free yaw
- Madgwick or an EKF in place of Mahony, for comparison
- Move the loop onto the ESP32 with micro-ROS to cut USB latency
- RViz model of the gimbal driven by `/imu/data`
- Replace the SG90s with metal-gear servos or small brushless motors

## License

MIT, see [LICENSE](LICENSE).
