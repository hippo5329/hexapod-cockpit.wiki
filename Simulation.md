# Simulation

Three ways to run the miniHexa without the robot. All use the firmware's own gait, IK and servo code
(`firmware/lib`), so what walks in simulation is what will walk on the robot:

- the [host simulator](#host-simulator): scripted scenarios with a pass/fail verdict;
- the same simulator as a [ROS 2 node](#ros-2-simulator-node), driven by `/cmd_vel` like the robot;
- the [firmware itself in sim mode](#firmware-sim-mode), on a bare ESP32.

> [Host simulator](#host-simulator) · [Simulated sensors](#simulated-sensors) · [ROS 2 node](#ros-2-simulator-node) · [Firmware sim mode](#firmware-sim-mode) · [Robot model](#robot-model-and-rviz) · [Walking view and EKF](#walking-view-and-the-ekf) · [Not yet](#not-yet)

---

## Host simulator

```bash
make -C sim run                            # every scenario, exit 0 on PASS
sim/hexa_sim --slip 0.10 --csv walk.csv    # another slip, a trace per tick
```

Each 20 ms tick follows the firmware's path: the gait gives foot targets, IK turns them into joint
angles, the calibration turns the angles into pulses, and each simulated servo turns toward its pulse.

The simulator then works out where the robot really went:
- forward kinematics of the servos' **actual** angles gives the real foot positions;
- a foot on the ground does not move in the world, so the body's true motion is the rigid transform
  that best explains how the grounded feet moved in the body frame (2-D least squares);
- a slip fraction then removes part of that motion.

It also integrates the commanded body motion, exactly as the firmware's `/odom/gait` does, and reports
how far that is from the truth.

**Scenarios:** forward, strafe, turn on the spot, arc, and a command beyond the stride limit (which gets
clamped). A scenario passes when no foot target was out of reach, no pulse was clamped, the robot stood
within two gait cycles of the stop, and the true travel was 75–105 % of the command. With no slip, the
true motion matches the command within about 1 mm and 1° over 0.3 m and 137°: the IK, FK and gait are
consistent with each other.

### Model figures

| Figure | Value | Basis |
|---|---|---|
| Servo rate | 10.5 rad/s | Listed HPD-0127 0.05 s/60° at 7.4 V, halved for load. **Unmeasured** |
| Servo deadband | 3 µs | A typical hobby micro servo. **Unmeasured** |
| Pulse resolution | 1 µs | The firmware rounds to whole µs |
| Foot slip | 5 % of stance motion (`--slip`) | Assumed for hard feet on a smooth floor. **Unmeasured** |
| Geometry | Coxa 30, femur 50, tibia 75 mm; hips on a 120 × 110 mm layout | **Placeholders** sized to the 240 × 234 mm listing |

Each figure gets replaced by a bench measurement once the robot is here: the simulation is only as good
as these numbers. The world (servos, foot contact, true pose, slip) is `firmware/lib/hexa_world`, the
same model the firmware's sim mode and the ROS 2 node run; the scenarios are `sim/hexa_sim.cpp`.

---

## Simulated sensors

The IMU and the ultrasonic (`firmware/lib/hexa_sensors`), fed by the model's true motion. A simulated
sensor behaves like a typical real one and declares the noise it actually makes: the white noise is
uniform on ±peak, so its variance is peak²/3, and that is the covariance in the message.

**IMU** (`/imu/data`, 50 Hz, frame `imu_link`): the QMI8658A, accelerometer and gyro, no magnetometer.
The orientation is the board's [[AHRS|Firmware#ahrs]] run on these samples.

| Figure | Value | Basis |
|---|---|---|
| Accel noise | Variance 8e-5 (m/s²)² | The QMI8658's datasheet figure |
| Gyro noise | Variance 2e-6 (rad/s)² | The same table |
| Gyro bias | Starts at 0 (calibrated at boot), random walk 0.0015 rad/s/√s, held within ±0.004 rad/s | Generic MEMS. **Unmeasured** |
| Accel bias | Random walk 0.01 m/s²/√s, held within ±0.03 m/s² | Generic MEMS. **Unmeasured** |
| Scale error | +1 % on every axis | Generic MEMS. **Unmeasured** |
| Band limit | 60 ms | The accelerometer's low-pass |
| Mount tilt | Roll 1.0°, pitch −1.5° | A board is never mounted level; the URDF's `imu_link` is level, so the stack meets the tilt as an unmodelled error, as on the robot |

Standing still it reads about 9.90 m/s² on z and +0.23 to +0.24 m/s² on x: the tilt leaking gravity,
less the bias. Turning 0.4 rad/s for 6 s, the integrated gyro is within 2 % of the true turn; the gait
odometry claims 6 % more than the truth, the slip the IMU can see and the gait cannot. Walking, the
tripod hand-overs show as ~0.6 m/s² jolts.

**Orientation** (the AHRS on the simulated IMU). The yaw column is the AHRS on the raw samples; with the
board's standing bias removal, 120 s standing drift 0.0045 rad at worst instead of 0.055.

| | Roll and pitch error, rms (worst) | Yaw (raw gyro) |
|---|---|---|
| Standing 30 s | 0.145° (0.45°) | +0.012 rad: the gyro bias's integral |
| Turning 0.4 rad/s, 6 s | 0.160° (0.45°) | 2.289 rad against the true 2.260 (1 % scale error) |
| Walking 0.05 m/s, 30 s | 0.150° (0.50°) | +0.012 rad |

**Ultrasonic** (`/sonar`, 10 Hz, frame `sonar_link`, `sensor_msgs/Range`): a 15° cone, raycast against
the walls of the world, by default a closed 2 m × 2 m room centred on the start pose (`room_half_size`).

| Figure | Value | Basis |
|---|---|---|
| Cone | 15°, 9 rays | HC-SR04 class. **Unmeasured** |
| Range | 0.02–4.0 m: `-inf` closer, `+inf` beyond (REP 117) | HC-SR04 class |
| Noise | ±(3 mm + 0.5 % of range) | **Unmeasured** |
| Reflection | A ray meeting a wall more than 30° off its normal reflects away: no echo from that ray | Specular, typical of a smooth wall |
| Mount | 0.08 m forward of the body centre, 0.08 m up, looking forward | **Placeholder**; the URDF's `sonar_link` is the same, checked by a test |

Not modelled: the floor echo, a corner's retro-reflection, and the first echo's dependence on the
target's size.

![The simulated miniHexa after a walk, the sonar cone on the room's wall](images/minihexa_sim_room.png)

---

## ROS 2 simulator node

The host simulator's world as a ROS 2 node (`ros/hexapod_sim`) that stands in for the firmware. No
board and no agent are needed:

```bash
ros2 launch hexapod_sim sim.launch.py              # node + walking view in RViz
ros2 launch hexapod_sim sim.launch.py slip:=0.10   # another floor
```

| Topic | Type | Notes |
|---|---|---|
| `/cmd_vel` | `Twist` (Jazzy), `TwistStamped` (Lyrical) | As the firmware is built; parameter `cmd_vel_stamped` overrides |
| `/joint_states` | `sensor_msgs/JointState` | The simulated servos' angles, 25 Hz |
| `/odom/gait` | `nav_msgs/Odometry` | The gait odometry, exactly as the firmware computes it |
| `/sim/ground_truth` | `nav_msgs/Odometry` | Where the body really went (grounded feet, less slip), 5 Hz; `odom` frame, same origin |
| `/imu/data` | `sensor_msgs/Imu` | The simulated QMI8658A, 50 Hz, with the AHRS's orientation |
| `/sonar` | `sensor_msgs/Range` | The simulated ultrasonic, 10 Hz |
| `/sim/walls` | `visualization_msgs/Marker` | The room's walls, latched, for RViz |

All but `/cmd_vel` and `/sim/walls` are best effort, as from the firmware. The node steps the world at
the firmware's 50 Hz frame, and the gait's 0.5 s command timeout applies. Parameters: `slip`,
`room_half_size`, `seed` (sensor noise), `cmd_vel_stamped`.

`sim.launch.py` includes the [walking view](#walking-view-and-the-ekf), so the robot is drawn where the
EKF says, as on the real robot. Three trails show the difference: orange for the gait odometry
(`/odom/gait`), blue for the EKF (`/odom`), green for where it really went (`/sim/ground_truth`).

It is tested against the board: the bare-ESP32 sim-mode check passes on the node with the same numbers.
Its own `colcon test` walks it 0.2 m and checks the ground truth against the slip, the IMU's rates,
covariances and standing reading, and the sonar's distance to the wall before and after the walk.

---

## Firmware sim mode

On a bare ESP32 (or the miniHexa before its pins are identified) the `base` application runs the same
model: simulated servos, their angles on `/joint_states`, and the simulated `/imu/data`, `/sonar` and
`/sim/ground_truth`, at the node's rates. A micro-ROS agent on the serial port and a `/cmd_vel`
publisher are enough to watch the gait in RViz (`display.launch.py source:=robot`, below).

---

## Robot model and RViz

`ros/hexapod_description` holds the miniHexa URDF (xacro), an RViz config and a display launch:

```bash
ros2 launch hexapod_description display.launch.py                # the gait's standing pose
ros2 launch hexapod_description display.launch.py source:=gui    # a slider per joint
ros2 launch hexapod_description display.launch.py source:=robot  # /joint_states from the firmware
```

- `stand` (the default) holds the gait's neutral stance (`config/stand_pose.yaml`).
- `gui` needs `joint_state_publisher_gui`, which not every image has.
- `robot` takes `/joint_states` from the firmware's `base` application through a micro-ROS agent. A
  hand-published `/joint_states` needs a real stamp: `robot_state_publisher` publishes nothing for stamp zero.

![The miniHexa's standing pose in RViz](images/minihexa_rviz.png)

The fixed frame is `base_footprint`, the floor under the standing body; `base_link` is at hip height.
The URDF is tied to the firmware by `colcon test`: the joint names are the firmware's 18; the foot
positions agree with the firmware's FK within 0.01 mm at 300 random poses; the joint limits are the
servo range; the standing pose puts every foot on the gait's neutral stance. Change a length in
`hexa_kin.cpp` without changing it in `minihexa.urdf.xacro` (or the reverse), and the tests fail.

---

## Walking view and the EKF

`display.launch.py source:=robot` shows the legs stepping, but the body stays on its grid cell. To watch
the robot walk, run the firmware's micro-ROS agent and:

```bash
ros2 launch hexapod_bringup view_robot.launch.py
```

`odom` → `base_footprint` comes from one node (a frame has one parent), chosen by `odom_tf`:
- `ekf` (the default): robot_localization's EKF ([below](#the-ekf)), filtered odometry on `/odom`;
- `gait`: `gait_odom_tf` republishes each `/odom/gait` pose as the transform: what the gait
  *commanded*, no slip. For a board without an IMU.

RViz's fixed frame is `odom`: the robot walks across the grid, with trails of `/odom/gait` (orange) and
`/odom` (blue) behind it.

### The EKF

robot_localization's `ekf_node` (`config/ekf.yaml`) in 2-D mode, `odom` → `base_footprint`, 50 Hz. It fuses:
- from `/odom/gait`: vx, vy and the yaw rate. The gait walks any direction, so vy is a measurement. Its
  pose is the integral of the same twist and is not fused;
- from `/imu/data`: the yaw rate only. There is no magnetometer, so no absolute yaw; roll and pitch do
  not enter a 2-D filter; the linear acceleration (gravity in it, the board tilted) would integrate into
  a drift.

Walking, the gyro (2e-6) outweighs the gait's yaw rate (0.02), so the heading follows the gyro, not the
slipping feet; the position is the gait's alone. Standing, the gait declares its twist exact (1e-8) and
the board has taken the gyro's bias out, so the heading holds. On the sim node (seed 5329,
deterministic, the same on Jazzy and Lyrical), the heading error against ground truth:

| | `/odom/gait` | EKF `/odom` |
|---|---|---|
| Standing 30 s | 0 | 0.001–0.003 rad |
| Walk 0.05 m/s, 4 s | 0.0006 rad | 0.001 rad |
| Turn 0.4 rad/s, 3 s (1.13 rad) | 0.067 rad | 0.011 rad |
| Arc 0.04 m/s + 0.25 rad/s, 8 s (1.89 rad) | 0.111 rad | 0.044 rad |
| Strafe 0.04 m/s, 4 s | 0.001 rad | 0.0001 rad |
| Position after all five | 22 mm off | 6 mm off |

The EKF's turn error is mostly the gyro's 1 % scale error and the bias's walk since it was learned; the
gait's is its slip. Its distance is the gait's, slip included (4 s walk: 0.197 m, truth 0.189 m).

![The miniHexa after a 0.3 m walk, the gait odometry trail behind it](images/minihexa_walk_rviz.png)

---

## Not yet

- A gyro scale calibration: the 1 % scale error is most of the EKF's turn error.
- A level calibration: the AHRS reports the sensor's tilt, mount included.
- Worlds other than the square room (obstacles, a saved map's walls).
- Uneven ground, and body roll and pitch from leg compliance.

---

[[Home|Home]] · [[Firmware|Firmware]] · [[Architecture|Architecture]]
