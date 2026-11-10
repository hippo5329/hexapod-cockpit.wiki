# hexapod-cockpit

One-click from a bare hexapod controller to ROS 2: unified micro-ROS firmware, a gait engine, a web
supervisor, SLAM and Nav2 for six-legged walkers. It is the sister project of
[linorobot2-cockpit](https://github.com/hippo5329/linorobot2-cockpit)
([wiki](https://github.com/hippo5329/linorobot2-cockpit/wiki)), which does the same for wheeled robots.

**Status: early.** The first target robot is the Hiwonder **miniHexa** Standard Kit (18 DOF, ESP32):
[[Hardware: miniHexa|Hardware-miniHexa]]. The plan is on [[Architecture|Architecture]].

---

## What runs today, without the robot

| Part | What it does | Page |
|---|---|---|
| Firmware | Tripod gait, leg IK, an AHRS and micro-ROS: `/cmd_vel` in; `/joint_states`, `/odom/gait` and `/imu/data` with orientation out. It drives simulated servos and a simulated IMU until the board's pins are identified | [Firmware](Firmware) |
| Host simulator | The same gait code walking simulated servos, with the true pose against the gait's odometry | [Simulation](Simulation#host-simulator) |
| Robot model | URDF and RViz view of the miniHexa, tested against the firmware's kinematics | [Simulation](Simulation#robot-model-and-rviz) |
| Walking view and EKF | robot_localization fuses the gait's twist with the gyro's yaw rate into `/odom` and the `odom` → `base_footprint` TF, so RViz shows the robot walking across the floor | [Simulation](Simulation#walking-view-and-the-ekf) |
| Simulator node | The host simulator in place of the firmware, with ground truth and the simulated IMU and ultrasonic in a walled room: no board needed | [Simulation](Simulation#ros-2-simulator-node) |

## Quick start

```bash
git clone https://github.com/hippo5329/hexapod-cockpit.git && cd hexapod-cockpit
make -C sim run                              # the host simulator's scenarios, exit 0 on PASS
pio test -d firmware -e native               # the firmware's IK, gait, servo, sensor and AHRS tests
```

In a colcon workspace with the three packages under `ros/` built:

```bash
ros2 launch hexapod_sim sim.launch.py                   # the simulated robot, walking view in RViz
ros2 launch hexapod_description display.launch.py       # the robot model alone
ros2 launch hexapod_bringup view_robot.launch.py        # the walking view, beside a micro-ROS agent
```

Drive it with any `/cmd_vel` publisher: `Twist` on Jazzy, `TwistStamped` on Lyrical.

## Goals

- Stock miniHexa in, ROS 2 robot out: flash once from the browser supervisor, then drive by `/cmd_vel`.
- Gait and inverse kinematics on the controller, so walking survives a dropped link.
- Honest odometry: a legged robot has no wheel encoders; the firmware reports commanded body motion
  and the IMU, and the stack says which one it trusts.
- Simulation mode that walks like the real robot, for testing without hardware.
- Both ROS 2 distros the cockpit supports (Jazzy and Lyrical).

## Pages

- [[Hardware: miniHexa|Hardware-miniHexa]]: the robot, its listed parts, and the questions for the first bench session.
- [[Architecture|Architecture]]: the layers, what carries over from linorobot2-cockpit, odometry, phases.
- [[Firmware|Firmware]]: build, applications, sim and real mode, the AHRS, topics, the serial link budget.
- [[Simulation|Simulation]]: the host simulator, simulated sensors, the ROS 2 node, the robot model, the walking view and the EKF.

## Licence

Apache-2.0: [LICENSE](https://github.com/hippo5329/hexapod-cockpit/blob/main/LICENSE).
