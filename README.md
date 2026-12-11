# UR_RTDE Controller

Controller for the UR10e using the RTDE Libraries
https://sdurobotics.gitlab.io/ur_rtde/api/api.html

## Dependencies

- ROS2 Humble
- Eigen3
- ur_rtde

## Installation

- Clone the Repository inside the `colcon_ws`:

        cd ~/colcon_ws/src
        git clone git@github.com:ARSControl/ur_rtde_controller.git

- Install the RTDE Libraries: **ur_rtde >= 1.6.4 is required** (`directTorque` with friction scales,
  `actual_current_as_torque`). The Ubuntu / PPA package is 1.6.3, so build ur_rtde in the workspace
  (it overrides the system library; `colcon.meta` in the workspace root disables the Python bindings and examples):

        cd ~/colcon_ws/src
        git clone https://gitlab.com/sdurobotics/ur_rtde.git && git -C ur_rtde checkout 7394aa8   # release 1.6.6
        cp ur_rtde_controller/colcon.meta ~/colcon_ws/   # or write your own

- Install Python Requirements:

        pip install -r ../path/to/this/repo/requirements.txt

- Build your workspace

        cd ~/colcon_ws
        colcon build --symlink-install

## Build New Robot Kinematic Libraries

The Kinematics Libraries are already available for the following robots:

- CB3 Series (UR3, UR5, UR10)
- e-Series (UR3e, UR5e, UR10e, UR16e)

If you want to add a new robot, follow these steps:

- Install `invoke`:

        pip install invoke

- Create the Kinematic Source Files in `src/kinematic/robot_name_kinematic`:

  - `compute_robot_name_direct_kinematic.cpp`
  - `compute_robot_name_jacobian.cpp`
  - `compute_robot_name_jacobian_dot_dq.cpp`

- Use <https://github.com/ARSControl/robot_kinematic> to generate the Robot Kinematic Source Files (Little Manual Edit is Needed).

- Edit the `src/kinematic/tasks.py` build file adding the new source and destination path.

- Build the Robot Kinematic Library:

        cd path/to/package/src
        invoke build

- Add the new libraries to the `scripts/kinematic_wrapper` script file.

## Running

- Set the UR Control Mode to `Remote` on the TP

- To use the RobotiQ Gripper remember to Activate it from the TP `UR+` Interface

- Launch RTDE Controller with a robot profile (see below), or with the IP only

        ros2 launch ur_rtde_controller rtde_controller.launch.py robot:=<name> [enable_gripper:=true ...]
        ros2 launch ur_rtde_controller rtde_controller.launch.py ROBOT_IP:=192.168.xx.xx [enable_gripper:=true ...]

### Robot Profiles

A robot profile collects everything that belongs to one physical robot, in `config/robots/<name>/`:

| File | Content | When missing |
| --- | --- | --- |
| `robot.yaml` | driver parameters of the robot (`ROBOT_IP`, `ft_sensor`, friction compensation tuning, ...), ROS 2 parameter file | required |
| `dynamics.yaml` | identified dynamic parameters -> `dynamics_model: identified`, `friction_model: identified` | UR model and UR friction compensation |
| `ur_gravity.yaml` | UR controller gravity model -> `gravity_correction: true` | no gravity correction |

`robot:=<name>` loads the profile; the launch file prints what it found. Precedence: node defaults < files found in the
profile < `robot.yaml` < launch arguments given explicitly (e.g. `robot:=<name> gravity_correction:=false`).
Profiles folder: `robots_dir:=<folder>`, else the environment variable `UR_ROBOTS_DIR`, else `config/robots` of this
package as installed: **rebuild the driver after adding or changing a profile**. Without `robot` the launch requires
`ROBOT_IP`.

Profiles in this repository:

| Name | Robot | IP | Identified model |
| --- | --- | --- | --- |
| `ur10e` | UR10e, ARSControl lab (PolyScope 5.26, no F/T sensor) | 192.168.2.40 | yes (2026-12-04) |

New profile: create the folder with a `robot.yaml` (copy an existing one and change `ROBOT_IP`): the driver works
with the UR model. For the identified model, identify the robot with
[`ur_dynamics_identification`](https://github.com/ARSControl/ur_dynamics_identification) ("New Robot"): it writes
`robot.yaml`, `dynamics.yaml` and `ur_gravity.yaml` in its own `config/robots/<name>/`. **Copy these files to
`config/robots/<name>/` of this package** and rebuild. The identification package is not a dependency of this driver.

## Joint Trajectory Controller

Topic: `/ur_rtde/controllers/trajectory_controller/command` (`trajectory_msgs/JointTrajectory`)

- The trajectory is executed at the controller `rate` (default 500 Hz -> 2 ms).
- Trajectories already sampled at `1/rate` (with velocities) are executed as they are, otherwise they are resampled:
  - positions + velocities + accelerations -> quintic segments
  - positions + velocities -> cubic Hermite segments
  - positions only -> clamped cubic spline (zero initial and final velocity)
- The first point must be within `trajectory_start_tolerance` [rad] of the actual joint position, the initial velocity must match the actual one and the final velocity must be zero.
- `joint_names` (if given) are used to reorder the joints.
- A new trajectory replaces the one in execution.
- At the end, `/ur_rtde/trajectory_executed` publishes `true` as soon as the final point is reached within `trajectory_goal_tolerance` [rad], `false` if it is still not reached within the settling time after the trajectory end (10% of the trajectory duration, minimum 0.5 s).

## Torque Mode (Direct Joint Torque Control)

Requires PolyScope >= 5.26 (e-Series / UR Series; ur_rtde >= 1.6.4 uses the new friction compensation of `direct_torque`). The controller only exposes the robot dynamics and forwards torque commands: the control law (e.g. impedance) runs in an external node.

- Start / stop: `/ur_rtde/torque_mode/start`, `/ur_rtde/torque_mode/stop` (`std_srvs/Trigger`). `/ur_rtde/torque_mode/active` (`std_msgs/Bool`, transient local) reports the state.
- Published at every robot cycle: `/ur_rtde/dynamics` (`RobotDynamics`): joint position, velocity, measured torque, mass matrix `M(q)`, Coriolis/centrifugal torques `C(q,dq)*dq`, TCP Jacobian and its time derivative (row-major), TCP pose and wrench.
- Command: `/ur_rtde/controllers/torque_controller/command` (`std_msgs/Float64MultiArray`, 6 joint torques [Nm]). Gravity is compensated by the robot: do not add it. The command is only saturated to `torque_limits`.
- Friction compensation (UR internal): default from the `torque_friction_compensation` param (`true`), can be changed with `/ur_rtde/torque_mode/set_friction_compensation` (`std_srvs/SetBool`). When enabled, the viscous / Coulomb terms of the UR friction model are compensated with the scales `torque_viscous_scale` (default `[0.9, 0.9, 0.8, 0.9, 0.9, 0.9]`) and `torque_coulomb_scale` (default `[0.8, 0.8, 0.7, 0.8, 0.8, 0.8]`), in [0, 1]; when disabled, both scales are zero.
- Seen from the command, the robot dynamics is `M(q) ddq + C(q, dq) dq = tau_cmd + tau_ext`. Note that `coriolis` in `RobotDynamics` is already the vector `C(q, dq) dq`, e.g. computed torque: `tau_cmd = M ddq_des + coriolis`.
- Torque mode starts at zero torque: the robot can be moved by hand (gravity and friction compensated) until the first command arrives. The last command is held for up to `torque_watchdog_cycles` missed cycles; after that, the driver sends zero torque again and torque mode stays active until `/ur_rtde/torque_mode/stop`, so an external controller can be stopped and restarted without leaving torque mode. At zero torque a moving arm is only slowed by the friction left by the compensation: stop it by hand or with the emergency stop. Torque mode stops (and the robot is stopped in position control) on `/ur_rtde/torque_mode/stop` and on emergency / protective stop.
- While torque mode is active, motion commands, freedrive, FK/IK and FT zeroing are rejected.

Parameters: `torque_limits` (default `[50, 50, 25, 10, 10, 10]` Nm, set them for your robot), `torque_watchdog_cycles` (default 5), `torque_friction_compensation` (default `true`), `torque_viscous_scale`, `torque_coulomb_scale`.

### Identified Dynamic Model (Optional)

The driver can use a dynamic model identified on your robot: a YAML parameter file (DH table, link inertial parameters, rotor inertia, friction; convention `ur_dh_joint_frames`), computed in the driver with Pinocchio (`src/dynamics/ur_dynamic_model.cpp`). The files are written by the identification tools (`export_robot_profile` of `ur_dynamics_identification`), which are not a dependency of the driver. Without the files nothing changes. Usually they are part of a robot profile (see [Robot Profiles](#robot-profiles)), which sets the parameters below: the explicit parameters are for files outside a profile.

- `dynamics_parameters_file`: identified parameters (links, rotor inertia, friction).
- `ur_gravity_parameters_file`: gravity model of the UR controller, `g_UR(q)`, same file format (only its gravity is used), reconstructed from recorded `target_moment` at rest (the UR controller adds `g_UR` in torque mode but does not expose it).
- `dynamics_model` (`ur` | `identified`, startup only): source of `mass_matrix` (identified: including the rotor inertia), `coriolis`, `jacobian` and `jacobian_dot` in `RobotDynamics`. With `identified` everything is computed in the driver (same kinematics as the controller, TCP offset read at torque mode start), so the torque loop makes no dynamics requests to the controller: each of them takes about 4 ms (measured in URSim: cycle 16.5 ms with `ur`, 2 ms with `identified`).
- Payload: the active payload of the robot (mass, center of mass and inertia, as set in PolyScope, by the payload estimation or by `set_target_payload` in a program) is read at every torque mode cycle and, with `dynamics_model: identified`, added to link 6 in `mass_matrix` and `coriolis` (with `ur` the controller already includes it). Its gravity is compensated by the UR controller, so `gravity_correction` does not change. `RobotDynamics` reports it in `payload_mass`, `payload_cog`, `payload_inertia`. The identified model must be of the arm without tool (identification with payload 0). The payload estimation of PolyScope gives mass and center of mass: set the inertia by hand for large tools.
- `friction_model` (`ur` | `identified`): with `identified` the driver adds `identified_friction_scale` (default `0.8`, in [0, 1]) times the identified friction at the measured velocity to the command and the UR friction compensation is off (scales zero). `torque_friction_compensation` / `set_friction_compensation` switch either model on and off. Keep the scale below 1: over-compensated friction pushes the joints along their motion (negative damping). `identified_friction_smoothing` (default `[0.02, 0.02, 0.02, 0.08, 0.08, 0.08]` rad/s) is the minimum `tanh` smoothing of the Coulomb term: near zero velocity the compensation acts like a negative damping of slope `scale * Fc / smoothing`, and on the light wrist joints a narrow smoothing gives a self-sustained vibration (UR10e, zero-torque test: joints 4 and 6 at ~6 Hz with scale >= 0.85 and smoothing 0.02; once started it persists at 0.8).
- `gravity_correction` (default `false`): adds `g_id(q) - g_UR(q)` to the command, so that the robot is compensated with the identified gravity (on the UR10e of the lab about 2 Nm on joint 2). Also `/ur_rtde/torque_mode/set_gravity_correction` (`std_srvs/SetBool`).
- `friction_model`, `identified_friction_scale`, `identified_friction_smoothing` and `gravity_correction` can be changed at runtime (`ros2 param set /ur_rtde_controller ...`), also in torque mode: they apply from the next cycle.

Torque sent to the robot: `clamp(command, torque_limits) + friction_compensation + gravity_correction` (the UR controller then adds `g_UR` and, with `friction_model: ur`, its own friction compensation). `RobotDynamics` reports `dynamics_model`, `friction_compensation`, `gravity_correction` and `torque_sent` (sent in the previous cycle). With both compensations on and `dynamics_model: identified`, the robot seen from the command is `M(q) ddq + C(q, dq) dq ≈ tau_cmd + tau_ext` with the identified `M` and `C`, up to the friction left by the scale.

    ros2 launch ur_rtde_controller rtde_controller.launch.py robot:=ur10e      # profile: all of the below

    ros2 launch ur_rtde_controller rtde_controller.launch.py ROBOT_IP:=<ip> ft_sensor:=false \
        dynamics_parameters_file:=<dir>/dynamics.yaml ur_gravity_parameters_file:=<dir>/ur_gravity.yaml \
        dynamics_model:=identified friction_model:=identified gravity_correction:=true
