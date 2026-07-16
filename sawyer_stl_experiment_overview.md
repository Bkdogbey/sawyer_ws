# Sawyer Robot Workspace — System Overview & STL Experiment Pipeline (Draft)

> Written for pasting into a Claude web session for research-planning brainstorming. Covers a physical Sawyer 7-DOF robot arm workspace at `/home/pi/sawyer_ws`, running ROS Noetic inside Docker. Section A documents the base infrastructure that actually exists. Section B is a fresh, draft proposal for a Signal Temporal Logic (STL) experiment pipeline built on top of that infrastructure — flagged wherever it should be refined against the actual paper.

---

## Section A — System Architecture Reference

### A.1 Purpose / framing

This is a physical 7-DOF Rethink Robotics **Sawyer** arm, controlled from a **Docker container running ROS Noetic** (Ubuntu 20.04-based) on a host machine (`osrf/ros:noetic-desktop-full` image, no custom Dockerfile — stock image + bind mount). The workspace is a standard `catkin_tools` ROS1 workspace. This document inventories the **base SDK/messaging layer** available to build experiments on — not the pre-existing demo-task scripts that also live in this repo (those are a separate, out-of-scope layer built on top of this SDK for classroom demos).

### A.2 Directory structure

```
sawyer_ws/
├── docker-compose.yml     # service "sawyer": osrf/ros:noetic-desktop-full, host networking, bind-mounts repo to /root/sawyer_ws
├── sawyer_shell.sh        # primary launcher — starts/attaches container, sources ROS env, sets ROS_MASTER_URI/ROS_IP
├── intera.sh              # Rethink's stock env-setup script (superseded by sawyer_shell.sh for this workflow)
├── build/, devel/, logs/  # catkin_tools build artifacts — generated, not authored
├── .catkin_tools/         # catkin_tools profile metadata
└── src/
    ├── intera_sdk/        # Rethink's Python robot API + example scripts (A.3 below)
    ├── intera_common/     # ROS message/service definitions used by the SDK (A.4 below)
    ├── sawyer_robot/      # Robot description: URDF, meshes, kinematic model (A.5 below)
    └── tasks/             # (Separate, pre-existing work — out of scope here) classroom demo scripts
                            # built on top of the SDK: pick-place, vision-guided grasp, teach-replay, etc.
```

### A.3 Runtime / Docker setup

- **Image**: `osrf/ros:noetic-desktop-full` (Ubuntu 20.04 + ROS Noetic), no custom build — stock image with the repo bind-mounted to `/root/sawyer_ws`.
- **Container**: `sawyer_noetic`, `network_mode: host`.
- **Launcher**: `sawyer_shell.sh` checks for a running container, starts it if absent (`--add-host` entry for the robot's mDNS hostname — mDNS resolution doesn't work inside Docker, so `021611CP00085.local` is manually mapped to the robot's IP in `/etc/hosts`), then `docker exec`s in with an rcfile that sources `/opt/ros/noetic/setup.bash` + `devel/setup.bash` and sets `ROS_MASTER_URI` / `ROS_IP` to point at the physical robot's ROS master.
- **Workspace tooling**: `catkin_tools` (`build/`, `devel/`, `logs/`, `.catkin_tools/` per-package artifacts).

### A.4 `intera_sdk` — the Python robot API

**`intera_interface` package** — the main Python API, one module per robot subsystem:

| Module | Wraps |
|---|---|
| `limb.py` | `Limb` — joint position/velocity/torque control, endpoint (Cartesian) state |
| `gripper.py` / `gripper_factory.py` | `Gripper` / `GripperFactory` — end-effector control + auto-detection |
| `head.py` / `head_display.py` | Head pan control; image-to-screen display |
| `cuff.py` | `Cuff` — wrist cuff buttons / zero-G grasp signal |
| `navigator.py` | `Navigator` — front-panel buttons/wheel/lights |
| `camera.py` | `Cameras` — onboard head/hand camera streams |
| `digital_io.py` | Generic digital I/O pin wrapper (deprecated) |
| `lights.py` | `Lights` — robot LED indicators |
| `joint_limits.py` | `JointLimits` — joint position/velocity/effort limits |
| `robot_enable.py` | `RobotEnable` — master enable/disable/reset/estop |
| `robot_params.py` | `RobotParams` — robot-identity ROS params (joint/limb names) |
| `clicksmart_plate.py` | `SimpleClickSmartGripper` — ClickSmart gripper plate |

**Sibling SDK packages**:
- `intera_io` — generic `IOInterface` underlying digital/analog IO, cuff, navigator, etc.
- `intera_control` — `PID` controller helper.
- `intera_dataflow` — small async/event utilities (`signals.py`, `wait_for.py`).
- `intera_joint_trajectory_action` — `JointTrajectoryActionServer` + interpolation math (`bezier.py`, `minjerk.py`).
- `intera_motion_interface` — wraps the `intera_motion_msgs` Trajectory/Waypoint API: `motion_trajectory.py`, `motion_waypoint.py`, `motion_waypoint_options.py`, `interaction_options.py` (impedance/interaction control), `motion_controller_action_client.py`.

**`intera_interface/scripts/`**: `enable_robot.py`, `calibrate_arm.py`, `home_joints.py`, `joint_trajectory_action_server.py`, `send_urdf_fragment.py`, `io_config_editor.py`.

**`intera_examples/scripts/`** (stock examples demonstrating SDK capability):
- Teleop: `joint_position_keyboard.py`, `joint_position_joystick.py`, `gripper_keyboard.py`, `gripper_joystick.py`
- Torque/velocity control: `joint_torque_springs.py`, `joint_velocity_wobbler.py`
- Record/replay: `joint_recorder.py`, `joint_position_file_playback.py`
- Trajectory-action: `joint_trajectory_client.py`, `send_random_trajectory.py`, `send_traj_from_file.py`
- Cartesian/motion API: `go_to_cartesian_pose.py`, `go_to_joint_angles.py`, `go_to_joint_angles_in_contact.py`, `set_interaction_options.py`, `stop_motion_trajectory.py`, `constrained_zeroG.py`
- Kinematics services: `ik_service_client.py`, `fk_service_client.py`
- Misc: `navigator_io.py`, `lights_blink.py`, `head_wobbler.py`, `head_display_image.py`, `gripper_cuff_control.py`, `camera_display.py`, `hello_sawyer.py` (minimal enable+move demo)

**`intera_examples/launch/`**: `joint_position_joystick.launch`, `gripper_joystick.launch`, `joint_trajectory_client.launch` (starts a trajectory action server for a limb), `joint_trajectory_file_playback.launch`.

### A.5 `intera_common` — message/service definitions

- **`intera_core_msgs`** — low-level robot state/command:
  `JointCommand`, `JointLimits`, `EndpointState(s)`, `EndpointNamesArray`, `SEAJointState`, `CollisionAvoidanceState`, `CollisionDetectionState`, `HomingCommand`/`HomingState`, `HeadPanCommand`, `HeadState`, `NavigatorState(s)`, `RobotAssemblyState`, `InteractionControlCommand`/`State`, `URDFConfiguration`, IO-framework msgs (`IOComponentCommand/Configuration/Status`, `IODeviceConfiguration/Status`, `IONodeConfiguration/Status`, `IOStatus`/`IODataStatus`), Digital/Analog IO (`DigitalIOState(s)`, `DigitalOutputCommand`, `AnalogIOState(s)`, `AnalogOutputCommand`), `CameraControl`, `CameraSettings`.
  Services: `SolvePositionFK.srv`, `SolvePositionIK.srv`, `IOComponentCommandSrv.srv`.
- **`intera_motion_msgs`** — motion-controller API:
  `Trajectory`, `Waypoint`, `WaypointSimple`, `WaypointOptions`, `TrajectoryOptions`, `TrajectoryAnalysis`, `InterpolatedPath`, `MotionStatus`, `JointTrackingError`, `EndpointTrackingError`, `TrackingOptions`.
- **`intera_tools_description`** — URDF/meshes for attachable end-effector tools.

### A.6 `sawyer_robot/sawyer_description` — kinematic model

- `sawyer.urdf.xacro` / `sawyer_base.urdf.xacro` — 23 joints total, including 7 revolute arm joints `right_j0`–`right_j6`.
- `sawyer_electric_gripper.urdf.xacro` — gripper model.
- `sawyer_base.gazebo.xacro` — Gazebo sim plugins.
- Meshes for multiple hardware variants (`sawyer_ft`, `sawyer_pv`, `sawyer_mp1`, `sawyer_mp3`).
- `params/named_poses.yaml` — predefined joint poses.
- `config/sawyer.rviz` — RViz viewing config.

### A.7 Dependency notes

- `intera_interface` depends on: `intera_core_msgs`, `intera_motion_msgs`, `control_msgs`, `trajectory_msgs`, `sensor_msgs`, `std_msgs`, `dynamic_reconfigure`, `actionlib`, `cv_bridge`, `rospy_message_converter`, `xacro`.
- `intera_examples` additionally depends on `intera_interface` and `joystick_drivers`.
- `sawyer_description` run-depends on `robot_state_publisher`, `joint_state_publisher`, `tf2_ros`, `rviz`.

---

## Section B — Proposed STL Experiment Pipeline (draft — refine once paper formulas are shared)

This section is a **starting-point proposal**, not a finished design. It's built directly on the base-SDK primitives in Section A, deliberately independent of the pre-existing `src/tasks/` demo layer. Bring the paper's actual STL/pSTL formalism, predicates, and claims into the web session to refine every numbered item below.

1. **Specification layer** — define STL/pSTL formulas over signals natively available from the SDK:
   - End-effector pose: `Limb.endpoint_pose()`, `EndpointState` topic
   - Joint angles/velocities/efforts: `Limb.joint_angles()/joint_velocities()/joint_efforts()`, `SEAJointState` topic
   - Gripper state: `Gripper` class
   Example requirement shapes: reach-goal-within-time-bound, always-avoid-region, bounded-joint-effort, always-gripper-closed-during-transport.

2. **Actuation/execution layer** — motions under test are generated/executed via `intera_motion_interface`'s Trajectory/Waypoint API (or the lower-level `intera_joint_trajectory_action` server), with goal poses resolved through the `SolvePositionIK`/`SolvePositionFK` services.

3. **Signal logging layer** — a new, minimal trace logger subscribing to `EndpointState`/`SEAJointState`/joint-state topics at a fixed rate, writing time-stamped traces to CSV/JSON. Built directly on SDK primitives; no dependency on `src/tasks/`.

4. **Offline robustness evaluation** — feed logged traces + formulas into an STL toolbox (e.g. **RTAMT** or **Breach**) to compute robustness values. Decision point: exact tool depends on the paper's formalism (standard STL vs pSTL/parametric, offline vs online/runtime monitoring).

5. **Experiment conditions/structure** — proposed comparison axes:
   - Different trajectory-generation settings (e.g. `intera_motion_interface` interaction/impedance options)
   - Varying execution speed
   - Trial count per condition (to be set based on the paper's statistical requirements)

6. **Metrics & analysis** — robustness value distributions, spec-violation rate, sensitivity of robustness to trajectory parameters; suggested statistical tests and plot types for the paper.

7. **Suggested code layout** — a new, independent package (e.g. `src/stl_eval/`) depending only on `intera_interface` / `intera_core_msgs` / `intera_motion_msgs` — kept separate from both `src/tasks/` and the vendored SDK packages.

8. **Pipeline diagram** (textual):

   ```
   Trajectory generation (motion API)
            │
            ▼
     Robot execution (Sawyer arm)
            │
            ▼
   Signal Logger (subscribes to SDK topics)
            │
            ▼
        Trace Store (CSV/JSON)
            │
            ▼
   STL Robustness Evaluator (RTAMT/Breach)
            │
            ▼
      Metrics / Plots → Paper figures & tables
   ```

9. **Open questions to resolve once the paper is available**:
   - Exact formula set / predicates
   - Monitoring tool choice (and offline vs online monitoring)
   - Sample-size / statistical power justification
   - Whether falsification (adversarial search over initial conditions/parameters) is in scope
