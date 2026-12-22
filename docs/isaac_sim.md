# ICON drones in Isaac Sim 5.1

The default vehicle is now a **provisional Fast-Drone-250 with a cased Intel NUC
and no camera**. Its 250 mm wheelbase and NUC case envelope come from the
hardware references; component masses, layout and propulsion remain estimates.
See [Fast250 sources and assumptions](drone_250_model.md). Its generated asset
has no camera or lidar bodies, sensor prims, image publishers or camera TF.
The headless startup check reaches PX4's "Ready for takeoff!" and exits cleanly.
An automated local SITL check also completed a 3 m takeoff command, hover,
landing and automatic disarming. Over 80 samples in the later hover interval,
PX4's reported altitude was 2.884–2.986 m relative to the starting position,
horizontal displacement stayed within 0.182 m, and roll/pitch stayed within
3.36 degrees. These are estimator-based smoke-test observations, not measured
real-aircraft performance or a quantitative ground-truth tracking validation.

The earlier X500 remains selectable with `--model x500`. Both windowed and
headless 15-second runs completed successfully with PX4 reporting "Ready for
takeoff!". On 2026-10-12, the user completed a QGroundControl takeoff to a
reported 3 m, a brief hover, and landing. The console log confirms takeoff,
landing and automatic disarming without runtime errors or failsafe messages.
A small landing bounce was observed. **Quantitative tracking accuracy, rendered
depth and the ROS launch have not yet been validated.**
That manual flight validated the X500, not the new Fast250 asset.
The NVIDIA driver is working on the development machine. System ROS is absent,
and ICON's PX4 message submodules are uninitialized.

## Start the simulator

The default paths match the installed sibling directories:

```bash
cd ~/ICON
python3 simulation/isaac/run.py --check
bash simulation/isaac/run.sh
```

The first command checks the model configuration, the built PX4 executable and the
required PX4 startup mechanism without loading Isaac or requiring a GPU. The
second launches Isaac, generates `build/isaac/fast250.usda` and its JSON manifest,
spawns the Fast250 over a ground plane, and starts PX4 instance 0. A working
NVIDIA driver is required for this second command, including `--headless` runs.
The launcher prepares Isaac's bundled ROS libraries even without `--ros2`,
because Pegasus imports its ROS backend when its extension loads. `--ros2`
controls publication of ICON's sensor and odometry topics.

The provisional Fast250 has mass **1.525 kg** (assumed 1.6 kg minus a 75 g D435)
and **48 N maximum total thrust** (uncalibrated). Component dimensions, masses,
payload positions and motor parameters are editable in
`simulation/isaac/models/fast250.json`. The generator recomputes rigid-body
inertia, aggregate COM and PX4 allocation/hover trim from those values. The
component mass ledger drives physics; `mass_reference` records the assumption
only. In particular, the lumped wiring/mount/fastener mass is an estimate.

```bash
# Explicit model selection or a measured replacement configuration:
bash simulation/isaac/run.sh --model fast250
python3 simulation/isaac/run.py --model fast250 --model-config /path/to/model.json --check
# Earlier SDF-derived baseline:
bash simulation/isaac/run.sh --model x500
```

With `--model fast250 --ros2`, the bridge publishes `/clock`,
`/isaac/fast250/odometry`, `/isaac/fast250/odometry_world` and the
`world -> base_link` transform. The existing ICON `x500_isaac` navigation
configuration below remains specific to the camera-equipped X500; do not use
it for Fast250 depth mapping. The current Fast250 milestone uses QGroundControl
and PX4's simulated IMU/magnetometer/GPS, without visual odometry.

## Optional underside manipulator prototype

Fast250 can carry a provisional three-revolute-joint arm with a fixed
transducer. Its three parallel FLU Y axes move the arm forward/backward in
the vertical X-Z plane. The cased NUC stays on the vehicle; no camera,
gripper or additional carried-object payload is added. See the
[aerial contact task specification](aerial_contact_task.md) for the confirmed
geometry, contact objective and remaining sensing/control decisions.

```bash
cd ~/ICON
# Check combined mass, inertia, joints and PX4 configuration without Isaac:
python3 simulation/isaac/run.py --arm --check
# Start with the arm held at its initial joint targets:
bash simulation/isaac/run.sh --arm
# Optional slow arm movement during flight:
bash simulation/isaac/run.sh --arm --arm-demo
# Include the vertical wall and contact diagnostics:
bash simulation/isaac/run.sh --arm --arm-demo --contact-wall
```

`--arm` works only with `--model fast250`, which is the default model.
`--arm-demo`, `--contact-wall` and `--arm-config /path/to/arm.json` require it.
The combined asset and manifest are generated as `build/isaac/fast250_arm.usda`
and `build/isaac/fast250_arm_manifest.json`. The simulator starts disarmed; these options
do not command takeoff, wall approach or contact hold.

The editable [arm configuration](../simulation/isaac/models/planar_arm.json)
uses 0.09/0.08/0.06 m links and a 0.02 m transducer. Its estimated 0.230 kg
assembly makes the default combined mass 1.755 kg. Mounting geometry, link
masses, joint limits, actuator torque/speed limits and contact properties
are development placeholders. The joints have torque-limited position drives;
they transfer arm reactions through the floating drone articulation.

The initial angles `[0, 0, 0]` extend the arm horizontally forward along +X.
This is not a final folded landing pose; clearance and landing arrangements
still need validation against the real design. The motion demo follows a
six-second cosine cycle with offsets `[0.18, -0.32, 0.14]` radians. It begins
above world Z = 1 m and returns toward the initial angles below world Z =
0.8 m. These thresholds are world heights, not QGC home-relative altitude.

With `--contact-wall`, the vertical front surface is at world X = 1 m; its
outward normal is -X and the marked target is `[1, 0, 1]` m. Contact diagnostics
are filtered to the transducer/wall pair and measure normal force only,
alongside face position, gap and alignment. A normal shutdown writes
`build/isaac/fast250_arm_run.json` with joint statistics and, when enabled,
wall diagnostics. `--output-dir` changes this output location.

Contact force is not yet a control objective: the desired force is undecided,
and no force controller, autonomous approach or RL training is implemented.
This prototype has not inherited the drone-only flight validation. Ground
stability, flight with the arm and sustained contact remain separate checks.

## Runtime behavior and PX4 connection

First-run shader compilation can take several minutes. PX4 starts after Isaac
finishes initializing physics and rendering, so shader compilation does not
leave PX4 waiting for its initial sensor messages. The ground plane is generated
locally and does not need a remote ground asset download.

PX4 launches from `build/px4_sitl_default/etc`, including its generated event,
parameter and actuator metadata. The launcher checks that these files exist.
Using the source `ROMFS/px4fmu_common` directory instead makes QGC's metadata
downloads fail and prevents its modern health display from interpreting PX4's
current checks. If the runtime check reports missing metadata, rebuild PX4's
`px4_sitl_default` target.

Override paths using `ISAAC_SIM_PATH`, `PEGASUS_PATH`, and `PX4_DIR`, or pass
`--px4-dir` and `--pegasus-dir` directly to the Python script. For example:

```bash
ISAAC_SIM_PATH=~/isaacsim PEGASUS_PATH=~/PegasusSimulator PX4_DIR=~/PX4-Autopilot \
  bash simulation/isaac/run.sh --headless --duration 30
```

`--duration` is simulation time. Pegasus lockstep can block if PX4 stops
responding; use an outer `timeout 300s ...` for unattended startup checks,
allowing time for initial shader compilation.
Closing Isaac or pressing Stop ends the script and its PX4 instance. Pause
keeps the current simulation alive. Restart the script for a fresh flight.

The simulator starts disarmed. Use QGroundControl for an initial manual
takeoff/hover/land check, or the ROS position command below. Pegasus provides
the physics/sensor link to PX4; QGroundControl uses PX4's normal MAVLink link.
Do not start another PX4 instance 0 or a Gazebo PX4 launch at the same time.

During startup, PX4 may briefly report `Preflight Fail: no heading reference`
while its estimator aligns yaw. In the validated startup runs this was followed
by `Ready for takeoff!`. QGroundControl's message history can retain the earlier
critical message after the failure clears. Check the current flight-readiness
status after allowing 20–30 seconds with the simulation playing. If the heading
failure remains active, use QGC's Analyze Tools → MAVLink Console to run
`listener estimator_status_flags` and `listener vehicle_magnetometer`.
`cs_yaw_align` should be true once heading alignment completes; preserve the
output for diagnosis if it is false. Clearing message history does not fix an
active estimator failure.

## Connect the X500 baseline to ICON through ROS 2

Use separate terminals for Isaac's Python 3.11 runtime and the ROS environment.
The simulator uses Isaac's bundled ROS bridge libraries. Run it from a clean
shell without sourcing the ROS workspace into Isaac's Python path:

```bash
cd ~/ICON
ROS_DISTRO=humble bash simulation/isaac/run.sh --model x500 --ros2
```

ICON additionally needs ROS 2, MicroXRCEAgent, and built `px4_interface`,
`quadrotor_msgs`, `utilities`, `px4_msgs`, `px4_ros_com`, and `icon_launch`
packages. The currently installed Isaac, Lab, Pegasus and PX4 repositories
alone do not supply this ROS workspace. Follow the repository's ROS dependency
instructions, and initialize the message/interface submodules:

```bash
git submodule update --init third_party/px4_msgs third_party/px4_ros_com
```

**Match `px4_msgs` to the PX4 firmware message definitions before building.**
The existing submodule pin is not guaranteed to match the installed PX4 main
checkout. See [PX4's ROS 2 guide](https://docs.px4.io/main/en/ros2/user_guide)
for message compatibility. The interface now uses each message type's
`MESSAGE_VERSION` to choose topic suffixes. For example, this installed PX4
publishes `/fmu/out/vehicle_command_ack_v1`; older version-zero messages retain
the original topic name. Topic suffix handling does not translate mismatched
message definitions.

For just the interface, after installing its ROS dependencies:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to px4_interface
colcon build --symlink-install --packages-select icon_launch
source install/setup.bash
ros2 launch icon_launch bringup.launch.py drone_model:=x500_isaac launch_navigation:=false
```

This starts MicroXRCEAgent on UDP 8888 and the two PX4 ROS interface nodes.
Pegasus owns PX4; the ROS launch attaches to it. No Gazebo process is started.
The existing full-workspace dependency declarations still include Gazebo
packages; selecting the packages above avoids building `icon_gz_plugins`.
An unconditional `rosdep` install for the entire workspace will still request
Gazebo dependencies.

Use the same `ROS_DOMAIN_ID` in both terminals. Check `/clock`,
`/isaac/x500/odometry`, `/isaac/x500/depth` and `/fmu/out/vehicle_odometry` before
commanding flight. The last topic is PX4's estimate; the Isaac topics are
ground truth. For PX4 outputs use best-effort QoS when inspecting messages:

```bash
ros2 topic echo /fmu/out/vehicle_odometry --qos-reliability best_effort --once
ros2 topic hz /isaac/x500/depth
```

Compare PX4's ENU `/odom` against `/isaac/x500/odometry_world` at rest and after
a small movement. Coordinate-axis conversion does not align estimator origins:
PX4 may set its local zero at the initial/home position while Isaac uses the
stage origin. The current interface has no automatic origin alignment.
Resolve any constant offset before enabling navigation; the standalone hover
goal below is interpreted in PX4's local ENU coordinates.

With navigation disabled, the Isaac config waits for a valid position command
before requesting offboard or arming. Send a one-meter hover goal in ENU:

```bash
ros2 topic pub --once /position_cmd quadrotor_msgs/msg/PositionCommand \
  '{position: {x: 0.0, y: 0.0, z: 1.0}, yaw: 0.0}'
```

The interface then maintains the setpoint and uses its existing approximately
20-second startup stream before requesting offboard/arm. Rejected commands
are reported by PX4; inspect those diagnostics and the estimator state. Once
enabled, this interface continues holding the last position if the publisher
exits. Use QGroundControl to land/end a manual validation flight.

After hover and camera checks pass and the full ICON algorithm dependencies
are built, relaunch the ROS side with `launch_navigation:=true`. This starts
the planner, depth mapping, trajectory server and RViz, and the trajectory
server's initial hover command enables flight. The Isaac configuration uses
PX4 position control initially. The copied MPC tuning is unvalidated for this
model; enabling it is a separate tuning step.

## X500 model and bridge contracts

The importer reads the installed PX4 `x500_base`, `x500` and `OakD-Lite` SDFs
and ICON's X500 camera/LiDAR wrapper. It preserves link masses, diagonal
inertias, centers of mass, rotor numbering, mount positions and box collision
shapes. Source file hashes are recorded in the generated manifest. Unsupported
frame or inertia changes raise errors.

| Parameter | Imported value on this machine |
| --- | --- |
| Total mass, including camera and LiDAR housing | 2.225307692 kg |
| Maximum total thrust | 34.19432 N |
| Maximum rotor speed | 1000 rad/s |
| Motor rise / fall time constants | 0.0125 / 0.025 s |
| Thrust coefficient | 8.54858e-6 |
| Yaw moment / thrust ratio | 0.016 m |
| Gravity | 9.80665 m/s² |

The existing Gazebo controller YAML assumes 2.66 kg. The new Isaac YAML uses
the imported mass. If the installed SDFs change, compare the manifest with
`x500_isaac.yaml` before using ICON, particularly mass, thrust and camera
intrinsics. PX4 geometry is supplied in FRD coordinates, while the USD model
uses FLU. Rotor positions are converted to lever arms about the assembled
vehicle's center of mass before supplying PX4. `THR_MDL_FAC=1` and zero-offset motor scaling make the MAVLink motor
outputs consistent with the quadratic thrust model.

PX4 uses `none_iris` only as a generic MAVLink startup template. The vehicle
asset, allocation geometry, motor coefficients and hover trim come from the
selected model. `gz_x500` would select the Gazebo transport and is not used. The launcher
owns a temporary writable filesystem for PX4 and uses Pegasus for MAVLink
communication. Installed airframes and saved parameters are not rewritten.

| Topic | Contract |
| --- | --- |
| `/clock` | Isaac simulation time, published at 50 Hz |
| `/isaac/x500/odometry` | ENU pose, body FLU linear/angular velocity, 50 Hz |
| `/isaac/x500/odometry_world` | ENU pose and world velocity for ICON's legacy planner convention |
| `/isaac/x500/camera_pose` | Capture-time camera pose with FLU axes, paired with depth |
| `/isaac/x500/depth` | 640×480 `32FC1`, optical-axis distance in meters, nominal 25 Hz |
| `/isaac/x500/camera_info` | Pinhole calibration, `fx=fy=432.496042`, `cx=320`, `cy=240` |
| `/tf` | `world → base_link → camera_flu → camera_optical` |

ICON projects depth along camera +X and does not apply TF extrinsics during
mapping. The bridge therefore publishes the actual camera position with FLU
orientation for mapping, while the image frame uses the normal optical axes.
It pairs rendered images with recorded capture poses using simulation time.
The world-velocity odometry stream is an ICON compatibility convention, not
the standard ROS body-twist interpretation; other ROS consumers should use
`/isaac/x500/odometry`. The historical `gazebo_odom_topic` parameter selects that
body-twist stream for ICON's controller.

## Current limits and next stages

The X500 port uses colored collision primitives in place of textured
DAE/STL visuals. It uses a ground plane rather than the Gazebo world/actors.
LiDAR mass and mounting are present, but no LiDAR data is generated yet;
`map_ros/sensor_mode: depth` avoids waiting for a missing point cloud. Rotor
drag, rolling aerodynamic moments, rotor spin/gyroscopic effects, Gazebo
contact tuning and motor-failure plugins are not reproduced. Thrust, reaction
yaw torque and motor lag are implemented. Check hover, axis responses and
step responses before treating the port as dynamically equivalent to Gazebo.

The installed stack inspected here is Isaac Sim 5.1, Pegasus extension 5.1.0,
Isaac Lab 2.3.1 and PX4 `v1.18.0-beta1-995-ge1c28e2755`. Pegasus's documented
PX4 baseline is older; startup and one manual takeoff/hover/landing sequence
with this checkout have been verified. Broader flight behavior and tracking
accuracy still need validation. References:
[Pegasus PX4 integration](https://pegasussimulator.github.io/PegasusSimulator/source/features/px4_integration.html),
[Isaac 5.1 ROS clock](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_clock.html),
[Isaac Lab 2.3.1](https://github.com/isaac-sim/IsaacLab/tree/v2.3.1).

The optional manipulator now extends the floating USD articulation with a
fixed underside mount, three driven revolute joints and a fixed transducer.
Its physical dimensions and actuators remain approximate; flight/contact
validation and replacement with the final mechanism are still required.
The [contact task specification](aerial_contact_task.md) defines the staged
evaluation and separates simulator diagnostics from planned onboard sensing.

For RL, create an Isaac Lab task around that combined asset, sharing the rotor
parameters and action conventions. The installed `Isaac-Quadcopter-Direct-v0`
is a useful task template, but models a Crazyflie with direct wrench actions.
For large batches, use a batched controller/motor model in Lab; use Pegasus
and PX4 for a smaller number of deployment validation runs. If PX4 will remain
on the real vehicle, choose a policy action interface that can be realized
through PX4, and model its controller dynamics during training. Start with
hover, then arm movement while hovering, then end-effector reaching/contact.

## Checks

```bash
python3 -B -m unittest discover -s tests -v
g++ -std=c++14 -Wall -Wextra -Werror \
  -I src/flight_controller/px4_interface/include \
  tests/test_px4_topic_names.cpp -o /tmp/icon_px4_topic_names
/tmp/icon_px4_topic_names
```

The USD structure test also runs when `pxr` is available in the Python
environment; otherwise it is explicitly skipped. These checks do not replace
an Isaac flight test or a ROS C++ build.
Before the arm prototype, all 37 Python checks passed in Isaac's USD-enabled Python after adding Fast250,
including payload-dependent inertia, PX4 COM offsets and camera-free ROS behavior.
Those results do not validate the arm's runtime flight or contact behavior.

### CAD drone with one-joint arm (experimental)

Run `bash simulation/isaac/run.sh --model cad` to start the CAD-based model
and PX4. `python3 simulation/isaac/run.py --model cad --check` reports the
mass and PX4 parameters. The model uses the measured Onshape mass properties
for the fixed group, arm and four propellers. The arm joint uses an estimated position-servo drive. With `--cad-arm-demo`, it makes a slow
provisional motion above 1 m; there is no contact controller yet.

The four rotor positions use propeller centers of mass as approximations of
motor axes. Motor thrust uses a quadratic approximation fitted to a single F2203.5 2850 KV,
4S GEMFAN 5125 full-throttle bench point. That is a different propeller from
the provisional five-inch design, and does not validate intermediate throttle.
Yaw reaction and spin directions remain placeholders and need verification.
The landing supports, body and arm collisions and arm drive are simplified;
servo/adapter visuals are incomplete. A 15-second disarmed headless startup
was checked; takeoff, hover and arm motion have not been validated on this
model. The generated asset and manifest are in `build/isaac/`.

A subsequent automated 3 m takeoff test with the provisional motor model did
not pass hover: after correcting the assembly spawn transform, the recorded
hover window ranged from 2.59 to 3.75 m, with up to 14.19 m horizontal drift
and 38.95 degrees roll/pitch. PX4 reported sensor/estimator faults during the
flight. The run landed and disarmed, but this model requires diagnosis before
flight use or RL training.

### Experimental INDI controller

`third_party/px4_ctrl_ros2` and its `max_thrust_estimator` dependency were
restored from `origin/Serena_2026_09_24`. The optional acceleration feedback is
selected with ROS parameter `indi.enabled: true`; it defaults to false. Its
standalone filter test can be run with:

```
g++ -std=c++17 -Wall -Wextra -Werror -I third_party/px4_ctrl_ros2/include/px4_ctrl_ros2 tests/cpp/indi_filter_test.cpp -o /tmp/icon_indi_filter_test
/tmp/icon_indi_filter_test
```

This test does not validate a flight controller. No ROS 2 development
installation or colcon is present in the environment used to make the change,
so the package was not compiled or connected to Isaac/PX4. In particular,
the restored node subscribes to `sensor_msgs/Imu` at `/fmu/out/vehicle_imu`;
confirm the actual topic type and frame/gravity conventions before enabling it.
The feedback uses requested rather than achieved actuation and has no
saturation anti-windup. Do not treat INDI flight or disturbance rejection as
validated. The current QGC takeoff uses PX4's own controller, not this node.

A separate experimental MAVLink INDI offboard loop is implemented in
`simulation/isaac/indi_mavlink.py`. It reads PX4 NED odometry, attitude, and
HIGHRES_IMU body-FRD specific force and sends attitude/thrust targets to PX4;
PX4 still provides the inner attitude/rate control and motor allocation. A
headless 15 s flight test reached a 3 m setpoint; during its final half the
altitude was 3.131–3.173 m and horizontal displacement reached 1.89 m, with
peak roll/pitch 18.98 degrees. PX4 reported high accelerometer bias. This is
not a satisfactory hover validation, arm motion was not tested, and the
controller is not started automatically by run.sh. Its requested acceleration
feedback is not actuator-saturation-aware. Do not treat it as validated.


### CAD INDI and arm PID demonstration

`bash simulation/isaac/run_cad_indi.sh` starts a bounded simulation, arms,
flies to 3 m, moves the arm slowly, lands, and waits for the simulation to
finish. It uses `/usr/bin/python3` with numpy and pymavlink, or set
`ICON_CONTROL_PYTHON` to an interpreter with both packages. This is a simulated
test only. PX4 retains its attitude/rate control, motor allocation and landing
mode; the external INDI controls position through attitude and thrust.

In the latest headless run, the second half of the hover measured 2.986–3.009 m
altitude and up to 0.284 m horizontal displacement; PX4 reported landed and
disarmed. Joint PID tracking error during the arm demo reached 0.115 rad
(6.6 degrees), so precision and gains require further tuning. The report is
`build/isaac/icon_cad_r_run.json`. Motor thrust, rotation directions, arm PID
gains, collision geometry and landing configuration remain provisional.
The vehicle is not validated for hardware or contact-force tasks.


### Historical torque-PID tuning results

The direct torque-control model below has since been replaced by the
position-commanded LX-16A surrogate described below; its results are not
validation of the current model.

For the current simulated 3 m hover and 0–0.12 rad arm motion, the arm PID
was changed from Kp=2.0, Ki=0.3, Kd=0.08 to Kp=6.0, Ki=1.0, Kd=0.12
(N m units, seconds and radians). Peak arm error during the demo decreased from
0.115 rad to 0.031 rad in these runs. In the final run its RMS error was
0.0121 rad; the provisional 1 N m torque limit was reached at least once
during the complete run, including ground settling.

The outer INDI position feedback changed from Kp=2.2, Kd=2.8 to Kp=3.5,
Kd=3.3. In single runs with the same tuned arm, maximum horizontal displacement
in the second half of the 15 s flight changed from 0.353 m to 0.254 m.
The latter altitude range was 2.997–3.017 m, peak roll/pitch 14.9 degrees,
and PX4 reported landed and disarmed. These are single stochastic simulation
runs, not a robustness guarantee; wind, physical calibration, force contact,
and a measured actuator torque limit have not been validated.


### Historical LX-16A torque-PID tuning

The user identified the arm actuator as an LX-16A. A published manual reports
6–8.4 V supply, 0.19 s/60 degrees no-load speed and 19.5 kg cm stall torque
at 7.4 V. Servo supply voltage and actual torque/speed curve are unverified.
The 1 N m direct-torque limit remains an estimate, not a sustained servo
rating; the LX-16A accepts serial position commands and has an internal loop.
Reference: https://manuals.plus/m/ec5d1565c558930335ad955a84610682a2b91cb0b581030057e3d23ca60f2346.pdf

In one 15-second flight per setting with the same arm trajectory, PID gains
(10, 1.5, 0.16) reduced demo peak error to 0.0177 rad at flight gains
(3.5, 3.3), versus 0.0309 rad previously. At flight gains (4.5, 3.8), the
hover-window horizontal maximum was 0.179 m and demo arm peak/RMS errors were
0.0229/0.00750 rad; no demo samples reached the provisional torque cap. At
flight gains (5.5, 4.2), horizontal maximum was 0.147 m but arm peak/RMS
errors rose to 0.0273/0.00874 rad and peak tilt was 16.0 degrees. All three
runs reported landed and disarmed. The defaults are the middle setting as a
tradeoff, not a claim of robustness: individual runs contain sensor noise and
were not repeated across disturbances or actuator model variation.


### Current LX-16A position interface

The servo model accepts quantized position targets at an assumed 20 ms command
period and uses a rate limit from the published 0.19 s/60 degree no-load
speed at 7.4 V. Midrange zero, joint travel, command period, 1 N m torque cap,
and the PhysX internal position-drive gains are assumptions. The actual servo
accepts position/time or speed commands; it does not expose a commanded torque
in the documented protocol. Its actual internal control and torque-speed
relationship are not established.

In a 15-second simulated flight, the first position-drive estimate had 0.0454
rad peak arm tracking error and 1.525 m maximum horizontal displacement in the
second half of flight. Increasing drive stiffness reduced peak arm error to
0.0233 rad and displacement to 1.336 m in a separate run; both landed and
disarmed. A subsequent stronger drone-gain trial triggered a pitch attitude
failsafe and disarmed before a valid hover. The conservative drone gains remain
the default. These single tests indicate the current position-servo simulation
is not yet robustly tuned.


### Position-commanded servo: recorded hover

The LX-16A surrogate receives quantized position commands; an estimated
internal PID produces simulated joint torque. The internal PID gains and the
1 N m torque cap are simulation estimates, not LX-16A specifications.
The direct position-drive tests above preceded this model.

A recorded headless test took off, moved the arm, landed and disarmed. During
the latter half of the 15 s flight, altitude was 2.9898–3.0060 m, maximum
horizontal displacement was 0.1813 m, and maximum roll/pitch was 16.34 deg.
The arm demo peak/RMS position errors were 0.02134/0.00734 rad, with no demo
torque-saturation samples at the provisional limit. The tracking camera moves
with the drone; the viewport video alone does not show displacement or altitude.
Results are a single simulated run and do not establish physical-servo fidelity
or robustness. Full video and telemetry are stored under build/isaac/.
