# ICON
ICON is an autonomous drone navigation system built on ROS 2 Humble. 

Currently supported drone platforms:
- **X500 with depth camera + LiDAR** (`x500_depth`) — simulation only
- **Crazyflie 2.1 with flow deck + multi-ranger** (`crazyflie`) — simulation and hardware, in development
- **ICON CAD drone with a single-joint arm and probe** — experimental Isaac Lab simulation

The experimental Isaac integration provides two separate paths: Isaac Sim +
Pegasus + PX4 for SITL flight, and an Isaac Lab environment for training and
evaluating the CAD drone-arm system. See [Isaac simulation and probe policy](#isaac-simulation-and-probe-policy) below.

## Isaac simulation and probe policy

**Current recommended run:** the probe-equipped `probe_return_v1` policy,
stored at [`simulation/isaac_lab/checkpoints/probe_return_v1/model.pt`](simulation/isaac_lab/checkpoints/probe_return_v1/model.pt).
Use the replay and evaluation commands below. The older `screw_contact_v1`
and `contact_return_v1` checkpoints, videos and reports describe earlier
geometry and tasks; they are retained for reference and are not the current run.

The Isaac Lab task uses the Onshape-derived ICON drone, its NUC, a single
revolute arm and a probe, with a screw-sized target on a vertical wall. The
packaged policy aligns the arm, holds stable contact for one second, returns
to the starting position and settles into a hover. The hold duration, return
criteria and other task settings are provisional and configurable.

The evaluated policy completed the full task in **16/16** simulated episodes
at seed 123 and **64/64** at seed 789. During valid contact holds in the
64-episode batch, maximum sampled tilt was 1.37°, maximum body drift was
1.64 mm, and the largest final position error was 1.11 cm. These tests use one
fixed target and small randomized horizontal starting offsets; they do not
establish performance on real hardware. The maximum sampled force across the
whole batch was 6.16 N, above the provisional 3 N upper limit for a qualifying
hold. Faster peaks may be missed at the 50 Hz sampling rate.

[Watch the probe contact-and-return run](artifacts/probe_policy/ICON_probe_contact_return.mp4) ·
[Current architecture and policy report (PDF)](docs/ICON_probe_policy_architecture.pdf) ·
[Probe model, training and evaluation guide](docs/isaac_lab_probe.md) ·
[Earlier stable-contact task](docs/isaac_lab_contact_return.md)

The probe's mass, center of mass and inertia have not been added. Its inferred
contact face uses a spherical collision proxy, and its housing is visual only.
The simulated flight controller uses idealized contact-force feedback; the
real system would need an equivalent sensor or disturbance estimate. The Lab
task does not run PX4 or INDI in each environment.

### Isaac Lab setup and replay

The tested setup uses Isaac Sim 5.1, Isaac Lab 2.3.1 and an NVIDIA GPU with a
working driver. Set `ISAACLAB_PATH` if Isaac Lab is not at `~/IsaacLab`.
`simulation/isaac_lab/run.sh` expects isolated Python dependencies under
`build/isaac_lab_deps/`; that generated directory is **not included in a fresh
clone**. With Isaac Sim's `python.sh` at `~/isaacsim/python.sh`, the local setup
used these commands:

```bash
cd ~/ICON
env -u CONDA_PREFIX ~/isaacsim/python.sh -m pip install \
  --target build/isaac_lab_deps/core 'packaging<24' hydra-core tensorboard flatdict
env -u CONDA_PREFIX ~/isaacsim/python.sh -m pip install --no-deps \
  --target build/isaac_lab_deps/core h5py GitPython gitdb smmap onnx 'rsl-rl-lib==3.0.1'
env -u CONDA_PREFIX ~/isaacsim/python.sh -m pip install --no-deps \
  --target build/isaac_lab_deps/tensordict 'tensordict==0.7.2' orjson cloudpickle
```

Use the Isaac Sim Python path for your installation if it differs. Then replay
the saved policy or run the 64-episode evaluation:

```bash
bash simulation/isaac_lab/run.sh probe_play.py --device cuda:0 \
  --checkpoint simulation/isaac_lab/checkpoints/probe_return_v1/model.pt

bash simulation/isaac_lab/run.sh probe_evaluate.py --headless --device cuda:0 \
  --num_envs 64 --seed 789 \
  --checkpoint simulation/isaac_lab/checkpoints/probe_return_v1/model.pt
```

For model preview, contact checks and commands to retrain the policy, see the
[probe guide](docs/isaac_lab_probe.md). Checkpoints from the earlier arm
geometry are separate and have not been validated on the probe-equipped model.

### Isaac Sim + Pegasus + PX4 SITL

The separate PX4 launcher defaults to a provisional Fast-Drone-250 with a cased
NUC and no camera. It requires Isaac Sim, Pegasus and a built PX4 SITL checkout:

```bash
python3 simulation/isaac/run.py --check
bash simulation/isaac/run.sh
```

The launcher defaults to `~/isaacsim`, `~/PegasusSimulator` and
`~/PX4-Autopilot`; set `ISAAC_SIM_PATH`, `PEGASUS_PATH` or `PX4_DIR` to use
other locations. The earlier X500 is selectable with `--model x500`. See the
[Isaac setup and validation guide](docs/isaac_sim.md) for the PX4/ROS workflow,
model options and limitations.


## Prerequisites

Clone this repo into your ROS 2 workspace:
```sh
git clone --recurse-submodules --shallow-submodules https://github.com/ShuSerena/ICON.git
cd ICON
# For the Isaac work while it is on this branch:
git switch isaac-sim
```
> **Note** *The `--shallow-submodules` flag is used to avoid downloading the full history of Git submodules.*

If submodules are not downloaded, run:
```sh
git submodule update --init --recursive
```

Download QGroundControl from Git Large File Storage (Git LFS):
```sh
sudo apt install git-lfs
git lfs install
git lfs pull
```

### Installation with Docker

1. Install [Docker Engine](https://docs.docker.com/engine/install). For Windows and macOS, either install a separate virtual machine such as WSL or use Docker Desktop.

2. Use `docker compose up -d` to automatically pull and start the container, then attach to it with `docker compose attach icon`. The Dev Containers VSCode extension can also be used instead of the command line.

3. If you wish to build the image yourself, run the `build.sh` script. This may take 20–30 minutes depending on the speed of your computer.

### Manual Installation

> **Note.** *The following installation instructions have only been test on an x86-64 Ubuntu 22 machine.*

1. Install **ROS 2 Humble**, **PX4 SITL**, **Gazebo Harmonic**, and the **Micro XRCE-DDS Agent** from [PX4's ROS 2 setup guide](https://docs.px4.io/main/en/ros2/user_guide#installation-setup). Instructions are compiled here:
    ```sh
    cd third_party/PX4-Autopilot
    touch COLCON_IGNORE
    ./Tools/setup/ubuntu.sh --no-nuttx
    make px4_sitl
    cd ..
    git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
    cd Micro-XRCE-DDS-Agent
    mkdir build
    cd build
    cmake ..
    make
    sudo make install
    sudo ldconfig /usr/local/lib/
    ```

2. Install **QGroundControl** following the [QGroundControl Daily Build](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html#ubuntu) instructions. Download the AppImage and place inside this folder:
    ```sh
    cd third_party
    sudo usermod -aG dialout $USER
    sudo systemctl mask --now ModemManager.service
    sudo apt install gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl python3-gi python3-gst-1.0 libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor-dev
    wget https://github.com/mavlink/qgroundcontrol/releases/download/v5.0.6/QGroundControl-x86_64.AppImage
    chmod +x QGroundControl-x86_64.AppImage
    ```
    Log out and log back in for the user group changes to take effect. QGroundControl is normally not required, but PX4 does not allow offboard control without a ground control station connected.
    > **Note.** *Here we download the AppImage from GitHub because the latest version requires a glibc version that is not present on Ubuntu 22.*

3. Install the necessary components to integrate ROS with Gazebo:
    ```sh
    sudo apt install ros-humble-ros-gzharmonic
    ```
    > **Note.** *Gazebo Harmonic is not officially supported in ROS Humble, but is the default option for PX4.*

4. [**IPOPT**](https://coin-or.github.io/Ipopt/INSTALL.html), Mumps, and [**CasADi C++**](https://github.com/casadi/casadi/wiki/InstallationLinux) need to compiled from source:
    ```sh
    git clone --depth 1 https://github.com/coin-or-tools/ThirdParty-Mumps.git
    cd ThirdParty-Mumps
    ./get.Mumps
    ./configure
    make
    sudo make install
    cd ..
    git clone --depth 1 https://github.com/coin-or/Ipopt.git
    cd Ipopt
    mkdir build
    cd build
    ../configure
    make
    sudo make install
    cd ../..
    git clone --depth 1 https://github.com/casadi/casadi.git -b main casadi
    cd casadi
    mkdir build
    cd build
    cmake -DWITH_IPOPT=ON ..
    make
    sudo make install
    ```

5. Install remaining dependencies:
    ```sh
    rosdep install -i --from-path src --rosdistro humble -y
    ```

6. *(Crazyflie only — both `sim_crazyflie` and `hardware_crazyflie`)* Install **crazyswarm2**  following the [Crazyswarm2 installation guide](https://imrclab.github.io/crazyswarm2/installation.html).

7. *(Crazyflie simulation `sim_crazyflie` mode only)* Install [**CrazySim**](https://github.com/gtfactslab/CrazySim) (which includes the crazyflie firmware SITL + Gazebo plugin). Clone it as a sibling of `ICON/`, then build its firmware + Gazebo plugin once:
    ```sh
    cd ..   # the folder that contains ICON/
    git clone https://github.com/gtfactslab/CrazySim.git --recursive
    cd CrazySim/crazyflie-firmware
    cmake -S sitl_make -B sitl_make/build && cmake --build sitl_make/build -j"$(nproc)"
    ```
    Produces `cf2` (firmware executable) + `libgz_crazysim_plugin.so` (Gazebo plugin). Needs Gazebo Harmonic dev headers, `Jinja2`, and `python` on `PATH` (if only `python3` exists, see Debug → *CrazySim build fails with Error 127*).

---

## Building

1. Build using `colcon build`. The `--symlink-install` flag is recommended: it symlinks (rather than copies) non-compiled files — `config/*.yaml`, launch files, Python nodes — into `install/`.
    ```sh
    colcon build --symlink-install
    ```
    If you previously built without it, do a clean switch once: `rm -rf build install log`.

2. Source the script `install/setup.bash`, or add this to your `.bashrc` so every new terminal sources it automatically:
    ```sh
    echo "source /path/to/ICON/install/setup.bash" >> ~/.bashrc
    ```

---

## Running

All launch entry points go through a single file. `drone_model` selects the per-drone config YAML; `mode` selects the infrastructure layer (simulation vs hardware).

```sh
# X500 with depth camera + LiDAR in Gazebo (mode auto-resolves to sim_px4)
ros2 launch icon_launch bringup.launch.py

# Crazyflie in Gazebo via CrazySim firmware SITL (mode auto-resolves to sim_crazyflie)
ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie

# Crazyflie in Gazebo via PX4 SITL (opt-in — override the auto default)
ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=sim_px4

# Crazyflie on real hardware
ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=hardware_crazyflie
```

`mode` values: `sim_px4` | `sim_isaac` | `sim_crazyflie` | `hardware_px4` | `hardware_crazyflie`. Leave `mode` unset to auto-pick: a `*_isaac` config uses `sim_isaac`, `crazyflie` uses `sim_crazyflie`, and other configs use `sim_px4`. Pass `mode:=` to override. Simulation modes use the active simulator's `/clock`; hardware modes use wall time. The Isaac launcher runs separately; see the [Isaac guide](docs/isaac_sim.md).

### Logging

`log_level` sets: `debug` | `info` | `warn` | `error` | `fatal`. Default is `info`.

```sh
ros2 launch icon_launch bringup.launch.py log_level:=debug   # debugging
```

### What happens at launch (PX4 simulation — `sim_px4`)

The launch system brings everything up automatically, in roughly this order:

1. Kills any stale Gazebo process.
2. Opens terminals for **PX4 SITL** (`make px4_sitl gz_<airframe>`), **MicroXRCEAgent** (the PX4 ↔ ROS 2 DDS bridge), and **QGroundControl** (if its AppImage is found next to `PX4-Autopilot/`).
3. Starts the flight-controller interface — **`px4_command_node`** (controller thrust/omega → PX4 setpoints, plus auto-arm + offboard) and **`px4_odom_node`** (PX4 EKF2 odometry → `/odom`).
4. Starts the **ICON algorithm nodes** (`traj_server`, `waypoint_generator`, RViz, plus `controller_manager` when `controller_choice: "mpc"`).
5. Once Gazebo and PX4 have settled, brings up **`ros_gz_bridge`** and finally **`exploration_node`** — these come up last (on a short delay) so they don't race the rest of startup.

### What happens at launch (Crazyflie simulation — `sim_crazyflie`)

Runs the **real Crazyflie firmware in the loop** (CrazySim: a `cf2` SITL process + a Gazebo plugin) through the *same* cflib stack as real hardware. **Startup order matters** — the launch sequences it so each piece is ready before the next connects:

1. Kills any stale `gz`/`cf2` from a previous run — a leftover process keeps the plugin's UDP ports bound and blocks the new firmware from connecting.
2. Starts **Gazebo**, **spawns the Crazyflie model** (so its Gazebo plugin binds the UDP ports), then starts **`cf2`** (the firmware SITL) — `cf2` only *after* the spawn, so the ports it connects to already exist.
3. Brings up **`ros_gz_bridge`** (`/clock`, Gazebo ground-truth odometry, `/multiranger`) and the cflib node stack: crazyswarm2's **`crazyflie_server`** (waits until `cf2` is linked, else the connect hangs) plus our **`cf_command_node`** / **`cf_odom_node`**.
4. The shared **ICON algorithm nodes** also launch in this mode, as in the `sim_px4` list.

The **cflib stack** is the same as hardware — the only differences are the transport (UDP vs radio) and the odometry source: odom and scan come from **Gazebo ground truth, not the firmware** (avoiding the estimator's yaw offset). Takeoff uses the **same explicit gate as hardware**: once everything is up, call `/crazyflie_0/icon_takeoff` (see *Arming and takeoff* below). 


### What happens at launch (Crazyflie hardware)

`mode:=hardware_crazyflie` runs **no Gazebo, no PX4, no MicroXRCEAgent** — just three nodes (plus the shared ICON algorithm nodes, as in `sim_px4`):

1. **`crazyflie_server`** (crazyswarm2/cflib) — bridges ROS ↔ drone via cflib over the radio: publishes `/<cf_name>/odom` (ENU) + `/<cf_name>/scan` upstream; forwards our `cmd_vel_legacy` / `cmd_full_state` setpoints downstream. Also sets the firmware controller per *Controller choice* (PID vs Mellinger).
2. **`cf_command_node`** — converts control output into crazyswarm2 setpoints (per `controller_choice`; see *Arming and takeoff*).
3. **`cf_odom_node`** — relays `/<cf_name>/odom` → `/odom`, rotating linear velocity body→world (pose passes through).

### Arming and takeoff 

#### **crazyflie on Crazysim and crazyflie on Hardware**

Both controller choices share one explicit takeoff gate: `cf_command_node` stays grounded and **streams nothing** (motors off) until you give the go. Once the control command is publishing, trigger takeoff:

```sh
ros2 service call /crazyflie_0/icon_takeoff std_srvs/srv/Trigger   # use your cf_name if changed
```
This arms the firmware and starts streaming — the drone flies straight off it.


#### **Crazyflie sim on PX4 — manual arm:**
 auto-arm fails (no GPS; the flow estimator can't validate position while grounded, so PX4 rejects the arm). Arm manually in the PX4 SITL terminal:
  ```sh
  commander arm
  ```

#### **x500 sim on PX4:** 
**auto-arm**, no action needed.


### Triggering exploration

With the drone armed and hovering, click **2D Nav Goal** in RViz to send a target and start exploration.



---

## Configuration

Per-drone parameters live in `src/icon_launch/config/<drone_model>.yaml`.
Constants shared across all drones live in `src/icon_launch/config/shared_params.yaml`.

| File | Purpose |
|---|---|
| `config/x500_depth.yaml` | X500 physical params, map bounds, topics, sensor mode |
| `config/crazyflie.yaml` | Crazyflie physical params, map bounds, topics, sensor mode |
| `config/crazyflie_hw_crazyswarm2.yaml` | crazyswarm2 connection params (URI, radio channel, firmware params) |
| `config/shared_params.yaml` | Constants shared by all drones — do not put drone-specific values here |
| `config/icon.rviz` | RViz layout |

### Sensor mode

Each drone YAML controls which sensors feed the occupancy map:

```yaml
map_ros/sensor_mode: both   # depth | lidar | both
```

- `depth` — depth camera image only (subscribes to `depth_topic`)
- `lidar` — point cloud only (subscribes to `cloud_topic`)
- `both` — both sensors write to the same probabilistic voxel grid additively

The X500 defaults to `both` (depth camera + LiDAR). The Crazyflie uses `lidar` (multi-ranger only, no depth camera).


### Odometry sources

Two consumers need odometry — 1. **map building + trajectory server**, and 2. the **controller loop** — and which source feeds each depends on the mode (set per drone YAML via `odometry_topic`/`sensor_pose_topic` and `controller_use_gazebo_odom`):

| Mode | Map + traj server | Controller |
|---|---|---|
| `sim_px4` (x500) | Gazebo ground truth | PX4 EKF2 (`/odom` via `px4_odom_node`) |
| `sim_isaac` (x500) | Isaac ground truth (`/isaac/x500/odometry_world`) | Isaac ground truth (`/isaac/x500/odometry`) |
| `sim_px4` (crazyflie) | Gazebo ground truth | Gazebo ground truth |
| `sim_crazyflie` (crazyflie) | Gazebo ground truth | Gazebo ground truth |
| `hardware_crazyflie` | firmware estimate (`/crazyflie_0/odom`) | same, relayed to `/odom` by `cf_odom_node` |

**Why ground truth in sim:** PX4 EKF2 initializes heading from the (non-zero) simulated magnetic field, so feeding it to map building would rotate the initial map. The simulation configurations use their simulator's ground truth for mapping. The Crazyflie controller and the Isaac X500 controller also use ground truth (`controller_use_gazebo_odom: true`); the Gazebo X500 controller uses EKF2 (`controller_use_gazebo_odom: false`). The parameter name is historical and also selects Isaac odometry in `x500_isaac.yaml`.

### Agent mass

**X500** sets `agent_mass` directly — uncomment the value matching your model SDF:

```yaml
# agent_mass: 2.57921   # depth camera only
agent_mass: 2.66        # depth camera + LiDAR
```

**Crazyflie** computes it from the bare frame plus the decks that are enabled, so just toggle each deck to match the hardware:

```yaml
bare_mass: 0.029          # bare frame (29 g)
flow_deck: true           # +1.6 g
multiranger_deck: true    # +2.3 g
# agent_mass = bare_mass + enabled decks
```

### Controller choice

`controller_choice` (per-drone YAML, default `"mpc"`) picks which controller closes the loop; anything but `"mpc"` means `controller_manager` is **not launched** and exploration drives the drone via `traj_server` → `/position_cmd`. Unknown values, or ones foreign to the launch mode, abort the launch.

| Value | Controller | Modes | Hover point |
|---|---|---|---|
| `"mpc"` | ICON `controller_manager` → `/ctrl_cmd/thrust_omega` | all | `init_hover_pos_and_yaw` |
| `"px4_position"` | PX4 position controller ← `/position_cmd` | `sim_px4`, `sim_isaac`, `hardware_px4` | `traj_server/init_x/y/z` |
| `"cf_mellinger"` | Crazyflie Mellinger ← `cmd_full_state` | `*_crazyflie` | `init_hover_pos_and_yaw` |

In `"px4_position"` PX4 flies the takeoff to the hover point (`px4_command_node` holds that setpoint at 5 Hz until exploration takes over).

---

## Gazebo World and Drone Model Setup

### Selecting the world and model

Set per drone YAML. PX4 modes use:

```yaml
gz_world: baylands        # world file (without .sdf)
gz_airframe: x500_depth   # used as: make px4_sitl gz_<gz_airframe>
gz_model: x500_depth_0    # Gazebo model instance name
```
To add a custom world (e.g., `singleHouseWorld`): copy its `.sdf` into `PX4-Autopilot/Tools/simulation/gz/worlds/`, fix the mesh URIs inside it to your `.dae` files on disk (comments mark where), adjust `<scale>` if needed, then set `gz_world: singleHouseWorld`.



---

## Key ROS 2 Topics

| Topic | Type | Description |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | converted from PX4 odometry (`/fmu/out/vehicle_odometry`) by `px4_odom_node` |
| `/odom_rotated` | `nav_msgs/Odometry` | `/odom` with quaternion `[0.5, -0.5, 0.5, -0.5]` applied to orientation |
| `/pose_rotated` | `geometry_msgs/PoseStamped` | PoseStamped subset of `/odom_rotated` — same rotated pose, no twist, for `sensor_pose_topic`. |
| `/model/x500_depth_0/odometry` | `nav_msgs/Odometry` | Gazebo ground-truth odometry — input to the map and trajectory server |
| `/depth_camera` | `sensor_msgs/Image` | depth camera from drone |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | depth camera as PointCloud2 |
| `/lidar_points/points` | `sensor_msgs/PointCloud2` | X500 LiDAR point cloud |
| `/world/baylands/model/x500_depth_0/link/camera_link/sensor/IMX214/image` | `sensor_msgs/Image` | RGB image |
| `/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu` | `sensor_msgs/Imu` | IMU data |
| `/ctrl_cmd/thrust_omega` | `quadrotor_msgs/ThrustAndOmega` | controller_manager output sent to `px4_command_node` or `cf_command_node` |
| `/planning/next_pos_and_yaw` | `quadrotor_msgs/NextPosAndYaw` | exploration next-viewpoint target |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | Manual navigation goal set via RViz 2D Nav Goal |
| `/clock` | `rosgraph_msgs/Clock` | Simulation clock from Gazebo — used by `px4_odom_node` to stamp `/odom` headers with sim time |

**Crazyflie cflib path** (`sim_crazyflie` / `hardware_crazyflie`) — additional topics/services (`crazyflie_0` is the default `cf_name`):

| Topic / service | Type | Description |
|---|---|---|
| `/crazyflie_0/cmd_vel_legacy` | `geometry_msgs/Twist` | `controller_choice: "mpc"`: thrust + body rates, `cf_command_node` → `crazyflie_server` (firmware PID) |
| `/crazyflie_0/cmd_full_state` | `crazyflie_interfaces/FullState` | `controller_choice: "cf_mellinger"`: full-state setpoint, `cf_command_node` → `crazyflie_server` (Mellinger) |
| `/crazyflie_0/odom` | `nav_msgs/Odometry` | Crazyflie odometry from `crazyflie_server` (cflib); relayed to `/odom` by `cf_odom_node` |
| `/crazyflie_0/scan` | `sensor_msgs/LaserScan` | raw multi-ranger — **hardware** (`crazyflie_server` via cflib) |
| `/multiranger` | `sensor_msgs/LaserScan` | raw multi-ranger — **`sim_crazyflie`** (Gazebo `gpu_lidar` via `ros_gz_bridge`) |
| `/multiranger/cloud` | `sensor_msgs/PointCloud2` | multi-ranger as cloud — `multiranger_scan_to_cloud` converts the raw scan (either source) → map |
| `/crazyflie_0/icon_takeoff` | `std_srvs/srv/Trigger` *(service)* | explicit takeoff gate — arms the firmware + starts streaming |


---

## Adding a New Drone

1. Create `src/icon_launch/config/<new_drone>.yaml` — copy `x500_depth.yaml` as a template.
2. Set `gz_world`, `gz_airframe`, `gz_model`, and `gz_bridge_topics` to match the Gazebo model.
3. Update all physical parameters: `agent_mass`, `agent_size`, `max_thrust`, `ctrl_input_min/max`, and the velocity/angle entries in `state_max`.
4. Set `sdf_map/map_size_x/y/z` and `sdf_map/box_min_z` to match the expected flight volume. The spatial entries in `state_max` are derived from these automatically.
5. Set `map_ros/sensor_mode` to match the drone's sensors.
6. In simulation, set `odometry_topic` and `sensor_pose_topic` to the Gazebo ground-truth topic (not `/odom`) to avoid map rotation from EKF2 heading initialization.
7. Add the OdometryPublisher plugin to the Gazebo model SDF (see above).
8. **Register the airframe in PX4.** Create an airframe config file:
    ```
    PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/<id>_gz_<airframe>
    ```
    Then add the filename to:
    ```
    PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt
    ```
    Pick the next available ID (currently up to `4022_gz_crazyflie`). See existing airframe files for the required format (motor layout, EKF2 sensor params, etc.).
9. `colcon build --symlink-install` and launch with `drone_model:=<new_drone>`.

---

## Dynamic Obstacle Awareness

The navigation system is aware of dynamic obstacles and incorporates their predicted motion into its exploration planning. This feature relies on a dedicated package for tracking and an EKF for motion prediction.

### **Obstacle Tracking (`icon_gz_plugins`)**

`ActorTrackerBearingPlugin`, in the `icon_gz_plugins` package, tracks dynamic actors within the Gazebo simulation. It publishes the following information:
- Position and velocity of dynamic obstacles in the world coordinate frame.
- Bearing of the dynamic obstacles relative to the drone's local coordinate frame.

### **Driving an Actor Manually (`move_person.py`)**

```sh
ros2 run icon_launch move_person.py
```

### **EKF Motion Prediction**

The system uses an Extended Kalman Filter (EKF) to predict the future trajectories of dynamic obstacles based on the tracking data. The prediction generates a series of future positions along with their corresponding covariance matrices, representing the uncertainty in the XY plane. This uncertainty grows as the prediction extends further into the future.

The prediction behavior is controlled by two ROS parameters:
- `map_ros/time_step`: The time interval between predicted points (e.g., `0.2` seconds).
- `map_ros/KFiterations`: The total number of prediction steps.

For example, with a `time_step` of 0.2s and `KFiterations` of 10, the system will predict the obstacle's path for the next 2 seconds.

### **Frontier Selection**

The predicted obstacle paths are integrated into the global frontier selection process. The planner evaluates the risk associated with each potential frontier and prioritizes viewpoints that are clear of predicted obstacle trajectories, leading to safer and more robust exploration in dynamic environments.

---

## Recording and Plotting a Run

`/pathfg/debug` carries the tracking error, governor progress, state, reference, thrust, body rates, and per-component compute times. It is recorded automatically — no need to run `ros2 bag record` by hand.

### Recording

Turn it on in `src/icon_launch/config/shared_params.yaml`, or override it for one run with `record_bag:=true|false` on the launch command line:

```yaml
record_bag:                         true
```

Recording starts when the flight does, not at launch, so the pre-flight wait stays out of the bag:

| Mode | Recording starts at |
| --- | --- |
| `hardware_crazyflie` | the **`icon_takeoff` service call** — the drone is grounded until then, so the climb and hover are captured as real controller performance |
| all other modes | the **2D Nav Goal** in RViz — the drone is already hovering by then, so the hover is excluded |

Each run writes its own folder, `~/.ros/bags/icon_<timestamp>/`. Timestamps come from Gazebo's `/clock` in simulation and the wall clock on hardware.

Stop the run with **Ctrl+C** and let it exit — `metadata.yaml` is only written on a clean shutdown. If the process is killed hard, recover the bag with `ros2 bag reindex <bag_dir>`.

### Plotting

```bash
ros2 run icon_launch plot_pathfg_debug.py
```

With no arguments this plots the **most recent** bag in `~/.ros/bags` (printing which one it picked) and writes `pathfg_gazebo_fig.pdf` and `.png` to the current directory. Three options change that, and they combine freely:

- **A specific bag** — pass the folder, not the `.db3` file, as the first argument. 
- **`--range START END`** — plots only a window of the flight, as fractions of the whole: `--range 0.1 0.4` covers 10% to 40%, Default is `0.0 1.0`, the whole run. The x-axis stays absolute flight time, so a window starts at its real elapsed time rather than at zero.
- **`--out`** — names the figure; both a `.pdf` and a `.png` are written.

```bash
# the 10%–40% window of an older run, written to a named file
ros2 run icon_launch plot_pathfg_debug.py ~/.ros/bags/icon_2026-07-11-22-27-25 --range 0.1 0.4 --out fig_gazebo.pdf
```

Constraint lines and drone mass are read from `config/x500_depth.yaml`; use `--config <yaml>` for a different drone, or `--help` for all options.

## Debug

- Pro tip: to attach a debugger to a ROS 2 node, add `prefix="gnome-terminal -- gdb --args"` to the `Node()` constructor in the launch file (for example `navigation_algorithms.launch`). Alternatively, use `prefix="gdbserver localhost:3000"` instead to attach to the node remotely, which is useful if you are using VSCode to debug.

- **ROS domain ID:** with multiple ROS 2 systems on one network, set `ROS_DOMAIN_ID` consistently across all terminals — nodes on different IDs can't see each other's topics.

- **Confirming topics are bridged:** use `ros2 topic list` / `ros2 topic hz <topic>` to check `ros_gz_bridge` is up and Gazebo data is flowing.

- **Gazebo window doesn't appear:** usually a prior Gazebo/PX4 session wasn't shut down cleanly. Kill leftovers: 
`pkill -9 -f "gz sim" ; pkill -9 -f "gz_bridge" ; pkill -9 -x gz ; pkill -9 -f "px4_sitl" ; pkill -9 -x px4 ; pkill -9 -f "make px4_sitl" ; pkill -9 -f parameter_bridge ; pkill -9 -f exploration_node ; pkill -9 -f controller_manager ; pkill -9 -f traj_server ; pkill -9 -f waypoint_generator ; pkill -9 -f px4_command_node ; pkill -9 -f px4_odom_node ; pkill -9 -f multiranger_scan ; pkill -9 -x rviz2 ; sleep 1 && echo "All clear"`

- **`libcasadi` not found at runtime:** it normally installs under `/usr/local`, not `/usr/lib`. Symlink it once: `sudo ln -s /usr/local/lib/libcasadi.so /usr/lib/libcasadi.so`.

- **`sim_crazyflie` won't connect** (cflib hangs on connect, or gz logs `Bind socket CfFirm failed`): a stale `gz`/`cf2` is still holding UDP ports 19850/19950. Run `bash src/icon_launch/scripts/sim_cleanup.sh` (kills the CrazySim processes + clears leaked shared memory), then relaunch.

- **CrazySim build fails with `Error 127` (`python: command not found`):** CrazySim's CMake calls bare `python`, which may not exist (only `python3`). Symlink it once: `ln -sf "$(which python3)" ~/.local/bin/python` (or `sudo apt install python-is-python3`).

- **`cf2` prints nothing / empty firmware log:** normal — the SITL firmware is silent on stdout, not a crash.

- **CRTP version warning on connect (Crazyflie SITL):** SITL reports CRTP v7, cflib wants v12 for the supervisor → cflib falls back to legacy arming. Harmless; arming and flight work.

- **Drone does not arm (PX4 / x500):** `px4_command_node` auto-arms automatically; if it fails (e.g. PX4 has not finished initializing), arm manually in the PX4 SITL terminal:
  ```sh
  commander mode offboard
  commander arm
  ```
