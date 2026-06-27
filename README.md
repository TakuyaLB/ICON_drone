# ICON
ICON is an autonomous drone navigation system built on ROS 2 Humble. 

Currently supported drone platforms:
- **X500 with depth camera + LiDAR** (`x500_depth`) — primary test platform
- **Crazyflie 2.1 with flow deck + multi-ranger** (`crazyflie`) — in development


## Prerequisites

Clone this repo into your ROS 2 workspace:
```sh
git clone --recurse-submodules --shallow-submodules https://github.com/ShuSerena/ICON.git
cd ICON
```
> **Note** *The `--shallow-submodules` flag is used to avoid downloading the full history of Git submodules.*

### Installation with Docker

1. Install [Docker Engine](https://docs.docker.com/engine/install).
2. Build the Docker image that contains all the dependencies with `./build.sh`. This may take 20–30 minutes depending on the speed of your computer.
3. Use `docker compose up -d` to start the container and attach to it with `docker compose attach icon`. The Dev Containers VSCode extension can also be used instead of the command line.

### Manual Installation

> **Note.** *The following installation instructions have only been test on an x86-64 Ubuntu 22 machine.*

1. Install **ROS 2 Humble**, **PX4 SITL**, **Gazebo Harmonic**, and the **Micro XRCE-DDS Agent** from [PX4's ROS 2 setup guide](https://docs.px4.io/main/en/ros2/user_guide#installation-setup). Instructions are compiled here:
    ```sh
    cd PX4-Autopilot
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

2. Install **QGroundControl** following the [QGroundControl Daily Build](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html#ubuntu) instructions. Download the AppImage and place it next to the `PX4-Autopilot/` folder:
    ```sh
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

4. [**IPOPT**](https://coin-or.github.io/Ipopt/INSTALL.html) and [**CasADi C++**](https://github.com/casadi/casadi/wiki/InstallationLinux) need to compiled from source:
    ```sh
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

6. *(Crazyflie hardware only)* Install **crazyswarm2** (provides the `crazyflie` package / `crazyflie_server`) following the [Crazyswarm2 installation guide](https://imrclab.github.io/crazyswarm2/installation.html). The simulation and PX4 modes do not need it.


## Building

2. Build using `colcon build`. The `--symlink-install` flag is recommended: it symlinks (rather than copies) non-compiled files — `config/*.yaml`, launch files, Python nodes — into `install/`, so edits to those take effect on the next launch without rebuilding (C++ changes still need a rebuild). Tuning the per-drone / shared YAMLs is much faster this way.
    ```sh
    colcon build --symlink-install
    ```
    If you previously built without it, do a clean switch once: `rm -rf build install log`.

3. Source the script `install/setup.bash`, or add this to your `.bashrc` so every new terminal sources it automatically:
    ```sh
    echo "source /path/to/ICON/install/setup.bash" >> ~/.bashrc
    ```

---

## Running

All launch entry points go through a single file. `drone_model` selects the per-drone config YAML; `mode` selects the infrastructure layer (simulation vs hardware).

```sh
# X500 with depth camera + LiDAR in Gazebo (default)
ros2 launch icon_launch bringup.launch.py

# Crazyflie in Gazebo
ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie

# X500 on real hardware
ros2 launch icon_launch bringup.launch.py mode:=hardware_px4

# Crazyflie on real hardware (cflib backend)
ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=hardware_crazyflie

# Rebuild and launch in one shot (convenient during development)
# With --symlink-install, YAML/launch edits don't need the rebuild — just relaunch.
clear && colcon build --symlink-install && ros2 launch icon_launch bringup.launch.py
```

`mode` values: `gz_sim` (default) | `hardware_px4` | `hardware_crazyflie`. The clock source is selected automatically from the mode — Gazebo's `/clock` in `gz_sim`, the wall clock on both hardware modes.

### What happens at launch (simulation)

The launch system does the following automatically, in order:

1. Kills any stale Gazebo process.
2. Opens a terminal running **PX4 SITL** (`make px4_sitl gz_<airframe>`).
3. Opens a terminal running **MicroXRCEAgent** (DDS bridge on UDP port 8888).
4. Opens **QGroundControl** if the AppImage is found next to `PX4-Autopilot/`.
5. After 21 s: starts **`ros_gz_bridge`** to relay Gazebo topics into ROS 2.
6. Starts **`px4_command_node`** — receives MPC thrust/omega commands and sends them to PX4 as attitude setpoints; also handles auto-arm and offboard mode switching.
7. Starts **`px4_odom_node`** — converts PX4 EKF2 vehicle odometry (`/fmu/out/vehicle_odometry`) to a standard ROS 2 `/odom` topic.
8. After 50 s: starts all **ICON algorithm nodes** (controller_manager, exploration_node, traj_server, waypoint_generator, RViz).

### What happens at launch (Crazyflie hardware)

`mode:=hardware_crazyflie` runs **no Gazebo, no PX4, no MicroXRCEAgent**. Instead it starts:

1. **`crazyflie_server`** — the crazyswarm2 cflib backend (external package). It connects to the radio and publishes `/<cf_name>/odom` (ENU) and `/<cf_name>/scan` (multi-ranger). The launch sets its **firmware** onboard controller per control mode: in **controller_manager mode** the firmware PID controller (`controller:1`) acts as the onboard inner loop tracking the body-rate setpoints (thrust, omega_x, omega_y, omega_z) from `controller_manager` using the `cmd_vel_legacy` interface; in **high-level mode** (`use_high_level_control: true`) the firmware Mellinger controller (`controller:2`) tracks a trajectory setpoint via the `FullState` interface — traj_server node sends position, velocity, acceleration, yaw and yaw-rate, leaving attitude flat (roll/pitch and their rates = 0), and Mellinger closes the loop. 
2. **`cflib_command_node`** — converts control output into crazyswarm2 setpoints. Behaviour depends on the control mode (see *Arming and takeoff* below).
3. **`cflib_odom_node`** — republishes `/<cf_name>/odom` → `/odom` for controller_manager, rotating the body-frame linear velocity into the world frame (position/orientation pass through unchanged).
4. params: `crazyflie_hw_crazyswarm2.yaml` sets the crazyswarm2 connection params (URI, radio channel, firmware params); `crazyflie.yaml` sets the drone's physical, per-drone, and hardware params (shared algorithm constants live in `shared_params.yaml`).

#### Arming and takeoff

**Both control modes use one explicit takeoff gate.** `cflib_command_node` holds on the ground and **streams nothing** (motors off) until you give the go. After launch, wait until the control command is being published (for controller_manager mode, `/ctrl_cmd/thrust_omega` once the map is ready, ~50 s), then trigger takeoff:

```sh
ros2 service call /crazyflie_real/icon_takeoff std_srvs/srv/Trigger
```

This arms the firmware and starts streaming our control command — the drone flies straight off it:
- **controller_manager mode (`use_high_level_control: false`)** → streams `cmd_vel_legacy` (thrust + body rates) to the firmware PID, climbing to `init_hover_pos_and_yaw`.
- **high-level mode (`use_high_level_control: true`)** → streams `FullState` (position, velocity, yaw, yaw-rate) from `traj_server` to the firmware Mellinger controller.

(Replace `crazyflie_real` with your `cf_name` if you changed it.)

### Triggering exploration

Once the drone is armed and hovering, click **2D Nav Goal** in RViz to send a target and start the exploration.

### If the drone does not arm

`px4_command_node` attempts auto-arm automatically. If it fails (e.g., PX4 has not finished initializing), arm manually in the PX4 SITL terminal:

```sh
commander mode offboard
commander arm
```

### Switching between high-level (trajectory) control and controller_manager low-level control

By default ICON uses its own controller_manager for thrust and angular rate commands. To let PX4/Mellinger execute high-level position commands from the exploration/trajectory stack directly (bypassing controller_manager), set in the drone YAML:

```yaml
use_high_level_control: true
```


---

## Configuration

Per-drone parameters live in `src/icon_launch/config/<drone_model>.yaml`.
Constants shared across all drones live in `src/icon_launch/config/shared_params.yaml`.

| File | Purpose |
|---|---|
| `config/x500_depth.yaml` | X500 physical params, map bounds, topics, sensor mode |
| `config/crazyflie.yaml` | Crazyflie physical params, map bounds, topics, sensor mode |
| `config/shared_params.yaml` | Constants shared by all drones (same for all drones — do not put drone-specific values here) |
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


### Odometry split (simulation)

Two odometry sources coexist in simulation and serve different roles:

| Topic | Source | Used by |
|---|---|---|
| `/model/<gz_model>/odometry` | Gazebo ground truth — yaw = 0 at spawn | map building, trajectory server |
| `/odom` | PX4 EKF2 via `px4_odom_node` | MPC controller loop |

PX4 EKF2 initializes heading from the simulated magnetic field, which is non-zero at the baylands world coordinates. Using EKF2 odometry for map building causes the initial map to be built at a rotated angle. The drone YAMLs set `odometry_topic` and `sensor_pose_topic` to the Gazebo ground-truth topic to avoid this. When the drone starts navigating, EKF2 odometry eventually converges and the map self-corrects, but starting from ground truth avoids the problem entirely.

For hardware, use a properly-fused odometry source (e.g., VIO or flow-fused EKF2) for both roles.

### Agent mass

The X500 has two configurations depending on payload:

```yaml
# agent_mass: 2.57921   # with depth camera only
agent_mass: 2.66        # with LiDAR
```

Uncomment the appropriate line and rebuild.


---

## Gazebo World and Drone Model Setup

### Changing the Gazebo world

The world is set in the drone YAML:

```yaml
gz_world: baylands
```

To use a custom world (e.g., `singleHouseWorld`):

1. Copy the `.sdf` world file into `PX4-Autopilot/Tools/simulation/gz/worlds/`.
2. Edit the URI paths inside the `.sdf` to point to your mesh files (`singleHouse.dae`) on disk (look for comments marking where to change the path).
3. If needed, adjust the model scale via the `<scale>` tag inside the world file.
4. Set `gz_world: singleHouseWorld` (without `.sdf`) in the drone YAML.

### Model, airframe, and world files (`env/`)

All Gazebo model and world files this project uses live under `env/`, grouped so each can be dropped into the matching PX4 location:

```
env/
├── crazyflie_model/
│   ├── crazyflie/                       # Gazebo model folder
│   │   ├── model.sdf
│   │   ├── model.config
│   │   └── meshes/collada_files/*.dae
│   └── 4022_gz_crazyflie                # PX4 airframe
├── x500_model/
│   ├── model_with_lidar_and_depth_camera/   # X500: LiDAR + depth camera
│   │   └── model.sdf
│   └── model_with_depth_camera/             # X500: depth camera only
│       └── model.sdf
└── world_model/
    └── baylands.sdf                         # Gazebo world
```

The drone model and world are selected in the drone YAML:

```yaml
gz_world: baylands        # world file name (without .sdf)
gz_airframe: x500_depth   # used as: make px4_sitl gz_<gz_airframe>
gz_model: x500_depth_0    # Gazebo model instance name
```

#### Where each file goes

Let `$PX4` be your `PX4-Autopilot` path.

| Source (in `env/`) | Destination |
|---|---|
| `world_model/baylands.sdf` | `$PX4/Tools/simulation/gz/worlds/baylands.sdf` |
| `x500_model/model_with_lidar_and_depth_camera/model.sdf` | `$PX4/Tools/simulation/gz/models/x500_depth/model.sdf` (LiDAR + depth) |
| `x500_model/model_with_depth_camera/model.sdf` | `$PX4/Tools/simulation/gz/models/x500_depth/model.sdf` (depth only) |
| `crazyflie_model/crazyflie/` (whole folder) | `$PX4/Tools/simulation/gz/models/crazyflie/` |
| `crazyflie_model/4022_gz_crazyflie` | `$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_crazyflie` |

The two X500 SDFs are alternative payload configs — copy whichever matches the `agent_mass` you set in the `x500_depth.yaml` file.

### Adding ground-truth odometry to a new Gazebo drone model

Add the following plugin to the drone's `.sdf` file to publish Gazebo ground-truth odometry (required for map building in simulation):

```xml
<plugin
    filename="gz-sim-odometry-publisher-system"
    name="gz::sim::systems::OdometryPublisher">
  <dimensions>3</dimensions>
  <odom_frame>odom</odom_frame>
  <robot_base_frame>base_link</robot_base_frame>
  <odom_publish_frequency>50</odom_publish_frequency>
</plugin>
```

Then add the resulting topic to `gz_bridge_topics` in the drone YAML:
```yaml
gz_bridge_topics:
  - "/model/<model_name>/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry"
```


---

## Key ROS 2 Topics

| Topic | Type | Description |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | converted from PX4 odometry (`/fmu/out/vehicle_odometry`) by `px4_odom_node` |
| `/odom_rotated` | `nav_msgs/Odometry` | `/odom` with quaternion `[0.5, -0.5, 0.5, -0.5]` applied to orientation |
| `/pose_rotated` | `geometry_msgs/PoseStamped` | PoseStamped subset of `/odom_rotated` — same rotated pose, no twist, for `sensor_pose_topic`. |
| `/model/x500_depth_0/odometry` | `nav_msgs/Odometry` | Gazebo ground-truth odometry — input to the map and trajectory server |
| `/depth_camera` | `sensor_msgs/Image` | depth camera from drone |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | depth camera converted to PointCloud2 format |
| `/lidar_points/points` | `sensor_msgs/PointCloud2` | X500 LiDAR point cloud |
| `/multiranger/points` | `sensor_msgs/PointCloud2` | Crazyflie multi-ranger point cloud |
| `/world/baylands/model/x500_depth_0/link/camera_link/sensor/IMX214/image` | `sensor_msgs/Image` | RGB image |
| `/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu` | `sensor_msgs/Imu` | IMU data |
| `/ctrl_cmd/thrust_omega` | `quadrotor_msgs/ThrustAndOmega` | MPC control output sent to `px4_command_node` |
| `/planning/next_pos_and_yaw` | `quadrotor_msgs/NextPosAndYaw` | exploration next-viewpoint target |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | Manual navigation goal set via RViz 2D Nav Goal |
| `/clock` | `rosgraph_msgs/Clock` | Simulation clock from Gazebo — used by `px4_odom_node` to stamp `/odom` headers with sim time |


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


## Debug

- **ROS domain ID:** If multiple ROS 2 systems are on the same network, make sure `ROS_DOMAIN_ID` is set consistently across all terminals. Nodes on different domain IDs will not see each other's topics.

- **Confirming topics are bridged:** After launch, use `ros2 topic list` and `ros2 topic hz <topic>` to confirm the `ros_gz_bridge` is running and data is flowing from Gazebo.

- **If Gazebo window doesn't show up:** It could be because the prior Gazebo/PX4 sessions are not properly shut down. Run the below commands in a terminal to shut down prior sessions: 
`pkill -9 -f "gz sim" ; pkill -9 -f "gz_bridge" ; pkill -9 -x gz ; pkill -9 -f "px4_sitl" ; pkill -9 -x px4 ; pkill -9 -f "make px4_sitl" ; pkill -9 -f parameter_bridge ; pkill -9 -f exploration_node ; pkill -9 -f controller_manager ; pkill -9 -f traj_server ; pkill -9 -f waypoint_generator ; pkill -9 -f px4_command_node ; pkill -9 -f px4_odom_node ; pkill -9 -f multiranger_scan ; pkill -9 -x rviz2 ; sleep 1 && echo "All clear"`

- **Manual arm needed (Crazyflie):** `px4_command_node` auto-arm currently does not work for the Crazyflie (no GPS; the optical-flow estimator can't validate a local position while stationary on the ground, so PX4 rejects the external arm command). The x500 auto-arms fine. For now, after launch, arm manually in the PX4 SITL terminal: 
  ```sh
  commander arm
  ```