# ICON
ICON is an autonomous drone navigation system built on ROS 2 Humble. 

Currently supported drone platforms:
- **X500 with depth camera + LiDAR** (`x500_depth`) — primary test platform
- **Crazyflie 2.1 with flow deck + multi-ranger** (`crazyflie`) — in development


## Prerequisites

1. Install **ROS 2 Humble**.

2. Install **PX4 SITL** and the **Micro XRCE-DDS Agent** following the steps in the [ROS 2 User Guide](https://docs.px4.io/main/en/ros2/user_guide.html).

3. Install **QGroundControl** following the [QGroundControl Daily Build](https://docs.px4.io/main/en/dev_setup/qgc_daily_build.html) instructions. Download the AppImage and place it next to the `PX4-Autopilot/` folder — the launch system will find and open it automatically.

4. Install the **Gazebo ↔ ROS 2 bridge**:
    ```sh
    sudo apt install ros-humble-ros-gzharmonic
    ```

---

## Build

1. Clone this repo into your ROS 2 workspace:
    ```sh
    git clone --recursive https://github.com/harryzhangzhx/drone_gazebo_Simulation_with_Vins_FUEL.git
    cd drone_gazebo_Simulation_with_Vins_FUEL
    ```

2. Install ROS dependencies:
    ```sh
    rosdep install -i --from-path src --rosdistro humble -y
    ```

3. Build:
    ```sh
    colcon build
    ```

4. Source the workspace. Add this to your `.bashrc` so every new terminal picks it up automatically:
    ```sh
    echo "source /path/to/ICON/install/setup.bash" >> ~/.bashrc
    ```

5. If `libcasadi` cannot be found at runtime, create a symbolic link into `/usr/lib` (it is normally installed under `/usr/local`):
    ```sh
    sudo ln -s /usr/local/lib/libcasadi.so /usr/lib/libcasadi.so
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

# Rebuild and launch in one shot (convenient during development)
clear && colcon build && ros2 launch icon_launch bringup.launch.py
```

### What happens at launch (simulation)

The launch system does the following automatically, in order:

1. Kills any stale Gazebo process.
2. Opens a terminal running **PX4 SITL** (`make px4_sitl gz_<airframe>`).
3. Opens a terminal running **MicroXRCEAgent** (DDS bridge on UDP port 8888).
4. Opens **QGroundControl** if the AppImage is found next to `PX4-Autopilot/`.
5. After 21 s: starts **`ros_gz_bridge`** to relay Gazebo topics into ROS 2.
6. Starts **`px4_command_node`** — receives MPC thrust/omega commands and sends them to PX4 as attitude setpoints; also handles auto-arm and offboard mode switching.
7. Starts **`px4_odom_node`** — converts PX4 EKF2 vehicle odometry (`/fmu/out/vehicle_odometry`) to a standard ROS 2 `/odom` topic.
8. After 50 s: starts all **ICON/FUEL algorithm nodes** (controller_manager, exploration_node, traj_server, waypoint_generator, RViz).

### Triggering exploration

Once the drone is armed and hovering, click **2D Nav Goal** in RViz to send a target and start the FUEL exploration algorithm.

### If the drone does not arm

`px4_command_node` attempts auto-arm automatically. If it fails (e.g., PX4 has not finished initializing), arm manually in the PX4 SITL terminal:

```sh
commander mode offboard
commander arm
```

### Switching between FUEL high-level control and MPC low-level control

By default ICON uses its own MPC controller for thrust and angular rate commands. To let PX4 execute high-level position commands from FUEL directly (bypassing the MPC), set in the drone YAML:

```yaml
use_FUEL_flag: true
```


---

## Configuration

Per-drone parameters live in `src/icon_launch/config/<drone_model>.yaml`.
FUEL algorithm constants shared across all drones live in `src/icon_launch/config/fuel_defaults.yaml`.

| File | Purpose |
|---|---|
| `config/x500_depth.yaml` | X500 physical params, map bounds, topics, sensor mode |
| `config/crazyflie.yaml` | Crazyflie physical params, map bounds, topics, sensor mode |
| `config/fuel_defaults.yaml` | FUEL algorithm constants (same for all drones — do not put drone-specific values here) |
| `config/ros2_fuel.rviz` | RViz layout |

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
| `/model/<gz_model>/odometry` | Gazebo ground truth — yaw = 0 at spawn | FUEL map building, trajectory server |
| `/odom` | PX4 EKF2 via `px4_odom_node` | MPC controller loop |

PX4 EKF2 initializes heading from the simulated magnetic field, which is non-zero at the baylands world coordinates. Using EKF2 odometry for FUEL causes the initial map to be built at a rotated angle. The drone YAMLs set `odometry_topic` and `sensor_pose_topic` to the Gazebo ground-truth topic to avoid this. When the drone starts navigating, EKF2 odometry eventually converges and the map self-corrects, but starting from ground truth avoids the problem entirely.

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

Add the following plugin to the drone's `.sdf` file to publish Gazebo ground-truth odometry (required for FUEL map building in simulation):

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
| `/pose_rotated` | `geometry_msgs/PoseStamped` | PoseStamped subset of `/odom_rotated` — same rotated pose, no twist, for `sensor_pose_topic` in FUEL. |
| `/model/x500_depth_0/odometry` | `nav_msgs/Odometry` | Gazebo ground-truth odometry — input to FUEL map and trajectory server |
| `/depth_camera` | `sensor_msgs/Image` | depth camera from drone |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | depth camera converted to PointCloud2 format |
| `/lidar_points/points` | `sensor_msgs/PointCloud2` | X500 LiDAR point cloud |
| `/multiranger/points` | `sensor_msgs/PointCloud2` | Crazyflie multi-ranger point cloud |
| `/world/baylands/model/x500_depth_0/link/camera_link/sensor/IMX214/image` | `sensor_msgs/Image` | RGB image |
| `/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu` | `sensor_msgs/Imu` | IMU data |
| `/ctrl_cmd/thrust_omega` | `quadrotor_msgs/ThrustAndOmega` | MPC control output sent to `px4_command_node` |
| `/planning/next_pos_and_yaw` | `quadrotor_msgs/NextPosAndYaw` | FUEL next viewpoint target |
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
9. `colcon build` and launch with `drone_model:=<new_drone>`.


## Debug

- **ROS domain ID:** If multiple ROS 2 systems are on the same network, make sure `ROS_DOMAIN_ID` is set consistently across all terminals. Nodes on different domain IDs will not see each other's topics.

- **Confirming topics are bridged:** After launch, use `ros2 topic list` and `ros2 topic hz <topic>` to confirm the `ros_gz_bridge` is running and data is flowing from Gazebo.
