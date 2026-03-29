# !/bin/bash

# # --- PARAMETERS ---
# # NOTE: if relative paths don't work, replace the below with absolute paths
# # the top-level folder of this project:
# export SETUP_PATH="../../install/setup.bash"
# # command to execute the QGroundContorl AppImage:
# export Q_GROUND_CONTROL_CMD="../../../QGroundControl-x86_64.AppImage"
# # the following parameter should be "MicroXRCEAgent" if built from source and
# # "micro-xrce-dds-agent" if installed from the snap package
# export MICRO_XRCE_DDS_AGENT_CMD="MicroXRCEAgent"
# # location of the PX4_Autopilot folder:
# export PX4_AUTOPILOT_DIR="../../../PX4-Autopilot"

# get various paths with respect to the path of the current file
export REAL_TIME_FACTOR=1.0 # 1.0 means to run in real-time
export SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export SETUP_PATH="$(realpath -m "$SCRIPT_DIR/../../install/setup.bash")"
export Q_GROUND_CONTROL_CMD="$(realpath -m "$SCRIPT_DIR/../../../QGroundControl-x86_64.AppImage")"
export PX4_AUTOPILOT_DIR="$(realpath -m "$SCRIPT_DIR/../../../PX4-Autopilot")"
export MICRO_XRCE_DDS_AGENT_CMD="${MICRO_XRCE_DDS_AGENT_CMD:-$(command -v micro-xrce-dds-agent || command -v MicroXRCEAgent || echo MicroXRCEAgent)}"

# terminal 0
source $SETUP_PATH
pkill -f gz # kill previous Gazebo process

# quoting from the manual page of gnome-terminal:
# Note that the COMMAND is not run via a shell: it is split into words and executed
# as a program. If shell syntax is required, use the form gnome-terminal -- sh -c '...'.

# terminal 1: PX4 software-in-the-loop
# to set a different sim environment, change PX4_GZ_WORLD=<environment>, currently set to baylands.
# drone model is set to gz_x500_depth, output are depth images and RGB images
gnome-terminal -- bash -c "source $SETUP_PATH && sleep 2 && cd $PX4_AUTOPILOT_DIR && PX4_GZ_WORLD=baylands PX4_SIM_SPEED_FACTOR=$REAL_TIME_FACTOR make px4_sitl gz_x500_depth && exit"

# terminal 2: MicroXRCEAgent
gnome-terminal -- bash -c "$MICRO_XRCE_DDS_AGENT_CMD udp4 -p 8888 && exit"

# terminal 3: QGroundControl
# quoting from https://docs.px4.io/main/en/ros2/offboard_control.html:
# Make sure that QGC is connected to PX4 before running the ROS 2 node.
# This is needed because, by default, you cannot arm a vehicle without a
# connection to ground station (QGC) or an established RC connection
# (this ensures there is always the option to regain manual control).
gnome-terminal -- bash -c "$Q_GROUND_CONTROL_CMD && exit"

# terminal 4: VINS-Fusion
# gnome-terminal -- bash -c "source $SETUP_PATH && ros2 run vins vins_node /home/serena/code/Drone_Nav/ICON/src/VINS-Fusion-ROS2/config/gazebo_x500/realsense_stereo_imu_config.yaml"

# terminal 4: ROS 2 parameter bridge
# quoting from the page for integrating ROS 2 with Gazebo Harmonic:
# The syntax is /TOPIC@ROS_MSG@GZ_MSG, such that TOPIC is the Gazebo internal topic,
# ROS_MSG is the ROS message type for this topic, and GZ_MSG is the Gazebo message type.
gnome-terminal -- bash -c "source $SETUP_PATH && sleep 21s && ros2 run ros_gz_bridge parameter_bridge \
/world/baylands/model/x500_depth_0/link/camera_link/sensor/IMX214/image@sensor_msgs/msg/Image@ignition.msgs.Image \
/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo \
/model/x500_depth_0/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry \
/depth_camera/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked \
/depth_camera@sensor_msgs/msg/Image@gz.msgs.Image \
/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
/lidar_points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU && exit"