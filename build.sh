#!/bin/bash
# NOTE: THIS SCRIPT SHOULD BE INVOKED FROM THE ROOT DIRECTORY OF THIS PROJECT
# the reason why we run this outside of the Dockerfile is because after building PX4 SITL, the files aren't installed to a system directory like /usr/local but rather stays in the current directory, so it will get overwritten when we mount the project folder into the Docker container
# the same goes for QGroundControl
cd PX4-Autopilot
touch COLCON_IGNORE # otherwise colcon will think PX4-Autopilot should be compiled
make px4_sitl && echo -e "\e[1;32mPX4 successfully compiled\e[0m"
cd ..
wget https://github.com/mavlink/qgroundcontrol/releases/download/v5.0.6/QGroundControl-x86_64.AppImage
chmod +x QGroundControl-x86_64.AppImage
./QGroundControl-x86_64.AppImage --appimage-extract # Docker disables mounting FUSE filesystems by default
mv squashfs-root QGroundControl # rename
rm QGroundControl-x86_64.AppImage
docker build -t icon-image .