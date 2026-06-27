#!/bin/bash
# NOTE: THIS SCRIPT SHOULD BE INVOKED FROM THE ROOT DIRECTORY OF THIS PROJECT
# if we ran these commands inside Dockerfile, they would get overriden when we bind mount this folder
touch PX4-Autopilot/COLCON_IGNORE # otherwise colcon will think PX4-Autopilot should be compiled
wget https://github.com/mavlink/qgroundcontrol/releases/download/v5.0.6/QGroundControl-x86_64.AppImage
chmod +x QGroundControl-x86_64.AppImage
docker build -t icon-image .