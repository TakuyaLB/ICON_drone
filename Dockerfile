FROM ros:humble AS icon-stage-1

# this is only used to do setup
# later we will use a bind mount instead
WORKDIR /icon
COPY ./src ./src
COPY ./PX4-Autopilot/Tools/setup ./PX4-Autopilot/Tools/setup

# packages that can be installed with rosdep
RUN \
  apt update && \
  rosdep update && \
  rosdep install --from-paths src --ignore-src -y

# PX4 and Micro XRCE-DDS (takes a long time to compile)
WORKDIR /icon/PX4-Autopilot
# ubuntu.sh uses dmidecode, but it in turn uses /dev/mem (doesn't exist in Docker)
RUN \
  apt install --no-install-recommends -y dmidecode && \
  rm /usr/sbin/dmidecode && \
  ln -s $(which true) /usr/sbin/dmidecode && \
  export RUNS_IN_DOCKER=true && \
  ./Tools/setup/ubuntu.sh --no-nuttx && \
  git clone --depth 1 -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /Micro-XRCE-DDS-Agent && \
  mkdir -p /Micro-XRCE-DDS-Agent/build
WORKDIR /Micro-XRCE-DDS-Agent/build
RUN \
  cmake .. && make && \
  sudo make install && \
  sudo ldconfig /usr/local/lib/

# setup for QGroundControl
# note that QGroundControl does not allow execution as root, so a new user is created
RUN \
  useradd -m qgc && \
  usermod -aG dialout qgc && \
  apt remove --purge -y modemmanager && \
  apt install --no-install-recommends -y gstreamer1.0-plugins-bad gstreamer1.0-libav \
    gstreamer1.0-gl python3-gi python3-gst-1.0 libfuse2 libxcb-xinerama0 \
    libxkbcommon-x11-0 libxcb-cursor-dev

# IPOPT
RUN \
  git clone --depth 1 https://github.com/coin-or/Ipopt.git /ipopt && \
  mkdir -p /ipopt/build
WORKDIR /ipopt/build
RUN \
  ../configure && \
  make && make install

# CasADi
RUN \
  git clone --depth 1 https://github.com/casadi/casadi.git -b main /casadi && \
  mkdir -p /casadi/build
WORKDIR /casadi/build
RUN \
  cmake -DWITH_IPOPT=ON .. && \
  make && make install

# ROS-Gazebo packages, GNOME Terminal (dbus-launch is needed too), and FUSE
RUN apt install --no-install-recommends -y ros-humble-ros-gzharmonic gnome-terminal dbus-x11 fuse3

# cleanup (note that /icon is not needed as it's bind mounted)
WORKDIR /
RUN \
  rm -r ipopt casadi Micro-XRCE-DDS-Agent icon && \
  apt autoremove -y

# Docker uses so-called "layers" of files, which makes the image take up a lot of space
# here we are "flattening" those layers so that the disk usage is smaller
# we do this with by copying everything over: https://stackoverflow.com/a/22713551
FROM scratch AS icon-stage-2
COPY --from=icon-stage-1 / /

# Git denies repos that are owned by other users by default
RUN git config --global --add safe.directory '*'

# for the uXRCE-DDS client
EXPOSE 8888/udp
# https://github.com/PX4/PX4-Autopilot/blob/main/Tools/setup/Dockerfile
# https://docs.px4.io/main/en/test_and_ci/docker#px4_containers
EXPOSE 14556/udp
EXPOSE 14557/udp
EXPOSE 14570/udp

# flattening the image wipes out some variables, so here they are
# this runs an interactive shell
ENTRYPOINT [ "/ros_entrypoint.sh" ]
CMD [ "bash" ]