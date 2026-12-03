#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/tiangong2pro_tf/install/setup.bash
[ -f ~/wifi_dds.xml ] && export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/wifi_dds.xml
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd ~/tiangong2pro_tf
exec /usr/bin/python3 pose_gui.py
