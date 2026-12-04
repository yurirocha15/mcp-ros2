#!/bin/bash
# Starts the demo: MoveIt's Panda arm in RViz, on a virtual display that a browser shows at
# http://localhost:6080/vnc.html.
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
export DISPLAY=:1
Xvfb :1 -screen 0 "${DEMO_SCREEN:-1280x800x24}" -nolisten tcp &
for _ in $(seq 50); do
  [ -e /tmp/.X11-unix/X1 ] && break
  sleep 0.1
done
openbox --config-file /demo/openbox.xml &
x11vnc -display :1 -localhost -forever -shared -nopw -quiet -rfbport 5900 &
websockify --web /usr/share/novnc 6080 localhost:5900 > /dev/null 2>&1 &
exec ros2 launch moveit_resources_panda_moveit_config demo.launch.py rviz_config:=/demo/panda.rviz
