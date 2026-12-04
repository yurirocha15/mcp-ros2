# A ROS 2 system to try mcp-ros2 on: MoveIt's Panda arm demo, with simulated hardware, shown in
# RViz in a web browser. Build it from the repository root:
#
#   docker build -f demo/Dockerfile -t mcp-ros2-demo .
#
# JOBS limits parallel compile jobs, so that the build fits in Docker's memory.
ARG DISTRO=lyrical
FROM ros:${DISTRO}-ros-base

ARG DISTRO
ARG JOBS=4
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${DISTRO}-moveit \
      ros-${DISTRO}-moveit-resources-panda-moveit-config \
      ros-${DISTRO}-ros2-controllers \
      libgl1-mesa-dri novnc openbox websockify x11vnc xvfb \
 && rm -rf /var/lib/apt/lists/*

COPY package.xml CMakeLists.txt /ws/src/mcp_ros2/
COPY src /ws/src/mcp_ros2/src
WORKDIR /ws
RUN apt-get update && rosdep update --rosdistro ${DISTRO} \
 && rosdep install --from-paths src --ignore-src -y --skip-keys mcp_cpp_sdk \
      -t buildtool -t build -t build_export -t exec \
 && rm -rf /var/lib/apt/lists/* \
 && . /opt/ros/${DISTRO}/setup.sh \
 && MAKEFLAGS=-j${JOBS} colcon build --event-handlers console_direct+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

COPY demo/start.sh demo/mcp-ros2 /usr/local/bin/
COPY demo/panda.rviz demo/openbox.xml /demo/
EXPOSE 6080
CMD ["start.sh"]
