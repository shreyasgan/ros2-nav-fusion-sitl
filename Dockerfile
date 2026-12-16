FROM ros:jazzy-ros-base

WORKDIR /ws/src/ros2_nav_fusion_sitl
COPY . .

WORKDIR /ws
RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --cmake-args -DBUILD_ROS2_NODE=ON -DBUILD_TESTS=ON -DBUILD_BENCH=ON

CMD ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && ros2 run ros2_nav_fusion_sitl nav_fusion_node"]
