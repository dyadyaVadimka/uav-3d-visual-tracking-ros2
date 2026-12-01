FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /ros2_ws

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-opencv \
    ros-humble-cv-bridge \
    ros-humble-vision-opencv \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir "numpy<2" ultralytics onnx onnxruntime lapx

COPY src/drone_interfaces /ros2_ws/src/drone_interfaces
COPY src/drone_perception /ros2_ws/src/drone_perception
COPY src/drone_control /ros2_ws/src/drone_control

RUN git clone --depth 1 https://github.com /ros2_ws/src/px4_msgs

RUN . /opt/ros/humble/setup.sh && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

CMD ["bash", "-c", "source /ros2_ws/install/setup.bash && ros2 launch drone_control tracking_mission.launch.py"]