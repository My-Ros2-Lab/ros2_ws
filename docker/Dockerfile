# Base image: ROS 2 Humble on Ubuntu 22.04
FROM osrf/ros:humble-desktop

# Set non-interactive mode for apt
ENV DEBIAN_FRONTEND=noninteractive

# Install additional dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-rosdep \
    python3-colcon-common-extensions \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-turtlebot3-gazebo \
    ros-humble-vision-msgs \
    ros-humble-cv-bridge \
    python3-opencv \
    && rm -rf /var/lib/apt/lists/*

# Install Python dependencies
RUN pip3 install --no-cache-dir torch torchvision \
    --index-url https://download.pytorch.org/whl/cpu && \
    pip3 install --no-cache-dir ultralytics onnxruntime tflite-runtime \
    "numpy<2"

# Pin setuptools for ROS 2 Humble ament_python compatibility
RUN pip3 install --no-cache-dir "setuptools==58.2.0"

# Create workspace
WORKDIR /ros2_ws

# Copy source code (filtered by .dockerignore)
COPY src/ src/

# Install any missing ROS dependencies for your copied packages
RUN apt-get update && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -y -r && \
    rm -rf /var/lib/apt/lists/*

# Build only your target packages
RUN . /opt/ros/humble/setup.sh && \
    colcon build --symlink-install \
    --packages-select my_interfaces phase2_project my_robot_cpp my_robot_pkg

# Source ROS 2 and workspace on container start
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc

# Default command
CMD ["/bin/bash"]
