FROM ejemyr/ros-humble-picamera2:latest
ARG USERNAME=USERNAME
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# Delete user if it exists in container (e.g Ubuntu Noble: ubuntu)
RUN if id -u $USER_UID ; then userdel `id -un $USER_UID` ; fi

# Create the user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    #
    # [Optional] Add sudo support. Omit if you don't need to install software after connecting.
    && apt update \
    && apt install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# Replace the ros repository with the official one
RUN rm /etc/apt/sources.list.d/ros2-latest.list
RUN apt install -y software-properties-common && add-apt-repository -y universe
RUN apt update && apt install curl -y \
    && export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') \
    && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb" \
    && dpkg -i /tmp/ros2-apt-source.deb

# Install deps  
RUN apt update && apt upgrade -y
RUN apt install -y python3-pip

# Set repository workspace
WORKDIR /home/mf/turtlebot3_ws/src

# Get BehaviorTree.ROS2 package
RUN /bin/bash -c "git clone -b humble https://github.com/BehaviorTree/BehaviorTree.ROS2.git \
    && rm -rf BehaviorTree.ROS2/btcpp_ros2_samples"

# Build dependency packages
WORKDIR /home/mf/turtlebot3_ws
RUN apt install -y ros-humble-behaviortree-cpp
USER $USERNAME
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && rosdep update --rosdistro=humble "
USER root
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && rosdep install -y --from-paths src --ignore-src \
    && colcon build --symlink-install"

# # Get dependencies for YOLO object detection
USER $USERNAME
RUN pip install cv_bridge
RUN pip install opencv-python-headless
RUN pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
RUN pip install ultralytics --no-deps
USER root

# Set default shell to bash
ENV SHELL /bin/bash
ENV USER=$USERNAME

# ********************************************************
# * Anything else you want to do like clean up goes here *
# ********************************************************

# [Optional] Set the default user. Omit if you want to keep the default as root.
USER $USERNAME
CMD ["/bin/bash"]