FROM ejemyr/ros-humble-picamera2:latest
ARG USERNAME=USERNAME
ARG USER_UID=1000
ARG USER_GID=$USER_UID
ARG HOST_VIDEO_GID=44  # Matches host 'video' group GID

# Delete user if it exists in container (e.g Ubuntu Noble: ubuntu)
RUN if id -u $USER_UID ; then userdel `id -un $USER_UID` ; fi

# Create the user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    # Add the user to the video group to access camera devices
    && usermod -aG $(getent group $HOST_VIDEO_GID | cut -d: -f1) $USERNAME \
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

# Get dependencies for YOLO object detection
USER $USERNAME
RUN pip install cv_bridge
RUN pip install opencv-python-headless
RUN pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
RUN pip install polars
RUN pip install ncnn
RUN pip install ultralytics --no-deps
USER root

# Install project packages by temporarily copying the workspace and building to a separate install dir (/home/mf/ros2_ws/install)
COPY ./ros2_ws /tmp/ros2_ws
WORKDIR /tmp/ros2_ws
# # Install dependencies
# USER $USERNAME
# RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
#     && rosdep update --rosdistro=humble "
# USER root
# RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
#     && rosdep install -y --from-paths src --ignore-src"
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build --build-base /home/mf/ros2_ws/build --install-base /home/mf/ros2_ws/install --executor sequential"
RUN rm -rf /tmp/ros2_ws

# Source the workspace
COPY setup.bash /home/$USERNAME/setup.bash
RUN echo "source /home/$USERNAME/setup.bash" >> /home/$USERNAME/.bashrc


# Set default shell to bash
ENV SHELL /bin/bash
ENV USER=$USERNAME

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# [Optional] Set the default user. Omit if you want to keep the default as root.
WORKDIR /home/$USERNAME
USER $USERNAME

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "get_workpiece_position", "workpiece_detector_launch.py"]