# some simple aliases
alias sb='source "$HOME"/.bashrc'

# source colon argcomplete for ROS2
source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash

source /opt/ros/humble/setup.bash
source "$HOME"/turtlebot3_ws/install/setup.bash
# source /usr/share/gazebo/setup.sh

export ROS_DOMAIN_ID=30 #TURTLEBOT3
export LDS_MODEL=LDS-02

# export TURTLEBOT3_MODEL=turtlebot3_manipulation
export TURTLEBOT3_MODEL=waffle_pi

# source custom workspace
source "$HOME"/WorkpieceDetector/ros2_ws/install/setup.bash
