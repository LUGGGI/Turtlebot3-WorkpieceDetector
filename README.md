# WorkpieceDetector
A ROS2 Humble Action Server that uses the Picam and LIDAR on the TurtleBot3 to determine and return the coordinates of a workpiece.


## Install instructions

1. Clone this repository
2. Install docker
   1. `curl -sSL https://get.docker.com | sh`
   2. `sudo usermod -aG docker $USER`
   3. `sudo systemctl enable docker` 
   3. `sudo reboot now`
3. Build Container
   1. Go to root of WorkpieceDetector repository
   2. Build image `docker build -t workpiece_detector -f .devcontainer/Dockerfile .`
4. Run docker container `docker run -d --restart unless-stopped --net=host -v /run/udev/data:/run/udev/data:ro -v /dev/:/dev/ --device /dev --name workpiece_detector <image>`


## Get Log from running container

1. Get container name `docker ps` should be workpiece_detector
2. View logs `docker logs -f <container_name_or_id>`

## Stop 

1. Get container name `docker ps` should be workpiece_detector
2. Stop container `docker stop <container_name_or_id>`

This will also prevent the container from restarting on boot (because of --restart unless-stopped). Container has to be run again with above command. 

## Build command

To rebuild the packages inside the container. (Has to be run inside the container).

```cd ~/WorkpieceDetector/ros2_ws && colcon build --build-base /home/mf/ros2_ws/build --install-base /home/mf/ros2_ws/install --executor sequential```

## Development

To develop this use vscode with the “Remote Development” Extension.

### Object detection and Image publishing

```bash
ros2 run camera_detection camera_detection
```

view images

```bash
ros2 run rqt_image_view rqt_image_view --ros-args --remap _image_transport:=compressed
```
Image transport plugins must be installed `sudo apt install ros-humble-image-transport-plugins`

enable or disable raw image publishing

```bash
ros2 service call /image_raw_pub/control std_srvs/srv/SetBool "{data: true}"
ros2 service call /image_raw_pub/control std_srvs/srv/SetBool "{data: false}"
```