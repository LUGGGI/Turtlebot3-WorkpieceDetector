#!/usr/bin/env bash

# Check if the script is run with sudo
if [ "$EUID" -ne 0 ]; then
  echo "Please run as root"
  exit 1
fi


# ## Install PiCamera2 ##
# Install libcamera
apt update && apt install -y \
    python3 python3-dev python3-pip git python3-jinja2 \
    libcamera-dev libepoxy-dev libjpeg-dev libtiff5-dev libpng-dev \
    libboost-dev \
    libgnutls28-dev openssl pybind11-dev liblttng-ust-dev \
    qtbase5-dev libqt5core5a libqt5gui5 libqt5widgets5 \
    cmake ninja-build \
    python3-yaml python3-ply
#     # libglib2.0-dev libgstreamer-plugins-base1.0-dev # Optional for gstreamer support

# Install meson via pip as the apt version is outdated
pip install --no-cache-dir meson
# might need to add ~/.local/bin to PATH if meson is not found
# PATH=$PATH:/home/$USER/.local/bin/

# Clone and build libcamera
git clone https://github.com/raspberrypi/libcamera.git
cd libcamera
# For gstreamer support, change -Dgstreamer=enabled
meson setup build --buildtype=release \
        -Dpipelines=rpi/vc4,rpi/pisp -Dipas=rpi/vc4,rpi/pisp \
        -Dv4l2=enabled -Dgstreamer=disabled -Dtest=false \
        -Dlc-compliance=disabled -Dcam=disabled -Dqcam=disabled \
        -Ddocumentation=disabled -Dpycamera=enabled
# Append the -j 1 flag to ninja commands to limit the build to a single process. 
ninja -C build -j 1 && ninja -C build install -j 1 

# # Install rpicam-apps
cd ~
apt update && apt install -y \
    libboost-program-options-dev libdrm-dev libexif-dev
git clone https://github.com/raspberrypi/rpicam-apps.git --branch v1.5.0
cd rpicam-apps
# For headless operation
meson setup build -Denable_libav=disabled -Denable_drm=enabled \
        -Denable_egl=disabled -Denable_qt=disabled \
        -Denable_opencv=disabled -Denable_tflite=disabled \
        -Denable_hailo=disabled
# For desktop operation
# RUN /bin/bash -c "meson setup build -Denable_libav=enabled -Denable_drm=enabled -Denable_egl=enabled -Denable_qt=enabled -Denable_opencv=disabled -Denable_tflite=disabled -Denable_hailo=disabled"
# Append the -j 1 flag to meson commands to limit the build to a single process.
meson compile -C build -j 1 && meson install -C build
ldconfig


apt install -y  libfmt-dev libdrm-dev libfmt-dev
# Install kmsxx
git clone https://github.com/tomba/kmsxx.git
cd kmsxx/
git submodule update --init
meson build -Dpykms=enabled
ninja -C build install

# First, ensure pip itself is up to date
pip install --upgrade pip setuptools wheel

# Force upgrade the specific libraries causing the conflict
pip install --upgrade packaging pyproject-metadata meson-python

apt install libcap-dev

pip install rpi-libcamera rpi-kms picamera2
