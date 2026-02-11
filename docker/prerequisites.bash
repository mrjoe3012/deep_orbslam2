#!/bin/bash
set -e
set +x

# install required packages
apt update
apt install -y \
    build-essential wget pkg-config cmake \
    libgl1-mesa-dev libglew-dev libopencv-dev \
    libeigen3-dev patchelf python3 python3-numpy \
    libzmq3-dev libczmq-dev
wget -qO- https://astral.sh/uv/install.sh | sh
rm -rf /var/lib/apt/lists/*
