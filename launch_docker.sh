#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/docker-build"
mkdir -p "$BUILD_DIR/build" "$BUILD_DIR/install" "$BUILD_DIR/log"

xhost +local:
docker run -it  --rm \
    --name mapper-icp \
    --network host \
    --ipc=host \
    -e DISPLAY=$DISPLAY \
    --device /dev/dri \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v $SCRIPT_DIR/workspace:/root/ws/src \
    -v $BUILD_DIR/build:/root/ws/build \
    -v $BUILD_DIR/install:/root/ws/install \
    -v $BUILD_DIR/log:/root/ws/log \
    mapper-icp:latest bash