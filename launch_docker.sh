#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"


docker run -it  --rm \
    --name mapper-icp \
    --network host \
    --ipc=host \
    -e DISPLAY=$DISPLAY \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v $SCRIPT_DIR/workspace:/root/ws/src \
    mapper-icp:latest bash