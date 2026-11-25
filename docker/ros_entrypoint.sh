#!/bin/bash
set -e

echo "| "
echo "| MapperICP dev container"
echo "| ROS2 Lyrical"
echo "| "

echo "source /opt/ros/lyrical/setup.bash" >> /root/.bashrc
echo "[ -f /root/ws/install/setup.bash ] && source /root/ws/install/setup.bash" >> /root/.bashrc

exec "$@"