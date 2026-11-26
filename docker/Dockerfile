FROM ros:lyrical
SHELL ["/bin/bash", "-c"]

WORKDIR /root/ws

COPY --chmod=755 ros_entrypoint.sh /ros_entrypoint.sh

RUN apt update && apt install -y \
    ros-lyrical-navigation2 \
    ros-lyrical-nav2-bringup \
    ros-lyrical-rviz2 \
    ros-lyrical-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*

CMD [ "/ros_entrypoint.bash" ]

