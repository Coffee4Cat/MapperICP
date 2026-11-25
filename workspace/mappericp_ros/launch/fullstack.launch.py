import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    tb3_sim_dir = get_package_share_directory("nav2_minimal_tb3_sim")
    mappericp_ros_dir = get_package_share_directory("mappericp_ros")

    # World is a xacro file - render it to a plain .sdf for Gazebo
    world_sdf = os.path.join(tempfile.gettempdir(), "mappericp_tb3_world.sdf")
    with open(world_sdf, "w") as f:
        f.write(xacro.process_file(
            os.path.join(tb3_sim_dir, "worlds", "tb3_sandbox.sdf.xacro"),
            mappings={"headless": "False"},
        ).toxml())

    with open(os.path.join(tb3_sim_dir, "urdf", "turtlebot3_waffle.urdf")) as f:
        robot_description = f.read()

    robot_sdf = xacro.process_file(
        os.path.join(tb3_sim_dir, "urdf", "gz_waffle.sdf.xacro"),
        mappings={"namespace": ""},
    ).toxml()

    # Gazebo must know where TB3 models (model:// and package://) are before it loads the world
    gz_resource_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.join(tb3_sim_dir, "models") + os.pathsep + os.path.dirname(tb3_sim_dir))

    gazebo = IncludeLaunchDescription(
        os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"),
        launch_arguments={"gz_args": f"-r {world_sdf}"}.items(),
    )

    spawn_tb3 = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", "turtlebot3_waffle", "-string", robot_sdf,
                   "-x", "-2.0", "-y", "-0.5", "-z", "0.01"],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{
            "config_file": os.path.join(
                get_package_share_directory("mappericp_ros"), "config", "gz_bridge.yaml"),
            "use_sim_time": True,
        }],
    )

    # MapperNode publishes in "map" frame - tie it to odom
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--frame-id", "map", "--child-frame-id", "odom"],
        parameters=[{"use_sim_time": True}],
    )

    mapper_node = Node(
        package="mappericp_ros",
        executable="mapper_node",
        name="mapper_node",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", f"{os.path.join(mappericp_ros_dir, "rviz", "basic.rviz")}"],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        gz_resource_path,
        gazebo,
        spawn_tb3,
        robot_state_publisher,
        gz_bridge,
        map_to_odom,
        mapper_node,
        rviz,
    ])
