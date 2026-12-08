# MapperICP
Mapping & Localization algorithm based on Iterative Closest Point for Robot with LiDAR 2D.
## About
This project is an algorithm for indoor LiDAR robots. It maps environment with voxel occupancy grid and corrects odometry drift with Iterative Closest Point approach.

## CI status
| Package | ROS 2 Humble | ROS 2 Jazzy | ROS 2 Lyrical |
|---|---|---|---|
| `mappericp_core` | [![build_core_humble](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_humble.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_humble.yml) | [![build_core_jazzy](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_jazzy.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_jazzy.yml) | [![build_core_lyrical](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_lyrical.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_lyrical.yml) |
| full workspace | – | – | [![CI](https://github.com/Coffee4Cat/MapperICP/actions/workflows/basic.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/basic.yml) |

## How it works
1. Every incoming LiDAR scan is matched against the previous one with point-to-point ICP (SVD-based), using wheel odometry as the initial guess.
2. The ICP result is accumulated into the robot pose and turned into a `map -> odom` correction of the odometry drift.
3. The scan is projected with the corrected pose into a voxel occupancy grid.

## Requirements
- Docker with X11 (recommended) - the image is based on `ros:lyrical`, or
- native ROS 2 Lyrical with Gazebo, `nav2_minimal_tb3_sim` and RViz.

`mappericp_core` alone also builds on ROS 2 Humble and Jazzy (see CI status above).

## How to build
```bash
cd docker
docker build -t mapper-icp .
cd ..
./launch_docker.sh
# inside the container:
colcon build
```

## How to run example
```bash
source install/setup.bash
ros2 launch mappericp_ros fullstack.launch.py
```

## Node interface (`mapper_node`)
| Type | Name | Message / frames |
|---|---|---|
| Subscribed | `/scan/points` | `sensor_msgs/PointCloud2` |
| Subscribed | `/odom` | `nav_msgs/Odometry` |
| Published | `/occupancy_grid` | `nav_msgs/OccupancyGrid` |
| Published | `/voxel_markers` | `visualization_msgs/MarkerArray` |
| TF published | `map -> odom` | odometry drift correction |
| TF required | `odom -> base_footprint -> <lidar frame>` | from odometry and `robot_state_publisher` |

## Tests
There are no unit tests yet. CI currently checks that the packages build.

## Known limitations
- Scan-to-scan ICP accumulates drift over time - there is no scan-to-map matching or loop closure yet.
- ICP and voxel map parameters are hardcoded in `MapperNode::createICP()` and `MapperNode::createVoxelMapper()`.

## Dependencies
| Dependency | License |
|---|---|
| ROS 2 (`rclcpp`, `rclcpp_components`, `tf2*`, message packages) | Apache 2.0 |
| [Eigen](https://eigen.tuxfamily.org) | MPL 2.0 |
| Gazebo, `ros_gz` | Apache 2.0 |
| `nav2_minimal_tb3_sim` (TurtleBot3 simulation) | Apache 2.0 |

## License
This project is licensed under the MIT License - see [LICENSE](LICENSE).
