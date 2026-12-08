# MapperICP
Mapping & Localization algorithm based on Iterative Closest Point for Robot with LiDAR 2D.
## About
This project is an algorithm for indor LiDAR robots. It maps environment with voxel occupancy grid and corrects odometry drift with Iterative Closest Point approach.

## CI status
| Package | ROS 2 Humble | ROS 2 Jazzy | ROS 2 Lyrical |
|---|---|---|---|
| `mappericp_core` | [![build_core_humble](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_humble.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_humble.yml) | [![build_core_jazzy](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_jazzy.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_jazzy.yml) | [![build_core_lyrical](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_lyrical.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/build_core_lyrical.yml) |
| full workspace | – | – | [![CI](https://github.com/Coffee4Cat/MapperICP/actions/workflows/basic.yml/badge.svg?branch=main)](https://github.com/Coffee4Cat/MapperICP/actions/workflows/basic.yml) |

## How to build
```bash
cd docker
docker build -t mapper-icp .
./launch_docker.bash
colcon build
```

## How to run tests
```bash
colcon test --packages-select mapper-icp --event-handlers console_direct+
```

## How to run example
```bash
ros2 launch mappericp_ros fullstack.launch.py 
```