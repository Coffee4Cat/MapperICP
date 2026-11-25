# MapperICP
Mapping algorithm for LiDAR 2D based on Iterative Closest Point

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