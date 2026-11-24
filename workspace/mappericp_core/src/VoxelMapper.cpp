#include "mappericp_core/VoxelMapper.hpp"



VoxelMapper::VoxelMapper(const std::array<int, 2>& grid_shape, const float& resolution):
    voxel_map(grid_shape, resolution), robot_pose(Eigen::Isometry2d::Identity()) {}
VoxelMapper::VoxelMapper(const std::array<int, 2>& grid_shape, const float& resolution, const Eigen::Isometry2d& robot_pose) :
    voxel_map(grid_shape, resolution), robot_pose(robot_pose) {}

void VoxelMapper::setRobotPose(const float& x, const float& y, const float& yaw) {
    robot_pose.translation() << x, y;
    robot_pose.linear() << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
}

std::array<float, 2> VoxelMapper::castRobotPointToWorldPoint(const std::array<float, 2>& robot_point) {
    Eigen::Vector2d world_point = robot_pose * Eigen::Vector2d(robot_point[0], robot_point[1]);
    return {world_point[0], world_point[1]};
}

void VoxelMapper::placeRobotPointOnVoxelMap(VoxelMap& voxel_map, const std::array<float, 2>& point) {
    std::array<int, 2> casted_point = voxel_map.castWorldToGridCoordinates(point);
    Voxel& voxel = voxel_map.getElementByGridCoordinates(casted_point);
    voxel.status = VoxelValue::OCCUPIED_SPACE;
}

void VoxelMapper::placeRobotPointsOnVoxelMap(VoxelMap& voxel_map, const std::vector<std::array<float, 2>>& points) {
    for (const auto& point : points) {
        placeRobotPointOnVoxelMap(voxel_map, point);
    }
}