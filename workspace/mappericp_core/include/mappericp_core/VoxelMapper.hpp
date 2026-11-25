#pragma once
#include "mappericp_core/VoxelMap.hpp"
#include <Eigen/Dense>


class VoxelMapper {
private:
    VoxelMap voxel_map;
    Eigen::Isometry2d robot_pose;

public:
    VoxelMapper(const std::array<int, 2>& grid_shape, const float& resolution);
    VoxelMapper(const std::array<int, 2>& grid_shape, const float& resolution, const Eigen::Isometry2d& robot_pose);
    
    void setRobotPose(const float& x, const float& y, const float& yaw);
    std::array<float, 2> castRobotPointToWorldPoint(const std::array<float, 2>& point);
    void placeRobotPointOnVoxelMap(VoxelMap& voxel_map, const std::array<float, 2>& point);
    void placeRobotPointsOnVoxelMap(VoxelMap& voxel_map, const std::vector<std::array<float, 2>>& points);

    VoxelMap& getVoxelMap() { return voxel_map; }
    const VoxelMap& getVoxelMap() const { return voxel_map; }
    const Eigen::Isometry2d& getRobotPose() const { return robot_pose; }
};
