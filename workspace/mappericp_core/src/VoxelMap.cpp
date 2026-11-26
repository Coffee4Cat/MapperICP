#include <cmath>
#include "mappericp_core/VoxelMap.hpp"

VoxelMap::VoxelMap(const std::array<int, 2>& grid_shape, const float& resolution) : grid_shape(grid_shape), resolution(resolution), voxel_grid(grid_shape), map_origin({0.0f, 0.0f})
{}


// input: sampled_coordinates | output: grid element at sampled_coorinates
Voxel& VoxelMap::getElementByGridCoordinates(const std::array<int, 2>& coordinates) {
    const auto center = getGridCenter();
    return this->voxel_grid.getElementByCoordinates({center[0] - coordinates[0], center[1] - coordinates[1]});
}
const Voxel& VoxelMap::getElementByGridCoordinates(const std::array<int, 2>& coordinates) const {
    const auto center = getGridCenter();
    return this->voxel_grid.getElementByCoordinates({center[0] - coordinates[0], center[1] - coordinates[1]});
}
std::array<int, 2> VoxelMap::castWorldToGridCoordinates(const std::array<float, 2>& world_coordinates) const {
    int x = std::floor((world_coordinates[0] - map_origin[0]) / resolution);
    int y = std::floor((world_coordinates[1] - map_origin[1]) / resolution);
    return std::array<int, 2>{x, y};
}
std::array<float, 2> VoxelMap::castGridToWorldCoordinates(const std::array<int, 2>& grid_coordinates) const {
    float x = grid_coordinates[0] * resolution + map_origin[0];
    float y = grid_coordinates[1] * resolution + map_origin[1];
    return std::array<float, 2>{x, y};
}
