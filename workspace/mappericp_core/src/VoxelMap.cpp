#include "mappericp_core/VoxelMap.hpp"


VoxelMap::VoxelMap(const std::array<int, 2>& grid_shape, const float& resolution) : grid_shape(grid_shape), resolution(resolution), voxel_grid(grid_shape), map_origin({0.0f, 0.0f})
{}



Voxel& VoxelMap::getElementByGridCoordinates(const std::array<int, 2>& coordinates) {
    static int center_x = static_cast<int>(grid_shape[0] / 2);
    static int center_y = static_cast<int>(grid_shape[1] / 2);
    return this->voxel_grid.getElementByCoordinates({center_x - coordinates[0], center_y - coordinates[1]});
}
std::array<int, 2> VoxelMap::castWorldToGridCoordinates(const std::array<float, 2>& world_coordinates) {
    int x = static_cast<int>((world_coordinates[0] - map_origin[0]) / resolution);
    int y = static_cast<int>((world_coordinates[1] - map_origin[1]) / resolution);
    return std::array<int, 2>{x, y};
}
std::array<float, 2> VoxelMap::castGridToWorldCoordinates(const std::array<int, 2>& grid_coordinates) {
    float x = grid_coordinates[0] * resolution + map_origin[0];
    float y = grid_coordinates[1] * resolution + map_origin[1];
    return std::array<float, 2>{x, y};
}


void placePointOnVoxelMap(VoxelMap& voxel_map, std::array<float, 2> point) {
    std::array<int, 2> casted_point = voxel_map.castWorldToGridCoordinates(point);
    Voxel& voxel = voxel_map.getElementByGridCoordinates(casted_point);
    voxel.status = VoxelValue::OCCUPIED_SPACE;
}