#pragma once
#include "mappericp_core/Grid.hpp"
#include <vector>
#include <array>


namespace VoxelValue {    
    constexpr unsigned char FREE_SPACE = 0;
    constexpr unsigned char OCCUPIED_SPACE = 255;
};

struct Voxel {
    unsigned char status = VoxelValue::FREE_SPACE;
    // std::array<int, 2> coordinates; maybe later???
};

class VoxelMap {
private:
    Grid<Voxel> voxel_grid;
    std::array<int, 2> grid_shape;

    std::array<float, 2> map_origin;
    float resolution;


public:
    VoxelMap(const std::array<int, 2>& grid_shape, const float& resolution);
    Voxel& getElementByGridCoordinates(const std::array<int, 2>& coordinates);
    std::array<int, 2> castWorldToGridCoordinates(const std::array<float, 2>& world_coordinates);
    std::array<float, 2> castGridToWorldCoordinates(const std::array<int, 2>& grid_coordinates);

};

void placePointOnVoxelMap(VoxelMap& voxel_map, std::array<float, 2> point);