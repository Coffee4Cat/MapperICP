#pragma once
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "mappericp_core/VoxelMapper.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_msgs/msg/color_rgba.hpp"


using MarkerArray_t = visualization_msgs::msg::MarkerArray;
using OccupancyGrid_t = nav_msgs::msg::OccupancyGrid;
using ColorRGBA_t = std_msgs::msg::ColorRGBA;

template<typename T>
class ExportStrategy {
protected:
    std::string frame_id = "map";
public:
    virtual ~ExportStrategy() = default;
    virtual T exportVoxelMapper(const VoxelMapper& voxel_mapper, const rclcpp::Time& time) = 0;
};


class ExportToMarkerArray : public ExportStrategy<MarkerArray_t> {
private:
    ColorRGBA_t color = ColorRGBA_t{r = 0.9, g = 0.3, b = 0.4, a = 1.0};
    

public:
    ExportToMarkerArray() = default;
    MarkerArray_t exportVoxelMapper(const VoxelMapper& voxel_mapper, const rclcpp::Time& time) override {

    }
};












class ExportToOccupancyGrid : public ExportStrategy<OccupancyGrid_t> {
private:


public:
    ExportToOccupancyGrid() = default;
    OccupancyGrid_t exportVoxelMapper(const VoxelMapper& voxel_mapper, const rclcpp::Time& time) override {

    }

};