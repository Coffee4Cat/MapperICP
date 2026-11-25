#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <rclcpp/rclcpp.hpp>
#include "mappericp_core/VoxelMapper.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"


using Marker_t = visualization_msgs::msg::Marker;
using MarkerArray_t = visualization_msgs::msg::MarkerArray;
using OccupancyGrid_t = nav_msgs::msg::OccupancyGrid;
using ColorRGBA_t = std_msgs::msg::ColorRGBA;
using Point_t = geometry_msgs::msg::Point;


namespace ExportUtils {
    inline ColorRGBA_t makeColor(float r, float g, float b, float a = 1.0f) {
        ColorRGBA_t color;
        color.r = r;
        color.g = g;
        color.b = b;
        color.a = a;
        return color;
    }

    struct GridBounds {
        std::array<int, 2> min;
        std::array<int, 2> max;
    };

    inline GridBounds getGridBounds(const VoxelMap& voxel_map) {
        const auto& shape = voxel_map.getGridShape();
        const auto center = voxel_map.getGridCenter();
        return GridBounds{
            {center[0] - shape[0] + 1, center[1] - shape[1] + 1},
            {center[0], center[1]}
        };
    }
}


template<typename T>
class ExportStrategy {
protected:
    std::string frame_id = "map";
public:
    ExportStrategy() = default;
    ExportStrategy(std::string frame_id) : frame_id(std::move(frame_id)) {}
    virtual ~ExportStrategy() = default;

    void setFrameId(const std::string& new_frame_id) { frame_id = new_frame_id; }
    const std::string& getFrameId() const { return frame_id; }

    virtual T exportVoxelMapper(const VoxelMapper& voxel_mapper, const rclcpp::Time& time) = 0;
};


class ExportToMarkerArray : public ExportStrategy<MarkerArray_t> {
private:
    ColorRGBA_t color = ExportUtils::makeColor(0.9f, 0.3f, 0.4f, 1.0f);
    std::string marker_namespace = "voxel_map";
    int marker_id = 0;
    double voxel_height = 0.1;
    double z_offset = 0.05;

public:
    ExportToMarkerArray() = default;
    ExportToMarkerArray(std::string frame_id, const ColorRGBA_t& color, double voxel_height = 0.1)
        : ExportStrategy<MarkerArray_t>(std::move(frame_id)), color(color), voxel_height(voxel_height) {}

    void setColor(const ColorRGBA_t& new_color) { color = new_color; }
    void setNamespace(const std::string& ns) { marker_namespace = ns; }
    void setVoxelHeight(double height) { voxel_height = height; }
    void setZOffset(double offset) { z_offset = offset; }

    MarkerArray_t exportVoxelMapper(const VoxelMapper& voxel_mapper, const rclcpp::Time& time) override {
        const VoxelMap& voxel_map = voxel_mapper.getVoxelMap();
        const double resolution = voxel_map.getResolution();
        const auto bounds = ExportUtils::getGridBounds(voxel_map);

        Marker_t marker;
        marker.header.frame_id = frame_id;
        marker.header.stamp = time;
        marker.ns = marker_namespace;
        marker.id = marker_id;
        marker.type = Marker_t::CUBE_LIST;
        marker.action = Marker_t::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = resolution;
        marker.scale.y = resolution;
        marker.scale.z = voxel_height;
        marker.color = color;
        marker.frame_locked = false;

        for (int gx = bounds.min[0]; gx <= bounds.max[0]; ++gx) {
            for (int gy = bounds.min[1]; gy <= bounds.max[1]; ++gy) {
                if (voxel_map.getElementByGridCoordinates({gx, gy}).status != VoxelValue::OCCUPIED_SPACE)
                    continue;

                const auto corner = voxel_map.castGridToWorldCoordinates({gx, gy});
                Point_t point;
                point.x = corner[0] + 0.5 * resolution;
                point.y = corner[1] + 0.5 * resolution;
                point.z = z_offset;
                marker.points.push_back(point);
            }
        }

        MarkerArray_t marker_array;
        marker_array.markers.push_back(std::move(marker));
        return marker_array;
    }
};





class ExportToOccupancyGrid : public ExportStrategy<OccupancyGrid_t> {
private:
    int8_t occupied_value = 100;
    int8_t free_value = 0;

public:
    ExportToOccupancyGrid() = default;
    ExportToOccupancyGrid(std::string frame_id) : ExportStrategy<OccupancyGrid_t>(std::move(frame_id)) {}


    OccupancyGrid_t exportVoxelMapper(const VoxelMapper& voxel_mapper, const rclcpp::Time& time) override {
        const VoxelMap& voxel_map = voxel_mapper.getVoxelMap();
        const auto& shape = voxel_map.getGridShape();
        const auto bounds = ExportUtils::getGridBounds(voxel_map);

        OccupancyGrid_t grid;
        grid.header.frame_id = frame_id;
        grid.header.stamp = time;

        grid.info.map_load_time = time;
        grid.info.resolution = voxel_map.getResolution();
        grid.info.width = static_cast<uint32_t>(shape[0]);
        grid.info.height = static_cast<uint32_t>(shape[1]);

        const auto origin = voxel_map.castGridToWorldCoordinates(bounds.min);
        grid.info.origin.position.x = origin[0];
        grid.info.origin.position.y = origin[1];
        grid.info.origin.position.z = 0.0;
        grid.info.origin.orientation.w = 1.0;

        grid.data.resize(static_cast<size_t>(shape[0]) * static_cast<size_t>(shape[1]), free_value);

        for (int gy = bounds.min[1]; gy <= bounds.max[1]; ++gy) {
            const size_t row = static_cast<size_t>(gy - bounds.min[1]);
            for (int gx = bounds.min[0]; gx <= bounds.max[0]; ++gx) {
                const size_t col = static_cast<size_t>(gx - bounds.min[0]);
                const Voxel& voxel = voxel_map.getElementByGridCoordinates({gx, gy});
                grid.data[row * grid.info.width + col] =
                    (voxel.status == VoxelValue::OCCUPIED_SPACE) ? occupied_value : free_value;
            }
        }

        return grid;
    }
};
