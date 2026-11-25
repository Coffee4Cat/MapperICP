#pragma once
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include "mappericp_ros/ExportStrategy.hpp"
#include "mappericp_core/VoxelMapper.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/odometry.hpp"


namespace MapperICP {

    using MarkerArray_t = visualization_msgs::msg::MarkerArray;
    using OccupancyGrid_t = nav_msgs::msg::OccupancyGrid;
    using Point_t = geometry_msgs::msg::Point;
    using PointCloud2_t = sensor_msgs::msg::PointCloud2;
    using Odometry_t = nav_msgs::msg::Odometry;


    class MapperNode : public rclcpp::Node {
    private:
        ExportToMarkerArray marker_array_exporter;
        ExportToOccupancyGrid occupancy_grid_exporter;
        VoxelMapper voxel_mapper;

        // this type of saving might be inefficient rn...
        PointCloud2_t last_pointcloud;
        Odometry_t last_odometry;
        bool has_pointcloud = false;
        bool has_odometry = false;

        rclcpp::Subscription<PointCloud2_t>::SharedPtr point_cloud_subscriber;
        rclcpp::Subscription<Odometry_t>::SharedPtr odometry_subscriber;

        rclcpp::Publisher<OccupancyGrid_t>::SharedPtr occupancy_grid_publisher;
        rclcpp::Publisher<MarkerArray_t>::SharedPtr marker_array_publisher;

        rclcpp::TimerBase::SharedPtr publish_timer;

        static VoxelMapper createVoxelMapper(rclcpp::Node& node);

    public:
        explicit MapperNode(const rclcpp::NodeOptions& options);

        void writeToVoxelMapper();
        void publishVisualization();
    };
}
