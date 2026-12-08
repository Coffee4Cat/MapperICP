#pragma once
#include <memory>
#include <optional>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include "mappericp_ros/ExportStrategy.hpp"
#include "mappericp_core/ICP.hpp"
#include "mappericp_core/VoxelMapper.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "visualization_msgs/msg/marker.hpp"





namespace MapperICP {
    
    using MarkerArray_t = visualization_msgs::msg::MarkerArray;
    using OccupancyGrid_t = nav_msgs::msg::OccupancyGrid;
    using Point_t = geometry_msgs::msg::Point;
    using PointCloud2_t = sensor_msgs::msg::PointCloud2;
    using Odometry_t = nav_msgs::msg::Odometry;
    using TFMessage_t = tf2_msgs::msg::TFMessage;
    using Marker_t = visualization_msgs::msg::Marker;
    
    Eigen::Isometry2d odomToIsometry2d(const nav_msgs::msg::Odometry& odom);
    Eigen::Isometry2d transformToIsometry2d(const geometry_msgs::msg::Transform& transform);
    
    class MapperNode : public rclcpp::Node {
    private:
        rclcpp::CallbackGroup::SharedPtr tf_group;

        ExportToMarkerArray marker_array_exporter;
        ExportToOccupancyGrid occupancy_grid_exporter;
        VoxelMapper voxel_mapper;
        ICP odometry_corrector;
        Eigen::Isometry2d absolute_robot_pose = Eigen::Isometry2d::Identity();
        std::optional<Eigen::Isometry2d> base_lidar_transform;

        // this type of saving might be inefficient rn...
        PointCloud2_t last_pointcloud;
        std::optional<PointCloud2_t> memory_pointcloud;
        Odometry_t last_odometry;
        std::optional<Odometry_t> memory_odometry;
        bool has_pointcloud = false;
        bool has_odometry = false;

        rclcpp::Subscription<PointCloud2_t>::SharedPtr point_cloud_subscriber;
        rclcpp::Subscription<Odometry_t>::SharedPtr odometry_subscriber;

        rclcpp::Publisher<OccupancyGrid_t>::SharedPtr occupancy_grid_publisher;
        rclcpp::Publisher<MarkerArray_t>::SharedPtr marker_array_publisher;
        rclcpp::Publisher<Marker_t>::SharedPtr marker_publisher;

        geometry_msgs::msg::TransformStamped map_odom;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener;
        std::mutex tf_broadcast_mutex;
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;


        rclcpp::TimerBase::SharedPtr publish_visualization_timer;
        rclcpp::TimerBase::SharedPtr publish_tf_timer;

        static VoxelMapper createVoxelMapper();
        static ICP createICP();

    public:
        explicit MapperNode(const rclcpp::NodeOptions& options);

        void writeToVoxelMapper();
        Eigen::Isometry2d correctOdometry();
        void setCorrection(const Eigen::Isometry2d& correction);
        void publishVisualization();
    };
}
