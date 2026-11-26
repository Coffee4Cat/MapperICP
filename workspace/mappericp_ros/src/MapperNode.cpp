#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include "mappericp_ros/MapperNode.hpp"
#include "mappericp_core/MathUtils.hpp"


namespace MapperICP {

    VoxelMapper MapperNode::createVoxelMapper() {
        return VoxelMapper({200, 200}, 0.05);
    }


    MapperNode::MapperNode(const rclcpp::NodeOptions& options) : rclcpp::Node("mapper_node", options), voxel_mapper(createVoxelMapper()) {
        const std::string frame_id = "map";
        const std::string pointcloud_topic = "/scan/points";
        const std::string odometry_topic = "/odom";
        const int publish_period_ms = 500;

        marker_array_exporter.setFrameId(frame_id);
        occupancy_grid_exporter.setFrameId(frame_id);

        odometry_subscriber = create_subscription<Odometry_t>(
            odometry_topic, rclcpp::SensorDataQoS(),
            [this](const Odometry_t::ConstSharedPtr msg) {
                last_odometry = *msg;
                has_odometry = true;
            });

        point_cloud_subscriber = create_subscription<PointCloud2_t>(
            pointcloud_topic, rclcpp::SensorDataQoS(),
            [this](const PointCloud2_t::ConstSharedPtr msg) {
                last_pointcloud = *msg;
                has_pointcloud = true;
                writeToVoxelMapper();
            });

        occupancy_grid_publisher = create_publisher<OccupancyGrid_t>("occupancy_grid", rclcpp::QoS(1).transient_local().reliable());
        marker_array_publisher = create_publisher<MarkerArray_t>("voxel_markers", 10);

        publish_timer = create_wall_timer(
            std::chrono::milliseconds(publish_period_ms),
            [this]() { 
                publishVisualization(); 
            });

        tf_buffer = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

        RCLCPP_INFO(get_logger(), "[MapperNode] Node Started");
    }


    void MapperNode::writeToVoxelMapper() {
        if (!has_pointcloud || !has_odometry) { return; }

        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tf_buffer->lookupTransform(
                "odom", last_pointcloud.header.frame_id,
                last_pointcloud.header.stamp,
                rclcpp::Duration::from_seconds(0.1));
        } catch (const tf2::TransformException& e) { return; }

        const auto& t = tf.transform.translation;
        const auto& q = tf.transform.rotation;
        voxel_mapper.setRobotPose(t.x, t.y, MathUtils::getYawFromQuaterion(q.x, q.y, q.z, q.w));

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(last_pointcloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(last_pointcloud, "y");

        VoxelMap& voxel_map = voxel_mapper.getVoxelMap();
        size_t out_of_map = 0;

        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
            const float x = *iter_x;
            const float y = *iter_y;
            if (!std::isfinite(x) || !std::isfinite(y))
                continue;

            const auto world_point = voxel_mapper.castRobotPointToWorldPoint({x, y});
            try {
                voxel_mapper.placeRobotPointOnVoxelMap(voxel_map, world_point);
            } catch (const std::out_of_range&) { ++out_of_map; }
        }

        has_pointcloud = false;

        if (out_of_map > 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%zu points fell outside the voxel map and were dropped", out_of_map);
        }
    }


    void MapperNode::publishVisualization() {
        const rclcpp::Time stamp = now();
        occupancy_grid_publisher->publish(occupancy_grid_exporter.exportVoxelMapper(voxel_mapper, stamp));
        marker_array_publisher->publish(marker_array_exporter.exportVoxelMapper(voxel_mapper, stamp));
    }

}


RCLCPP_COMPONENTS_REGISTER_NODE(MapperICP::MapperNode)
