#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <tf2_eigen/tf2_eigen.hpp>
#include "mappericp_ros/MapperNode.hpp"
#include "mappericp_core/MathUtils.hpp"


namespace MapperICP {

    Eigen::Isometry2d odomToIsometry2d(const nav_msgs::msg::Odometry& odom) {
        auto p = odom.pose.pose.position;
        auto q = odom.pose.pose.orientation;
        double yaw = MathUtils::getYawFromQuaterion(q.x, q.y, q.z, q.w);
        Eigen::Isometry2d isometry = Eigen::Isometry2d::Identity();
        isometry.translate(Eigen::Vector2d(p.x, p.y));
        isometry.rotate(Eigen::Rotation2D(yaw));
        return isometry;
    }

    VoxelMapper MapperNode::createVoxelMapper() {
        return VoxelMapper({200, 200}, 0.05);
    }
    ICP MapperNode::createICP() {
        return ICP(20, 1.0, 5.0, 360);
    }


    MapperNode::MapperNode(const rclcpp::NodeOptions& options) : rclcpp::Node("mapper_node", options), voxel_mapper(createVoxelMapper()), odometry_corrector(createICP()) {
        const std::string frame_id = "map";
        const std::string pointcloud_topic = "/scan/points";
        const std::string odometry_topic = "/odom";
        const int publish_period_ms = 500;


        marker_array_exporter.setFrameId(frame_id);
        occupancy_grid_exporter.setFrameId(frame_id);

        odometry_subscriber = create_subscription<Odometry_t>(
            odometry_topic, rclcpp::SensorDataQoS(),
            [this](const Odometry_t::ConstSharedPtr msg) {
                static bool memory_odom_initialized = false;
                if (!memory_odom_initialized) {
                    memory_odom_initialized = true;
                    memory_odometry = *msg;
                }
                last_odometry = *msg;
                has_odometry = true;
            });

        point_cloud_subscriber = create_subscription<PointCloud2_t>(
            pointcloud_topic, rclcpp::SensorDataQoS(),
            [this](const PointCloud2_t::ConstSharedPtr msg) {
                static bool memory_pc_initialized = false;
                if (!memory_pc_initialized) {
                    memory_pc_initialized = true;
                    memory_pointcloud = *msg;
                }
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

    Eigen::Isometry2d MapperNode::correctOdometry() {
        static Eigen::Isometry2d initial_result = Eigen::Isometry2d::Identity();
        static Eigen::Isometry2d correction = Eigen::Isometry2d::Identity();

        sensor_msgs::PointCloud2ConstIterator<float> iter_x_last(last_pointcloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y_last(last_pointcloud, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_x_mem(memory_pointcloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y_mem(memory_pointcloud, "y");
        
        odometry_corrector.clearPointClouds();
        for (; iter_x_last != iter_x_last.end(); ++iter_x_last, ++iter_y_last, ++iter_x_mem, ++iter_y_mem) {
            const float x_last = *iter_x_last;
            const float y_last = *iter_y_last;
            const float x_mem = *iter_x_mem;
            const float y_mem = *iter_y_mem;
            if (!std::isfinite(x_last) || !std::isfinite(y_last) || !std::isfinite(x_mem) || !std::isfinite(y_mem))
                continue;
            odometry_corrector.addPointP(Eigen::Vector2d(x_last, y_last));
            odometry_corrector.addPointQ(Eigen::Vector2d(x_mem, y_mem));
        }

        Eigen::Isometry2d last_isometry = odomToIsometry2d(last_odometry);
        Eigen::Isometry2d memory_isometry = odomToIsometry2d(memory_odometry);

        Eigen::Vector2d result_t = last_isometry.translation() - memory_isometry.translation();
        double result_angle = Eigen::Rotation2Dd(last_isometry.rotation()).angle() - Eigen::Rotation2Dd(memory_isometry.rotation()).angle(); 
        initial_result.setIdentity();
        initial_result.translate(result_t);
        initial_result.rotate(Eigen::Rotation2D(result_angle));

        ResultICP result_icp = odometry_corrector.calculateTransform(initial_result);
        correction.setIdentity();
        correction.translate(result_icp.transform.translation() - initial_result.translation());
        correction.rotate(Eigen::Rotation2D(Eigen::Rotation2Dd(result_icp.transform.rotation()).angle() - Eigen::Rotation2Dd(initial_result.rotation()).angle()));
        
        return correction;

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

        // correctOdometry();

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
