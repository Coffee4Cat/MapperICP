#include <mutex>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <tf2_eigen/tf2_eigen.hpp>
#include "mappericp_ros/MapperNode.hpp"
#include "mappericp_core/MathUtils.hpp"


namespace MapperICP {

    void writeTfToOdometry(const geometry_msgs::msg::TransformStamped& tf, Odometry_t& odometry) {
        odometry.header = tf.header;
        odometry.child_frame_id = tf.child_frame_id;
        tf2::Vector3 translation;
        tf2::fromMsg(tf.transform.translation, translation);
        tf2::toMsg(translation, odometry.pose.pose.position);
        odometry.pose.pose.orientation = tf.transform.rotation;
    }



    Eigen::Isometry2d odomToIsometry2d(const nav_msgs::msg::Odometry& odom) {
        auto p = odom.pose.pose.position;
        auto q = odom.pose.pose.orientation;
        double yaw = MathUtils::getYawFromQuaterion(q.x, q.y, q.z, q.w);
        Eigen::Isometry2d isometry = Eigen::Isometry2d::Identity();
        isometry.translate(Eigen::Vector2d(p.x, p.y));
        isometry.rotate(Eigen::Rotation2D(yaw));
        return isometry;
    }

    Eigen::Isometry2d transformToIsometry2d(const geometry_msgs::msg::Transform& transform) {
        const auto& t = transform.translation;
        const auto& q = transform.rotation;
        Eigen::Isometry2d isometry = Eigen::Isometry2d::Identity();
        isometry.translate(Eigen::Vector2d(t.x, t.y));
        isometry.rotate(Eigen::Rotation2Dd(MathUtils::getYawFromQuaterion(q.x, q.y, q.z, q.w)));
        return isometry;
    }

    VoxelMapper MapperNode::createVoxelMapper() {
        return VoxelMapper({200, 200}, 0.05);
    }
    ICP MapperNode::createICP() {
        return ICP(30, 0.1, 0.25, 360);
    }


    MapperNode::MapperNode(const rclcpp::NodeOptions& options) : rclcpp::Node("mapper_node", options), voxel_mapper(createVoxelMapper()), odometry_corrector(createICP()) {
        const std::string frame_id = "map";
        const std::string pointcloud_topic = "/scan/points";
        const std::string odometry_topic = "/odom";
        constexpr int publish_visualization_period_ms = 500;
        constexpr int publish_tf_period_ms = 50;


        marker_array_exporter.setFrameId(frame_id);
        occupancy_grid_exporter.setFrameId(frame_id);

        odometry_subscriber = create_subscription<Odometry_t>(
            odometry_topic, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](const Odometry_t::ConstSharedPtr msg) {
                if (!memory_odometry) { memory_odometry = *msg; }
            });

        point_cloud_subscriber = create_subscription<PointCloud2_t>(
            pointcloud_topic, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](const PointCloud2_t::ConstSharedPtr msg) {
                if (!memory_pointcloud) { memory_pointcloud = *msg; }
                last_pointcloud = *msg;
                writeToVoxelMapper();
            });

        tf_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        occupancy_grid_publisher = create_publisher<OccupancyGrid_t>("occupancy_grid", rclcpp::QoS(1).transient_local().reliable());
        marker_array_publisher = create_publisher<MarkerArray_t>("voxel_markers", 10);
        marker_publisher = create_publisher<Marker_t>("position_markers", 10);

        map_odom.header.frame_id = "map";
        map_odom.child_frame_id = "odom";
        map_odom.transform.rotation.w = 1.0;

        publish_visualization_timer = create_wall_timer(
            std::chrono::milliseconds(publish_visualization_period_ms),
            [this]() { 
                publishVisualization(); 
        });
        publish_tf_timer = create_wall_timer(
            std::chrono::milliseconds(publish_tf_period_ms),
            [this]() { 
                std::lock_guard<std::mutex> lock(tf_broadcast_mutex);
                map_odom.header.stamp = this->now();
                tf_broadcaster->sendTransform(map_odom);
        }, tf_group);
        

        tf_buffer = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        RCLCPP_INFO(get_logger(), "[MapperNode] Node Started");
    }

    Eigen::Isometry2d MapperNode::correctOdometry() {
        static Eigen::Isometry2d initial_result = Eigen::Isometry2d::Identity();
        static Eigen::Isometry2d correction = Eigen::Isometry2d::Identity();

        sensor_msgs::PointCloud2ConstIterator<float> iter_x_last(last_pointcloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y_last(last_pointcloud, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_x_mem(*memory_pointcloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y_mem(*memory_pointcloud, "y");
        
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

        Eigen::Isometry2d last_odom_isometry = odomToIsometry2d(last_odometry);
        Eigen::Isometry2d memory_odom_isometry = odomToIsometry2d(*memory_odometry);

        const Eigen::Isometry2d& base_lidar = *base_lidar_transform;
        initial_result = memory_odom_isometry.inverse() * last_odom_isometry;
        const Eigen::Isometry2d initial_result_lidar = base_lidar.inverse() * initial_result * base_lidar;
        ResultICP result_icp = odometry_corrector.calculateTransform(initial_result_lidar);

        if(std::isfinite(result_icp.error)) {
            const Eigen::Isometry2d icp_delta_base = base_lidar * result_icp.transform * base_lidar.inverse();
            absolute_robot_pose = absolute_robot_pose * icp_delta_base;
        } else {
            absolute_robot_pose = absolute_robot_pose * initial_result;
        }
        correction = absolute_robot_pose * last_odom_isometry.inverse();

        *memory_pointcloud = last_pointcloud;
        *memory_odometry = last_odometry;
        
        return correction;
    }

    void MapperNode::writeToVoxelMapper() {
        geometry_msgs::msg::TransformStamped tf;
        geometry_msgs::msg::TransformStamped tf_odom_base;
        try {
            tf = tf_buffer->lookupTransform(
                "odom", last_pointcloud.header.frame_id,
                last_pointcloud.header.stamp,
                rclcpp::Duration::from_seconds(0.1));
            tf_odom_base = tf_buffer->lookupTransform(
                "odom", (*memory_odometry).child_frame_id.c_str(),
                last_pointcloud.header.stamp,
                rclcpp::Duration::from_seconds(0.1));
        } catch (const tf2::TransformException& e) { return; }

        writeTfToOdometry(tf_odom_base, last_odometry);

        if (!base_lidar_transform) {
            try {
                const auto base_lidar_tf = tf_buffer->lookupTransform(
                    last_odometry.child_frame_id, last_pointcloud.header.frame_id,
                    tf2::TimePointZero);
                base_lidar_transform = transformToIsometry2d(base_lidar_tf.transform);
            } catch (const tf2::TransformException& e) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No %s -> %s transform yet: %s",
                    last_odometry.child_frame_id.c_str(), last_pointcloud.header.frame_id.c_str(), e.what());
                return;
            }
        }



        Eigen::Isometry2d correction = correctOdometry();
        setCorrection(correction);        
        
        const Eigen::Isometry2d odom_lidar = transformToIsometry2d(tf.transform);
        const Eigen::Isometry2d map_lidar = correction * odom_lidar;
        const double map_lidar_yaw = Eigen::Rotation2Dd(map_lidar.linear()).angle();

        voxel_mapper.setRobotPose(map_lidar.translation().x(), map_lidar.translation().y(), map_lidar_yaw);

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


    void MapperNode::setCorrection(const Eigen::Isometry2d& correction) {
        std::lock_guard<std::mutex> lock(tf_broadcast_mutex);
        map_odom.header.stamp = last_pointcloud.header.stamp;
        map_odom.header.frame_id = "map";
        map_odom.child_frame_id = "odom";

        map_odom.transform.translation.x = correction.translation().x();
        map_odom.transform.translation.y = correction.translation().y();
        map_odom.transform.translation.z = 0.0;

        const double yaw = Eigen::Rotation2Dd(correction.linear()).angle();
        map_odom.transform.rotation.x = 0.0;
        map_odom.transform.rotation.y = 0.0;
        map_odom.transform.rotation.z = std::sin(yaw / 2.0);
        map_odom.transform.rotation.w = std::cos(yaw / 2.0);
    }

    void MapperNode::publishVisualization() {
        const rclcpp::Time stamp = now();
        occupancy_grid_publisher->publish(occupancy_grid_exporter.exportVoxelMapper(voxel_mapper, stamp));
        marker_array_publisher->publish(marker_array_exporter.exportVoxelMapper(voxel_mapper, stamp));
        

    }

}


RCLCPP_COMPONENTS_REGISTER_NODE(MapperICP::MapperNode)
