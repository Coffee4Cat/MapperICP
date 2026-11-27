#include "mappericp_core/MathUtils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>



namespace MathUtils {

    float getYawFromQuaterion(float qx, float qy, float qz, float qw) {
        return std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (std::pow(qy,2) + std::pow(qz,2)));
    }

    double calculateEuclideanDistance(const Eigen::Vector2d& point_1, const Eigen::Vector2d& point_2) {
        return std::sqrt(std::pow(point_1[0] - point_2[0], 2) + std::pow(point_1[1] - point_2[1], 2));
    }

    MathUtils::ResultClosestPoint FindClosestPoint(const Eigen::Vector2d& point, const std::vector<Eigen::Vector2d>& points) {
        double minimum_distance = std::numeric_limits<double>::infinity();
        Eigen::Vector2d closest_point;
        for(auto& p : points) {
            double current_distance = calculateEuclideanDistance(point, p);
            if (current_distance < minimum_distance) {
                minimum_distance = current_distance;
                closest_point = p;
            }
        }
        return MathUtils::ResultClosestPoint{closest_point, minimum_distance};
    }


}
