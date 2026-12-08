#include "mappericp_core/ICP.hpp"


ICP::ICP(uint8_t max_iterations, double max_error, double distance_max, size_t pointcloud_capacity) : max_iterations(max_iterations), max_error(max_error), distance_max(distance_max) {
    P.reserve(pointcloud_capacity);
    Q.reserve(pointcloud_capacity);
}

void ICP::clearPointClouds(void) {
    P.clear();
    Q.clear();
}

void ICP::addPointP(const Eigen::Vector2d& point) {
    P.push_back(point);
}

void ICP::addPointQ(const Eigen::Vector2d& point) {
    Q.push_back(point);
}

ResultICP ICP::calculateTransform(const Eigen::Isometry2d& initial_result) {
    static constexpr double eps = 1e-6;
    double current_error = std::numeric_limits<double>::infinity();
    Eigen::Isometry2d result(initial_result);

    for(uint8_t i = 0; i < max_iterations; i++) {
        std::vector<Eigen::Vector2d> P_t(P.size());
        for(size_t i = 0; i < P_t.size(); i++)
            P_t.at(i) = result.rotation() * P.at(i) + result.translation();
        std::vector<Eigen::Matrix2d> pairs = {};
        for(auto& p_t : P_t) {
            MathUtils::ResultClosestPoint closest_point_result = MathUtils::FindClosestPoint(p_t, Q);
            if(closest_point_result.distance <= distance_max)
                pairs.push_back((Eigen::Matrix2d() << p_t, closest_point_result.point).finished());
        }

        if(pairs.size() < 3)
            return ResultICP{Eigen::Isometry2d::Identity(), std::numeric_limits<double>::infinity()}; // Need exception here later
        
        const Eigen::Vector2d v_zero = Eigen::Vector2d::Zero();
        Eigen::Vector2d p_mean = std::accumulate(pairs.begin(), pairs.end(), v_zero,
            [](const Eigen::Vector2d& acc, const Eigen::Matrix2d& m) {return acc + m.col(0);}) / static_cast<double>(pairs.size());
        Eigen::Vector2d q_mean = std::accumulate(pairs.begin(), pairs.end(), v_zero,
            [](const Eigen::Vector2d& acc, const Eigen::Matrix2d& m) {return acc + m.col(1);}) / static_cast<double>(pairs.size());
        
        Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
        for(size_t i = 0; i < pairs.size(); i++)
            H += (pairs[i].col(0) - p_mean) * (pairs[i].col(1) - q_mean).transpose();

        Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const Eigen::Matrix2d U = svd.matrixU();
        Eigen::Matrix2d V = svd.matrixV();
        Eigen::Matrix2d delta_R = V * U.transpose();
        if(delta_R.determinant() < 0) {
            V.col(1) *= -1;
            delta_R = V * U.transpose();
        }
        const Eigen::Vector2d delta_t = q_mean - delta_R * p_mean;

        result.linear() = delta_R * result.linear();
        result.translation() = delta_R * result.translation() + delta_t;

        double squared_sum = 0.0; // RMSE
        for(const auto& pair : pairs)
            squared_sum += (delta_R * pair.col(0) + delta_t - pair.col(1)).squaredNorm();
        const double error = std::sqrt(squared_sum / static_cast<double>(pairs.size()));

        const bool converged = std::abs(current_error - error) < eps;
        current_error = error;
        if(converged)
            break;
    }
    return ResultICP{result, current_error};

}
