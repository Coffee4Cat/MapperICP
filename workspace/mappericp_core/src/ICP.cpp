#include "mappericp_core/ICP.hpp"


ICP::ICP(uint8_t max_iterations, double max_error, double distance_max) : max_iterations(max_iterations), max_error(max_error), distance_max(distance_max) {}

ResultICP ICP::calculateTransform(const std::vector<Eigen::Vector2d>& P, const std::vector<Eigen::Vector2d>& Q) {
    static double eps = 0.00001; // Temp
    Eigen::Isometry2d result;
    double current_error = std::numbers::infinity;

    for(uint8_t i = 0; i < max_iterations; i++) {
        Eigen::MatrixXd P_t = result.rotation() * P + result.translation();
        std::vector<Eigen::Matrix2d> pairs = {};
        for(auto& p_t : P_t) {
            MathUtils::ResultClosestPoint closest_point_result = MathUtils::FindClosestPoint(p_t, Q);
            if(closest_point_result.distance <= distance_max)
                pairs.push_back((Eigen::Matrix2d() << p_t, closest_point_result.point).finished());
        }

        if(pairs.size() < 3)
            return result; // Need exception here later
        
        const Eigen::Vector2d v_zero = Eigen::Vector2d::Zero();
        Eigen::Vector2d p_mean = std::accumulate(pairs.begin(), pairs.end(), v_zero,
            [](const Eigen::Vector2d& acc, const Eigen::Matrix2d& m) {return acc + m.col(0);}) / static_cast<double>(pairs.size());
        Eigen::Vector2d q_mean = std::accumulate(pairs.begin(), pairs.end(), v_zero,
            [](const Eigen::Vector2d& acc, const Eigen::Matrix2d& m) {return acc + m.col(1);}) / static_cast<double>(pairs.size());
        
        Eigen::Matrix3d H; //???


        MathUtils::ResultSVD result_svd = MathUtils::SingularValueDecomposition(H);
        Eigen::MatrixXd V = result_svd.Vt.transpose();
        auto delta_R = V * result_svd.U.transpose();
        if(delta_R.determinant() < 0) {
            V.col(2) *= -1;
            delta_R = V * result_svd.U.transpose();
        }
        auto delta_t = q_mean - delta_R * p_mean;

        result.rotation() = delta_R * result.rotation();
        result.translation() = delta_R * result.translation() + delta_t;

        double error = (1.0/pairs.size()); /// DALEJ
        if(std::abs(current_error - error) < eps) 
            break;
        current_error = error;
    }
    return ResultICP{result, current_error};

}
