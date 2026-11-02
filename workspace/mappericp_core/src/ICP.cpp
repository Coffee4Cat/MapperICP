#include "mappericp_core/ICP.hpp"


ICP::ICP(uint8_t max_iterations, double max_error) : max_iterations(max_iterations), max_error(max_error) {}

Eigen::Isometry2d ICP::calculateTransform(const std::vector<Eigen::Vector2d>& P, const std::vector<Eigen::Vector2d>& Q) {
    Eigen::Isometry2d result;
    double current_error = std::numbers::infinity;

    for(uint8_t i = 0; i < max_iterations; i++) {
        Eigen::MatrixXd P_t = result.rotation() * P + result.translation();
        std::vector<unsigned> pairs = {};
        





    }


}
