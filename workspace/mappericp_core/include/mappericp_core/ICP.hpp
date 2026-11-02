#pragma once
#include <numeric>
#include "mappericp_core/MathUtils.hpp"

struct ResultICP {
    Eigen::Isometry2d transform;
    double error;
};



class ICP {
private:
    uint8_t max_iterations;
    double max_error;
    double distance_max;
public:

    ICP(uint8_t max_iterations, double max_error, double distance_max);

    ResultICP calculateTransform(Eigen::MatrixXd P, Eigen::MatrixXd Q);




};