#pragma once
#include "mappericp_core/MathUtils.hpp"



class ICP {
private:
    uint8_t max_iterations;
    double max_error;
public:

    ICP(uint8_t max_iterations, double max_error);

    Eigen::Isometry2d calculateTransform(Eigen::MatrixXd P, Eigen::MatrixXd Q);




};