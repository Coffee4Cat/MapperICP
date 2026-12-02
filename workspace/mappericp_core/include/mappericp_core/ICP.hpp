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
    std::vector<Eigen::Vector2d> P;
    std::vector<Eigen::Vector2d> Q;

public:    
    ICP(uint8_t max_iterations, double max_error, double distance_max, size_t pointcloud_capacity);
    void clearPointClouds(void);
    void addPointP(const Eigen::Vector2d& point);
    void addPointQ(const Eigen::Vector2d& point);
    ResultICP calculateTransform(const Eigen::Isometry2d& initial_result);
};