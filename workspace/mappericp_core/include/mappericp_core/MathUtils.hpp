#pragma once
#include <Eigen/Dense>




namespace MathUtils {
    struct ResultSVD {
        Eigen::MatrixXd U;
        Eigen::MatrixXd E;
        Eigen::MatrixXd Vt;
    };
    struct ResultClosestPoint {
        Eigen::Vector2d point;
        double distance;
    };

    float getYawFromQuaterion(float qx, float qy, float qz, float qw);
    MathUtils::ResultSVD SingularValueDecomposition(const std::vector<Eigen::Vector2d>& A);
    double calculateEuclideanDistance(const Eigen::Vector2d& point_1, const Eigen::Vector2d& point_2);
    MathUtils::ResultClosestPoint FindClosestPoint(const Eigen::Vector2d& point, const std::vector<Eigen::Vector2d>& points);




}
