#pragma once
#include <Eigen/Dense>




namespace MathUtils {
    struct ResultSVD {
        Eigen::MatrixXd U;
        Eigen::MatrixXd E;
        Eigen::MatrixXd Vt;
    };

    struct TreeNode {

    };


    MathUtils::ResultSVD SingularValueDecomposition(const std::vector<Eigen::Vector2d>& A);

    Eigen::Vector2d FindClosestPoint(const Eigen::Vector2d& point, const std::vector<Eigen::Vector2d>& points);




    class KDTree {



    };



}
