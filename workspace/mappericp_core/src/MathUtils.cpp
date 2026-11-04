#include "mappericp_core/MathUtils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>



namespace MathUtils {

    float getYawFromQuaterion(float qx, float qy, float qz, float qw) {
        return std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (std::pow(qy,2) + std::pow(qz,2)));
    }

    MathUtils::ResultSVD SingularValueDecomposition(const Eigen::MatrixXd& A) {
        MathUtils::ResultSVD result;
        
        const Eigen::Index m = A.rows();
        const Eigen::Index n = A.cols();
        const Eigen::Index k = std::min(m, n);

        Eigen::MatrixXd AtA = A.transpose() * A;
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(AtA);

        Eigen::VectorXd eigenvalues_AtA = solver.eigenvalues().reverse();
        Eigen::MatrixXd V = solver.eigenvectors().rowwise().reverse();

        Eigen::VectorXd singular_values(k);
        for (Eigen::Index i = 0; i < k; ++i) {
            singular_values(i) = std::sqrt(std::max(eigenvalues_AtA(i), 0.0));
        }

        const double max_eigenvalue = std::max(eigenvalues_AtA.size() > 0 ? eigenvalues_AtA(0) : 0.0, 0.0);
        const double tolerance = static_cast<double>(std::max(m, n)) * std::numeric_limits<double>::epsilon() * max_eigenvalue;
        Eigen::Index rank = 0;
        while (rank < k && eigenvalues_AtA(rank) > tolerance) {
            ++rank;
        }

        Eigen::MatrixXd U = Eigen::MatrixXd::Zero(m, m);
        for (Eigen::Index i = 0; i < rank; ++i) {
            U.col(i) = A * V.col(i) / singular_values(i);
        }

        if (rank == 0) {
            U.setIdentity();
        } else if (rank < m) {
            Eigen::HouseholderQR<Eigen::MatrixXd> qr(U.leftCols(rank));
            Eigen::MatrixXd Q = qr.householderQ();
            U.rightCols(m - rank) = Q.rightCols(m - rank);
        }

        result.U = U;
        result.E = Eigen::MatrixXd::Zero(m, n);
        result.E.diagonal().head(rank) = singular_values.head(rank);
        result.Vt = V.transpose();
        return result;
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
