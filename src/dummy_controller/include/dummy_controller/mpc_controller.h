#pragma once

#include <Eigen/Dense>
#include <OsqpEigen/OsqpEigen.h>
#include <vector>

class MPCController {
public:
    MPCController(int N = 10, double dt = 0.05, double L = 2.5);

    Eigen::Vector2d solve(const Eigen::VectorXd& x0,
                          const std::vector<Eigen::VectorXd>& ref_traj);

private:
    int N_;
    double dt_;
    double L_;
    int nx_, nu_;

    Eigen::MatrixXd A_, B_;
    Eigen::MatrixXd Q_, R_;

    OsqpEigen::Solver solver_;
    Eigen::SparseMatrix<double> hessian_;
    Eigen::SparseMatrix<double> constraintMatrix_;
    Eigen::VectorXd gradient_;
    Eigen::VectorXd lowerBound_, upperBound_;
};
