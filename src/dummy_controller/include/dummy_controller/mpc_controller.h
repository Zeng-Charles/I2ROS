#pragma once

#include <Eigen/Dense>
#include <OsqpEigen/OsqpEigen.h>
#include <vector>

class MPCController {
public:
    // Constructor: initialize prediction horizon, time step, and vehicle wheelbase
    MPCController(int N = 10, double dt = 0.05, double L = 2.5);

    // Solve the MPC problem given current state x0 and reference trajectory
    // Returns: control input vector [steering, acceleration]
    Eigen::Vector2d solve(const Eigen::VectorXd& x0,
                          const std::vector<Eigen::VectorXd>& ref_traj);

    // Set the weight matrices Q and R (flattened row-major vectors)
    void setWeights(const std::vector<double>& Q_flat, const std::vector<double>& R_flat);

    // Accessor for prediction horizon
    int getPredictionHorizon() const { return N_; }

private:
    // MPC parameters
    int N_;       // Prediction horizon
    double dt_;   // Time step
    double L_;    // Vehicle wheelbase

    int nx_, nu_; // Dimensions of state and control vectors

    // System model matrices
    Eigen::MatrixXd A_, B_;     // Discrete-time dynamics

    // Cost matrices
    Eigen::MatrixXd Q_, R_;     // State and control cost matrices

    // OSQP solver components
    OsqpEigen::Solver solver_;
    Eigen::SparseMatrix<double> hessian_;
    Eigen::SparseMatrix<double> constraintMatrix_;
    Eigen::VectorXd gradient_;
    Eigen::VectorXd lowerBound_, upperBound_;
};
