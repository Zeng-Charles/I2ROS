#pragma once
#include <Eigen/Dense>
#include <OsqpEigen/OsqpEigen.h>
#include <vector>
#include <iostream>
#include <cmath>

// 内联函数：角度归一化到 [-pi, pi]
inline double normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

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
    
    // Accessor for time step (useful for debugging)
    double getTimeStep() const { return dt_; }
    
    // Accessor for wheelbase
    double getWheelbase() const { return L_; }

private:
    // MPC parameters
    int N_;     // Prediction horizon
    double dt_; // Time step
    double L_;  // Vehicle wheelbase
    int nx_, nu_; // Dimensions of state and control vectors
    
    // System model matrices
    Eigen::MatrixXd A_, B_; // Discrete-time dynamics (will be updated dynamically)
    
    // Cost matrices
    Eigen::MatrixXd Q_, R_; // State and control cost matrices
    
    // OSQP solver components
    OsqpEigen::Solver solver_;
    
    // Note: The following members are not needed as they're created locally in solve()
    // but kept for potential future use or debugging
    Eigen::SparseMatrix<double> hessian_;
    Eigen::SparseMatrix<double> constraintMatrix_;
    Eigen::VectorXd gradient_;
    Eigen::VectorXd lowerBound_, upperBound_;
};