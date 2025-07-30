/**
 * @file mpc_controller.h
 * @brief Model Predictive Controller interface for Modular Path Controller
 * 
 * This header provides MPC functionality when OSQP dependencies are available.
 * When dependencies are not found, the interface is disabled gracefully.
 * 
 * @author Jizhou Cheng Team12
 * @date 07.2025
 */

 #pragma once

 // Only compile MPC controller when dependencies are available
 #ifdef USE_MPC_CONTROLLER
 
 #include <Eigen/Dense>
 #include <OsqpEigen/OsqpEigen.h>
 #include <vector>
 #include <iostream>
 #include <cmath>
 
 // Angle normalization utility function [-pi, pi]
 inline double normalizeAngle(double angle) {
     while (angle > M_PI) angle -= 2.0 * M_PI;
     while (angle < -M_PI) angle += 2.0 * M_PI;
     return angle;
 }
 
 /**
  * @class MPCController
  * @brief Model Predictive Controller for trajectory tracking
  * 
  * Implements quadratic programming-based MPC using OSQP solver for
  * optimal control of autonomous vehicle trajectory following.
  */
 class MPCController {
 public:
     /**
      * @brief Constructor: initialize prediction horizon, time step, and vehicle wheelbase
      * @param N Prediction horizon (default: 10)
      * @param dt Time step in seconds (default: 0.05)
      * @param L Vehicle wheelbase in meters (default: 2.5)
      */
     MPCController(int N = 10, double dt = 0.05, double L = 2.5);
 
     /**
      * @brief Solve the MPC problem given current state and reference trajectory
      * @param x0 Current state vector [x, y, v, yaw]
      * @param ref_traj Reference trajectory as vector of state vectors
      * @return Control input vector [steering, acceleration]
      */
     Eigen::Vector2d solve(const Eigen::VectorXd& x0,
                          const std::vector<Eigen::VectorXd>& ref_traj);
 
     /**
      * @brief Set the weight matrices Q and R (flattened row-major vectors)
      * @param Q_flat State cost matrix Q as flattened vector (4x4 -> 16 elements)
      * @param R_flat Control cost matrix R as flattened vector (2x2 -> 4 elements)
      */
     void setWeights(const std::vector<double>& Q_flat, const std::vector<double>& R_flat);
 
     // Accessor methods for debugging and parameter inspection
     int getPredictionHorizon() const { return N_; }
     double getTimeStep() const { return dt_; }
     double getWheelbase() const { return L_; }
 
 private:
     // MPC parameters
     int N_;       // Prediction horizon
     double dt_;   // Time step
     double L_;    // Vehicle wheelbase
     int nx_, nu_; // Dimensions of state and control vectors
 
     // System model matrices
     Eigen::MatrixXd A_, B_; // Discrete-time dynamics (updated dynamically)
 
     // Cost matrices
     Eigen::MatrixXd Q_, R_; // State and control cost matrices
 
     // OSQP solver components
     OsqpEigen::Solver solver_;
 
     // QP problem matrices (for potential future use or debugging)
     Eigen::SparseMatrix<double> hessian_;
     Eigen::SparseMatrix<double> constraintMatrix_;
     Eigen::VectorXd gradient_;
     Eigen::VectorXd lowerBound_, upperBound_;
 };
 
 #else
 
 // ============================================================================
 // FALLBACK INTERFACE - When MPC dependencies are not available
 // ============================================================================
 
 #include <vector>
 #include <iostream>
 #include <cmath>
 
 /**
  * @brief Angle normalization utility function [-pi, pi]
  * Available even when MPC dependencies are missing
  */
 inline double normalizeAngle(double angle) {
     while (angle > M_PI) angle -= 2.0 * M_PI;
     while (angle < -M_PI) angle += 2.0 * M_PI;
     return angle;
 }
 
 /**
  * @class MPCController
  * @brief Stub implementation when MPC dependencies are not available
  * 
  * This provides a compatible interface but logs warnings when MPC
  * functionality is requested without proper dependencies.
  */
 class MPCController {
 public:
     /**
      * @brief Stub constructor - logs dependency warning
      */
     MPCController(int N = 10, double dt = 0.05, double L = 2.5) 
         : N_(N), dt_(dt), L_(L) {
         std::cout << "[MPC] Warning: MPC Controller stub - OSQP dependencies not available" << std::endl;
         std::cout << "[MPC] Falling back to PID control mode" << std::endl;
     }
 
     /**
      * @brief Stub solve method - returns zero control
      * @return Zero control vector (safe fallback)
      */
     std::vector<double> solve(const std::vector<double>& x0,
                              const std::vector<std::vector<double>>& ref_traj) {
         std::cout << "[MPC] Warning: MPC solve() called but dependencies not available" << std::endl;
         return {0.0, 0.0}; // Safe zero control
     }
 
     /**
      * @brief Stub weight setting method
      */
     void setWeights(const std::vector<double>& Q_flat, const std::vector<double>& R_flat) {
         std::cout << "[MPC] Warning: MPC setWeights() called but dependencies not available" << std::endl;
     }
 
     // Accessor methods (still functional)
     int getPredictionHorizon() const { return N_; }
     double getTimeStep() const { return dt_; }
     double getWheelbase() const { return L_; }
 
 private:
     int N_;
     double dt_;
     double L_;
 };
 
 #endif // USE_MPC_CONTROLLER