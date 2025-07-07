#include "dummy_controller/mpc_controller.h"

MPCController::MPCController(int N, double dt, double L)
    : N_(N), dt_(dt), L_(L), nx_(3), nu_(2)
{
    A_ = Eigen::MatrixXd::Zero(nx_, nx_);
    B_ = Eigen::MatrixXd::Zero(nx_, nu_);

    A_ << 1.0, dt_, 0,
          0.0, 1.0, 0,
          0.0, 0.0, 1.0;

    B_ << 0.0,        0.0,
          dt_,        0.0,
          0.0,        dt_;

    Q_ = Eigen::MatrixXd::Identity(nx_, nx_);
    Q_(2, 2) = 0.1;
    R_ = 0.1 * Eigen::MatrixXd::Identity(nu_, nu_);
}

Eigen::Vector2d MPCController::solve(const Eigen::VectorXd& x0,
                                     const std::vector<Eigen::VectorXd>&)
{
    int num_var = N_ * nu_;
    hessian_ = Eigen::SparseMatrix<double>(num_var, num_var);
    gradient_ = Eigen::VectorXd::Zero(num_var);

    for (int i = 0; i < N_; ++i)
        for (int j = 0; j < nu_; ++j)
            hessian_.insert(i * nu_ + j, i * nu_ + j) = R_(j, j);

    solver_.data()->setNumberOfVariables(num_var);
    solver_.data()->setNumberOfConstraints(0);
    solver_.data()->setHessianMatrix(hessian_);
    solver_.data()->setGradient(gradient_);
    solver_.data()->setLinearConstraintsMatrix(constraintMatrix_);
    solver_.data()->setLowerBound(lowerBound_);
    solver_.data()->setUpperBound(upperBound_);
    solver_.initSolver();
    solver_.solveProblem();

    return solver_.getSolution().head(2);
}
