#include "dummy_controller/mpc_controller.h"

MPCController::MPCController(int N, double dt, double L)
    : N_(N), dt_(dt), L_(L), nx_(4), nu_(2)
{
    A_ = Eigen::MatrixXd::Zero(nx_, nx_);
    B_ = Eigen::MatrixXd::Zero(nx_, nu_);

    A_ << 1.0, 0.0, dt_, 0.0,
          0.0, 1.0, 0.0, dt_,
          0.0, 0.0, 1.0, 0.0,
          0.0, 0.0, 0.0, 1.0;

    B_ << 0.0,        0.0,
          0.0,        0.0,
          dt_,        0.0,
          0.0,        dt_;

    Q_ = Eigen::MatrixXd::Identity(nx_, nx_) * 1.0;
    Q_(2,2) = 2.0;
    Q_(3,3) = 0.1;

    R_ = 0.01 * Eigen::MatrixXd::Identity(nu_, nu_);

    //R_(0,0) = 0.1;   
    //R_(1,1) = 0.01;  

}

Eigen::Vector2d MPCController::solve(const Eigen::VectorXd& x0,
    const std::vector<Eigen::VectorXd>& ref_traj)
{
    const int n_var = N_ * nu_;
    const int n_con = N_ * nx_;

    Eigen::MatrixXd Phi = Eigen::MatrixXd::Zero(n_con, nx_);
    Eigen::MatrixXd Gamma = Eigen::MatrixXd::Zero(n_con, n_var);

    for (int i = 0; i < N_; ++i) {
        Eigen::MatrixXd A_power = Eigen::MatrixXd::Identity(nx_, nx_);
        for (int j = 0; j < i; ++j)
            A_power *= A_;
        Phi.block(i*nx_, 0, nx_, nx_) = A_power;

        for (int j = 0; j <= i; ++j) {
            Eigen::MatrixXd A_tmp = Eigen::MatrixXd::Identity(nx_, nx_);
            for (int k = 0; k < i - j; ++k)
                A_tmp *= A_;
            Gamma.block(i*nx_, j*nu_, nx_, nu_) = A_tmp * B_;
        }
    }

    Eigen::MatrixXd Q_bar = Eigen::MatrixXd::Zero(n_con, n_con);
    Eigen::MatrixXd R_bar = Eigen::MatrixXd::Zero(n_var, n_var);
    for (int i = 0; i < N_; ++i) {
        Q_bar.block(i*nx_, i*nx_, nx_, nx_) = Q_;
        R_bar.block(i*nu_, i*nu_, nu_, nu_) = R_;
    }

    Eigen::VectorXd ref_vec(n_con);
    for (int i = 0; i < N_; ++i)
        ref_vec.segment(i*nx_, nx_) = ref_traj[i];

    Eigen::MatrixXd H_dense = Gamma.transpose() * Q_bar * Gamma + R_bar;
    Eigen::VectorXd g_dense = Gamma.transpose() * Q_bar * (Phi * x0 - ref_vec);
    Eigen::SparseMatrix<double> H = H_dense.sparseView();
    Eigen::VectorXd g = g_dense;

    Eigen::SparseMatrix<double> A_dyn = Gamma.sparseView();
    Eigen::VectorXd lb_dyn = Eigen::VectorXd::Constant(n_con, -1e10);
    Eigen::VectorXd ub_dyn = Eigen::VectorXd::Constant(n_con,  1e10);

    const double max_steer = 0.4;
    const double max_accel = 3.0;
    Eigen::VectorXd lb_input(n_var);
    Eigen::VectorXd ub_input(n_var);
    for (int i = 0; i < N_; ++i) {
        lb_input(i*2+0) = -max_steer;
        ub_input(i*2+0) =  max_steer;
        lb_input(i*2+1) = -max_accel;
        ub_input(i*2+1) =  max_accel;
    }

    Eigen::SparseMatrix<double> A_total(n_con + n_var, n_var);
    for (int k = 0; k < A_dyn.outerSize(); ++k)
        for (Eigen::SparseMatrix<double>::InnerIterator it(A_dyn, k); it; ++it)
            A_total.insert(it.row(), it.col()) = it.value();
    for (int i = 0; i < n_var; ++i)
        A_total.insert(n_con + i, i) = 1.0;

    Eigen::VectorXd lb_total(n_con + n_var);
    Eigen::VectorXd ub_total(n_con + n_var);
    lb_total << lb_dyn, lb_input;
    ub_total << ub_dyn, ub_input;

    solver_.clearSolver();
    solver_.data()->clearHessianMatrix();
    solver_.data()->clearLinearConstraintsMatrix();
    solver_.data()->setNumberOfVariables(n_var);
    solver_.data()->setNumberOfConstraints(n_con + n_var);
    solver_.data()->setHessianMatrix(H);
    solver_.data()->setGradient(g);
    solver_.data()->setLinearConstraintsMatrix(A_total);
    solver_.data()->setLowerBound(lb_total);
    solver_.data()->setUpperBound(ub_total);
    solver_.initSolver();

    if (solver_.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) {
        std::cerr << "[MPC] OSQP solver failed!" << std::endl;
        return Eigen::Vector2d::Zero();
    }

    Eigen::VectorXd sol = solver_.getSolution();
    if (sol.size() < 2 || sol(0) != sol(0) || std::abs(sol(0)) > 1e3) {
        std::cerr << "[MPC] Invalid or infeasible solution, returning zero." << std::endl;
        return Eigen::Vector2d::Zero();
    }

    return sol.head(2);
}
