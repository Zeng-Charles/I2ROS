#include "dummy_controller/mpc_controller.h"

MPCController::MPCController(int N, double dt, double L)
    : N_(N), dt_(dt), L_(L), nx_(4), nu_(2)
{
    A_ = Eigen::MatrixXd::Zero(nx_, nx_);
    B_ = Eigen::MatrixXd::Zero(nx_, nu_);

    // 基础运动学模型
    A_ << 1.0, 0.0, dt_, 0.0,
          0.0, 1.0, 0.0, dt_,
          0.0, 0.0, 1.0, 0.0,
          0.0, 0.0, 0.0, 1.0;

    B_ << 0.0,        0.0,
          0.0,        0.0,
          0.0,        dt_,      
          dt_/L_,     0.0;      

    Q_ = Eigen::MatrixXd::Identity(nx_, nx_);
    R_ = Eigen::MatrixXd::Identity(nu_, nu_);
}

void MPCController::setWeights(const std::vector<double>& Q_flat, const std::vector<double>& R_flat) {
    Q_ = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(Q_flat.data());
    R_ = Eigen::Map<const Eigen::Matrix<double, 2, 2, Eigen::RowMajor>>(R_flat.data());
}

Eigen::Vector2d MPCController::solve(const Eigen::VectorXd& x0,
    const std::vector<Eigen::VectorXd>& ref_traj)
{
    if (ref_traj.empty()) {
        std::cerr << "[MPC] Empty reference trajectory!" << std::endl;
        return Eigen::Vector2d::Zero();
    }

    // 更激进的动态模型更新
    double v_current = std::max(0.1, std::abs(x0(2)));
    double yaw_current = x0(3);
    
    // 完整的非线性模型线性化
    A_(0, 2) = dt_ * std::cos(yaw_current);
    A_(0, 3) = -dt_ * v_current * std::sin(yaw_current);
    A_(1, 2) = dt_ * std::sin(yaw_current);
    A_(1, 3) = dt_ * v_current * std::cos(yaw_current);
    
    // 更直接的转向效果
    B_(3, 0) = dt_ * v_current / L_;

    const int n_var = N_ * nu_;
    const int n_con = N_ * nx_;

    // 构建预测矩阵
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

    // 激进的成本矩阵设置
    Eigen::MatrixXd Q_bar = Eigen::MatrixXd::Zero(n_con, n_con);
    Eigen::MatrixXd R_bar = Eigen::MatrixXd::Zero(n_var, n_var);
    
    for (int i = 0; i < N_; ++i) {
        Eigen::MatrixXd Q_current = Q_;
        
        // 前几步使用更高的跟踪权重
        if (i < 3) {
            Q_current.block(0, 0, 2, 2) *= 3.0;  // 位置权重三倍
            Q_current(3, 3) *= 2.0;              // 航向角权重加倍
        }
        
        Q_bar.block(i*nx_, i*nx_, nx_, nx_) = Q_current;
        
        // 降低控制权重，允许更激进的控制
        Eigen::MatrixXd R_current = R_ * 0.5;  // 控制权重减半
        R_bar.block(i*nu_, i*nu_, nu_, nu_) = R_current;
    }

    // 简化的参考轨迹处理
    Eigen::VectorXd ref_vec(n_con);
    for (int i = 0; i < N_; ++i) {
        Eigen::VectorXd ref_point;
        if (i < ref_traj.size()) {
            ref_point = ref_traj[i];
        } else {
            ref_point = ref_traj.back();
        }
        
        // 简单角度处理，优先响应性
        ref_point(3) = normalizeAngle(ref_point(3));
        ref_vec.segment(i*nx_, nx_) = ref_point;
    }

    // 构建QP问题
    Eigen::MatrixXd H_dense = Gamma.transpose() * Q_bar * Gamma + R_bar;
    Eigen::VectorXd g_dense = Gamma.transpose() * Q_bar * (Phi * x0 - ref_vec);
    
    // 最小正则化，保持响应性
    H_dense += 1e-6 * Eigen::MatrixXd::Identity(n_var, n_var);
    
    Eigen::SparseMatrix<double> H = H_dense.sparseView();
    Eigen::VectorXd g = g_dense;

    // 动态约束
    Eigen::SparseMatrix<double> A_dyn = Gamma.sparseView();
    Eigen::VectorXd lb_dyn = Eigen::VectorXd::Constant(n_con, -1e10);
    Eigen::VectorXd ub_dyn = Eigen::VectorXd::Constant(n_con,  1e10);

    // 使用完整的物理限制
    const double max_steer = 0.349;   // 20度
    const double max_accel = 1.89;    // 完整加速度范围

    Eigen::VectorXd lb_input(n_var);
    Eigen::VectorXd ub_input(n_var);
    for (int i = 0; i < N_; ++i) {
        lb_input(i*2+0) = -max_steer;
        ub_input(i*2+0) =  max_steer;
        lb_input(i*2+1) = -max_accel;
        ub_input(i*2+1) =  max_accel;
    }

    // 组合约束（不添加变化率约束，提高响应性）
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

    // 快速求解器设置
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
    
    // 快速求解器参数
    solver_.settings()->setWarmStart(true);
    solver_.settings()->setVerbosity(false);
    solver_.settings()->setAbsoluteTolerance(1e-3);  // 放宽收敛条件
    solver_.settings()->setRelativeTolerance(1e-3);
    solver_.settings()->setMaxIteration(1000);       // 减少最大迭代次数
    solver_.settings()->setAlpha(1.0);               // 激进步长
    
    solver_.initSolver();

    auto result = solver_.solveProblem();
    if (result != OsqpEigen::ErrorExitFlag::NoError) {
        std::cerr << "[MPC] OSQP solver failed, code: " << static_cast<int>(result) << std::endl;
        return Eigen::Vector2d::Zero();
    }

    Eigen::VectorXd sol = solver_.getSolution();
    if (sol.size() < 2 || !sol.allFinite()) {
        std::cerr << "[MPC] Invalid solution!" << std::endl;
        return Eigen::Vector2d::Zero();
    }

    // 直接输出，最小限制
    Eigen::Vector2d control = sol.head(2);
    control(0) = std::clamp(control(0), -max_steer, max_steer);
    control(1) = std::clamp(control(1), -max_accel, max_accel);

    return control;
}