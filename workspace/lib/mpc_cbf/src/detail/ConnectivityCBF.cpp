#include <cmath>
#include <mpc_cbf/Helpers.hpp>
#include <mpc_cbf/detail/ConnectivityCBF.h>
#include <vector>

// Default alpha function for Control Barrier Functions (CBF)
// Implements a linear scaling of the barrier function
// Parameters:
//   b: The barrier function value
//   gamma: Scaling factor to control convergence rate
GiNaC::ex defaultAlpha(GiNaC::ex b, double gamma = 1.0)
{
    return gamma * b;
}

// Cubic alpha function for Control Barrier Functions
// Implements a cubic (power of 3) scaling of the barrier function
// Parameters:
//   myh: The barrier function value
//   mygamma: Scaling factor to control convergence rate
GiNaC::ex myAlpha(GiNaC::ex myh, double mygamma)
{
    return mygamma * GiNaC::pow(myh, 3);
}

// Fifth-order alpha function for Control Barrier Functions
// Implements a fifth-order (power of 5) scaling of the barrier function
// Parameters:
//   myh: The barrier function value
//   mygamma: Scaling factor to control convergence rate
GiNaC::ex fifthAlpha(GiNaC::ex myh, double mygamma)
{
    return mygamma * GiNaC::pow(myh, 5);
}

namespace mpc_cbf
{
    auto logger = spdlog::default_logger();
    using mpc_cbf::matrixSubs;
    using mpc_cbf::valueSubs;
    using mpc_cbf::matrixSubsMatrix;

    // Constructor for Connectivity Control Barrier Function
    // Initializes the CBF with minimum/maximum distance constraints and velocity limits
    // Parameters:
    //   min_dist: Minimum allowed distance between agents
    //   max_dist: Maximum allowed distance between agents (connectivity range)
    //   vmin: Minimum velocity limits for each control dimension
    //   vmax: Maximum velocity limits for each control dimension
    ConnectivityCBF::ConnectivityCBF(double min_dist, double max_dist, Eigen::VectorXd vmin, Eigen::VectorXd vmax, double epsilon_in)
        : dmin(min_dist), dmax(max_dist), vmin(vmin), vmax(vmax), epsilon_(epsilon_in),
          px("px"), py("py"), th("th"), vx("vx"), vy("vy"), w("w"), px_n("px_n"), py_n("py_n"), vx_n("vx_n"), vy_n("vy_n"), robs("r_eff")
    {
        // Define dimensions of the state and control spaces
        STATE_VARS = 6;
        CONTROL_VARS = 3;
        gamma = 1.0;   // More aggressive convergence rate (increased from 1.0)
        epsilon = epsilon_in; // lambda2_min for connectivity CBF

        // System dynamics matrix (state transition matrix)
        // Represents continuous-time kinematics of the system
        A = {{0, 0, 0, 1, 0, 0},
             {0, 0, 0, 0, 1, 0},
             {0, 0, 0, 0, 0, 1},
             {0, 0, 0, 0, 0, 0},
             {0, 0, 0, 0, 0, 0},
             {0, 0, 0, 0, 0, 0}};

        // Control input matrix
        // Maps control inputs to state derivatives
        B = {{0, 0, 0},
             {0, 0, 0},
             {0, 0, 0},
             {1, 0, 0},
             {0, 1, 0},
             {0, 0, 1}};

        // Create state vector of the ego agent
        state = {{px, py, th, vx, vy, w}};
        state = state.transpose();

        // Create state vector of the neighbor agent
        p_n = {{px_n, py_n}};
        p_n = p_n.transpose();
        v_n = {{vx_n, vy_n}};
        v_n = v_n.transpose();

        // Define system dynamics (f + g*u)
        // f = A*x (drift term)
        // g = B (control input matrix)
        f = A.mul(state);
        g = B;

        // Use a linear class-K function consistently across all constraints.
        alpha = defaultAlpha;

        // Initialize all Control Barrier Functions (CBFs)

        // Minimum distance CBF: Ensures minimum safe distance is maintained between agents
        auto res = initSafetyCBF();
        Ac_safe = res.first;  // Constraint matrix
        Bc_safe = res.second; // Constraint bound

        auto res_CLF = initCLFCBF();
        Ac_CLF = res_CLF.first;  // Constraint matrix
        Bc_CLF = res_CLF.second; // Constraint bound

        auto res_obs = initObstacleCBF();
        Ac_obs = res_obs.first;
        Bc_obs = res_obs.second;

        // Velocity constraint CBFs: Enforce maximum velocity limits
        // Setup max velocity constraint for x-direction
        GiNaC::ex bv1 = -state[3] + vmax(0);
        res = initVelCBF(bv1);
        Ac_v1_max = res.first;
        Bc_v1_max = res.second;

        // Setup max velocity constraint for y-direction
        GiNaC::ex bv2 = -state[4] + vmax(1);
        res = initVelCBF(bv2);
        Ac_v2_max = res.first;
        Bc_v2_max = res.second;

        // Setup max velocity constraint for angular velocity
        GiNaC::ex bv3 = -state[5] + vmax(2);
        res = initVelCBF(bv3);
        Ac_v3_max = res.first;
        Bc_v3_max = res.second;

        // Setup min velocity constraint for x-direction
        GiNaC::ex bv4 = state[3] - vmin(0);
        res = initVelCBF(bv4);
        Ac_v1_min = res.first;
        Bc_v1_min = res.second;

        // Setup min velocity constraint for y-direction
        GiNaC::ex bv5 = state[4] - vmin(1);
        res = initVelCBF(bv5);
        Ac_v2_min = res.first;
        Bc_v2_min = res.second;

        // Setup min velocity constraint for angular velocity
        GiNaC::ex bv6 = state[5] - vmin(2);
        res = initVelCBF(bv6);
        Ac_v3_min = res.first;
        Bc_v3_min = res.second;
    }

    // Destructor for the ConnectivityCBF class
    ConnectivityCBF::~ConnectivityCBF()
    {}

    // Initialize the minimum distance Control Barrier Function
    // This CBF ensures that the robot maintains a minimum safe distance (dmin) from other agents
    // Returns:
    //   A pair containing the CBF constraint matrix (Ac) and bound (Bc)
    std::pair<GiNaC::matrix, GiNaC::ex> ConnectivityCBF::initSafetyCBF()
    {

        GiNaC::ex dx = px - px_n; // x-distance to other agent
        GiNaC::ex dy = py - py_n; // y-distance to other agent
        GiNaC::ex dvx = vx - vx_n; // x-velocity difference to other agent
        GiNaC::ex dvy = vy - vy_n; // y-velocity difference

        // Calculate barrier function: h(p) = ||p - p_n||^2 - dmin^2
        GiNaC::ex h = dx * dx + dy * dy - GiNaC::pow(dmin, 2);

        // First Lie derivative of the barrier function: L_f h = ∇h · f 
        // This could be analytically derived
        GiNaC::ex Lf_h = 2 * (dx * dvx + dy * dvy);

        // Second Lie derivative of the barrier function: L_f^2 h = ∇(L_f h) · f
        // This could also be analytically derived
        GiNaC::ex Lf2_h = 2 * (dvx * dvx + dvy * dvy); // L_f^2 h = 2 * (dvx*dvx + dvy*dvy)

        // Calculate gradient of alpha(h) where alpha is the class of K functions
        GiNaC::matrix grad_alpha = GiNaC::matrix(STATE_VARS, 1);
        GiNaC::ex alpha_b = alpha(h, gamma);
        grad_alpha(0, 0) = GiNaC::diff(alpha_b, px);
        grad_alpha(1, 0) = GiNaC::diff(alpha_b, py);
        grad_alpha(2, 0) = GiNaC::diff(alpha_b, th);
        grad_alpha(3, 0) = GiNaC::diff(alpha_b, vx);
        grad_alpha(4, 0) = GiNaC::diff(alpha_b, vy);
        grad_alpha(5, 0) = GiNaC::diff(alpha_b, w);

        // Calculate Lie derivative of alpha(h) along f
        GiNaC::ex Lf_alpha = 0.0;
        for (int i = 0; i < STATE_VARS; i++)
        {
            Lf_alpha = Lf_alpha + grad_alpha(i, 0) * f(i, 0);
        }

        // Calculate Ac = L_g L_f h = ∇(L_f h) · g
        // This can be analytically derived as well
        GiNaC::matrix Ac = GiNaC::matrix(1, CONTROL_VARS);
        Ac(0, 0) = 2 * dx;
        Ac(0, 1) = 2 * dy;

        // Calculate the constraint bound: L_f^2 h + L_f alpha(h) + alpha(L_f h + alpha(h))
        GiNaC::ex psi1 = Lf_h + alpha_b;
        GiNaC::ex Bc = Lf2_h + Lf_alpha + alpha(psi1, gamma);

        return std::make_pair(Ac, Bc);
    }

    std::pair<GiNaC::matrix, GiNaC::ex> ConnectivityCBF::initObstacleCBF()
    {
        GiNaC::ex dx  = px - px_n;
        GiNaC::ex dy  = py - py_n;
        GiNaC::ex dvx = vx;       // vx - 0
        GiNaC::ex dvy = vy;       // vy - 0

        // h = ||p - c||^2 - r_eff^2
        GiNaC::ex h = dx*dx + dy*dy - GiNaC::pow(robs, 2);

        // L_f h, L_f^2 h
        GiNaC::ex Lf_h  = 2*(dx*dvx + dy*dvy);
        GiNaC::ex Lf2_h = 2*(dvx*dvx + dvy*dvy);

        // alpha(h) uses the class-level alpha function (configured as linear).
        GiNaC::ex alpha_h = alpha(h, gamma);

        // ∇α(h)
        GiNaC::matrix grad_alpha(STATE_VARS, 1);
        grad_alpha(0,0) = GiNaC::diff(alpha_h, px);
        grad_alpha(1,0) = GiNaC::diff(alpha_h, py);
        grad_alpha(2,0) = GiNaC::diff(alpha_h, th);
        grad_alpha(3,0) = GiNaC::diff(alpha_h, vx);
        grad_alpha(4,0) = GiNaC::diff(alpha_h, vy);
        grad_alpha(5,0) = GiNaC::diff(alpha_h, w);

        // L_f α(h) = ∇α(h) · f
        GiNaC::ex Lf_alpha = 0;
        for (int i = 0; i < STATE_VARS; ++i) Lf_alpha += grad_alpha(i,0) * f(i,0);

        // ψ1 = L_f h + α(h)
        GiNaC::ex psi1 = Lf_h + alpha_h;

        GiNaC::matrix Ac(1, CONTROL_VARS);
        Ac(0,0) = 2*dx;
        Ac(0,1) = 2*dy;
        Ac(0,2) = 0;

        // Bc = L_f^2 h + L_f α(h) + α(ψ1)
        GiNaC::ex Bc = Lf2_h + Lf_alpha + alpha(psi1, gamma);

        return std::make_pair(Ac, Bc);
    }

    std::pair<GiNaC::matrix, GiNaC::ex> ConnectivityCBF::initCLFCBF()
    {
        GiNaC::ex dx = px - px_n;
        GiNaC::ex dy = py - py_n;
        GiNaC::symbol d_recovery("d_recovery");
        GiNaC::symbol kappa("kappa");
        const double d_recovery_val = dmax;
        const double kappa_val = 0.2;

        GiNaC::ex dist = GiNaC::sqrt(dx * dx + dy * dy);
        GiNaC::ex dist_error = dist - d_recovery;
        // Smooth one-sided recovery objective:
        // V = softplus(dist - d_recovery)^2, where softplus(z)=log(1+exp(k*z))/k.
        // This activates strongly when distance is larger than d_recovery and stays near zero otherwise.
        GiNaC::ex softplus = GiNaC::log(1 + GiNaC::exp(kappa * dist_error)) / kappa;
        GiNaC::ex V = GiNaC::pow(softplus, 2);

        // Gradient of V
        GiNaC::ex dV_dpx = GiNaC::diff(V, px);
        GiNaC::ex dV_dpy = GiNaC::diff(V, py);

        // Lf V = ∇V ⋅ f
        GiNaC::ex Lf_V = dV_dpx * vx + dV_dpy * vy;

        // ∇(Lf V)
        GiNaC::ex dLfV_dvx = GiNaC::diff(Lf_V, vx);
        GiNaC::ex dLfV_dvy = GiNaC::diff(Lf_V, vy);

        // Lf² V
        GiNaC::ex dLfV_dpx = GiNaC::diff(Lf_V, px);
        GiNaC::ex dLfV_dpy = GiNaC::diff(Lf_V, py);
        GiNaC::ex Lf2_V = dLfV_dpx * vx + dLfV_dpy * vy;

        // Ac
        GiNaC::matrix Ac(1, CONTROL_VARS);
        Ac(0, 0) = dLfV_dvx;
        Ac(0, 1) = dLfV_dvy;
        Ac(0, 2) = 0.0;

        // Bc
        double beta1 = 1;
        double beta2 = 0.5;
        GiNaC::ex Bc = Lf2_V + beta1 * Lf_V + beta2 * V;

        GiNaC::lst replace_list;
        replace_list.append(d_recovery == d_recovery_val);
        replace_list.append(kappa == kappa_val);

        Ac(0, 0) = Ac(0, 0).subs(replace_list);
        Ac(0, 1) = Ac(0, 1).subs(replace_list);
        Bc = Bc.subs(replace_list);
        return std::make_pair(Ac, Bc);
    }


    // Initialize velocity Control Barrier Functions
    // This creates CBFs to enforce velocity limits (min or max)
    // Parameters:
    //   bv: The barrier function for the velocity constraint
    // Returns:
    //   A pair containing the CBF constraint matrix (Ac) and bound (Bc)
    std::pair<GiNaC::matrix, GiNaC::ex> ConnectivityCBF::initVelCBF(GiNaC::ex bv)
    {
        // Calculate gradient of barrier function with respect to state variables
        GiNaC::matrix grad_bv = GiNaC::matrix(STATE_VARS, 1);
        grad_bv(0, 0) = GiNaC::diff(bv, px);
        grad_bv(1, 0) = GiNaC::diff(bv, py);
        grad_bv(2, 0) = GiNaC::diff(bv, th);
        grad_bv(3, 0) = GiNaC::diff(bv, vx);
        grad_bv(4, 0) = GiNaC::diff(bv, vy);
        grad_bv(5, 0) = GiNaC::diff(bv, w);

        // Calculate Lie derivative of h along f: L_f h = ∇h · f
        GiNaC::ex lfbv = 0.0;
        for (int i = 0; i < STATE_VARS; i++)
        {
            lfbv = lfbv + grad_bv(i, 0) * f(i, 0);
        }

        // Calculate L_g h = ∇h · g for each control input
        // For velocity constraints, this is simpler as they are relative degree 1
        GiNaC::matrix Ac_v1 = GiNaC::matrix(1, CONTROL_VARS);
        for (int j = 0; j < CONTROL_VARS; j++)
        {
            GiNaC::ex Ac_v1j = 0.0;
            for (int i = 0; i < STATE_VARS; i++)
            {
                Ac_v1j += grad_bv(i, 0) * g(i, j);
            }
            Ac_v1(0, j) = Ac_v1j;
        }

        // Calculate the constraint bound: L_f h + α(h)
        // Using default linear alpha for velocity constraints
        GiNaC::ex Bc_v1 = lfbv + defaultAlpha(bv, 1);
        return std::make_pair(Ac_v1, Bc_v1);
    }


    // Get the minimum distance constraint vector for the current state and agent
    // Parameters:
    //   state: Current state vector
    //   neighbor_state: Other agent state vector
    // Returns:
    //   Constraint vector for the QP solver
    Eigen::VectorXd ConnectivityCBF::getSafetyConstraints(Eigen::VectorXd state, Eigen::VectorXd neighbor_state)
    {
        // Substitute numerical values into symbolic matrix and convert to Eigen vector
        GiNaC::ex matrix_expr = matrixSubs(Ac_safe, state, neighbor_state, *this);
        Eigen::VectorXd Ac;
        Ac.resize(CONTROL_VARS);
        Ac.setZero();
        for (int i = 0; i < CONTROL_VARS; i++)
        {
            GiNaC::ex val = matrix_expr[i].evalf();
            Ac(i) = GiNaC::ex_to<GiNaC::numeric>(val).to_double();
        }
        return Ac;
    }

    static inline Eigen::VectorXd makeStaticObstacleNeighbor(const Eigen::VectorXd& obs_center_xy) {
        Eigen::VectorXd n(6);
        n.setZero();
        n(0) = obs_center_xy(0); // cx
        n(1) = obs_center_xy(1); // cy
        return n;
    }

    Eigen::VectorXd ConnectivityCBF::getObstacleConstraints(const Eigen::VectorXd& state,
                                                            const Eigen::VectorXd& obs_center,
                                                            double /*r_eff*/) const
    {
        const Eigen::VectorXd neigh = makeStaticObstacleNeighbor(obs_center);
        GiNaC::ex matrix_expr = matrixSubs(Ac_obs, state, neigh, *this);

        Eigen::VectorXd Ac(CONTROL_VARS);
        Ac.setZero();
        for (int i = 0; i < CONTROL_VARS; ++i) {
            GiNaC::ex val = matrix_expr[i].evalf();
            Ac(i) = GiNaC::ex_to<GiNaC::numeric>(val).to_double();
        }
        
        // logger->info("bstacleConstraints: Ac_obs numeric = {}", Ac.transpose());
        return Ac;
    }


    Eigen::VectorXd ConnectivityCBF::getCLFConstraints(Eigen::VectorXd state, Eigen::VectorXd neighbor_state)
    {
        GiNaC::ex matrix_expr = matrixSubs(Ac_CLF, state, neighbor_state, *this);
        Eigen::VectorXd Ac;
        Ac.resize(CONTROL_VARS);
        Ac.setZero();
        for (int i = 0; i < CONTROL_VARS; i++)
        {
            GiNaC::ex val = matrix_expr[i].evalf();
            Ac(i) = GiNaC::ex_to<GiNaC::numeric>(val).to_double();
        }
        return Ac;
    }

    // Get the maximum velocity constraint matrix for the current state
    // Parameters:
    //   state: Current state vector
    // Returns:
    //   Constraint matrix for the QP solver (one row per control variable)
    Eigen::MatrixXd ConnectivityCBF::getMaxVelContraints(Eigen::VectorXd state)
    {
        // Create dummy agent (not needed for velocity constraints)
        Eigen::VectorXd dummy_agent(6);
        dummy_agent.setZero();

        // Get constraint matrices for each velocity component
        std::vector<GiNaC::ex> expressions(CONTROL_VARS);
        expressions[0] = matrixSubs(Ac_v1_max, state, dummy_agent, *this);
        expressions[1] = matrixSubs(Ac_v2_max, state, dummy_agent, *this);
        expressions[2] = matrixSubs(Ac_v3_max, state, dummy_agent, *this);

        // Convert to Eigen matrix
        Eigen::MatrixXd Acs;
        Acs.resize(CONTROL_VARS, CONTROL_VARS);
        Acs.setZero();
        for (int i = 0; i < CONTROL_VARS; ++i)
        {
            for (int j = 0; j < CONTROL_VARS; ++j)
            {
                GiNaC::ex val = expressions[i][j].evalf();
                Acs(i, j) = GiNaC::ex_to<GiNaC::numeric>(val).to_double();
            }
        }

        return Acs;
    }

    // Get the minimum velocity constraint matrix for the current state
    // Parameters:
    //   state: Current state vector
    // Returns:
    //   Constraint matrix for the QP solver (one row per control variable)
    Eigen::MatrixXd ConnectivityCBF::getMinVelContraints(Eigen::VectorXd state)
    {
        // Create dummy agent (not needed for velocity constraints)
        Eigen::VectorXd dummy_agent(6);
        dummy_agent.setZero();

        // Get constraint matrices for each velocity component
        std::vector<GiNaC::ex> expressions(CONTROL_VARS);
        expressions[0] = matrixSubs(Ac_v1_min, state, dummy_agent, *this);
        expressions[1] = matrixSubs(Ac_v2_min, state, dummy_agent, *this);
        expressions[2] = matrixSubs(Ac_v3_min, state, dummy_agent, *this);

        // Convert to Eigen matrix
        Eigen::MatrixXd Acs;
        Acs.resize(CONTROL_VARS, CONTROL_VARS);
        Acs.setZero();
        for (int i = 0; i < CONTROL_VARS; ++i)
        {
            for (int j = 0; j < CONTROL_VARS; ++j)
            {
                GiNaC::ex val = expressions[i][j].evalf();
                Acs(i, j) = GiNaC::ex_to<GiNaC::numeric>(val).to_double();
            }
        }

        return Acs;
    }

    // Internal lambda2 solver from a dense 2D position matrix.
    std::pair<double, Eigen::VectorXd>
    ConnectivityCBF::getLambda2Internal(const Eigen::MatrixXd &robot_positions) const {
        const double Rs_value = dmax;
        const double sigma_value = dmax * dmax * dmax * dmax / std::log(2.0);
        const int N = robot_positions.rows();
        // Construct the Adjacency matrix A in numerical form
        Eigen::MatrixXd A_num = Eigen::MatrixXd::Zero(N, N);
        double Rs_value2 = Rs_value * Rs_value;
        for (int i = 0; i < N; ++i)
        {
            const auto pi = robot_positions.row(i);
            for (int j = 0; j < N; ++j)
            {
                if (i == j)
                    continue;
                double dij2 = (pi - robot_positions.row(j)).squaredNorm();

                if (dij2 <= Rs_value2)
                {
                    double weight = std::exp(std::pow(Rs_value2 - dij2, 2) / sigma_value) - 1;
                    A_num(i, j) = weight;
                }
            }
        }

        // Construct the Diagonal matrix D and Laplacian matrix L in numerical form
        Eigen::MatrixXd D_num = Eigen::MatrixXd::Zero(N, N);
        for (int i = 0; i < N; ++i)
            D_num(i, i) = A_num.row(i).sum();
        Eigen::MatrixXd L_num = D_num - A_num;

        // Numerically solve for the second smallest eigenvalue and corresponding eigenvector
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(L_num);
        Eigen::VectorXd eigenvals = solver.eigenvalues();
        Eigen::MatrixXd eigenvecs = solver.eigenvectors();
        return {eigenvals(1), eigenvecs.col(1)};
    }

    void ConnectivityCBF::initSymbolLists(int N)
    {
        px_list.clear();
        py_list.clear();
        eigenvec_list.clear();
        for (int i = 0; i < N; ++i)
        {
            px_list.emplace_back(GiNaC::symbol("px" + std::to_string(i)));
            py_list.emplace_back(GiNaC::symbol("py" + std::to_string(i)));
            eigenvec_list.emplace_back(GiNaC::symbol("eigenvec" + std::to_string(i)));
        }
    }

    // Symbolically compute the gradient of the barrier function with respect to state variables
    // Parameters:
    //   N: Number of agents
    //   Rs: Symbolic representation of the maximum distance for connectivity
    //   sigma: Symbolic representation of the weight function parameter
    GiNaC::matrix ConnectivityCBF::compute_dh_dx(int N, const GiNaC::ex &Rs, const GiNaC::ex &sigma)
    {
        initSymbolLists(N);
        GiNaC::matrix grad(N, 2);
        for (int i = 0; i < N; ++i)
        {
            GiNaC::ex dLdx = 0, dLdy = 0;
            for (int j = 0; j < N; ++j)
            {
                if (i == j)
                    continue;
                GiNaC::ex dx = px_list[i] - px_list[j];
                GiNaC::ex dy = py_list[i] - py_list[j];
                GiNaC::ex dij2 = dx * dx + dy * dy;
                GiNaC::ex diff = GiNaC::pow(Rs, 2) - dij2;
                GiNaC::ex Aij = GiNaC::exp(GiNaC::pow(diff, 2) / sigma) - 1;

                // Explicit closed-form expressions for the derivatives
                GiNaC::ex dAij_dx = -4 * (Aij + 1) * diff / sigma * dx;
                GiNaC::ex dAij_dy = -4 * (Aij + 1) * diff / sigma * dy;

                // Calculate each component in the gradient (formula (12) in the paper)
                GiNaC::ex vdiff2 = GiNaC::pow(eigenvec_list[i] - eigenvec_list[j], 2);
                dLdx += dAij_dx * vdiff2;
                dLdy += dAij_dy * vdiff2;
            }
            grad(i, 0) = dLdx;
            grad(i, 1) = dLdy;
        }
        return grad;
    }

    // Compute the second derivative (Hessian) of the barrier function with respect to state variables
    // Parameters:
    //   dh_dx_sym: Symbolic gradient of the barrier function
    //   self_idx: Index of the current robot in the gradient matrix
    // Returns:
    //   Hessian matrix (2x2) of the barrier function with respect to px and py in symbolic form
    GiNaC::matrix ConnectivityCBF::compute_d2h_dx2(const GiNaC::matrix &dh_dx_sym, int self_idx)
    {
        GiNaC::matrix hess(2, 2);
        hess(0, 0) = GiNaC::diff(dh_dx_sym(self_idx, 0), px_list[self_idx]);
        hess(0, 1) = GiNaC::diff(dh_dx_sym(self_idx, 0), py_list[self_idx]);
        hess(1, 0) = GiNaC::diff(dh_dx_sym(self_idx, 1), px_list[self_idx]);
        hess(1, 1) = GiNaC::diff(dh_dx_sym(self_idx, 1), py_list[self_idx]);
        return hess;
    }

    Eigen::VectorXd ConnectivityCBF::compute_dLf_h_dx(
        const GiNaC::matrix &dh_dx_sym,
        int self_idx,
        const Eigen::MatrixXd &robot_positions,
        const Eigen::VectorXd &eigenvec,
        const Eigen::VectorXd &x_self)
    {
        GiNaC::matrix hess_sym = compute_d2h_dx2(dh_dx_sym, self_idx);
        GiNaC::matrix hess_eval = matrixSubsMatrix(hess_sym, robot_positions, eigenvec, x_self.head<2>(), *this);
        double fx = x_self(3);
        double fy = x_self(4);
        Eigen::Vector2d hess_term;
        hess_term(0) = GiNaC::ex_to<GiNaC::numeric>(hess_eval(0, 0) * fx + hess_eval(0, 1) * fy).to_double();
        hess_term(1) = GiNaC::ex_to<GiNaC::numeric>(hess_eval(1, 0) * fx + hess_eval(1, 1) * fy).to_double();
        GiNaC::matrix dh_eval = matrixSubsMatrix(dh_dx_sym, robot_positions, eigenvec, x_self.head<2>(), *this);
        Eigen::VectorXd dh_dx = Eigen::VectorXd::Zero(6);
        dh_dx(0) = GiNaC::ex_to<GiNaC::numeric>(dh_eval(self_idx, 0)).to_double();
        dh_dx(1) = GiNaC::ex_to<GiNaC::numeric>(dh_eval(self_idx, 1)).to_double();
        Eigen::VectorXd jac_term = Eigen::VectorXd::Zero(6);
        jac_term(3) = dh_dx(0);
        jac_term(4) = dh_dx(1);
        Eigen::VectorXd total = jac_term;
        total.head<2>() += hess_term;
        return total;
    }

    // Ac should be a vector of shape 1 x CONTROL_VARS, Bc should be a scalar
    std::pair<Eigen::VectorXd, double> ConnectivityCBF::initConnCBF(const std::vector<State> &states,
                                                                    int self_idx) {
        Eigen::MatrixXd robot_positions(states.size(), 2);
        for (size_t i = 0; i < states.size(); ++i) {
            robot_positions(static_cast<Eigen::Index>(i), 0) = states[i].pos_(0);
            robot_positions(static_cast<Eigen::Index>(i), 1) = states[i].pos_(1);
        }

        Eigen::VectorXd x_self = Eigen::VectorXd::Zero(STATE_VARS);
        const auto &self = states.at(static_cast<size_t>(self_idx));
        x_self(0) = self.pos_(0);
        x_self(1) = self.pos_(1);
        x_self(2) = self.pos_(2);
        x_self(3) = self.vel_(0);
        x_self(4) = self.vel_(1);
        x_self(5) = self.vel_(2);

        const int N = robot_positions.rows(); // Number of robots

        // Step 1: h = λ₂ - λ₂_min (numerically)
        const double sigma_val = dmax * dmax * dmax * dmax / std::log(2.0); // σ = R_s^4 / ln(2)
        auto [lambda2_val, eigenvec] = getLambda2Internal(robot_positions);
        eigenvec = eigenvec / eigenvec.norm();
        double h = lambda2_val - epsilon;

        // The numeric lambda2 computation truncates graph weights to zero for pairs with dij > dmax.
        // The symbolic derivative path below does not encode that truncation and can overflow for far
        // pairs (exp(large positive)), producing inf/NaN in Ac/Bc. When far pairs are present, use a
        // finite-difference derivative path on the same numeric lambda2 function so the derivatives
        // remain consistent with the truncated graph model.
        const double rs2 = dmax * dmax;
        bool has_far_pairs = false;
        for (int i = 0; i < N && !has_far_pairs; ++i) {
            for (int j = i + 1; j < N; ++j) {
                const double dij2 = (robot_positions.row(i) - robot_positions.row(j)).squaredNorm();
                if (dij2 > rs2) {
                    has_far_pairs = true;
                    break;
                }
            }
        }

        if (has_far_pairs) {
            const double fd_step = 1e-3;
            const double inv_2h = 1.0 / (2.0 * fd_step);
            const double inv_h2 = 1.0 / (fd_step * fd_step);

            auto eval_h_from_positions = [&](const Eigen::MatrixXd& positions) -> double {
                auto [lambda2_fd, eigvec_fd] = getLambda2Internal(positions);
                (void)eigvec_fd;
                return lambda2_fd - epsilon;
            };

            Eigen::MatrixXd pos_px = robot_positions;
            Eigen::MatrixXd pos_mx = robot_positions;
            Eigen::MatrixXd pos_py = robot_positions;
            Eigen::MatrixXd pos_my = robot_positions;
            pos_px(self_idx, 0) += fd_step;
            pos_mx(self_idx, 0) -= fd_step;
            pos_py(self_idx, 1) += fd_step;
            pos_my(self_idx, 1) -= fd_step;

            const double h_px = eval_h_from_positions(pos_px);
            const double h_mx = eval_h_from_positions(pos_mx);
            const double h_py = eval_h_from_positions(pos_py);
            const double h_my = eval_h_from_positions(pos_my);

            const double dhx = (h_px - h_mx) * inv_2h;
            const double dhy = (h_py - h_my) * inv_2h;

            const double h_xx = (h_px - 2.0 * h + h_mx) * inv_h2;
            const double h_yy = (h_py - 2.0 * h + h_my) * inv_h2;

            Eigen::MatrixXd pos_pp = robot_positions;
            Eigen::MatrixXd pos_pm = robot_positions;
            Eigen::MatrixXd pos_mp = robot_positions;
            Eigen::MatrixXd pos_mm = robot_positions;
            pos_pp(self_idx, 0) += fd_step; pos_pp(self_idx, 1) += fd_step;
            pos_pm(self_idx, 0) += fd_step; pos_pm(self_idx, 1) -= fd_step;
            pos_mp(self_idx, 0) -= fd_step; pos_mp(self_idx, 1) += fd_step;
            pos_mm(self_idx, 0) -= fd_step; pos_mm(self_idx, 1) -= fd_step;
            const double h_pp = eval_h_from_positions(pos_pp);
            const double h_pm = eval_h_from_positions(pos_pm);
            const double h_mp = eval_h_from_positions(pos_mp);
            const double h_mm = eval_h_from_positions(pos_mm);
            const double h_xy = (h_pp - h_pm - h_mp + h_mm) / (4.0 * fd_step * fd_step);

            Eigen::VectorXd dh_dx = Eigen::VectorXd::Zero(STATE_VARS);
            dh_dx(0) = dhx;
            dh_dx(1) = dhy;

            Eigen::VectorXd f_x = Eigen::VectorXd::Zero(STATE_VARS);
            f_x(0) = x_self(3); // vx
            f_x(1) = x_self(4); // vy
            f_x(2) = x_self(5); // w
            const double lfh = dh_dx.dot(f_x);

            Eigen::Matrix2d H;
            H << h_xx, h_xy,
                 h_xy, h_yy;
            Eigen::Vector2d hess_term = H * Eigen::Vector2d(x_self(3), x_self(4));

            Eigen::VectorXd dlfh_dx = Eigen::VectorXd::Zero(STATE_VARS);
            dlfh_dx(0) = hess_term(0);
            dlfh_dx(1) = hess_term(1);
            dlfh_dx(3) = dh_dx(0);
            dlfh_dx(4) = dh_dx(1);

            const double lf2h = dlfh_dx.dot(f_x);

            Eigen::MatrixXd g = Eigen::MatrixXd::Zero(STATE_VARS, CONTROL_VARS);
            g(3, 0) = 1.0;
            g(4, 1) = 1.0;
            Eigen::VectorXd Ac = (dlfh_dx.transpose() * g).transpose();
            Ac(2) = 0.0;

            double psi1 = lfh + gamma * h;
            double Bc = lf2h + gamma * lfh + gamma * psi1;

            return std::make_pair(Ac, Bc);
        }

        initSymbolLists(N);
        GiNaC::matrix dh_dx_sym = compute_dh_dx(N, dmax, sigma_val);                                 // shape Nx2
        GiNaC::matrix dh_dx_ginac =
            matrixSubsMatrix(dh_dx_sym, robot_positions, eigenvec, Eigen::Vector2d::Zero(), *this);
        Eigen::VectorXd dh_dx = Eigen::VectorXd::Zero(STATE_VARS);
        dh_dx(0) = GiNaC::ex_to<GiNaC::numeric>(dh_dx_ginac(self_idx, 0)).to_double();
        dh_dx(1) = GiNaC::ex_to<GiNaC::numeric>(dh_dx_ginac(self_idx, 1)).to_double();

        // Step 3: L_f h = ∇h · f(x_self)
        Eigen::VectorXd f_x = Eigen::VectorXd::Zero(STATE_VARS);
        f_x(0) = x_self(3); // vx
        f_x(1) = x_self(4); // vy
        f_x(2) = x_self(5); // w
        double lfh = dh_dx.dot(f_x);
        Eigen::VectorXd dlfh_dx = compute_dLf_h_dx(dh_dx_sym, self_idx, robot_positions, eigenvec, x_self);

        //  Step 5: L_f² h = ∇(L_f h) · f
        double lf2h = dlfh_dx.dot(f_x);

        //  Step 6: L_g L_f h = ∇(L_f h) · g
        Eigen::MatrixXd g = Eigen::MatrixXd::Zero(STATE_VARS, CONTROL_VARS);
        g(3, 0) = 1.0;
        g(4, 1) = 1.0;
        Eigen::VectorXd Ac = (dlfh_dx.transpose() * g).transpose(); // size = 3
        Ac(2) = 0.0;

        // Step 7: Bc = L_f² h + L_f(α(h)) + α(L_f h + α(h)), where α is a class of K functions
        double psi1 = lfh + gamma * h; // psi1 = L_f h + alpha1(h), assuming linear alpha1
        double Bc = lf2h               // L_f^2 h
                    + gamma * lfh      // Assuming linear alpha11: L_f(α(h)) = γ L_f h
                    + gamma * psi1;    // Assuming linear alpha2:
        return std::make_pair(Ac, Bc);
    }

    // Get the minimum distance constraint bound for the current state and agent
    // Parameters:
    //   state: Current state vector
    //   neighbor_state: Other agent state vector
    // Returns:
    //   Bound value for the minimum distance constraint
    double ConnectivityCBF::getSafetyBound(Eigen::VectorXd state, Eigen::VectorXd neighbor_state)
    {
        // Substitute numerical values and evaluate
        GiNaC::ex expr = valueSubs(Bc_safe, state, neighbor_state, *this);
        double Bc = GiNaC::ex_to<GiNaC::numeric>(expr).to_double();

        return Bc;
    }

    double ConnectivityCBF::getObstacleBound(const Eigen::VectorXd& state,
                                            const Eigen::VectorXd& obs_center,
                                            double r_eff) const
    {
        const Eigen::VectorXd neigh = makeStaticObstacleNeighbor(obs_center);

        GiNaC::ex expr = valueSubs(Bc_obs, state, neigh, *this);
        expr = GiNaC::subs(expr, robs == r_eff);
        expr = expr.evalf();
        double Bc = GiNaC::ex_to<GiNaC::numeric>(expr).to_double();
        // logger->info("bstacleBound: Bc_obs numeric = {}", Bc);
        // spdlog::info("[ObsCBF] use r_eff = {:.2f}", r_eff);
        return Bc;
    }

    double ConnectivityCBF::getCLFBound(Eigen::VectorXd state, Eigen::VectorXd neighbor_state)
    {
        GiNaC::ex expr = valueSubs(Bc_CLF, state, neighbor_state, *this);
        //std::ostringstream oss;
        //oss << expr;
        //logger->info("CLF Bc symbolic expression after subs: {}", oss.str());
        double Bc = GiNaC::ex_to<GiNaC::numeric>(expr).to_double();
        //logger->info("CLF Bc numeric value: {:.6f}", Bc);
        return Bc;
    }

    // Get the maximum distance constraint bound for the current state and agent
    // Parameters:
    //   state: Current state vector
    //   neighbor_state: Other agent state vector
    // Returns:
    //   Bound value for the maximum distance constraint
    double ConnectivityCBF::getMaxDistBound(Eigen::VectorXd state, Eigen::VectorXd neighbor_state)
    {
        // Substitute numerical values and evaluate
        GiNaC::ex expr = valueSubs(Bc_connectivity, state, neighbor_state, *this);
        double Bc = GiNaC::ex_to<GiNaC::numeric>(expr).to_double();

        return Bc;
    }

    // Get the maximum velocity constraint bounds for the current state
    // Parameters:
    //   state: Current state vector
    // Returns:
    //   Vector of bound values for maximum velocity constraints
    Eigen::VectorXd ConnectivityCBF::getMaxVelBounds(Eigen::VectorXd state)
    {
        // Create dummy agent (not needed for velocity constraints)
        Eigen::VectorXd dummy_agent(6);
        dummy_agent.setZero();

        // Get bounds for each velocity component
        std::vector<GiNaC::ex> expressions(CONTROL_VARS);
        expressions[0] = valueSubs(Bc_v1_max, state, dummy_agent, *this);
        expressions[1] = valueSubs(Bc_v2_max, state, dummy_agent, *this);
        expressions[2] = valueSubs(Bc_v3_max, state, dummy_agent, *this);

        // Convert to Eigen vector
        Eigen::VectorXd Bs;
        Bs.resize(CONTROL_VARS);

        for (int i = 0; i < CONTROL_VARS; ++i)
        {
            Bs(i) = GiNaC::ex_to<GiNaC::numeric>(expressions[i]).to_double();
        }

        return Bs;
    }

    // Get the minimum velocity constraint bounds for the current state
    // Parameters:
    //   state: Current state vector
    // Returns:
    //   Vector of bound values for minimum velocity constraints
    Eigen::VectorXd ConnectivityCBF::getMinVelBounds(Eigen::VectorXd state)
    {
        // Create dummy agent (not needed for velocity constraints)
        Eigen::VectorXd dummy_agent(6);
        dummy_agent.setZero();

        // Get bounds for each velocity component
        std::vector<GiNaC::ex> expressions(CONTROL_VARS);
        expressions[0] = valueSubs(Bc_v1_min, state, dummy_agent, *this);
        expressions[1] = valueSubs(Bc_v2_min, state, dummy_agent, *this);
        expressions[2] = valueSubs(Bc_v3_min, state, dummy_agent, *this);

        // Convert to Eigen vector
        Eigen::VectorXd Bs;
        Bs.resize(CONTROL_VARS);

        for (int i = 0; i < CONTROL_VARS; ++i)
        {
            Bs(i) = GiNaC::ex_to<GiNaC::numeric>(expressions[i]).to_double();
        }

        return Bs;
    }

    // Set a custom alpha function for the CBFs
    // Parameters:
    //   newAlpha: New alpha function to use
    void ConnectivityCBF::setAlpha(std::function<GiNaC::ex(GiNaC::ex, double)> newAlpha)
    {
        alpha = newAlpha;
    }
}
