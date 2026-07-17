#ifndef CBF_CONNECTIVITY_CBF_H
#define CBF_CONNECTIVITY_CBF_H

#include <common/logging.hpp>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Sparse>
#include <functional>
#include <ginac/ginac.h>
#include <math/Types.h>
#include <model/DoubleIntegrator.h>
#include <vector>

namespace cbf {
    class ConnectivityCBF;
    GiNaC::ex     matrixSubs(GiNaC::matrix, Eigen::VectorXd, Eigen::VectorXd, const ConnectivityCBF&);
    GiNaC::ex     valueSubs (GiNaC::ex,     Eigen::VectorXd, Eigen::VectorXd, const ConnectivityCBF&);
    GiNaC::matrix matrixSubsMatrix(const GiNaC::matrix&,
                                       const Eigen::MatrixXd&,
                                       const Eigen::VectorXd&,
                                       const Eigen::Vector2d&,
                                       const ConnectivityCBF&);
    } // namespace cbf

namespace cbf
{
struct SlackConfig {
    bool safety_slack = false;              // Enable slack for safety constraints
    bool clf_slack = false;                 // Enable slack for CLF constraints  
    bool connectivity_slack = false;        // Enable slack for connectivity constraints
    double safety_slack_cost = 100000.0;    // Cost penalty for safety constraint violations
    double clf_slack_cost = 50000.0;        // Cost penalty for CLF constraint violations
    double connectivity_slack_cost = 25000.0; // Cost penalty for connectivity constraint violations
    double slack_decay_rate = 0.1;            // Slack decay rate over prediction horizon
};

template <typename T>
struct ConnectivityCBFParams {
    T dmin_, dmax_;
    SlackConfig slack_config_;
    T epsilon_;
};
    class ConnectivityCBF
    {
        friend GiNaC::ex     cbf::matrixSubs(GiNaC::matrix, Eigen::VectorXd, Eigen::VectorXd, const ConnectivityCBF&);
        friend GiNaC::ex     cbf::valueSubs (GiNaC::ex,     Eigen::VectorXd, Eigen::VectorXd, const ConnectivityCBF&);
        friend GiNaC::matrix cbf::matrixSubsMatrix(const GiNaC::matrix&,
                                                       const Eigen::MatrixXd&,
                                                       const Eigen::VectorXd&,
                                                       const Eigen::Vector2d&,
                                                       const ConnectivityCBF&);


    private:
        // Parameters
        double dmin, dmax;
        Eigen::VectorXd vmin, vmax;
        int STATE_VARS;
        int CONTROL_VARS;
        double gamma;
        double epsilon;
        // Symbols
        GiNaC::symbol px, py, th, vx, vy, w;                        // State for ego agent
        GiNaC::symbol px_n, py_n, vx_n, vy_n;                       // State for neighbor agent (omit th and w for simplicty)
        std::vector<GiNaC::symbol> px_list, py_list, eigenvec_list;
        // System dynamics
        GiNaC::matrix A, B, f, g;
        // States for the ego and neighbor agent
        GiNaC::matrix state, p_n, v_n;
        // Symbolic constraints and bounds
        GiNaC::matrix Ac_safe, Ac_connectivity, Ac_CLF;
        GiNaC::matrix Ac_v1_max, Ac_v2_max, Ac_v3_max;
        GiNaC::matrix Ac_v1_min, Ac_v2_min, Ac_v3_min;
        GiNaC::ex Bc_safe, Bc_connectivity, Bc_CLF;
        GiNaC::ex Bc_v1_max, Bc_v2_max, Bc_v3_max;
        GiNaC::ex Bc_v1_min, Bc_v2_min, Bc_v3_min;
        GiNaC::symbol robs;
        GiNaC::matrix Ac_obs;
        GiNaC::ex     Bc_obs;
        // Alpha function
        std::function<GiNaC::ex(GiNaC::ex, double)> alpha;
        // Internal initialization
        std::pair<GiNaC::matrix, GiNaC::ex> initSafetyCBF();
        std::pair<GiNaC::matrix, GiNaC::ex> initCLFCBF();
        std::pair<GiNaC::matrix, GiNaC::ex> initObstacleCBF();
        std::pair<GiNaC::matrix, GiNaC::ex> initVelCBF(GiNaC::ex bv);
        void initSymbolLists(int N);
        // Helpers for connectivity CBF
        GiNaC::matrix compute_dh_dx(int N, const GiNaC::ex &Rs, const GiNaC::ex &sigma);
        GiNaC::matrix compute_d2h_dx2(const GiNaC::matrix &dh_dx_sym, int self_idx);
        Eigen::VectorXd compute_dLf_h_dx(
            const GiNaC::matrix &dh_dx_sym,
            int self_idx,
            const Eigen::MatrixXd &robot_positions,
            const Eigen::VectorXd &eigenvec,
            const Eigen::VectorXd &x_self);
        std::pair<double, Eigen::VectorXd> getLambda2Internal(const Eigen::MatrixXd &robot_positions) const;
        double epsilon_{1e-6};

    public:
        using Vector3d = math::VectorDIM<double, 3>;
        static constexpr unsigned int DIM = 3U;
        using State = model::State<double, DIM>;
        ConnectivityCBF(double min_dist, double max_dist, Eigen::VectorXd vmin, Eigen::VectorXd vmax,
                        double epsilon_in = 0.1);
        ~ConnectivityCBF();
        // Basic constraints
        Eigen::VectorXd getSafetyConstraints(Eigen::VectorXd state, Eigen::VectorXd neighbor_state);
        double getSafetyBound(Eigen::VectorXd state, Eigen::VectorXd neighbor_state);
        double getMaxDistBound(Eigen::VectorXd state, Eigen::VectorXd neighbor_state);
        // Velocity constraints
        Eigen::MatrixXd getMaxVelContraints(Eigen::VectorXd state);
        Eigen::MatrixXd getMinVelContraints(Eigen::VectorXd state);
        Eigen::VectorXd getMaxVelBounds(Eigen::VectorXd state);
        Eigen::VectorXd getMinVelBounds(Eigen::VectorXd state);
        std::pair<Eigen::VectorXd, double> initConnCBF(const std::vector<State> &states, int self_idx);
        // Alpha setter
        void setAlpha(std::function<GiNaC::ex(GiNaC::ex, double)> newAlpha);
        double getEpsilon() const { return epsilon; }
        template <typename StateT>
        std::pair<double, Eigen::VectorXd> getLambda2(const std::vector<StateT> &states) const {
            Eigen::MatrixXd robot_positions(states.size(), 2);
            for (size_t i = 0; i < states.size(); ++i) {
                robot_positions(static_cast<Eigen::Index>(i), 0) = states[i].pos_(0);
                robot_positions(static_cast<Eigen::Index>(i), 1) = states[i].pos_(1);
            }
            return getLambda2Internal(robot_positions);
        }
        std::pair<double, Eigen::VectorXd> getLambda2(const Eigen::MatrixXd& robot_positions) const {
            return getLambda2Internal(robot_positions);
        }
        Eigen::VectorXd getCLFConstraints(Eigen::VectorXd state, Eigen::VectorXd neighbor_state);
        double getCLFBound(Eigen::VectorXd state, Eigen::VectorXd neighbor_state);
        double getDmax() const { return dmax; }
        Eigen::VectorXd getObstacleConstraints(const Eigen::VectorXd& x_self,
                                       const Eigen::VectorXd& obs_center,
                                       double r_eff) const;

        double getObstacleBound(const Eigen::VectorXd &x_self, const Eigen::VectorXd &obs_center, double r_eff) const;
    };
} // namespace cbf
#endif // CBF_CONNECTIVITY_CBF_H
