//
// Created by yutong on 8/4/25.
//

#ifndef MPC_CBF_CONNECTIVITYIMPCCBF_H
#define MPC_CBF_CONNECTIVITYIMPCCBF_H

#include <mpc_cbf/detail/ConnectivityCBF.h>
#include <math/Helpers.h>
#include <math/Obstacles.h>
#include <math/collision_shapes/CollisionShape.h>
#include <mpc_cbf/optimization/ConnectivityMPCCBFQPGenerator.h>
#include <memory>
#include <numeric>
#include <qpcpp/Problem.h>
#include <qpcpp/solvers/CPLEX.h>
#include <vector>

namespace mpc_cbf {
template <typename T, unsigned int DIM>
class ConnectivityIMPCCBF {
  public:
    using MPCCBFParams = typename mpc_cbf::ConnectivityMPCCBFQPOperations<T, DIM>::Params;
    using DoubleIntegrator =
        typename mpc_cbf::ConnectivityMPCCBFQPOperations<T, DIM>::DoubleIntegrator;
    using ConnectivityMPCCBFQPOperations = mpc_cbf::ConnectivityMPCCBFQPOperations<T, DIM>;
    using ConnectivityMPCCBFQPGenerator = mpc_cbf::ConnectivityMPCCBFQPGenerator<T, DIM>;
    using ConnectivityCBF =
        typename mpc_cbf::ConnectivityMPCCBFQPOperations<T, DIM>::ConnectivityCBF;
    using State = typename mpc_cbf::ConnectivityMPCCBFQPOperations<T, DIM>::State;
    using TuningParams = mpc::TuningParams<T>;

    using SingleParameterPiecewiseCurve = splines::SingleParameterPiecewiseCurve<T, DIM>;
    using VectorDIM = math::VectorDIM<T, DIM>;
    using Vector = math::Vector<T>;

    using Matrix = math::Matrix<T>;
    using CollisionShape = math::CollisionShape<T, DIM>;
    using Problem = qpcpp::Problem<T>;
    using CPLEXSolver = qpcpp::CPLEXSolver<T>;
    using SolveStatus = qpcpp::SolveStatus;
    using StaticObstacle = math::SphereObstacle<T, DIM>;

    struct IMPCParams {
        int cbf_horizon_;
        int impc_iter_;
        mpc_cbf::SlackConfig slack_config_;
    };

    struct Params {
        MPCCBFParams& mpc_cbf_params;
        IMPCParams& impc_params;
        T obs_safety_{0};
        T robot_radius_{0};
    };
    
    void setObstacles(const std::vector<StaticObstacle>& obs) {
        obstacles_ = obs;
    }
    void setEnableConnectivityCLF(bool enable) { enable_connectivity_clf_ = enable; }
    void setEnableSlackGating(bool enable) { enable_slack_gating_ = enable; }
    void setSlackGatingTransitionWidth(T width) { blend_transition_width_ = std::max(static_cast<T>(0), width); }

    ConnectivityIMPCCBF(Params& p, std::shared_ptr<DoubleIntegrator> model_ptr,
                        std::shared_ptr<ConnectivityCBF> connectivity_cbf_ptr,
                        std::shared_ptr<const CollisionShape> collision_shape_ptr,
                        int num_neighbors = 0);
    ~ConnectivityIMPCCBF() = default;

    bool optimize(std::vector<SingleParameterPiecewiseCurve>& result_curve,
                  const std::vector<State>& current_states, size_t self_idx,
                  const Vector& ref_positions,
                  const std::vector<std::shared_ptr<SingleParameterPiecewiseCurve>>* neighbor_pred_traj_ptrs,
                  const std::vector<double>* neighbor_traj_eval_ts,
                  T lambda2_value);

    void resetProblem();

  private:
    TuningParams mpc_tuning_;
    VectorDIM v_min_;
    VectorDIM v_max_;
    VectorDIM a_min_;
    VectorDIM a_max_;

    Vector ts_samples_;
    T h_;
    int k_hor_;
    Vector h_samples_;
    T epsilon_;
    T blend_transition_width_{};
    T gate_phi_min_{};
    ConnectivityMPCCBFQPGenerator qp_generator_;
    // the derivative degree that the resulting trajectory must be
    // continuous upto.
    uint64_t bezier_continuity_upto_degree_;
    std::shared_ptr<const CollisionShape> collision_shape_ptr_;
    int impc_iter_;
    int cbf_horizon_;
    T slack_cost_;
    T slack_decay_rate_;
    bool slack_mode_;
    std::vector<StaticObstacle> obstacles_;
    T obs_safety_{0};
    T robot_radius_{0};
    bool enable_connectivity_clf_{true};
    bool enable_slack_gating_{true};
    enum class ConstraintMode { Connectivity, CLF, Safety };
    ConstraintMode current_mode_{ConstraintMode::Safety};

    mpc_cbf::SlackConfig slack_config_{};

    State makeStaticObstacleState(const StaticObstacle& obstacle) const;
    T obstacleEffectiveRadius(const StaticObstacle& obstacle) const;
    T computeConnectivityBlendWeight(T lambda2) const;
};

} // namespace mpc_cbf

#endif // MPC_CBF_CONNECTIVITYIMPCCBF_H
