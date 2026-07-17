//
// Created by yutong on 8/4/25.
//
#include <algorithm>
#include <cmath>
#include <limits>
#include <mpc_cbf/controller/ConnectivityIMPCCBF.h>
#include <mpc_cbf/detail/ConnectivityCBF.h>
#include <spdlog/spdlog.h>

namespace mpc_cbf {
template <typename T, unsigned int DIM>
ConnectivityIMPCCBF<T, DIM>::ConnectivityIMPCCBF(Params &p, std::shared_ptr<DoubleIntegrator> model_ptr,
                                                 std::shared_ptr<ConnectivityCBF> connectivity_cbf_ptr,
                                                 std::shared_ptr<const CollisionShape> collision_shape_ptr,
                                                 int num_neighbors)
    : bezier_continuity_upto_degree_(p.mpc_cbf_params.piecewise_bezier_params.bezier_continuity_upto_degree_),
      collision_shape_ptr_(collision_shape_ptr),
      qp_generator_(std::make_unique<ConnectivityMPCCBFQPOperations>(p.mpc_cbf_params, model_ptr, connectivity_cbf_ptr),
                    num_neighbors, p.impc_params.slack_config_),
      epsilon_(p.mpc_cbf_params.connectivity_cbf_params.epsilon_) {
    // impc params
    impc_iter_ = p.impc_params.impc_iter_;
    cbf_horizon_ = p.impc_params.cbf_horizon_;
    slack_config_ = p.impc_params.slack_config_;

    // load mpc tuning params
    mpc_tuning_ = p.mpc_cbf_params.mpc_params.tuning_;
    v_min_ = p.mpc_cbf_params.mpc_params.limits_.v_min_;
    v_max_ = p.mpc_cbf_params.mpc_params.limits_.v_max_;
    a_min_ = p.mpc_cbf_params.mpc_params.limits_.a_min_;
    a_max_ = p.mpc_cbf_params.mpc_params.limits_.a_max_;

    const T h = p.mpc_cbf_params.mpc_params.h_;
    const T Ts = p.mpc_cbf_params.mpc_params.Ts_;

    // control sequence U control point coefficient
    const int u_interp = static_cast<int>(h / Ts);
    ts_samples_ = Vector::LinSpaced(u_interp, 0, h - Ts);

    // for position prediction
    h_ = h;
    k_hor_ = p.mpc_cbf_params.mpc_params.k_hor_;
    h_samples_ = Vector::LinSpaced(k_hor_, 0, static_cast<T>(k_hor_ - 1) * h_);
    obs_safety_ = p.obs_safety_;
    robot_radius_ = p.robot_radius_;
    blend_transition_width_ = static_cast<T>(0.1);
    gate_phi_min_ = static_cast<T>(0.001);
}

template <typename T, unsigned int DIM>
bool ConnectivityIMPCCBF<T, DIM>::optimize(
    std::vector<SingleParameterPiecewiseCurve> &result_curves, const std::vector<State> &current_states,
    size_t self_idx, const Vector &ref_positions,
    const std::vector<std::shared_ptr<SingleParameterPiecewiseCurve>> *neighbor_pred_traj_ptrs,
    const std::vector<double> *neighbor_traj_eval_ts, T lambda2_value) {
    bool success = true;
    assert(impc_iter_ >= 1);

    // Build per-call views used by different constraint families.
    // other_robot_states stores full neighbor states for pairwise safety/CLF terms.
    const State &current_state = current_states.at(self_idx);
    const VectorDIM &current_pos = current_state.pos_;
    const VectorDIM &current_vel = current_state.vel_;
    std::vector<Vector> other_robot_states;
    other_robot_states.reserve(current_states.size() - 1);
    std::vector<size_t> other_robot_global_indices;
    other_robot_global_indices.reserve(current_states.size() - 1);
    for (size_t i = 0; i < current_states.size(); ++i) {
        Vector robot_state(2 * DIM);
        robot_state << current_states[i].pos_, current_states[i].vel_;

        if (i != self_idx) {
            other_robot_states.push_back(robot_state);
            other_robot_global_indices.push_back(i);
        }
    }
    Vector state(2 * DIM);
    state << current_pos, current_vel;

    const size_t num_neighbors = other_robot_states.size();
    std::vector<size_t> idx(num_neighbors);
    std::iota(idx.begin(), idx.end(), 0);

    std::vector<T> distances(num_neighbors);
    for (size_t i = 0; i < num_neighbors; ++i) {
        constexpr size_t spatial_dims = 2;
        VectorDIM other_robot_pos = other_robot_states[i].head(DIM);
        distances[i] = (other_robot_pos.head(spatial_dims) - current_pos.head(spatial_dims)).norm();
    }

    std::sort(idx.begin(), idx.end(), [&distances](size_t a, size_t b) { return distances[a] < distances[b]; });

    std::vector<double> safety_weights(num_neighbors);
    std::vector<double> clf_weights(num_neighbors);

    // Rank neighbors by proximity and decay slack weights by rank so closer neighbors are
    // penalized more strongly when constraints are relaxed.
    for (size_t i = 0; i < num_neighbors; ++i) {
        const T decay = std::pow(slack_config_.slack_decay_rate, static_cast<T>(i));
        safety_weights[idx[i]] = slack_config_.safety_slack_cost * decay;
        clf_weights[idx[i]] = slack_config_.clf_slack_cost * decay;
    }

    // In the default mode, blend connectivity-CBF vs CLF slack pressure from lambda2.
    // No-gating ablation keeps both slack costs at their configured base magnitudes.
    const bool use_slack_gating = enable_connectivity_clf_ && enable_slack_gating_;
    const T connectivity_weight = use_slack_gating ? computeConnectivityBlendWeight(lambda2_value)
                                                   : static_cast<T>(1);
    const T clf_weight = enable_connectivity_clf_
                             ? (use_slack_gating ? static_cast<T>(1) - connectivity_weight : static_cast<T>(1))
                             : static_cast<T>(0);
    std::vector<double> gated_clf_weights(num_neighbors);
    for (size_t i = 0; i < num_neighbors; ++i) {
        gated_clf_weights[i] = static_cast<double>(clf_weight) * clf_weights[i];
    }
    std::vector<double> gated_connectivity_weights = {static_cast<double>(connectivity_weight) *
                                                      slack_config_.connectivity_slack_cost};

    for (size_t iter = 0; iter < impc_iter_; ++iter) {
        // Rebuild the QP from scratch every iMPC iteration.
        resetProblem();

        size_t num_pieces = qp_generator_.piecewise_mpc_qp_generator_ptr()->numPieces();
        qp_generator_.piecewise_mpc_qp_generator_ptr()->addPositionErrorPenaltyCost(current_state, ref_positions);

        for (size_t d = 1; d <= bezier_continuity_upto_degree_; ++d) {
            qp_generator_.piecewise_mpc_qp_generator_ptr()->addIntegratedSquaredDerivativeCost(d, mpc_tuning_.w_u_eff_);
        }

        qp_generator_.piecewise_mpc_qp_generator_ptr()->addEvalConstraint(0, 0, current_pos);
        qp_generator_.piecewise_mpc_qp_generator_ptr()->addEvalConstraint(0, 1, current_vel);

        for (size_t piece_index = 0; piece_index < num_pieces - 1; ++piece_index) {
            for (size_t d = 0; d <= bezier_continuity_upto_degree_; ++d) {
                qp_generator_.piecewise_mpc_qp_generator_ptr()->addContinuityConstraint(piece_index, d);
            }
        }

        if (iter == 0) {
            // No fresh Bezier trajectory is available yet on the first iteration.
            // Use constant-velocity rollout as the nominal prediction for obstacle CBFs.
            T slack_value = 0;
            for (size_t i = 0; i < num_neighbors; ++i) {
                qp_generator_.addSafetyCBFConstraint(state, other_robot_states[i], i, slack_value);
            }

            std::vector<State> pred0;
            pred0.resize(cbf_horizon_);
            for (size_t k = 0; k < cbf_horizon_; ++k) {
                const T tk = h_ * static_cast<T>(k);
                pred0[k].pos_ = current_pos + current_vel * tk;
                pred0[k].vel_ = current_vel;
            }
            const size_t neighbor_base = num_neighbors;
            for (size_t j = 0; j < obstacles_.size(); ++j) {
                const State obs_state = makeStaticObstacleState(obstacles_[j]);
                const T r_eff = obstacleEffectiveRadius(obstacles_[j]);
                qp_generator_.addPredSafetyCBFConstraintsAgainstStaticObstacle(pred0, obs_state, r_eff,
                                                                               neighbor_base + j);
            }

            qp_generator_.addConnectivityConstraint(current_states, self_idx, 0);
            if (enable_connectivity_clf_) {
                for (size_t i = 0; i < num_neighbors; ++i) {
                    qp_generator_.addCLFConstraint(state, other_robot_states[i], i, slack_value);
                }
            }
        } else if (iter > 0 && success) {
            // Use the previous iteration's solved Bezier as the nominal trajectory.
            std::vector<State> pred_states;
            pred_states.reserve(cbf_horizon_);
            for (size_t k = 0; k < cbf_horizon_; ++k) {
                State pred_state;
                pred_state.pos_ = result_curves.back().eval(h_samples_(k), 0);
                pred_state.vel_ = result_curves.back().eval(h_samples_(k), 1);
                pred_states.push_back(pred_state);
            }

            std::vector<std::vector<State>> pred_robot_states(cbf_horizon_, current_states);
            for (size_t k = 0; k < cbf_horizon_; ++k) {
                pred_robot_states[k][self_idx] = pred_states[k];
            }
            for (size_t i = 0; i < num_neighbors; ++i) {
                const size_t neighbor_global_idx = other_robot_global_indices[i];
                const bool has_neighbor_curve = neighbor_pred_traj_ptrs != nullptr &&
                                                neighbor_traj_eval_ts != nullptr &&
                                                neighbor_global_idx < neighbor_pred_traj_ptrs->size() &&
                                                neighbor_global_idx < neighbor_traj_eval_ts->size() &&
                                                (*neighbor_pred_traj_ptrs)[neighbor_global_idx] != nullptr;
                for (size_t k = 0; k < cbf_horizon_; ++k) {
                    VectorDIM neighbor_pred_pos = VectorDIM::Zero();
                    VectorDIM neighbor_pred_vel = pred_robot_states[k][neighbor_global_idx].vel_;
                    if (has_neighbor_curve) {
                        const auto &neighbor_curve = (*neighbor_pred_traj_ptrs)[neighbor_global_idx];
                        double sample_t =
                            (*neighbor_traj_eval_ts)[neighbor_global_idx] + static_cast<double>(h_samples_(k));
                        if (sample_t > neighbor_curve->max_parameter()) {
                            sample_t = neighbor_curve->max_parameter();
                        }
                        neighbor_pred_pos = neighbor_curve->eval(sample_t, 0);
                        neighbor_pred_vel = neighbor_curve->eval(sample_t, 1);
                    } else {
                        // Fallback when neighbor plans are unavailable.
                        const VectorDIM neighbor_pos = other_robot_states[i].template head<DIM>();
                        const VectorDIM neighbor_vel = other_robot_states[i].template segment<DIM>(DIM);
                        const T tk = h_ * static_cast<T>(k);
                        neighbor_pred_pos = neighbor_pos + neighbor_vel * tk;
                        neighbor_pred_vel = neighbor_vel;
                    }
                    pred_robot_states[k][neighbor_global_idx].pos_ = neighbor_pred_pos;
                    pred_robot_states[k][neighbor_global_idx].vel_ = neighbor_pred_vel;
                }
            }

            for (size_t i = 0; i < num_neighbors; ++i) {
                qp_generator_.addPredSafetyCBFConstraints(pred_states, other_robot_states[i], i);
            }

            const size_t neighbor_base = num_neighbors;
            for (size_t j = 0; j < obstacles_.size(); ++j) {
                const State obs_state = makeStaticObstacleState(obstacles_[j]);
                const T r_eff = obstacleEffectiveRadius(obstacles_[j]);

                qp_generator_.addPredSafetyCBFConstraintsAgainstStaticObstacle(pred_states, obs_state, r_eff,
                                                                               neighbor_base + j);
            }

            qp_generator_.addPredConnectivityConstraints(pred_robot_states, self_idx, 0);
            if (enable_connectivity_clf_) {
                for (size_t i = 0; i < num_neighbors; ++i) {
                    qp_generator_.addPredCLFConstraints(pred_states, other_robot_states[i], i);
                }
            }
        }

        // Add gated slack penalties after constraints are assembled.
        if (slack_config_.safety_slack && !qp_generator_.safety_slack_variables_.empty()) {
            qp_generator_.addSlackCost(safety_weights, qp_generator_.safety_slack_variables_);
        }
        if (enable_connectivity_clf_ && slack_config_.clf_slack && !qp_generator_.clf_slack_variables_.empty()) {
            qp_generator_.addSlackCost(gated_clf_weights, qp_generator_.clf_slack_variables_);
        }
        if (slack_config_.connectivity_slack && !qp_generator_.connectivity_slack_variables_.empty()) {
            qp_generator_.addSlackCost(gated_connectivity_weights, qp_generator_.connectivity_slack_variables_);
        }

        qp_generator_.piecewise_mpc_qp_generator_ptr()->addEvalBoundConstraints(2, a_min_, a_max_);
        qp_generator_.piecewise_mpc_qp_generator_ptr()->addEvalBoundConstraints(1, v_min_, v_max_);

        // Solve and keep the latest curve as warm-start information for the next iMPC iteration.
        Problem &problem = qp_generator_.problem();
        CPLEXSolver cplex_solver;
        SolveStatus solve_status = cplex_solver.solve(problem);
        if (solve_status == SolveStatus::OPTIMAL) {
            success = true;
            result_curves.push_back(qp_generator_.piecewise_mpc_qp_generator_ptr()->generateCurveFromSolution());
        } else {
            success = false;
            spdlog::warn("QP failed: status={}", qpcpp::SolveStatusToStr(solve_status));
        }
    }

    return success;
}

template <typename T, unsigned int DIM>
typename ConnectivityIMPCCBF<T, DIM>::State
ConnectivityIMPCCBF<T, DIM>::makeStaticObstacleState(const StaticObstacle &obstacle) const {
    State obstacle_state;
    obstacle_state.pos_ = obstacle.center;
    obstacle_state.vel_.setZero();
    return obstacle_state;
}

template <typename T, unsigned int DIM>
T ConnectivityIMPCCBF<T, DIM>::obstacleEffectiveRadius(const StaticObstacle &obstacle) const {
    return obstacle.radius + robot_radius_ + obs_safety_;
}

template <typename T, unsigned int DIM> T ConnectivityIMPCCBF<T, DIM>::computeConnectivityBlendWeight(T lambda2) const {
    if (blend_transition_width_ <= std::numeric_limits<T>::epsilon()) {
        return lambda2 > epsilon_ ? static_cast<T>(1) - gate_phi_min_ : gate_phi_min_;
    }

    const T normalized = (lambda2 - epsilon_) / blend_transition_width_;
    const T phi = static_cast<T>(0.5) * (static_cast<T>(1) + std::tanh(normalized));
    return std::clamp(phi, gate_phi_min_, static_cast<T>(1) - gate_phi_min_);
}

template <typename T, unsigned int DIM> void ConnectivityIMPCCBF<T, DIM>::resetProblem() {
    qp_generator_.problem().resetProblem();
    current_mode_ = ConstraintMode::Safety;
}

template class ConnectivityIMPCCBF<double, 3U>;
} // namespace mpc_cbf
