//
// Created on 4/10/25.
//

#include <cbf/controller/ConnectivityControl.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace cbf {
auto logger = common::initializeLogging();

template <typename T, unsigned int DIM>
ConnectivityControl<T, DIM>::ConnectivityControl(std::shared_ptr<ConnectivityCBF> cbf,
                                                 const SlackConfig& slack_config,
                                                 size_t num_neighbors)
    : qp_generator_(cbf, slack_config, num_neighbors),
      slack_config_(slack_config),
      num_neighbors_(num_neighbors),
      cbf_(cbf),
      epsilon_(cbf ? static_cast<T>(cbf->getEpsilon()) : T(0.1)) {}

template <typename T, unsigned int DIM>
bool ConnectivityControl<T, DIM>::optimize(VectorDIM& cbf_u, const VectorDIM& desired_u,
                                           const std::vector<State>& current_states, size_t self_idx,
                                           const VectorDIM& u_min, const VectorDIM& u_max,
                                           T lambda2_value) {
    qp_generator_.resetProblem();

    const State& current_state = current_states.at(self_idx);
    Vector state(2 * DIM);
    state << current_state.pos_, current_state.vel_;

    std::vector<Vector> other_robot_states;
    other_robot_states.reserve(current_states.size() - 1);
    for (size_t i = 0; i < current_states.size(); ++i) {
        if (i == self_idx) {
            continue;
        }
        Vector neighbor_state(2 * DIM);
        neighbor_state << current_states[i].pos_, current_states[i].vel_;
        other_robot_states.push_back(neighbor_state);
    }
    const size_t num_neighbors = other_robot_states.size();

    if (!std::isfinite(lambda2_value) && cbf_) {
        lambda2_value = static_cast<T>(cbf_->getLambda2(current_states).first);
    }

    std::vector<size_t> idx(num_neighbors);
    std::iota(idx.begin(), idx.end(), 0);
    std::vector<T> distances(num_neighbors, T(0));
    for (size_t i = 0; i < num_neighbors; ++i) {
        constexpr size_t spatial_dims = 2;
        const VectorDIM other_robot_pos = other_robot_states[i].head(DIM);
        distances[i] = (other_robot_pos.head(spatial_dims) - current_state.pos_.head(spatial_dims)).norm();
    }
    std::sort(idx.begin(), idx.end(), [&distances](size_t a, size_t b) { return distances[a] < distances[b]; });

    std::vector<T> safety_weights(num_neighbors, T(0));
    std::vector<T> clf_weights(num_neighbors, T(0));
    for (size_t rank = 0; rank < num_neighbors; ++rank) {
        const T decay = std::pow(static_cast<T>(slack_config_.slack_decay_rate), static_cast<T>(rank));
        safety_weights[idx[rank]] = static_cast<T>(slack_config_.safety_slack_cost) * decay;
        clf_weights[idx[rank]] = static_cast<T>(slack_config_.clf_slack_cost) * decay;
    }

    const T connectivity_weight =
        enable_connectivity_clf_ ? computeConnectivityBlendWeight(lambda2_value) : static_cast<T>(1);
    const T clf_weight = enable_connectivity_clf_ ? static_cast<T>(1) - connectivity_weight : static_cast<T>(0);
    std::vector<T> gated_clf_weights(num_neighbors, T(0));
    for (size_t i = 0; i < num_neighbors; ++i) {
        gated_clf_weights[i] = clf_weight * clf_weights[i];
    }
    const std::vector<T> gated_connectivity_weights = {
        connectivity_weight * static_cast<T>(slack_config_.connectivity_slack_cost)};

    // Add cost terms
    qp_generator_.addDesiredControlCost(desired_u);

    // add constraints

    // Add safety constraints
    for (size_t i = 0; i < num_neighbors; ++i) {
        qp_generator_.addSafetyConstraint(state, other_robot_states[i], i);
    }
    const size_t obstacle_base = num_neighbors;
    for (size_t j = 0; j < obstacles_.size(); ++j) {
        const VectorDIM& obs_center = obstacles_[j].first;
        const T r_eff = obstacles_[j].second + robot_radius_ + obs_safety_;
        const T slack_value = T(0);

        qp_generator_.addSafetyCBFConstraintAgainstStaticObstacle(
            state, obs_center, r_eff, obstacle_base + j, slack_value);
    }

    // Add velocity and acceleration constraints
    qp_generator_.addMinVelConstraints(state);
    qp_generator_.addMaxVelConstraints(state);
    qp_generator_.addControlBoundConstraint(u_min, u_max);

    qp_generator_.addConnConstraint(current_states, self_idx);

    if (enable_connectivity_clf_) {
        for (size_t i = 0; i < num_neighbors; ++i) {
            qp_generator_.addCLFConstraint(state, other_robot_states[i], i);
        }
    }

    if (slack_config_.safety_slack && !qp_generator_.safety_slack_variables_.empty()) {
        qp_generator_.addSlackCost(safety_weights, qp_generator_.safety_slack_variables_);
    }
    if (enable_connectivity_clf_ && slack_config_.clf_slack && !qp_generator_.clf_slack_variables_.empty()) {
        qp_generator_.addSlackCost(gated_clf_weights, qp_generator_.clf_slack_variables_);
    }
    if (slack_config_.connectivity_slack && !qp_generator_.connectivity_slack_variables_.empty()) {
        qp_generator_.addSlackCost(gated_connectivity_weights, qp_generator_.connectivity_slack_variables_);
    }

    // solve QP
    Problem& problem = qp_generator_.problem();
    CPLEXSolver cplex_solver;
    SolveStatus solve_status = cplex_solver.solve(problem);
    bool success;
    if (solve_status == SolveStatus::OPTIMAL) {
        success = true;
    } else {
        success = false;
    }

    cbf_u = qp_generator_.generatorCBFControlInput();
    return success;
}

template <typename T, unsigned int DIM>
T ConnectivityControl<T, DIM>::computeConnectivityBlendWeight(T lambda2) const {
    if (blend_transition_width_ <= std::numeric_limits<T>::epsilon()) {
        return lambda2 > epsilon_ ? static_cast<T>(1) - gate_phi_min_ : gate_phi_min_;
    }

    const T normalized = (lambda2 - epsilon_) / blend_transition_width_;
    const T phi = static_cast<T>(0.5) * (static_cast<T>(1) + std::tanh(normalized));
    return std::clamp(phi, gate_phi_min_, static_cast<T>(1) - gate_phi_min_);
}

// Explicit template instantiation
template class ConnectivityControl<double, 3U>;

} // namespace cbf
