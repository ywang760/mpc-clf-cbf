//
// Created by yutong on 8/4/25.
//

#include <mpc_cbf/optimization/ConnectivityMPCCBFQPOperations.h>
#include <spdlog/spdlog.h>
#include <cassert>

namespace mpc_cbf {
auto logger = spdlog::default_logger();
template <typename T, unsigned int DIM>
ConnectivityMPCCBFQPOperations<T, DIM>::ConnectivityMPCCBFQPOperations(
    Params& p, std::shared_ptr<DoubleIntegrator> model_ptr,
    std::shared_ptr<ConnectivityCBF> connectivity_cbf_ptr)
    : MPCCBFQPOperationsBase<T, DIM>(model_ptr), connectivity_cbf_ptr_(connectivity_cbf_ptr) {
    // mpc operations
    typename PiecewiseBezierMPCQPOperations::Params bezier_mpc_p = {p.piecewise_bezier_params,
                                                                    p.mpc_params};
    this->piecewise_mpc_operations_ptr_ =
        std::make_unique<PiecewiseBezierMPCQPOperations>(bezier_mpc_p, model_ptr);

    // mpc params
    this->h_ = p.mpc_params.h_;
    this->k_hor_ = p.mpc_params.k_hor_;
    this->mpc_tuning_ = p.mpc_params.tuning_;
    // control input predict
    this->U_basis_ =
        this->piecewise_mpc_operations_ptr_->U_basis(); // [3K, num_piece*dim*num_control_pts]
}

template <typename T, unsigned int DIM>
typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint
ConnectivityMPCCBFQPOperations<T, DIM>::safetyCBFConstraint(const Vector& current_state,
                                                            const Vector& neighbor_state,
                                                            T slack_value) {
    // Use connectivity_cbf_ptr_ for proper constraint generation
    Vector a = connectivity_cbf_ptr_->getSafetyConstraints(current_state, neighbor_state);
    T b = connectivity_cbf_ptr_->getSafetyBound(current_state, neighbor_state);

    Vector A0 = Vector::Zero(DIM * this->k_hor_); // [3K, 1]
    A0.segment(0, DIM) = a;
    Row A_control_pts = -1.0 * A0.transpose() * this->U_basis_;

    return LinearConstraint(A_control_pts, std::numeric_limits<T>::lowest(), b + slack_value);
}

template <typename T, unsigned int DIM>
typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint
ConnectivityMPCCBFQPOperations<T, DIM>::connectivityConstraint(const std::vector<State> &robot_states,
                                                               std::size_t self_idx, T slack_value) {
    // Extract the required connectivity inputs (positions + self full state) inside ConnectivityCBF.
    auto [Ac, Bc] = connectivity_cbf_ptr_->initConnCBF(robot_states, static_cast<int>(self_idx));

    Vector A0 = Vector::Zero(DIM * this->k_hor_);
    A0.segment(0, DIM) = Ac;
    Row A_control_pts = -1.0 * A0.transpose() * this->U_basis_;

    return LinearConstraint(A_control_pts, std::numeric_limits<T>::lowest(), Bc + slack_value);
}

template <typename T, unsigned int DIM>
typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint
ConnectivityMPCCBFQPOperations<T, DIM>::clfConstraint(const Vector& current_state,
                                                      const Vector& neighbor_state, T slack_value) {
    Vector a = connectivity_cbf_ptr_->getCLFConstraints(current_state, neighbor_state);
    T b = -1.0 * connectivity_cbf_ptr_->getCLFBound(current_state, neighbor_state);

    Vector A0 = Vector::Zero(DIM * this->k_hor_);
    A0.segment(0, DIM) = a;
    Row A_control_pts = 1.0 * A0.transpose() * this->U_basis_;
    return LinearConstraint(A_control_pts, std::numeric_limits<T>::lowest(), b + slack_value);
}

template <typename T, unsigned int DIM>
std::vector<typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint>
ConnectivityMPCCBFQPOperations<T, DIM>::predSafetyCBFConstraints(
    const std::vector<State>& pred_states, const Vector& neighbor_state) {
    std::vector<LinearConstraint> linear_constraints;
    for (size_t k = 0; k < pred_states.size(); ++k) {
        const State& pred_state = pred_states.at(k);
        Vector state(2 * DIM);
        state << pred_state.pos_, pred_state.vel_;

        // Use connectivity_cbf_ptr_ for proper constraint generation
        Vector ak = connectivity_cbf_ptr_->getSafetyConstraints(state, neighbor_state);
        T bk = connectivity_cbf_ptr_->getSafetyBound(state, neighbor_state);

        Vector Ak = Vector::Zero(DIM * this->k_hor_);
        Ak.segment(k * DIM, DIM) = ak;
        Row Ak_control_pts = -1.0 * Ak.transpose() * this->U_basis_;
        linear_constraints.push_back(
            LinearConstraint(Ak_control_pts, std::numeric_limits<T>::lowest(), bk));
    }
    return linear_constraints;
}

template <typename T, unsigned int DIM>
typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint
ConnectivityMPCCBFQPOperations<T, DIM>::safetyCBFConstraintAgainstStaticObstacle(
    const Vector& x_self,
    const State&  obs_state,   // pos = center, vel = 0
    T r_eff,
    T slack_value)
{
    // Vector getObstacleConstraints(const Vector& x_self,
    //                               const VectorDIM& obs_center, T r_eff) const;
    // T      getObstacleBound      (const Vector& x_self,
    //                               const VectorDIM& obs_center, T r_eff) const;

    const VectorDIM& c = obs_state.pos_;
    Vector a = connectivity_cbf_ptr_->getObstacleConstraints(x_self, c, r_eff);
    T b = connectivity_cbf_ptr_->getObstacleBound(x_self, c, r_eff);
    Vector A0 = Vector::Zero(DIM * this->k_hor_);
    A0.segment(0, DIM) = a;

    Row A_control_pts = -1.0 * A0.transpose() * this->U_basis_;
    return LinearConstraint(A_control_pts, std::numeric_limits<T>::lowest(), b + slack_value);
}

template <typename T, unsigned int DIM>
std::vector<typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint>
ConnectivityMPCCBFQPOperations<T, DIM>::predConnectivityConstraints(
    const std::vector<std::vector<State>> &pred_robot_states, std::size_t self_idx) {
    std::vector<LinearConstraint> linear_constraints;
    for (size_t k = 0; k < pred_robot_states.size(); ++k) {
        auto [Ac, Bc] = connectivity_cbf_ptr_->initConnCBF(pred_robot_states[k], static_cast<int>(self_idx));

        Vector Ak = Vector::Zero(DIM * this->k_hor_);
        Ak.segment(k * DIM, DIM) = Ac;
        Row Ak_control_pts = -1.0 * Ak.transpose() * this->U_basis_;
        linear_constraints.push_back(
            LinearConstraint(Ak_control_pts, std::numeric_limits<T>::lowest(), Bc));
    }
    return linear_constraints;
}

template <typename T, unsigned int DIM>
std::vector<typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint>
ConnectivityMPCCBFQPOperations<T, DIM>::predCLFConstraints(const std::vector<State>& pred_states,
                                                           const Vector& neighbor_state) {
    std::vector<LinearConstraint> linear_constraints;
    for (size_t k = 0; k < pred_states.size(); ++k) {
        const State& pred_state = pred_states.at(k);
        Vector state(2 * DIM);
        state << pred_state.pos_, pred_state.vel_;

        Vector ak = connectivity_cbf_ptr_->getCLFConstraints(state, neighbor_state);
        T bk = -1.0 * connectivity_cbf_ptr_->getCLFBound(state, neighbor_state);

        Vector Ak = Vector::Zero(DIM * this->k_hor_);
        Ak.segment(k * DIM, DIM) = ak;
        Row Ak_control_pts = 1.0 * Ak.transpose() * this->U_basis_;
        linear_constraints.push_back(
            LinearConstraint(Ak_control_pts, std::numeric_limits<T>::lowest(), bk));
    }
    return linear_constraints;
}

template <typename T, unsigned int DIM>
std::vector<typename ConnectivityMPCCBFQPOperations<T, DIM>::LinearConstraint>
ConnectivityMPCCBFQPOperations<T, DIM>::predSafetyCBFConstraintsAgainstStaticObstacle(
    const std::vector<State>& x_self_pred,
    const State&              obs_state,
    T                         r_eff)
{
    std::vector<LinearConstraint> linear_constraints;
    linear_constraints.reserve(x_self_pred.size());

    const VectorDIM& c = obs_state.pos_;

    for (size_t k = 0; k < x_self_pred.size(); ++k) {
        Vector xk(2 * DIM);
        xk << x_self_pred[k].pos_, x_self_pred[k].vel_;

        Vector ak = connectivity_cbf_ptr_->getObstacleConstraints(xk, c, r_eff);
        T      bk = connectivity_cbf_ptr_->getObstacleBound      (xk, c, r_eff);
        Vector Ak = Vector::Zero(DIM * this->k_hor_);
        Ak.segment(k * DIM, DIM) = ak;

        Row Ak_control_pts = -1.0 * Ak.transpose() * this->U_basis_;
        linear_constraints.emplace_back(Ak_control_pts, std::numeric_limits<T>::lowest(), bk);
    }
    return linear_constraints;
}

template <typename T, unsigned int DIM>
std::unique_ptr<typename ConnectivityMPCCBFQPOperations<T, DIM>::PiecewiseBezierMPCQPOperations>
ConnectivityMPCCBFQPOperations<T, DIM>::piecewise_mpc_operations_ptr() {
    return std::move(this->piecewise_mpc_operations_ptr_);
}

template <typename T, unsigned int DIM>
std::shared_ptr<typename ConnectivityMPCCBFQPOperations<T, DIM>::ConnectivityCBF>
ConnectivityMPCCBFQPOperations<T, DIM>::connectivityCBF() const {
    return connectivity_cbf_ptr_;
}

// Explicit template instantiation
template class ConnectivityMPCCBFQPOperations<double, 3U>;

} // namespace mpc_cbf
