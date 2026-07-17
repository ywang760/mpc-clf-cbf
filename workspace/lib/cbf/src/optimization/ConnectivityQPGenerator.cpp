//
// Created on 4/10/25.
//

#include <cbf/optimization/ConnectivityQPGenerator.h>

namespace cbf {
template <typename T, unsigned int DIM>
ConnectivityQPGenerator<T, DIM>::ConnectivityQPGenerator(std::shared_ptr<ConnectivityCBF> cbf,
                                                         const SlackConfig& slack_config, 
                                                         size_t num_neighbors)
    : CBFQPGeneratorBase<T, DIM>(), cbf_(cbf), slack_config_(slack_config) {
    
    // Create separate slack variables based on configuration
    T max_slack_value = std::numeric_limits<T>::max();
    
    // Safety slack variables - one per neighbor
    if (slack_config_.safety_slack) {
        for (size_t i = 0; i < num_neighbors; ++i) {
            qpcpp::Variable<T>* safety_slack = this->problem_.addVariable(0, max_slack_value);
            safety_slack_variables_.push_back(safety_slack);
        }
    }
    
    // CLF slack variables - one per neighbor
    if (slack_config_.clf_slack) {
        for (size_t i = 0; i < num_neighbors; ++i) {
            qpcpp::Variable<T>* clf_slack = this->problem_.addVariable(0, max_slack_value);
            clf_slack_variables_.push_back(clf_slack);
        }
    }
    
    // Connectivity slack variable - just one
    if (slack_config_.connectivity_slack) {
        qpcpp::Variable<T>* connectivity_slack = this->problem_.addVariable(0, max_slack_value);
        connectivity_slack_variables_.push_back(connectivity_slack);
    }
}

template <typename T, unsigned int DIM>
void ConnectivityQPGenerator<T, DIM>::addConnConstraint(const std::vector<State>& robot_states,
                                                        size_t self_idx) {
    auto [Ac, Bc] = cbf_->initConnCBF(robot_states, static_cast<int>(self_idx));
    Vector coefficients = -1.0 * Ac.template cast<T>();
    T bound = static_cast<T>(Bc);

    // Create a linear constraint with lower bound negative infinity
    LinearConstraint linear_constraint(coefficients, std::numeric_limits<T>::lowest(), bound);

    // Handle constraint with or without connectivity slack variable
    if (this->slack_config_.connectivity_slack && !connectivity_slack_variables_.empty()) {
        Row slack_coefficients = Row::Zero(connectivity_slack_variables_.size());
        slack_coefficients(0) = -1; // Only one connectivity slack variable

        this->addLinearConstraintForControlInputWithSlackVariables(
            linear_constraint, slack_coefficients, connectivity_slack_variables_);
    } else {
        this->addLinearConstraintForControlInput(linear_constraint);
    }
}

template <typename T, unsigned int DIM>
void ConnectivityQPGenerator<T, DIM>::addCLFConstraint(const Vector& state,
                                                       const Vector& neighbor_state,
                                                       std::size_t slack_idx) {
    // Get CLF constraint coefficiencts and bound
    Vector coefficients = cbf_->getCLFConstraints(state, neighbor_state);
    T bound = -1.0 * cbf_->getCLFBound(state, neighbor_state);

    // Create a linear constraint with lower bound negative infinity
    LinearConstraint linear_constraint(coefficients, std::numeric_limits<T>::lowest(), bound);

    // Handle constraint with or without CLF slack variable
    if (this->slack_config_.clf_slack && !clf_slack_variables_.empty() &&
        slack_idx < clf_slack_variables_.size()) {
        Row slack_coefficients = Row::Zero(clf_slack_variables_.size());
        slack_coefficients(slack_idx) = -1; // Use the specific CLF slack variable

        this->addLinearConstraintForControlInputWithSlackVariables(
            linear_constraint, slack_coefficients, clf_slack_variables_);
    } else {
        this->addLinearConstraintForControlInput(linear_constraint);
    }
}

template <typename T, unsigned int DIM>
void ConnectivityQPGenerator<T, DIM>::addSafetyConstraint(const Vector& state,
                                                          const Vector& neighbor_state,
                                                          std::size_t slack_idx) {
    // Get safety constraint coefficients from the CBF implementation
    Vector coefficients = -1.0 * cbf_->getSafetyConstraints(state, neighbor_state);

    // Get the safety constraint bound from the CBF implementation
    T bound = cbf_->getSafetyBound(state, neighbor_state);

    // Create a linear constraint with lower bound negative infinity
    LinearConstraint linear_constraint(coefficients, std::numeric_limits<T>::lowest(), bound);

    // Handle constraint with or without safety slack variable
    if (this->slack_config_.safety_slack && !safety_slack_variables_.empty() &&
        slack_idx < safety_slack_variables_.size()) {
        Row slack_coefficients = Row::Zero(safety_slack_variables_.size());
        slack_coefficients(slack_idx) = -1; // Use the specific safety slack variable

        this->addLinearConstraintForControlInputWithSlackVariables(
            linear_constraint, slack_coefficients, safety_slack_variables_);
    } else {
        this->addLinearConstraintForControlInput(linear_constraint);
    }
}

template <typename T, unsigned int DIM>
void ConnectivityQPGenerator<T, DIM>::addSafetyCBFConstraintAgainstStaticObstacle(
    const Vector&    x_self,
    const VectorDIM& obs_center,
    T                r_eff,
    std::size_t      obstacle_idx,
    T                slack_value)
{
    Vector Ac = cbf_->getObstacleConstraints(x_self, obs_center, r_eff);
    T      Bc = cbf_->getObstacleBound      (x_self, obs_center, r_eff);

    Vector coefficients = -1.0 * Ac;

    LinearConstraint lc(
        coefficients,
        std::numeric_limits<T>::lowest(),
        Bc + slack_value
    );
    if (this->slack_config_.safety_slack && !safety_slack_variables_.empty()) {
        Row slack_coefficients = Row::Zero(safety_slack_variables_.size());
        const std::size_t slack_idx = obstacle_idx % safety_slack_variables_.size();
        slack_coefficients(static_cast<Eigen::Index>(slack_idx)) = -1;
        this->addLinearConstraintForControlInputWithSlackVariables(
            lc, slack_coefficients, safety_slack_variables_);
    } else {
        this->addLinearConstraintForControlInput(lc);
    }
}




template <typename T, unsigned int DIM>
void ConnectivityQPGenerator<T, DIM>::addMinVelConstraints(const Vector& state) {
    // Get minimum velocity constraint coefficients for all dimensions
    typename CBFQPGeneratorBase<T, DIM>::Matrix coefficient_matrix =
        cbf_->getMinVelContraints(state);

    // Get minimum velocity constraint bounds for all dimensions
    Vector bounds = cbf_->getMinVelBounds(state);

    // Ensure the coefficient matrix and bounds vector dimensions match
    assert(coefficient_matrix.rows() == bounds.size());

    // Create and add a linear constraint for each minimum velocity constraint
    for (size_t i = 0; i < coefficient_matrix.rows(); ++i) {
        // Extract the coefficients for this constraint
        Vector coefficients = -1.0 * coefficient_matrix.row(i);

        // Extract the bound for this constraint
        T bound = bounds(i);

        // Create a linear constraint with lower bound negative infinity
        LinearConstraint linear_constraint(coefficients, std::numeric_limits<T>::lowest(), bound);
        this->addLinearConstraintForControlInput(linear_constraint);
    }
}

template <typename T, unsigned int DIM>
void ConnectivityQPGenerator<T, DIM>::addMaxVelConstraints(const Vector& state) {
    // Get maximum velocity constraint coefficients for all dimensions
    typename CBFQPGeneratorBase<T, DIM>::Matrix coefficient_matrix =
        cbf_->getMaxVelContraints(state);

    // Get maximum velocity constraint bounds for all dimensions
    Vector bounds = cbf_->getMaxVelBounds(state);

    // Ensure the coefficient matrix and bounds vector dimensions match
    assert(coefficient_matrix.rows() == bounds.size());

    // Create and add a linear constraint for each maximum velocity constraint
    for (size_t i = 0; i < coefficient_matrix.rows(); ++i) {
        // Extract the coefficients for this constraint
        Vector coefficients = -1.0 * coefficient_matrix.row(i);

        // Extract the bound for this constraint
        T bound = bounds(i);

        // Create a linear constraint with lower bound negative infinity
        LinearConstraint linear_constraint(coefficients, std::numeric_limits<T>::lowest(), bound);
        this->addLinearConstraintForControlInput(linear_constraint);
    }
}

// Explicit template instantiation
template class ConnectivityQPGenerator<double, 3U>;

} // namespace cbf
