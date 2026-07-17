#ifndef CBF_CONNECTIVITY_QP_GENERATOR_H
#define CBF_CONNECTIVITY_QP_GENERATOR_H
#include <limits>

#include <memory>
#include <vector>
#include <Eigen/Dense>

#include <cbf/detail/ConnectivityCBF.h>
#include <cbf/optimization/CBFQPGeneratorBase.h>

namespace cbf {
    

template <typename T, unsigned int DIM>
class ConnectivityQPGenerator : public CBFQPGeneratorBase<T, DIM> {
public:
    using Base               = CBFQPGeneratorBase<T, DIM>;
    using typename Base::VectorDIM;
    using typename Base::Vector;
    using typename Base::Row;
    using typename Base::LinearConstraint;
    using typename Base::Matrix;
    using State = model::State<T, DIM>;

    explicit ConnectivityQPGenerator(std::shared_ptr<ConnectivityCBF> cbf,
                                     const SlackConfig& slack_config = SlackConfig{},
                                     size_t num_neighbors = 0);

    void addConnConstraint(const std::vector<State>& robot_states,
                           size_t self_idx);

    void addCLFConstraint(const Vector& state,
                          const Vector& neighbor_state,
                          std::size_t slack_idx);

    void addSafetyConstraint(const Vector& state,
                             const Vector& neighbor_state,
                             std::size_t slack_idx = 0);

    void addMinVelConstraints(const Vector& state) override;
    void addMaxVelConstraints(const Vector& state) override;

    SlackConfig slack_config_;
    std::vector<qpcpp::Variable<T>*> safety_slack_variables_;
    std::vector<qpcpp::Variable<T>*> clf_slack_variables_;
    std::vector<qpcpp::Variable<T>*> connectivity_slack_variables_;

    void addSafetyCBFConstraintAgainstStaticObstacle(
    const Vector&    x_self,
    const VectorDIM& obs_center,
    T r_eff,
    std::size_t obstacle_idx,
    T slack_value = T(0));

private:
    std::shared_ptr<ConnectivityCBF> cbf_;
    using Base::addLinearConstraintForControlInput;
    using Base::addLinearConstraintForControlInputWithSlackVariables;
};

} // namespace cbf

#endif // CBF_CONNECTIVITY_QP_GENERATOR_H
