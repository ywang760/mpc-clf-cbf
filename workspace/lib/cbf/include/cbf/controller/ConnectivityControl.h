//
// Created on 4/10/25.
//
#ifndef CBF_CONNECTIVITYCONTROL_H
#define CBF_CONNECTIVITYCONTROL_H

#include <memory>
#include <utility>
#include <vector>
#include <numeric>
#include <limits>

#include <qpcpp/solvers/CPLEX.h>
#include <cbf/detail/ConnectivityCBF.h>
#include <cbf/optimization/ConnectivityQPGenerator.h>
#include <model/DoubleIntegrator.h>

namespace cbf {

struct SlackConfig;

template <typename T, unsigned int DIM>
class ConnectivityControl {
public:
  using QPGenerator  = cbf::ConnectivityQPGenerator<T, DIM>;
  using Problem      = qpcpp::Problem<T>;
  using CPLEXSolver  = qpcpp::CPLEXSolver<T>;
  using SolveStatus  = qpcpp::SolveStatus;
  using Vector       = math::Vector<T>;
  using VectorDIM    = math::VectorDIM<T, DIM>;
  using Matrix       = math::Matrix<T>;
  using State        = model::State<T, DIM>;

  /**
   * @brief Constructor for ConnectivityControl
   * @param cbf Shared pointer to ConnectivityCBF implementation
   * @param slack_config Configuration for different types of slack variables
   * @param num_neighbors Number of neighboring robots (for slack sizing / indexing)
   */
  ConnectivityControl(std::shared_ptr<ConnectivityCBF> cbf,
                      const SlackConfig& slack_config = SlackConfig{},
                      size_t num_neighbors = 0);
  ~ConnectivityControl() = default;

  /**
   * @brief Solve the optimization problem to get connectivity-preserving control input
   * @param cbf_u      Output: optimized control input
   * @param desired_u  Desired control input without CBF constraints
   * @param current_states Current states of all robots
   * @param self_idx   Index of the ego robot
   * @param u_min      Min control bounds
   * @param u_max      Max control bounds
   * @return true if success
   */
  bool optimize(VectorDIM& cbf_u,
                const VectorDIM& desired_u,
                const std::vector<State>& current_states,
                size_t self_idx,
                const VectorDIM& u_min,
                const VectorDIM& u_max,
                T lambda2_value);

  void setEnableConnectivityCLF(bool enable) { enable_connectivity_clf_ = enable; }
  bool enableConnectivityCLF() const { return enable_connectivity_clf_; }

  void setObstacles(const std::vector<std::pair<VectorDIM, T>>& obs) { obstacles_ = obs; }
  void addObstacle(const VectorDIM& center, T radius) { obstacles_.emplace_back(center, radius); }
  void clearObstacles() { obstacles_.clear(); }
  const std::vector<std::pair<VectorDIM, T>>& obstacles() const { return obstacles_; }

  void setRobotRadius(T r) { robot_radius_ = r; }
  T    robot_radius() const { return robot_radius_; }

  void setObstacleSafetyMargin(T m) { obs_safety_ = m; }
  T    obstacle_safety_margin() const { return obs_safety_; }

  void setNumNeighbors(size_t n) { num_neighbors_ = n; }
  size_t numNeighbors() const { return num_neighbors_; }

private:
  T computeConnectivityBlendWeight(T lambda2) const;

  QPGenerator                        qp_generator_;
  SlackConfig                        slack_config_;
  size_t                             num_neighbors_{0};
  std::shared_ptr<ConnectivityCBF>   cbf_;

  std::vector<std::pair<VectorDIM, T>> obstacles_;                 // {center, radius}
  T                                   robot_radius_{T(0)};
  T                                   obs_safety_{T(0)};
  bool                                enable_connectivity_clf_{true};
  T                                   epsilon_{T(0.1)};
  T                                   blend_transition_width_{T(0.1)};
  T                                   gate_phi_min_{T(0.001)};
};

} // namespace cbf

#endif // CBF_CONNECTIVITYCONTROL_H
