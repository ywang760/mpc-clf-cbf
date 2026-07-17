#ifndef COMMON_EXPERIMENT_REPORTER_HPP
#define COMMON_EXPERIMENT_REPORTER_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>
#include <string>
#include <vector>

namespace common {

struct ArtifactPaths {
    std::string states_file;
    std::string metrics_file;
    std::string lambda2_series_file;

    static ArtifactPaths fromStatesFile(const std::string& states_file_path) {
        ArtifactPaths out;
        out.states_file = states_file_path;
        const auto slash = states_file_path.find_last_of('/');
        const std::string dir = (slash == std::string::npos) ? "." : states_file_path.substr(0, slash);
        out.metrics_file = dir + "/metrics.json";
        out.lambda2_series_file = dir + "/lambda2_series.json";
        return out;
    }
};

struct CollisionModel {
    enum class Type {
        None,
        Box,
        Circle,
    };

    Type type = Type::None;
    double box_x = 0.0;
    double box_y = 0.0;
    double radius = 0.0;
};

struct Obstacle2D {
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    double radius = 0.0;
};

class ExperimentReporter {
  public:
    static constexpr double kLambda2PositiveThreshold = 1e-6;

    ExperimentReporter(const std::string& config_file,
                       const ArtifactPaths& artifact_paths,
                       std::size_t num_robots,
                       std::size_t num_obstacles,
                       double dt_s,
                       double epsilon,
                       double sim_runtime_requested_s,
                       double goal_threshold,
                       const CollisionModel& collision_model,
                       const std::vector<Obstacle2D>& obstacles_2d = {})
        : config_file_(config_file),
          artifact_paths_(artifact_paths),
          num_robots_(num_robots),
          num_obstacles_(num_obstacles),
          dt_s_(dt_s),
          epsilon_(epsilon),
          sim_runtime_requested_s_(sim_runtime_requested_s),
          goal_threshold_(goal_threshold),
          collision_model_(collision_model),
          obstacles_2d_(obstacles_2d),
          failures_per_robot_(num_robots, 0),
          opt_runtime_sum_ms_per_robot_(num_robots, 0.0),
          opt_runtime_max_ms_per_robot_(num_robots, 0.0),
          opt_runtime_samples_per_robot_(num_robots, 0) {}

    void recordOptimization(std::size_t robot_idx, bool success) {
        ++total_opt_calls_;
        if (!success) {
            ++total_qp_failures_;
            if (robot_idx < failures_per_robot_.size()) {
                ++failures_per_robot_[robot_idx];
            }
        }
    }

    void recordOptimization(std::size_t robot_idx, bool success, double runtime_ms) {
        recordOptimization(robot_idx, success);
        if (!std::isfinite(runtime_ms) || runtime_ms < 0.0) {
            return;
        }

        ++opt_runtime_samples_total_;
        opt_runtime_total_ms_ += runtime_ms;
        if (runtime_ms > opt_runtime_max_ms_) {
            opt_runtime_max_ms_ = runtime_ms;
        }

        if (robot_idx < opt_runtime_sum_ms_per_robot_.size()) {
            ++opt_runtime_samples_per_robot_[robot_idx];
            opt_runtime_sum_ms_per_robot_[robot_idx] += runtime_ms;
            if (runtime_ms > opt_runtime_max_ms_per_robot_[robot_idx]) {
                opt_runtime_max_ms_per_robot_[robot_idx] = runtime_ms;
            }
        }
    }

    void recordLambda2(double lambda2) {
        lambda2_series_.push_back(lambda2);
        lambda2_sum_ += lambda2;
        if (lambda2 < lambda2_min_) {
            lambda2_min_ = lambda2;
        }
        if (lambda2 > lambda2_max_) {
            lambda2_max_ = lambda2;
        }
        if (lambda2 < epsilon_) {
            ++lambda2_below_epsilon_steps_;
        }
        if (lambda2 > kLambda2PositiveThreshold) {
            ++lambda2_above_zero_steps_;
        }
    }

    void recordPairwiseStats(const std::vector<Eigen::Vector2d>& positions, double sim_time_s) {
        const std::size_t n = positions.size();
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = i + 1; j < n; ++j) {
                const double dx = positions[j](0) - positions[i](0);
                const double dy = positions[j](1) - positions[i](1);
                const double dist = std::sqrt(dx * dx + dy * dy);
                if (dist < min_inter_robot_distance_) {
                    min_inter_robot_distance_ = dist;
                }
                if (isCollision(positions[i], positions[j])) {
                    ++robot_robot_collision_count_;
                    if (!first_collision_happened_) {
                        first_collision_happened_ = true;
                        first_collision_time_s_ = sim_time_s;
                        first_collision_i_ = static_cast<int>(i);
                        first_collision_j_ = static_cast<int>(j);
                        first_collision_distance_ = dist;
                    }
                }
            }
        }

        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < obstacles_2d_.size(); ++j) {
                const auto& obs = obstacles_2d_[j];
                const double dx = positions[i](0) - obs.center(0);
                const double dy = positions[i](1) - obs.center(1);
                const double dist = std::sqrt(dx * dx + dy * dy);
                if (dist < min_robot_obstacle_distance_) {
                    min_robot_obstacle_distance_ = dist;
                }
                if (isRobotObstacleCollision(positions[i], obs)) {
                    ++robot_obstacle_collision_count_;
                    if (!first_obstacle_collision_happened_) {
                        first_obstacle_collision_happened_ = true;
                        first_obstacle_collision_time_s_ = sim_time_s;
                        first_obstacle_collision_robot_i_ = static_cast<int>(i);
                        first_obstacle_collision_obstacle_j_ = static_cast<int>(j);
                        first_obstacle_collision_distance_ = dist;
                    }
                }
            }
        }
    }

    void writeStates(const nlohmann::json& states_json) const {
        std::ofstream out(artifact_paths_.states_file, std::ofstream::trunc);
        out << std::setw(4) << states_json << std::endl;
    }

    void writeLambda2Series() const {
        nlohmann::json lambda2_json;
        lambda2_json["schema_version"] = 1;
        lambda2_json["epsilon"] = epsilon_;
        lambda2_json["dt_s"] = dt_s_;
        lambda2_json["series"] = lambda2_series_;

        std::ofstream out(artifact_paths_.lambda2_series_file, std::ofstream::trunc);
        out << std::setw(4) << lambda2_json << std::endl;
    }

    void writeMetrics(bool all_robots_reached_goal,
                      bool early_exit,
                      double makespan_s,
                      std::size_t robots_reached_goal_count) const {
        const std::size_t lambda2_steps = lambda2_series_.size();
        const double lambda2_avg = lambda2_steps == 0 ? 0.0 : (lambda2_sum_ / static_cast<double>(lambda2_steps));
        const double lambda2_final = lambda2_series_.empty() ? 0.0 : lambda2_series_.back();
        const double lambda2_min = std::isfinite(lambda2_min_) ? lambda2_min_ : 0.0;
        const double lambda2_max = std::isfinite(lambda2_max_) ? lambda2_max_ : 0.0;
        const double lambda2_above_zero_ratio =
            lambda2_steps == 0 ? 0.0
                               : static_cast<double>(lambda2_above_zero_steps_) / static_cast<double>(lambda2_steps);
        const double lambda2_above_zero_percentage = 100.0 * lambda2_above_zero_ratio;
        const double min_dist = std::isfinite(min_inter_robot_distance_) ? min_inter_robot_distance_ : 0.0;
        const double min_robot_obstacle_dist =
            std::isfinite(min_robot_obstacle_distance_) ? min_robot_obstacle_distance_ : 0.0;
        const double robots_reached_goal_percentage =
            num_robots_ == 0 ? 0.0
                             : 100.0 * static_cast<double>(robots_reached_goal_count) / static_cast<double>(num_robots_);
        const double opt_runtime_mean_ms =
            opt_runtime_samples_total_ == 0 ? 0.0 : (opt_runtime_total_ms_ / static_cast<double>(opt_runtime_samples_total_));
        std::vector<double> opt_runtime_mean_ms_per_robot(opt_runtime_sum_ms_per_robot_.size(), 0.0);
        for (std::size_t i = 0; i < opt_runtime_sum_ms_per_robot_.size(); ++i) {
            if (opt_runtime_samples_per_robot_[i] == 0) {
                continue;
            }
            opt_runtime_mean_ms_per_robot[i] =
                opt_runtime_sum_ms_per_robot_[i] / static_cast<double>(opt_runtime_samples_per_robot_[i]);
        }

        nlohmann::json metrics;
        metrics["schema_version"] = 1;
        metrics["run"] = {{"config_file", config_file_},
                          {"sim_runtime_requested_s", sim_runtime_requested_s_},
                          {"sim_time_executed_s", makespan_s},
                          {"dt_s", dt_s_},
                          {"num_robots", num_robots_},
                          {"num_obstacles", num_obstacles_}};
        metrics["outcome"] = {{"all_robots_reached_goal", all_robots_reached_goal},
                              {"robots_reached_goal_count", robots_reached_goal_count},
                              {"robots_reached_goal_percentage", robots_reached_goal_percentage},
                              {"goal_threshold", goal_threshold_},
                              {"early_exit", early_exit},
                              {"makespan_s", makespan_s}};
        metrics["optimization"] = {{"total_opt_calls", total_opt_calls_},
                                   {"successful_opt_calls", total_opt_calls_ - total_qp_failures_},
                                   {"total_qp_failures", total_qp_failures_},
                                   {"failures_per_robot", failures_per_robot_},
                                   {"opt_runtime_samples", opt_runtime_samples_total_},
                                   {"opt_runtime_total_ms", opt_runtime_total_ms_},
                                   {"opt_runtime_mean_ms", opt_runtime_mean_ms},
                                   {"opt_runtime_max_ms", opt_runtime_max_ms_},
                                   {"opt_runtime_samples_per_robot", opt_runtime_samples_per_robot_},
                                   {"opt_runtime_mean_ms_per_robot", opt_runtime_mean_ms_per_robot},
                                   {"opt_runtime_max_ms_per_robot", opt_runtime_max_ms_per_robot_}};
        metrics["safety"] = {{"robot_robot_collision_count", robot_robot_collision_count_},
                             {"robot_obstacle_collision_count", robot_obstacle_collision_count_},
                             {"min_inter_robot_distance", min_dist},
                             {"min_robot_obstacle_center_distance", min_robot_obstacle_dist},
                             {"first_collision",
                              {{"happened", first_collision_happened_},
                               {"time_s", first_collision_happened_ ? first_collision_time_s_ : 0.0},
                               {"robot_i", first_collision_happened_ ? first_collision_i_ : -1},
                               {"robot_j", first_collision_happened_ ? first_collision_j_ : -1},
                               {"distance", first_collision_happened_ ? first_collision_distance_ : 0.0}}},
                             {"first_obstacle_collision",
                              {{"happened", first_obstacle_collision_happened_},
                               {"time_s", first_obstacle_collision_happened_ ? first_obstacle_collision_time_s_ : 0.0},
                               {"robot_i", first_obstacle_collision_happened_ ? first_obstacle_collision_robot_i_ : -1},
                               {"obstacle_j",
                                first_obstacle_collision_happened_ ? first_obstacle_collision_obstacle_j_ : -1},
                               {"distance",
                                first_obstacle_collision_happened_ ? first_obstacle_collision_distance_ : 0.0}}}};
        metrics["connectivity"] = {{"epsilon", epsilon_},
                                   {"lambda2_min", lambda2_min},
                                   {"lambda2_max", lambda2_max},
                                   {"lambda2_avg", lambda2_avg},
                                   {"lambda2_final", lambda2_final},
                                   {"lambda2_below_epsilon_steps", lambda2_below_epsilon_steps_},
                                   {"lambda2_above_zero_steps", lambda2_above_zero_steps_},
                                   {"lambda2_above_zero_percentage", lambda2_above_zero_percentage}};
        metrics["artifacts"] = {{"states_file", artifact_paths_.states_file},
                                {"metrics_file", artifact_paths_.metrics_file},
                                {"lambda2_series_file", artifact_paths_.lambda2_series_file}};

        std::ofstream out(artifact_paths_.metrics_file, std::ofstream::trunc);
        out << std::setw(4) << metrics << std::endl;
    }

    const ArtifactPaths& artifactPaths() const {
        return artifact_paths_;
    }

    const std::vector<std::size_t>& failuresPerRobot() const {
        return failures_per_robot_;
    }

    std::size_t totalQpFailures() const {
        return total_qp_failures_;
    }

    void logFailureSummary(const std::shared_ptr<spdlog::logger>& logger) const {
        logger->info("===== Optimization Failure Summary =====");
        logger->info("Total failures: {}", total_qp_failures_);
        for (std::size_t i = 0; i < failures_per_robot_.size(); ++i) {
            logger->info("Robot {} failures: {}", i, failures_per_robot_[i]);
        }
    }

  private:
    bool isCollision(const Eigen::Vector2d& p1, const Eigen::Vector2d& p2) const {
        if (collision_model_.type == CollisionModel::Type::Box) {
            const double xA = p1(0) - collision_model_.box_x / 2.0;
            const double yA = p1(1) - collision_model_.box_y / 2.0;
            const double xB = p2(0) - collision_model_.box_x / 2.0;
            const double yB = p2(1) - collision_model_.box_y / 2.0;
            const double w = 2.0 * collision_model_.box_x;
            const double h = 2.0 * collision_model_.box_y;
            return xA < xB + w && xA + w > xB && yA < yB + h && yA + h > yB;
        }
        if (collision_model_.type == CollisionModel::Type::Circle) {
            const double dx = p2(0) - p1(0);
            const double dy = p2(1) - p1(1);
            return std::sqrt(dx * dx + dy * dy) <= 2.0 * collision_model_.radius;
        }
        return false;
    }

    bool isRobotObstacleCollision(const Eigen::Vector2d& robot_pos, const Obstacle2D& obstacle) const {
        if (collision_model_.type == CollisionModel::Type::Box) {
            const double hx = collision_model_.box_x;
            const double hy = collision_model_.box_y;
            const double dx = std::max(std::abs(robot_pos(0) - obstacle.center(0)) - hx, 0.0);
            const double dy = std::max(std::abs(robot_pos(1) - obstacle.center(1)) - hy, 0.0);
            return (dx * dx + dy * dy) <= (obstacle.radius * obstacle.radius);
        }
        if (collision_model_.type == CollisionModel::Type::Circle) {
            const double dx = robot_pos(0) - obstacle.center(0);
            const double dy = robot_pos(1) - obstacle.center(1);
            const double threshold = collision_model_.radius + obstacle.radius;
            return (dx * dx + dy * dy) <= (threshold * threshold);
        }
        return false;
    }

    std::string config_file_;
    ArtifactPaths artifact_paths_;
    std::size_t num_robots_;
    std::size_t num_obstacles_;
    double dt_s_;
    double epsilon_;
    double sim_runtime_requested_s_;
    double goal_threshold_;
    CollisionModel collision_model_;
    std::vector<Obstacle2D> obstacles_2d_;

    std::size_t total_opt_calls_ = 0;
    std::size_t total_qp_failures_ = 0;
    std::vector<std::size_t> failures_per_robot_;
    std::size_t opt_runtime_samples_total_ = 0;
    double opt_runtime_total_ms_ = 0.0;
    double opt_runtime_max_ms_ = 0.0;
    std::vector<double> opt_runtime_sum_ms_per_robot_;
    std::vector<double> opt_runtime_max_ms_per_robot_;
    std::vector<std::size_t> opt_runtime_samples_per_robot_;

    std::vector<double> lambda2_series_;
    double lambda2_sum_ = 0.0;
    double lambda2_min_ = std::numeric_limits<double>::infinity();
    double lambda2_max_ = -std::numeric_limits<double>::infinity();
    std::size_t lambda2_below_epsilon_steps_ = 0;
    std::size_t lambda2_above_zero_steps_ = 0;

    std::size_t robot_robot_collision_count_ = 0;
    bool first_collision_happened_ = false;
    double first_collision_time_s_ = 0.0;
    int first_collision_i_ = -1;
    int first_collision_j_ = -1;
    double first_collision_distance_ = 0.0;
    double min_inter_robot_distance_ = std::numeric_limits<double>::infinity();
    std::size_t robot_obstacle_collision_count_ = 0;
    bool first_obstacle_collision_happened_ = false;
    double first_obstacle_collision_time_s_ = 0.0;
    int first_obstacle_collision_robot_i_ = -1;
    int first_obstacle_collision_obstacle_j_ = -1;
    double first_obstacle_collision_distance_ = 0.0;
    double min_robot_obstacle_distance_ = std::numeric_limits<double>::infinity();
};

} // namespace common

#endif // COMMON_EXPERIMENT_REPORTER_HPP
