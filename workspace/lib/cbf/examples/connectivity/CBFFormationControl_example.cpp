//
// Created by Yichun on 6/27/2025
//

#include <model/DoubleIntegratorXYYaw.h>
#include <cbf/detail/ConnectivityCBF.h>
#include <cbf/controller/ConnectivityControl.h>
#include <common/experiment_reporter.hpp>
#include <common/parsing.hpp>
#include <nlohmann/json.hpp>
#include <cxxopts.hpp>
#include <fstream>
#include <cmath>
#include <limits>
#include <math/Geometry.h>
#include <math/Controls.h>
#include <math/Random.h>
#include <spdlog/spdlog.h>
#include <common/logging.hpp>

int main(int argc, char *argv[])
{
    constexpr unsigned int DIM = 3U;
    // Type aliases for better readability
    using ConnectivityCBF = cbf::ConnectivityCBF;
    using DoubleIntegratorXYYaw = model::DoubleIntegratorXYYaw<double>;
    using ConnectivityControl = cbf::ConnectivityControl<double, DIM>;
    using PiecewiseBezierParams = mpc::PiecewiseBezierParams<double, DIM>;
    using MPCParams = mpc::MPCParams<double>;
    using IMPCParams = mpc_cbf::ConnectivityIMPCCBF<double, DIM>::IMPCParams;
    using json = nlohmann::json;
    using Matrix = math::Matrix<double>;
    using VectorDIM = math::VectorDIM<double, DIM>;
    using State = model::State<double, DIM>;
    constexpr double kNominalSpringConstant = 2.0;

    // Initialize logging with environment variable support
    auto logger = common::initializeLogging();

    const std::string DF_CFG = "experiments/config/example_2r.json";
    const std::string DF_OUT = "states.json";

    // Parse command-line arguments
    cxxopts::Options options(
        "simulation",
        "connectivity simulation");

    options.add_options()("config_file", "Path to experiment configuration file",
                          cxxopts::value<std::string>()->default_value(DF_CFG))
                         ("write_filename", "Write output JSON to this file",
                          cxxopts::value<std::string>()->default_value(DF_OUT))
                         ("sim_runtime", "Simulation runtime in seconds",
                          cxxopts::value<double>()->default_value("40"))
                         ("goal_threshold", "Distance threshold to consider robot arrived at goal",
                          cxxopts::value<double>()->default_value("0.2"))
                         ("max_steps", "Optional maximum number of simulation steps (legacy override)",
                          cxxopts::value<int>()->default_value("-1"))
                         ("no-clf", "Disable connectivity CLF constraints (CBF-only connectivity ablation)",
                          cxxopts::value<bool>()->default_value("false")->implicit_value("true"))
                         ("no-obs", "Ignore all obstacles from config",
                          cxxopts::value<bool>()->default_value("false")->implicit_value("true"));

    auto option_parse = options.parse(argc, argv);
    const bool no_clf = option_parse["no-clf"].as<bool>();
    const bool no_obs = option_parse["no-obs"].as<bool>();
    // Load experiment configuration
    logger->info("Starting CBF Formation Control Example...");

    // Configuration file path
    std::string experiment_config_filename = option_parse["config_file"].as<std::string>();
    std::fstream experiment_config_fc(experiment_config_filename.c_str(), std::ios_base::in);
    json experiment_config_json = json::parse(experiment_config_fc);

    // Match mpc_cbf example's config cross-validation for fairer comparisons.
    const PiecewiseBezierParams piecewise_bezier_params =
        common::parsePiecewiseBezierParams<double, DIM>(experiment_config_json);
    const MPCParams parsed_mpc_params = common::parseMPCParams<double>(experiment_config_json);
    const IMPCParams parsed_impc_params = common::parseIMPCParams<double, DIM>(experiment_config_json);
    common::validateCrossParameterRelationships<double, DIM>(parsed_mpc_params, piecewise_bezier_params,
                                                             parsed_impc_params);

    // Extract simulation parameters (match mpc_cbf semantics: outer step h, inner rollout Ts)
    const double h = experiment_config_json["mpc_params"]["h"];
    const double Ts = experiment_config_json["mpc_params"].value("Ts", h);

    // physical settings
    VectorDIM v_min;
    v_min << experiment_config_json["physical_limits"]["v_min"][0],
        experiment_config_json["physical_limits"]["v_min"][1],
        experiment_config_json["physical_limits"]["v_min"][2];

    VectorDIM v_max;
    v_max << experiment_config_json["physical_limits"]["v_max"][0],
        experiment_config_json["physical_limits"]["v_max"][1],
        experiment_config_json["physical_limits"]["v_max"][2];

    VectorDIM a_min;
    a_min << experiment_config_json["physical_limits"]["a_min"][0],
        experiment_config_json["physical_limits"]["a_min"][1],
        experiment_config_json["physical_limits"]["a_min"][2];

    VectorDIM a_max;
    a_max << experiment_config_json["physical_limits"]["a_max"][0],
        experiment_config_json["physical_limits"]["a_max"][1],
        experiment_config_json["physical_limits"]["a_max"][2];

    double pos_std = experiment_config_json["physical_limits"]["pos_std"];
    double vel_std = experiment_config_json["physical_limits"]["vel_std"];

    // init model
    std::shared_ptr<DoubleIntegratorXYYaw> pred_model_ptr = std::make_shared<DoubleIntegratorXYYaw>(Ts);

    // Parse CBF parameters directly
    double d_min = experiment_config_json["cbf_params"]["d_min"];
    double d_max = experiment_config_json["cbf_params"]["d_max"];
    
    // Parse slack configuration - support both old and new format
    cbf::SlackConfig slack_config;
    
    if (experiment_config_json["cbf_params"].contains("slack_config")) {
        // New format with separate slack controls
        const auto& slack_json = experiment_config_json["cbf_params"]["slack_config"];
        slack_config.safety_slack = slack_json.value("safety_slack", false);
        slack_config.clf_slack = slack_json.value("clf_slack", false);
        slack_config.connectivity_slack = slack_json.value("connectivity_slack", false);
        slack_config.safety_slack_cost = slack_json.value("safety_slack_cost", 100000.0);
        slack_config.clf_slack_cost = slack_json.value("clf_slack_cost", 50000.0);
        slack_config.connectivity_slack_cost = slack_json.value("connectivity_slack_cost", 25000.0);
        slack_config.slack_decay_rate = slack_json.value("slack_decay_rate", 0.1);
    } else if (experiment_config_json["cbf_params"].contains("slack_mode")) {
        // Backward compatibility with old format
        bool slack_mode = experiment_config_json["cbf_params"]["slack_mode"];
        if (slack_mode) {
            // Default behavior: enable safety and connectivity slack
            slack_config.safety_slack = true;
            slack_config.connectivity_slack = true;
            // Use default costs
        }
    }
    if (no_clf) {
        slack_config.clf_slack = false;
        logger->info("`--no-clf` enabled: disabling connectivity CLF constraints/slacks.");
    }

    double epsilon = experiment_config_json["cbf_params"].value("epsilon", 0.1);
    cbf::ConnectivityCBFParams<double> cbf_params{d_min, d_max, slack_config, epsilon};
    std::shared_ptr<ConnectivityCBF> connectivity_cbf =
        std::make_shared<ConnectivityCBF>(cbf_params.dmin_, cbf_params.dmax_, v_min, v_max, cbf_params.epsilon_);
    logger->info("Nominal controller mode: spring");
    logger->info("Nominal spring constant (fixed): {:.3f}", kNominalSpringConstant);

    // load the tasks
    std::vector<State> current_states;
    std::vector<VectorDIM> target_positions;
    size_t num_robots = experiment_config_json["tasks"]["so"].size();
    json so_json = experiment_config_json["tasks"]["so"];
    json sf_json = experiment_config_json["tasks"]["sf"];
    for (size_t i = 0; i < num_robots; ++i)
    {
        // load initial positions and set current state to initial state
        State current_state;
        current_state.pos_ << so_json[i][0], so_json[i][1], so_json[i][2];
        current_state.vel_ << VectorDIM::Zero();
        current_states.push_back(current_state);
        // load target positions
        VectorDIM target_pos;
        target_pos << sf_json[i][0], sf_json[i][1], sf_json[i][2];
        target_positions.push_back(target_pos);
    }

    const std::string states_filename = option_parse["write_filename"].as<std::string>();
    json states;
    states["dt"] = h;
    states["Ts"] = Ts;

    double robot_radius = 0.0;
    if (experiment_config_json.contains("robot_params") &&
        experiment_config_json["robot_params"].contains("collision_shape") &&
        experiment_config_json["robot_params"]["collision_shape"].is_object()) {
        robot_radius = experiment_config_json["robot_params"]["collision_shape"].value("radius", 0.0);
    }

    double obs_safety = 2.0;
    if (experiment_config_json.contains("cbf_params") &&
        experiment_config_json["cbf_params"].is_object()) {
        obs_safety = experiment_config_json["cbf_params"].value("obs_safety", 2.0);
    }

    std::vector<std::pair<VectorDIM, double>> obstacles;
    const auto parsed_obstacles = common::parseSphereObstacles<double, DIM>(experiment_config_json);
    obstacles.reserve(parsed_obstacles.size());
    for (const auto& obs : parsed_obstacles) {
        obstacles.emplace_back(obs.center, obs.radius);
    }
    if (no_obs) {
        logger->info("`--no-obs` enabled: ignoring {} obstacles from config.", obstacles.size());
        obstacles.clear();
    }

    auto min_h_obs_for_state = [&](const State &s) -> double {
        if (obstacles.empty()) {
            return std::numeric_limits<double>::infinity();
        }
        const Eigen::Vector2d p = s.pos_.template head<2>();
        double min_h = std::numeric_limits<double>::infinity();
        for (const auto &obs : obstacles) {
            const Eigen::Vector2d c = obs.first.template head<2>();
            const double r_eff = obs.second + robot_radius + obs_safety;
            const double h_obs = (p - c).squaredNorm() - r_eff * r_eff;
            if (h_obs < min_h) {
                min_h = h_obs;
            }
        }
        return min_h;
    };
    for (size_t i = 0; i < num_robots; ++i) {
        const double h0 = min_h_obs_for_state(current_states[i]);
        if (std::isfinite(h0) && h0 < 0.0) {
            logger->error("[Init] Robot {} starts inside an inflated obstacle: h_obs = {:.6f}", i, h0);
            return 1;
        }
    }

    const common::ArtifactPaths artifact_paths = common::ArtifactPaths::fromStatesFile(states_filename);
    common::CollisionModel collision_model;
    const auto &collision_json = experiment_config_json["robot_params"]["collision_shape"];
    if (collision_json.contains("aligned_box")) {
        collision_model.type = common::CollisionModel::Type::Box;
        collision_model.box_x = collision_json["aligned_box"][0];
        collision_model.box_y = collision_json["aligned_box"][1];
    } else if (collision_json.contains("radius")) {
        collision_model.type = common::CollisionModel::Type::Circle;
        collision_model.radius = collision_json["radius"];
    }

    std::vector<common::Obstacle2D> obstacles_2d;
    obstacles_2d.reserve(obstacles.size());
    for (const auto& [center, radius] : obstacles) {
        common::Obstacle2D o;
        o.center = center.template head<2>();
        o.radius = radius;
        obstacles_2d.push_back(o);
    }

    size_t num_neighbors = num_robots - 1;
    cbf::ConnectivityControl<double, DIM> connectivity_control(connectivity_cbf, slack_config, num_neighbors);
    connectivity_control.setEnableConnectivityCLF(!no_clf);
    connectivity_control.setObstacles(obstacles);
    connectivity_control.setRobotRadius(robot_radius);
    connectivity_control.setObstacleSafetyMargin(obs_safety);
    const double sim_runtime = option_parse["sim_runtime"].as<double>();
    const double goal_threshold = option_parse["goal_threshold"].as<double>();
    const int max_steps = option_parse["max_steps"].as<int>();
    common::ExperimentReporter reporter(experiment_config_filename, artifact_paths, num_robots, obstacles.size(), h,
                                        epsilon, sim_runtime, goal_threshold, collision_model, obstacles_2d);
    double lambda2_value = connectivity_cbf->getLambda2(current_states).first;
    const double rollout_ratio = h / Ts;
    const int rollout_substeps = std::max(1, static_cast<int>(std::lround(rollout_ratio)));
    if (std::abs(rollout_ratio - static_cast<double>(rollout_substeps)) > 1e-9) {
        logger->warn("mpc_params.h / mpc_params.Ts is not an integer (h/Ts = {:.6f}); using {} rollout substeps",
                     rollout_ratio, rollout_substeps);
    }

    // Main simulation loop
    int loop_idx = 0;
    double sim_t = 0.0;
    bool all_robots_arrived = false;
    std::size_t robots_reached_goal_count = 0;
    while (sim_t < sim_runtime && (max_steps < 0 || loop_idx < max_steps)) {
        logger->info("loop_idx: {}, sim_t: {:.3f} seconds", loop_idx, sim_t);
        // Process each robot in the simulation
        for (int robot_idx = 0; robot_idx < num_robots; ++robot_idx)
        {
            const VectorDIM &target_pos = target_positions.at(robot_idx);
            const VectorDIM desired_u = math::criticallyDampedSpringControl<double, DIM>(
                current_states.at(robot_idx), target_pos, kNominalSpringConstant);

            // Apply CBF to modify control for safety and connectivity  
            VectorDIM cbf_u;
            bool success = connectivity_control.optimize(
                cbf_u, desired_u, current_states, robot_idx, a_min, a_max, lambda2_value);
            reporter.recordOptimization(robot_idx, success);
            if (!success)
            {
                logger->warn("Optimization failed for robot {} at timestep {}", robot_idx, loop_idx);
                // VectorDIM brake = (-k_stop) * current_states[robot_idx].vel_;
                // cbf_u = brake.cwiseMax(a_min).cwiseMin(a_max);
                cbf_u = VectorDIM::Zero(); // Fallback to zero control if optimization fails
            }

            for (int t_idx = 0; t_idx < rollout_substeps; ++t_idx) {
                State next_state = pred_model_ptr->applyInput(current_states.at(robot_idx), cbf_u);
                next_state = math::addRandomNoise<double, DIM>(next_state, pos_std, vel_std);
                next_state.vel_ = next_state.vel_.cwiseMax(v_min).cwiseMin(v_max);
                current_states.at(robot_idx) = next_state;

                states["robots"][std::to_string(robot_idx)]["states"].push_back(
                    {next_state.pos_(0), next_state.pos_(1), next_state.pos_(2), next_state.vel_(0),
                     next_state.vel_(1), next_state.vel_(2)});
            }
        }

        std::vector<Eigen::Vector2d> positions_2d;
        positions_2d.reserve(num_robots);
        for (const auto& state : current_states) {
            positions_2d.emplace_back(state.pos_(0), state.pos_(1));
        }
        auto [lambda2_current, _] = connectivity_cbf->getLambda2(current_states);
        logger->info("lambda2: {:.6f}", lambda2_current);
        reporter.recordLambda2(lambda2_current);
        reporter.recordPairwiseStats(positions_2d, sim_t);
        lambda2_value = lambda2_current;

        loop_idx += 1;
        sim_t += h;

        double avg_goal_distance = 0.0;
        robots_reached_goal_count = 0;
        all_robots_arrived = true;
        for (size_t i = 0; i < num_robots; ++i) {
            const double goal_dist = (current_states[i].pos_ - target_positions[i]).norm();
            avg_goal_distance += goal_dist;
            if (goal_dist < goal_threshold) {
                ++robots_reached_goal_count;
            } else {
                all_robots_arrived = false;
            }
        }
        avg_goal_distance /= static_cast<double>(num_robots);
        logger->info("avg_goal_distance: {:.6f}", avg_goal_distance);

        if (all_robots_arrived) {
            logger->info("===== All robots arrived at goal positions! =====");
            logger->info("Early exit at sim_t: {:.3f} seconds, loop_idx: {}", sim_t, loop_idx);
            logger->info("Goal threshold: {:.3f}", goal_threshold);
            break;
        }
    }

    reporter.logFailureSummary(logger);
    reporter.writeStates(states);
    reporter.writeMetrics(all_robots_arrived, all_robots_arrived, sim_t, robots_reached_goal_count);
    reporter.writeLambda2Series();
    return 0;
}
