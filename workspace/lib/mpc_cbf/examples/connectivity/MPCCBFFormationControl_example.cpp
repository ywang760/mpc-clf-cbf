//
// Created by Yutong on 8/1/2025
//

#include <cmath>
#include <chrono>
#include <common/experiment_reporter.hpp>
#include <common/logging.hpp>
#include <common/parsing.hpp>
#include <cxxopts.hpp>
#include <fstream>
#include <limits>
#include <math/collision_shapes/AlignedBoxCollisionShape.h>
#include <math/Random.h>
#include <model/DoubleIntegratorXYYaw.h>
#include <mpc_cbf/controller/ConnectivityIMPCCBF.h>
#include <mpc_cbf/detail/ConnectivityCBF.h>
#include <nlohmann/json.hpp>
#include <vector>

int main(int argc, char *argv[]) {
    constexpr unsigned int DIM = 3U;
    using ConnectivityCBF = mpc_cbf::ConnectivityCBF;
    using DoubleIntegratorXYYaw = model::DoubleIntegratorXYYaw<double>;
    using ConnectivityIMPCCBF = mpc_cbf::ConnectivityIMPCCBF<double, DIM>;
    using State = model::State<double, DIM>;
    using VectorDIM = math::VectorDIM<double, DIM>;
    using Vector = math::Vector<double>;
    using AlignedBoxCollisionShape = math::AlignedBoxCollisionShape<double, DIM>;

    using PiecewiseBezierParams = mpc::PiecewiseBezierParams<double, DIM>;
    using MPCParams = mpc::MPCParams<double>;
    using ConnectivityCBFParams = mpc_cbf::ConnectivityCBFParams<double>;
    using ConnectivityMPCCBFParams = mpc_cbf::ConnectivityMPCCBFQPOperations<double, DIM>::Params;
    using IMPCParams = mpc_cbf::ConnectivityIMPCCBF<double, DIM>::IMPCParams;
    using IMPCCBFParams = mpc_cbf::ConnectivityIMPCCBF<double, DIM>::Params;
    using SingleParameterPiecewiseCurve = splines::SingleParameterPiecewiseCurve<double, DIM>;
    using json = nlohmann::json;

    auto logger = common::initializeLogging();

    const std::string DF_CFG = "experiments/config/example_2r.json";
    const std::string DF_OUT = "states.json";

    cxxopts::Options options("simulation", "connectivity simulation");
    options.add_options()("config_file", "Path to experiment configuration file",
                          cxxopts::value<std::string>()->default_value(DF_CFG))(
        "write_filename", "Write output JSON to this file", cxxopts::value<std::string>()->default_value(DF_OUT))(
        "sim_runtime", "Simulation runtime in seconds", cxxopts::value<double>()->default_value("40"))(
        "goal_threshold", "Distance threshold to consider robot arrived at goal",
        cxxopts::value<double>()->default_value("0.2"))(
        "no-clf", "Disable connectivity CLF constraints (CBF-only connectivity ablation)",
        cxxopts::value<bool>()->default_value("false")->implicit_value("true"))(
        "no-gating",
        "Disable lambda2-based gating between connectivity and CLF slack penalties",
        cxxopts::value<bool>()->default_value("false")->implicit_value("true"))(
        "gating-transition-width",
        "Lambda2 gating transition width (negative value keeps controller default)",
        cxxopts::value<double>()->default_value("-1"))(
        "no-obs", "Ignore all obstacles from config",
        cxxopts::value<bool>()->default_value("false")->implicit_value("true"));
    const auto option_parse = options.parse(argc, argv);
    const bool no_clf = option_parse["no-clf"].as<bool>();
    const bool no_gating = option_parse["no-gating"].as<bool>();
    const double gating_transition_width = option_parse["gating-transition-width"].as<double>();

    logger->info("Starting MPC CBF Formation Control Example...");

    // Load experiment configuration and parse all controller/model parameters.
    const std::string experiment_config_filename = option_parse["config_file"].as<std::string>();
    std::fstream experiment_config_fc(experiment_config_filename.c_str(), std::ios_base::in);
    const json experiment_config_json = json::parse(experiment_config_fc);

    PiecewiseBezierParams piecewise_bezier_params =
        common::parsePiecewiseBezierParams<double, DIM>(experiment_config_json);
    MPCParams mpc_params = common::parseMPCParams<double>(experiment_config_json);
    IMPCParams impc_params = common::parseIMPCParams<double, DIM>(experiment_config_json);
    if (no_clf) {
        impc_params.slack_config_.clf_slack = false;
        logger->info("`--no-clf` enabled: disabling connectivity CLF constraints/slacks.");
    }
    if (no_gating) {
        logger->info("`--no-gating` enabled: disabling lambda2-based slack gating.");
    }
    ConnectivityCBFParams connectivity_cbf_params = common::parseConnectivityCBFParams<double>(experiment_config_json);
    const std::shared_ptr<const AlignedBoxCollisionShape> aligned_box_collision_shape_ptr =
        common::parseCollisionShape<double, DIM>(experiment_config_json);
    common::validateCrossParameterRelationships<double, DIM>(mpc_params, piecewise_bezier_params, impc_params);

    ConnectivityMPCCBFParams connectivity_mpc_cbf_params = {piecewise_bezier_params, mpc_params,
                                                            connectivity_cbf_params};
    IMPCCBFParams impc_cbf_params = {connectivity_mpc_cbf_params, impc_params};
    const double pos_std = experiment_config_json["physical_limits"].value("pos_std", 0.0);
    const double vel_std = experiment_config_json["physical_limits"].value("vel_std", 0.0);

    const bool no_obs = option_parse["no-obs"].as<bool>();
    const auto parsed_obstacles = common::parseSphereObstacles<double, DIM>(experiment_config_json);
    auto obstacles = parsed_obstacles;
    if (no_obs) {
        logger->info("`--no-obs` enabled: ignoring {} obstacles from config.", obstacles.size());
        obstacles.clear();
    }
    impc_cbf_params.obs_safety_ = experiment_config_json["cbf_params"].value("obs_safety", 2.0);
    impc_cbf_params.robot_radius_ = experiment_config_json["robot_params"]["collision_shape"].value("radius", 0.0);
    connectivity_cbf_params.epsilon_ =
        experiment_config_json["cbf_params"].value("epsilon", connectivity_cbf_params.epsilon_);

    // Validate initial states against inflated obstacle boundaries.
    auto min_h_obs_for_state = [&](const State &s) -> double {
        if (obstacles.empty()) {
            return std::numeric_limits<double>::infinity();
        }
        const Eigen::Vector2d p = s.pos_.template head<2>();
        const double r_robot = impc_cbf_params.robot_radius_;
        const double r_safe = impc_cbf_params.obs_safety_;
        double min_h = std::numeric_limits<double>::infinity();
        for (const auto &obs : obstacles) {
            const Eigen::Vector2d c = obs.center.template head<2>();
            const double r_eff = obs.radius + r_robot + r_safe;
            const double h = (p - c).squaredNorm() - r_eff * r_eff;
            if (h < min_h) {
                min_h = h;
            }
        }
        return min_h;
    };

    const std::shared_ptr<DoubleIntegratorXYYaw> pred_model_ptr =
        std::make_shared<DoubleIntegratorXYYaw>(mpc_params.h_);
    const std::shared_ptr<ConnectivityCBF> connectivity_cbf = std::make_shared<ConnectivityCBF>(
        connectivity_cbf_params.dmin_, connectivity_cbf_params.dmax_, mpc_params.limits_.v_min_,
        mpc_params.limits_.v_max_, connectivity_cbf_params.epsilon_);

    // Build the controller once and reuse it for all robots each loop.
    const size_t num_robots = experiment_config_json["tasks"]["so"].size();
    const size_t num_neighbors = num_robots - 1;
    ConnectivityIMPCCBF connectivity_impc_cbf(impc_cbf_params, pred_model_ptr, connectivity_cbf,
                                              aligned_box_collision_shape_ptr, static_cast<int>(num_neighbors));
    connectivity_impc_cbf.setObstacles(obstacles);
    connectivity_impc_cbf.setEnableConnectivityCLF(!no_clf);
    connectivity_impc_cbf.setEnableSlackGating(!no_gating);
    if (gating_transition_width >= 0.0) {
        connectivity_impc_cbf.setSlackGatingTransitionWidth(gating_transition_width);
        logger->info("Using gating transition width: {:.6f}", gating_transition_width);
    } else {
        logger->info("Using controller default gating transition width.");
    }

    // Initialize start/goal states from config tasks.
    std::vector<State> current_states;
    std::vector<VectorDIM> target_positions;
    const json so_json = experiment_config_json["tasks"]["so"];
    const json sf_json = experiment_config_json["tasks"]["sf"];
    for (size_t i = 0; i < num_robots; ++i) {
        State current_state;
        current_state.pos_ << so_json[i][0], so_json[i][1], so_json[i][2];
        current_state.vel_ << VectorDIM::Zero();
        current_states.push_back(current_state);

        VectorDIM target_pos;
        target_pos << sf_json[i][0], sf_json[i][1], sf_json[i][2];
        target_positions.push_back(target_pos);
    }

    for (size_t i = 0; i < num_robots; ++i) {
        const double h0 = min_h_obs_for_state(current_states[i]);
        if (std::isfinite(h0) && h0 < 0.0) {
            logger->error("[Init] Robot {} starts inside an inflated obstacle: h_obs = {:.6f}", i, h0);
            return 1;
        }
    }

    std::vector<std::shared_ptr<SingleParameterPiecewiseCurve>> pred_traj_ptrs(num_robots);
    std::vector<double> traj_eval_ts(num_robots, 0.0);
    const double pred_horizon = piecewise_bezier_params.num_pieces_ * piecewise_bezier_params.piece_max_parameter_;

    const std::string states_filename = option_parse["write_filename"].as<std::string>();
    const double sim_runtime = option_parse["sim_runtime"].as<double>();
    const double goal_threshold = option_parse["goal_threshold"].as<double>();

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
    for (const auto& obs : obstacles) {
        common::Obstacle2D o;
        o.center = obs.center.template head<2>();
        o.radius = static_cast<double>(obs.radius);
        obstacles_2d.push_back(o);
    }

    // Reporter owns run artifacts and summary bookkeeping.
    common::ExperimentReporter reporter(experiment_config_filename, artifact_paths, num_robots, obstacles.size(),
                                        mpc_params.h_, connectivity_cbf_params.epsilon_, sim_runtime, goal_threshold,
                                        collision_model, obstacles_2d);
    double lambda2_value = connectivity_cbf->getLambda2(current_states).first;

    json states;
    states["dt"] = mpc_params.h_;
    states["Ts"] = mpc_params.Ts_;

    double sim_t = 0.0;
    int loop_idx = 0;
    bool all_robots_arrived = false;
    std::size_t robots_reached_goal_count = 0;
    // Main simulation loop: solve per-robot MPC-CBF, roll state forward, then collect global metrics.
    while (sim_t < sim_runtime) {
        logger->info("loop_idx: {}, sim_t: {:.3f} seconds", loop_idx, sim_t);

        for (size_t robot_idx = 0; robot_idx < num_robots; ++robot_idx) {
            connectivity_impc_cbf.resetProblem();

            Vector ref_positions(DIM * mpc_params.k_hor_);
            ref_positions = target_positions.at(robot_idx).replicate(mpc_params.k_hor_, 1);

            std::vector<SingleParameterPiecewiseCurve> trajs;
            const auto optimize_start = std::chrono::steady_clock::now();
            const bool success = connectivity_impc_cbf.optimize(trajs, current_states, robot_idx, ref_positions,
                                                                &pred_traj_ptrs, &traj_eval_ts, lambda2_value);
            const auto optimize_end = std::chrono::steady_clock::now();
            const double optimize_runtime_ms =
                std::chrono::duration<double, std::milli>(optimize_end - optimize_start).count();
            reporter.recordOptimization(robot_idx, success, optimize_runtime_ms);

            if (!success) {
                logger->warn("Optimization failed for robot {} at sim_t {:.3f}", robot_idx, sim_t);
                if (!trajs.empty()) {
                    logger->warn("Returning the last successful trajectory for robot {}", robot_idx);
                }
            }

            if (!trajs.empty()) {
                pred_traj_ptrs.at(robot_idx) = std::make_shared<SingleParameterPiecewiseCurve>(std::move(trajs.back()));
                traj_eval_ts.at(robot_idx) = 0.0;
            }

            if (pred_traj_ptrs.at(robot_idx) != nullptr) {
                double eval_t = 0.0;
                for (int t_idx = 1; t_idx <= int(mpc_params.h_ / mpc_params.Ts_); ++t_idx) {
                    eval_t = traj_eval_ts.at(robot_idx) + mpc_params.Ts_ * t_idx;
                    if (eval_t > pred_traj_ptrs.at(robot_idx)->max_parameter()) {
                        eval_t = pred_traj_ptrs.at(robot_idx)->max_parameter();
                    }

                    const Vector x_t_pos = pred_traj_ptrs.at(robot_idx)->eval(eval_t, 0);
                    const Vector x_t_vel = pred_traj_ptrs.at(robot_idx)->eval(eval_t, 1);
                    State next_state = {x_t_pos, x_t_vel};
                    next_state = math::addRandomNoise<double, DIM>(next_state, pos_std, vel_std);
                    next_state.vel_ =
                        next_state.vel_.cwiseMax(mpc_params.limits_.v_min_).cwiseMin(mpc_params.limits_.v_max_);
                    current_states.at(robot_idx) = next_state;

                    states["robots"][std::to_string(robot_idx)]["states"].push_back(
                        {next_state.pos_(0), next_state.pos_(1), next_state.pos_(2), next_state.vel_(0),
                         next_state.vel_(1), next_state.vel_(2)});
                }
                traj_eval_ts.at(robot_idx) = eval_t;
            } else {
                logger->warn("Robot {} has no trajectory, keeping stationary at sim_t {:.3f}", robot_idx, sim_t);
                for (int t_idx = 1; t_idx <= int(mpc_params.h_ / mpc_params.Ts_); ++t_idx) {
                    State next_state = current_states.at(robot_idx);
                    next_state.vel_.setZero();
                    next_state = math::addRandomNoise<double, DIM>(next_state, pos_std, vel_std);
                    next_state.vel_ =
                        next_state.vel_.cwiseMax(mpc_params.limits_.v_min_).cwiseMin(mpc_params.limits_.v_max_);
                    current_states.at(robot_idx) = next_state;

                    states["robots"][std::to_string(robot_idx)]["states"].push_back(
                        {next_state.pos_(0), next_state.pos_(1), next_state.pos_(2), next_state.vel_(0),
                         next_state.vel_(1), next_state.vel_(2)});
                }
            }
        }

        // Compute global lambda2 and pairwise safety stats from updated robot states.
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

        double avg_goal_distance = 0.0;
        robots_reached_goal_count = 0;
        all_robots_arrived = true;
        for (size_t robot_idx = 0; robot_idx < num_robots; ++robot_idx) {
            const VectorDIM position_error = current_states.at(robot_idx).pos_ - target_positions.at(robot_idx);
            const double goal_distance = position_error.norm();
            avg_goal_distance += goal_distance;
            if (goal_distance < goal_threshold) {
                ++robots_reached_goal_count;
            } else {
                all_robots_arrived = false;
            }
        }
        avg_goal_distance /= static_cast<double>(num_robots);
        logger->info("avg_goal_distance: {:.6f}", avg_goal_distance);

        sim_t += mpc_params.h_;
        loop_idx += 1;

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
