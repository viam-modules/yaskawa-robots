#include "yaskawa_arm.hpp"
#include "yaskawa_arm_config.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <boost/asio/io_context.hpp>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <future>
#include <iomanip>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>

#include <boost/accumulators/accumulators.hpp>
#include <boost/accumulators/statistics/median.hpp>
#include <boost/accumulators/statistics/stats.hpp>
#include <boost/accumulators/statistics/variance.hpp>
#include <boost/dll/runtime_symbol_info.hpp>
#include <boost/format.hpp>
#include <boost/io/ostream_joiner.hpp>
#include <boost/numeric/conversion/cast.hpp>
#include <boost/range/adaptor/transformed.hpp>
#include <boost/range/algorithm.hpp>

#include <viam/lib/motoplus_flasher.hpp>
#include <viam/lib/robot_socket.hpp>
#include <viam/lib/scope_guard.hpp>
#include <viam/sdk/common/pose.hpp>
#include <viam/sdk/common/proto_value.hpp>
#include <viam/sdk/components/component.hpp>
#include <viam/sdk/config/resource.hpp>
#include <viam/sdk/log/logging.hpp>
#include <viam/sdk/module/module.hpp>
#include <viam/sdk/module/service.hpp>
#include <viam/sdk/registry/registry.hpp>
#include <viam/sdk/rpc/grpc_context_observer.hpp>

#include <grpcpp/server_context.h>

#include <third_party/trajectories/Trajectory.h>

#if __has_include(<xtensor/containers/xarray.hpp>)
#include <xtensor/containers/xarray.hpp>
#else
#include <xtensor/xarray.hpp>
#endif

#include <ranges>
#include <viam/trajex/totg/tools/planner.hpp>
#include <viam/trajex/totg/totg.hpp>
#include <viam/trajex/totg/trajectory.hpp>
#include <viam/trajex/totg/uniform_sampler.hpp>
#include <viam/trajex/totg/waypoint_utils.hpp>
#include <viam/trajex/types/hertz.hpp>

#include "utils.hpp"

// this chunk of code uses the rust FFI to handle the spatialmath calculations
// to turn a UR vector to a pose
extern "C" void* quaternion_from_euler_angles(double rx, double ry, double rz);
extern "C" void free_quaternion_memory(void* q);

extern "C" void* orientation_vector_from_quaternion(void* q);
extern "C" void free_orientation_vector_memory(void* ov);

extern "C" double* orientation_vector_get_components(void* ov);
extern "C" void free_orientation_vector_components(double* ds);

namespace {

constexpr double k_min_sampling_freq_hz = 1.0;
// this is a rough bound, since we validate the config before we can reach a controller. the real
// limit comes from the group's interpolation period, which we check when a move is enqueued.
constexpr double k_max_sampling_freq_hz = 250.0;
constexpr double k_default_min_timestep_sec = 1e-2;

// Firmware bundled in the module tarball, relative to resource_root_. Installed next to the
// kinematics by CMakeLists.txt (`make get-firmware` fetches it from GCS pre-build). Used as the
// default when `firmware_path` is unset. Local builds that skip get-firmware won't have it.
constexpr char k_packaged_firmware_relpath[] = "firmware/viammoto.out";

xt::xarray<double> eigen_waypoints_to_xarray(const std::list<Eigen::VectorXd>& waypoints) {
    if (waypoints.empty()) {
        return xt::xarray<double>::from_shape({0, 0});
    }

    const size_t num_waypoints = waypoints.size();
    const size_t dof = static_cast<size_t>(waypoints.front().size());

    xt::xarray<double> result = xt::zeros<double>({num_waypoints, dof});

    size_t i = 0;
    for (const auto& waypoint : waypoints) {
        for (size_t j = 0; j < dof; ++j) {
            result(i, j) = waypoint[static_cast<Eigen::Index>(j)];
        }
        ++i;
    }

    return result;
}

// Build a trajectory_point_t from dynamic-sized position/velocity containers.
template <typename Container>
trajectory_point_t make_trajectory_point(const Container& positions, const Container& velocities, duration_t time_from_start) {
    trajectory_point_t pt{};
    const auto n = std::min(static_cast<size_t>(NUMBER_OF_DOF), static_cast<size_t>(positions.size()));
    for (size_t i = 0; i < n; ++i) {
        pt.positions[i] = positions(static_cast<Eigen::Index>(i));
    }
    const auto nv = std::min(static_cast<size_t>(NUMBER_OF_DOF), static_cast<size_t>(velocities.size()));
    for (size_t i = 0; i < nv; ++i) {
        pt.velocities[i] = velocities(static_cast<Eigen::Index>(i));
    }
    pt.time_from_start = time_from_start;
    return pt;
}

struct segment_accumulator {
    std::vector<trajectory_point_t> samples;
    std::chrono::duration<double> cumulative_time{0};
    double total_duration = 0.0;
    double total_generation_time = 0.0;
    size_t total_waypoints = 0;
    double total_arc_length = 0.0;
    size_t segment_count = 0;
};

template <typename Func>
void sampling_func(std::vector<trajectory_point_t>& samples, double duration_sec, double sampling_frequency_hz, const Func& f) {
    if (duration_sec <= 0.0 || sampling_frequency_hz <= 0.0) {
        throw std::invalid_argument("duration_sec and sampling_frequency_hz are not both positive");
    }
    static constexpr std::size_t k_max_samples = 2000000;
    const auto putative_samples = duration_sec * sampling_frequency_hz;
    if (!std::isfinite(putative_samples) || putative_samples > k_max_samples) {
        throw std::invalid_argument(
            "duration_sec and sampling_frequency_hz exceed "
            "the maximum allowable samples");
    }
    const auto num_samples = static_cast<std::size_t>(std::ceil(putative_samples) + 1);
    const double step = duration_sec / static_cast<double>((num_samples - 1));

    for (std::size_t i = 1; i < num_samples - 1; ++i) {
        samples.push_back(f(static_cast<double>(i) * step, step));
    }

    samples.push_back(f(duration_sec, step));
}

pose cartesian_position_to_pose(CartesianPosition&& pos) {
    auto q = std::unique_ptr<void, decltype(&free_quaternion_memory)>(
        quaternion_from_euler_angles(degrees_to_radians(pos.rx), degrees_to_radians(pos.ry), degrees_to_radians(pos.rz)),
        &free_quaternion_memory);
    auto ov = std::unique_ptr<void, decltype(&free_orientation_vector_memory)>(orientation_vector_from_quaternion(q.get()),
                                                                               &free_orientation_vector_memory);

    auto components = std::unique_ptr<double[], decltype(&free_orientation_vector_components)>(orientation_vector_get_components(ov.get()),
                                                                                               &free_orientation_vector_components);
    auto position = coordinates{pos.x, pos.y, pos.z};
    auto orientation = pose_orientation{components[0], components[1], components[2]};
    auto theta = radians_to_degrees(components[3]);

    return {position, orientation, theta};
}

std::vector<std::string> validate_config_(const ResourceConfig& cfg) {
    if (!find_config_attribute<std::string>(cfg, "host")) {
        throw std::invalid_argument("attribute `host` is required");
    }
    auto vel_dim = validate_joint_limit_attribute(cfg, "speed_rad_per_sec");
    auto acc_dim = validate_joint_limit_attribute(cfg, "acceleration_rad_per_sec2");
    if (vel_dim > 1 && acc_dim > 1 && vel_dim != acc_dim) {
        throw std::invalid_argument(
            std::format("`speed_rad_per_sec` ({} elements) and `acceleration_rad_per_sec2` ({} elements) "
                        "must have the same dimension",
                        vel_dim,
                        acc_dim));
    }

    auto threshold = find_config_attribute<double>(cfg, "reject_move_request_threshold_rad");
    constexpr double k_min_threshold = 0.0;
    constexpr double k_max_threshold = 2 * M_PI;
    if (threshold && (*threshold < k_min_threshold || *threshold > k_max_threshold)) {
        throw std::invalid_argument(
            std::format("attribute `reject_move_request_threshold_rad` should be "
                        "between {} and {} , it is : {} radians",
                        k_min_threshold,
                        k_max_threshold,
                        *threshold));
    }
    auto sampling_freq = find_config_attribute<double>(cfg, "trajectory_sampling_freq_hz");
    if (sampling_freq && (*sampling_freq < k_min_sampling_freq_hz || *sampling_freq > k_max_sampling_freq_hz)) {
        throw std::invalid_argument(
            boost::str(boost::format("attribute `trajectory_sampling_freq_hz` should be between %1% and %2%, it is: %3% Hz") %
                       k_min_sampling_freq_hz % k_max_sampling_freq_hz % *sampling_freq));
    }

    parse_stream_limit_tolerance_ratio(cfg);

    auto waypoint_dedup_tolerance = find_config_attribute<double>(cfg, "waypoint_deduplication_tolerance_deg");
    constexpr double k_min_waypoint_dedup_tolerance_deg = 0.0;
    constexpr double k_max_waypoint_dedup_tolerance_deg = 10.0;
    if (waypoint_dedup_tolerance && (*waypoint_dedup_tolerance < k_min_waypoint_dedup_tolerance_deg ||
                                     *waypoint_dedup_tolerance > k_max_waypoint_dedup_tolerance_deg)) {
        throw std::invalid_argument(
            std::format("attribute `waypoint_deduplication_tolerance_deg` should be between {} and {}, it is: {} degrees",
                        k_min_waypoint_dedup_tolerance_deg,
                        k_max_waypoint_dedup_tolerance_deg,
                        *waypoint_dedup_tolerance));
    }

    auto path_tolerance = find_config_attribute<double>(cfg, "path_tolerance_rad");
    if (path_tolerance && (*path_tolerance < 0.0 || *path_tolerance > 3.0)) {
        throw std::invalid_argument(std::format("attribute `path_tolerance_rad` must be between 0.0 and 3.0, got {}", *path_tolerance));
    }

    auto segmentation_threshold = find_config_attribute<double>(cfg, "segmentation_threshold_rad");
    if (segmentation_threshold && (*segmentation_threshold <= 0.0 || *segmentation_threshold > 0.1)) {
        throw std::invalid_argument(
            std::format("attribute `segmentation_threshold_rad` must be between (0.0, 0.1], got {}", *segmentation_threshold));
    }

    auto collinearization = find_config_attribute<double>(cfg, "collinearization_ratio");
    if (collinearization && (*collinearization < 0.0 || *collinearization > 2.0)) {
        throw std::invalid_argument(
            std::format("attribute `collinearization_ratio` must be between 0.0 and 2.0, got {}", *collinearization));
    }

    auto max_duration = find_config_attribute<double>(cfg, "max_trajectory_duration_secs");
    constexpr double k_min_max_trajectory_duration_secs = 0.1;
    constexpr double k_max_max_trajectory_duration_secs = 3600.0;
    if (max_duration && (*max_duration < k_min_max_trajectory_duration_secs || *max_duration > k_max_max_trajectory_duration_secs)) {
        throw std::invalid_argument(std::format("attribute `max_trajectory_duration_secs` should be between {} and {}, it is: {} seconds",
                                                k_min_max_trajectory_duration_secs,
                                                k_max_max_trajectory_duration_secs,
                                                *max_duration));
    }

    const auto enable_new_planner =
        find_config_attribute<bool>(cfg, "enable_new_trajectory_planner").value_or(YaskawaArm::k_default_enable_new_trajectory_planner);
    const auto enable_legacy_planner = find_config_attribute<bool>(cfg, "enable_legacy_trajectory_planner")
                                           .value_or(YaskawaArm::k_default_enable_legacy_trajectory_planner);
    if (!enable_new_planner && !enable_legacy_planner) {
        throw std::invalid_argument(
            "at least one of `enable_new_trajectory_planner` or `enable_legacy_trajectory_planner` must be enabled");
    }

    // Validate telemetry_output_path if provided
    auto telemetry_path = find_config_attribute<std::string>(cfg, "telemetry_output_path");
    if (telemetry_path && telemetry_path->empty()) {
        throw std::invalid_argument("attribute `telemetry_output_path` cannot be empty");
    }
    parse_telemetry_traceid_template(cfg);

    auto group_index = find_config_attribute<double>(cfg, "group_index");
    constexpr int k_min_group_index = 0;
    constexpr int k_max_group_index = MAX_GROUPS - 1;
    if (group_index && (*group_index < k_min_group_index || *group_index > k_max_group_index || floor(*group_index) != *group_index)) {
        throw std::invalid_argument(std::format("attribute `group_index` should be a whole number between {} and {} , it is : {}",
                                                k_min_group_index,
                                                k_max_group_index,
                                                *group_index));
    }

    return {};
}

using viam::make_scope_guard;

}  // namespace

const ModelFamily& YaskawaArm::model_family() {
    static const auto family = ModelFamily{"viam", "yaskawa-robots"};
    return family;
}

Model YaskawaArm::model(std::string model_name) {
    return {model_family(), std::move(model_name)};
}

std::vector<std::shared_ptr<ModelRegistration>> YaskawaArm::create_model_registrations(boost::asio::io_context& io_context) {
    const auto model_strings = {
        "gp12",
        "gp180-120",
        "gp35l",
        "gp8",
        "gp20hl",
    };

    const auto arm = API::get<Arm>();
    const auto registration_factory = [&](auto m) {
        const auto model = YaskawaArm::model(m);
        return std::make_shared<ModelRegistration>(
            arm,
            model,
            // NOLINTNEXTLINE(performance-unnecessary-value-param): Signature is
            // fixed by ModelRegistration.
            [&, model](const auto& deps, const auto& config) {
                auto robot = std::make_shared<YaskawaArm>(model, deps, config, io_context);
                robot->configure(deps, config);
                return robot;
            },
            [](auto const& config) { return validate_config_(config); });
    };

    auto registrations = model_strings | boost::adaptors::transformed(registration_factory);
    return {std::make_move_iterator(begin(registrations)), std::make_move_iterator(end(registrations))};
}

YaskawaArm::YaskawaArm(Model model, const Dependencies&, const ResourceConfig& cfg, boost::asio::io_context& io_context)
    : Arm(cfg.name()), model_(std::move(model)), io_context_(io_context) {
    // Configure the global logger to use VIAM SDK logging
}

void YaskawaArm::configure(const Dependencies& deps, const ResourceConfig& cfg) {
    configure_logger(cfg);

    VIAM_SDK_LOG(info) << "Yaskawa Arm constructor called (model: " << model_.to_string() << ")";

    configure_(deps, cfg);
}

void YaskawaArm::configure_(const Dependencies&, const ResourceConfig& config) {
    VIAM_SDK_LOG(info) << "Yaskawa arm  starting up";

    const auto module_executable_path = boost::dll::program_location();
    const auto module_executable_directory = module_executable_path.parent_path();

    resource_root_ = std::filesystem::canonical(module_executable_directory / k_relpath_bindir_to_datadir / "yaskawa-robots");
    VIAM_SDK_LOG(info) << "Yaskawa robots module executable found in `" << module_executable_path << "; resources will be found in `"
                       << resource_root_ << "`";

    // Only tear down the existing controller if the connection target actually changed. A
    // disconnect+reconstruct on every reconfigure wastes a TCP/UDP cycle (and breaks any
    // sibling arm sharing the same controller via the registry) when the user is only
    // tweaking unrelated attributes like speed limits.
    auto new_host_attr = find_config_attribute<std::string>(config, "host");
    if (!new_host_attr) {
        throw std::runtime_error("host attribute is required");
    }
    const auto& new_host = *new_host_attr;
    auto new_tcp_port_attr = find_config_attribute<double>(config, "tcp_port");
    auto new_tcp_port = new_tcp_port_attr ? static_cast<uint16_t>(*new_tcp_port_attr) : static_cast<uint16_t>(TCP_PORT);
    if (robot_ && (robot_->host() != new_host || robot_->tcp_port() != new_tcp_port)) {
        VIAM_SDK_LOG(info) << "connection target changed (" << robot_->host() << ":" << robot_->tcp_port() << " -> " << new_host << ":"
                           << new_tcp_port << "), resetting connection";
        // Drop the old controller rather than disconnecting it, for the same reason the destructor
        // does: a sibling arm may still be pointed at that host.
        robot_.reset();
    }
    threshold_ = find_config_attribute<double>(config, "reject_move_request_threshold_rad");

    // Firmware flashing config (used by do_command "flash_firmware"; see MotoPlusFlasher).
    firmware_path_ = find_config_attribute<std::string>(config, "firmware_path");
    firmware_dest_name_ = find_config_attribute<std::string>(config, "firmware_dest_name");

    // Get telemetry output path from config or fall back to VIAM_MODULE_DATA
    telemetry_output_path_ = [&] {
        auto path = find_config_attribute<std::string>(config, "telemetry_output_path");
        if (path) {
            return path.value();
        }

        auto* const viam_module_data = std::getenv("VIAM_MODULE_DATA");  // NOLINT: Yes, we know getenv isn't thread safe
        if (!viam_module_data) {
            throw std::runtime_error("required environment variable `VIAM_MODULE_DATA` unset");
        }
        VIAM_SDK_LOG(debug) << "VIAM_MODULE_DATA: " << viam_module_data;

        return std::string{viam_module_data};
    }();

    VIAM_SDK_LOG(debug) << "telemetry output path set : " << telemetry_output_path_;
    telemetry_output_path_append_traceid_template_ = parse_telemetry_traceid_template(config);
    traceid_metadata_key_ = find_config_attribute<std::string>(config, "traceid_metadata_key").value_or("");

    if (!robot_) {
        robot_ = YaskawaController::get_or_create(io_context_, config);
    }
    group_index_ = static_cast<uint32_t>(find_config_attribute<double>(config, "group_index").value_or(0));

    auto dof = number_of_dof_configured(config, "speed_rad_per_sec", "acceleration_rad_per_sec2");
    velocity_limits_ = read_limit_vector(config, "speed_rad_per_sec", dof);
    acceleration_limits_ = read_limit_vector(config, "acceleration_rad_per_sec2", dof);

    constexpr double k_default_trajectory_sampling_freq = 3.0;
    constexpr double k_default_waypoint_dedup_tolerance_rads = 1e-3;
    constexpr double k_default_segmentation_threshold = 0.005;

    trajectory_sampling_freq_ =
        find_config_attribute<double>(config, "trajectory_sampling_freq_hz").value_or(k_default_trajectory_sampling_freq);
    auto waypoint_dedup_tolerance_deg = find_config_attribute<double>(config, "waypoint_deduplication_tolerance_deg");
    waypoint_dedup_tolerance_rad_ =
        waypoint_dedup_tolerance_deg ? degrees_to_radians(*waypoint_dedup_tolerance_deg) : k_default_waypoint_dedup_tolerance_rads;
    use_new_trajectory_planner_ =
        find_config_attribute<bool>(config, "enable_new_trajectory_planner").value_or(k_default_enable_new_trajectory_planner);
    use_legacy_trajectory_planner_ =
        find_config_attribute<bool>(config, "enable_legacy_trajectory_planner").value_or(k_default_enable_legacy_trajectory_planner);
    path_tolerance_rad_ = find_config_attribute<double>(config, "path_tolerance_rad").value_or(0.1);
    collinearization_ratio_ = find_config_attribute<double>(config, "collinearization_ratio");
    segmentation_threshold_rad_ =
        find_config_attribute<double>(config, "segmentation_threshold_rad").value_or(k_default_segmentation_threshold);
    stream_limit_tolerance_ratio_ = parse_stream_limit_tolerance_ratio(config).value_or(k_default_stream_limit_tolerance_ratio);
    max_trajectory_duration_secs_ =
        find_config_attribute<double>(config, "max_trajectory_duration_secs").value_or(k_default_max_trajectory_duration_secs);

    // Optionally flash the controller firmware on startup. Version-gated (RSDK-14150) and run in the
    // background so it neither blocks configure_ nor races the FSM connect; see start_flash_on_start_.
    if (find_config_attribute<bool>(config, "flash_on_start").value_or(true)) {
        start_flash_on_start_();
    }

    // YaskawaController spins up its FSM in the constructor; the resource is up immediately,
    // and the FSM connects (and reconnects) in the background.
}

std::vector<double> YaskawaArm::get_joint_positions(const ProtoStruct&) {
    const std::shared_lock rlock{config_mutex_};
    auto joint_rads = robot_->get_group_position_velocity_torque(static_cast<uint8_t>(group_index_));
    auto joint_position_degree = joint_rads.position | boost::adaptors::transformed(radians_to_degrees<const double&>);
    return {std::begin(joint_position_degree), std::end(joint_position_degree)};
}

void YaskawaArm::move_through_joint_positions(const std::vector<std::vector<double>>& positions,
                                              const MoveOptions& options,
                                              const viam::sdk::ProtoStruct&) {
    const std::shared_lock rlock{config_mutex_};

    if (positions.empty()) {
        throw std::invalid_argument("positions must not be empty");
    }

    std::list<Eigen::VectorXd> waypoints;

    // Convert joint positions from degrees to radians and filter duplicate
    // waypoints
    for (const auto& position : positions) {
        auto next_waypoint_deg = Eigen::VectorXd::Map(position.data(), boost::numeric_cast<Eigen::Index>(position.size()));
        auto next_waypoint_rad = degrees_to_radians(std::move(next_waypoint_deg)).eval();

        // Skip waypoints that are too close to the previous one to avoid
        // redundant motion
        if ((!waypoints.empty()) && (next_waypoint_rad.isApprox(waypoints.back(), waypoint_dedup_tolerance_rad_))) {
            continue;
        }
        waypoints.emplace_back(std::move(next_waypoint_rad));
    }

    auto velocity = velocity_limits_;
    if (options.max_vel_degs_per_sec) {
        apply_move_limit(velocity, *options.max_vel_degs_per_sec);
    }

    auto acceleration = acceleration_limits_;
    if (options.max_acc_degs_per_sec2) {
        apply_move_limit(acceleration, *options.max_acc_degs_per_sec2);
    }

    const auto unix_time = unix_time_iso8601();

    std::optional<RealtimeTrajectoryLogger> logger;
    try {
        logger.emplace(request_telemetry_output_path_(), unix_time, model_.model_name(), group_index_);
    } catch (const std::exception& e) {
        VIAM_SDK_LOG(warn) << "Failed to create realtime trajectory logger: " << e.what();
    }

    auto traj_result = generate_trajectory_(waypoints, group_index_, unix_time, velocity, acceleration, logger);
    if (!traj_result) {
        VIAM_SDK_LOG(debug) << "already at desired position";
        return;
    }

    robot_
        ->enqueue_move_request(
            group_index_,
            static_cast<uint32_t>(velocity.size()),
            std::move(traj_result->samples),
            traj_result->tolerance,
            trajectory_sampling_freq_,
            std::move(logger),
            [observer = viam::sdk::GrpcContextObserver::current()] { return observer && observer->context().IsCancelled(); })
        .get();
}

void YaskawaArm::move_to_joint_positions(const std::vector<double>& positions, const ProtoStruct&) {
    const std::shared_lock rlock{config_mutex_};

    auto next_waypoint_deg = Eigen::VectorXd::Map(positions.data(), boost::numeric_cast<Eigen::Index>(positions.size())).eval();
    auto next_waypoint_rad = degrees_to_radians(std::move(next_waypoint_deg));
    std::list<Eigen::VectorXd> waypoints;
    waypoints.emplace_back(std::move(next_waypoint_rad));

    const auto unix_time = unix_time_iso8601();

    std::optional<RealtimeTrajectoryLogger> logger;
    try {
        logger.emplace(request_telemetry_output_path_(), unix_time, model_.model_name(), group_index_);
    } catch (const std::exception& e) {
        VIAM_SDK_LOG(warn) << "Failed to create realtime trajectory logger: " << e.what();
    }

    auto traj_result = generate_trajectory_(waypoints, group_index_, unix_time, velocity_limits_, acceleration_limits_, logger);
    if (!traj_result) {
        VIAM_SDK_LOG(debug) << "already at desired position";
        return;
    }

    robot_
        ->enqueue_move_request(
            group_index_,
            static_cast<uint32_t>(velocity_limits_.size()),
            std::move(traj_result->samples),
            traj_result->tolerance,
            trajectory_sampling_freq_,
            std::move(logger),
            [observer = viam::sdk::GrpcContextObserver::current()] { return observer && observer->context().IsCancelled(); })
        .get();
}

YaskawaArm::stream_outcome YaskawaArm::move_through_joint_positions_streamed(
    const std::function<boost::optional<std::vector<trajectory_point>>()>& batch_source,
    const std::function<bool(trajectory_update)>& update_handler,
    const viam::sdk::ProtoStruct&) {
    // how the producer side of the stream ended. either one of four clean exits, or an error we
    // carry as an exception so we can rethrow it once the move is done.
    enum class exit_reason : std::uint8_t { k_completed, k_halted_by_update_handler, k_cancelled, k_move_finished_early };
    struct loop_result {
        std::future<void> completion;
        std::variant<exit_reason, std::exception_ptr> outcome;
    };

    std::shared_lock rlock{config_mutex_};

    // prime the move, then feed it. we move the read lock in here so it is released when this
    // lambda returns, before we wait for the move to finish. a streamed move can run for a long
    // time and we do not want reconfigure stuck behind it. we do hold the lock across the blocking
    // batch_source() calls so robot_ stays valid, and if the client stalls grpc will tear down the
    // rpc and break us out.
    auto result = [&, rlock = std::move(rlock)]() -> std::optional<loop_result> {
        // streamed points are checked against the configured limits rather than any per-move
        // override, since those are what we publish in the kinematics for the client to plan
        // against.
        const auto limits = make_streamed_limits(velocity_limits_, acceleration_limits_, stream_limit_tolerance_ratio_);

        // the producer picks the point times, so nobody has checked them against what this
        // controller can actually run. we carry the last time across batches so the gap between
        // two batches gets checked too.
        const auto interpolation_period = robot_->interpolation_period(group_index_);
        std::optional<std::chrono::microseconds> last_point_time;

        // pull until we have enough points to open the goal with. we have to prime the move
        // because the fsm worker thread sends the first chunk, and that thread also sends the
        // heartbeat, so it can never block waiting on a remote producer. the sender picks the batch
        // size and it might be one point, so we accumulate across batches instead of assuming the
        // first one is big enough.
        std::vector<trajectory_point_t> primer;
        while (primer.size() < robot::k_min_goal_points) {
            const auto batch = batch_source();
            if (!batch) {
                // the stream ended before it described any motion. either we got no points, or we
                // got one point, which is where the trajectory starts and so where the arm already
                // is. nothing to do either way.
                return std::nullopt;
            }
            if (batch->empty()) {
                // the sdk dispatcher should filter these out, but check anyway, the same way the
                // feed loop below does.
                continue;
            }
            check_streamed_spacing(*batch, interpolation_period, last_point_time);
            const auto converted = convert_streamed_batch(*batch, limits);
            primer.insert(primer.end(), converted.begin(), converted.end());
        }

        // the goal monitor fills in the planned trajectory as it takes points off the stream. we
        // deliberately leave out the limits and waypoints that the unary paths record. the client
        // planned this trajectory against limits of its own choosing and there are no waypoints,
        // so writing ours into the file would invite a reader to check the trajectory against
        // constraints that never shaped it.
        std::optional<RealtimeTrajectoryLogger> logger;
        try {
            logger.emplace(request_telemetry_output_path_(), unix_time_iso8601(), model_.model_name(), group_index_);
        } catch (const std::exception& e) {
            VIAM_SDK_LOG(warn) << "Failed to create realtime trajectory logger: " << e.what();
        }

        auto move = robot_->enqueue_streamed_move_request(
            group_index_,
            static_cast<uint32_t>(velocity_limits_.size()),
            primer,
            {},
            trajectory_sampling_freq_,
            std::move(logger),
            [observer = viam::sdk::GrpcContextObserver::current()] { return observer && observer->context().IsCancelled(); });

        std::variant<exit_reason, std::exception_ptr> outcome;
        try {
            outcome = [&]() -> exit_reason {
                while (true) {
                    if (!update_handler({})) {
                        // on the server the handler only returns false when the grpc call is being
                        // torn down, which means the same thing as an async cancel, so stop the arm.
                        move.stream->abort("move cancelled: update handler asked the stream to stop");
                        return exit_reason::k_halted_by_update_handler;
                    }

                    const auto batch = batch_source();
                    if (!batch) {
                        // an empty batch source means either end of stream or a torn down rpc, and
                        // we handle those two in opposite ways. close lets the arm finish the points
                        // it has, abort stops it. check the context instead of guessing.
                        if (const auto& observer = viam::sdk::GrpcContextObserver::current();
                            observer && observer->context().IsCancelled()) {
                            VIAM_SDK_LOG(info) << "streamed move: batch source disengaged and the call is cancelled, aborting the move";
                            move.stream->abort("move cancelled: the client cancelled the stream");
                            return exit_reason::k_cancelled;
                        }
                        // end of stream. if close returns false the goal monitor already finished
                        // the move before we got here, which we treat like any other early finish.
                        VIAM_SDK_LOG(debug) << "streamed move: end of stream, closing with " << move.stream->pending_count()
                                            << " points still buffered";
                        return move.stream->close() ? exit_reason::k_completed : exit_reason::k_move_finished_early;
                    }
                    if (batch->empty()) {
                        // the sdk dispatcher should filter these out, but check anyway.
                        continue;
                    }
                    check_streamed_spacing(*batch, interpolation_period, last_point_time);
                    // extend returns false once the goal monitor has finished the move, either from
                    // a fault or because the arm stopped early. no point feeding a stream that
                    // nobody is reading.
                    if (!move.stream->extend(convert_streamed_batch(*batch, limits))) {
                        return exit_reason::k_move_finished_early;
                    }
                }
            }();
        } catch (...) {
            // the producer gave us something bad, like a malformed point, or the update handler
            // threw. abort so the monitor stops the arm instead of running out the points it
            // already has. we wait for that abort below and then rethrow the original error, since
            // it says more than the message we pass to abort.
            move.stream->abort("move failed: error while feeding the trajectory stream");
            outcome = std::current_exception();
        }

        return loop_result{std::move(move.completion), std::move(outcome)};
    }();

    // we no longer hold the config read lock. do not touch any members past this point, the only
    // thing left to do is wait for the move to finish.

    if (!result) {
        return stream_outcome::k_completed;
    }

    // wait on the move when we have already decided to report something else. we do not want to
    // propagate the exception, but a real arm fault can land here at the same time the client goes
    // away, so log it instead of dropping it.
    const auto drain_completion = [&result](std::string_view reporting) {
        try {
            result->completion.get();
        } catch (const std::exception& e) {
            VIAM_SDK_LOG(warn) << "streamed move: reporting " << reporting << ", but the move itself failed: " << e.what();
        } catch (...) {
            VIAM_SDK_LOG(warn) << "streamed move: reporting " << reporting << ", but the move itself failed with an unknown exception";
        }
    };

    if (const auto* error = std::get_if<std::exception_ptr>(&result->outcome)) {
        // wait for the abort to land so a retry does not race the dying move, then rethrow the
        // error the producer gave us.
        drain_completion("a producer-side error");
        std::rethrow_exception(*error);
    }

    switch (std::get<exit_reason>(result->outcome)) {
        case exit_reason::k_completed:
            result->completion.get();
            return stream_outcome::k_completed;
        case exit_reason::k_halted_by_update_handler:
        case exit_reason::k_cancelled:
            // we aborted, either because the handler asked us to or because the client cancelled,
            // so a cancellation error here is expected and not a fault. both cases report the same
            // outcome. the sdk does not have a cancelled value, and a cancelled rpc has nobody left
            // to report to anyway.
            drain_completion("a halted stream");
            return stream_outcome::k_halted_by_update_handler;
        case exit_reason::k_move_finished_early:
            // the move finished before the stream did. that is usually a fault, which get() will
            // rethrow. if it completed cleanly then the arm finished a motion we never told it was
            // done with, so report that instead of hiding it.
            result->completion.get();
            throw std::runtime_error("arm reported trajectory completion before end-of-stream");
    }

    // we should never get here, the switch covers every exit_reason.
    throw std::logic_error("move_through_joint_positions_streamed: unhandled exit_reason");
}

::viam::sdk::KinematicsData YaskawaArm::get_kinematics(const ProtoStruct&) {
    using KinematicsDataSVA = viam::sdk::KinematicsDataSVA;
    const std::shared_lock rlock{config_mutex_};

    constexpr char kSvaFileTemplate[] = "kinematics/%1%.json";
    const auto sva_file_path = resource_root_ / str(boost::format(kSvaFileTemplate) % model_.model_name());

    // Open the file in binary mode
    std::ifstream sva_file(sva_file_path, std::ios::binary);
    if (!sva_file) {
        throw std::runtime_error(boost::str(boost::format("unable to open kinematics file '%1%'") % sva_file_path.string()));
    }

    // Read the entire file into a vector without computing size ahead of time
    std::vector<char> temp_bytes(std::istreambuf_iterator<char>(sva_file), {});
    if (sva_file.bad()) {
        throw std::runtime_error(boost::str(boost::format("error reading kinematics file '%1%'") % sva_file_path.string()));
    }

    // The shipped file carries position bounds only, so we add the configured speed and
    // acceleration on the way out. A MoveOptions override applies to one move and never touches
    // these members, so what we publish is what an un-overridden move will use.
    //
    // RDK builds the machine's whole frame system from this call, so failing to attach limits must
    // not fail the call. validate_config_ accepts a configured DOF that disagrees with the
    // model's joint count (a scalar paired with an array of another length, for instance), and that
    // used to be harmless here because we returned the file untouched. We keep that behaviour and
    // warn, since losing the limits is what every caller got before this existed.
    try {
        const auto patched = sva_with_joint_limits({temp_bytes.begin(), temp_bytes.end()}, velocity_limits_, acceleration_limits_);
        return KinematicsDataSVA({patched.begin(), patched.end()});
    } catch (const std::exception& e) {
        VIAM_SDK_LOG(warn) << "get_kinematics: serving '" << sva_file_path.string()
                           << "' without velocity or acceleration limits: " << e.what();
        return KinematicsDataSVA({temp_bytes.begin(), temp_bytes.end()});
    }
}

pose YaskawaArm::get_end_position(const ProtoStruct&) {
    const std::shared_lock rlock{config_mutex_};

    auto p = cartesian_position_to_pose(robot_->getCartPosition(group_index_));

    // The controller is what provides is with a cartesian position. However, it
    // is not aware of the base links position, i.e. that is translated up by some
    // amount.
    const auto model_name = model_.model_name();
    if (model_name == "gp12") {
        // For the gp12 model that translation is 450mm
        // https://github.com/ros-industrial/motoman/blob/noetic-devel/motoman_gp12_support/urdf/gp12_macro.xacro#L154
        p.coordinates.z += 450;
    } else if (model_name == "gp180-120") {
        // For the gp180-120 model that translation is 650mm
        // https://github.com/Yaskawa-Global/motoman_ros2_support_packages/blob/3187e27b9e59615b7bb4d25ca406e4280e8ebe26/motoman_gp180_support/urdf/gp180_120_macro.xacro#L148
        p.coordinates.z += 650;
    } else if (model_name == "gp35l" || model_name == "gp20hl") {
        // Both models put joint_1_s 540mm above base_link (joint_1_s origin
        // xyz="0 0 0.540" in gp35l_macro.xacro and gp20hl_macro.xacro)
        // https://github.com/ros-industrial/motoman/blob/846fbbc57c60223f12bf4795ea6404982d57709e/motoman_gp20hl_support/urdf/gp20hl_macro.xacro
        p.coordinates.z += 540;
    } else if (model_name == "gp8") {
        // For the gp8 model that translation is 330mm (from gp8_macro.xacro
        // joint_1_s origin xyz="0 0 0.330")
        // https://github.com/ros-industrial/motoman/blob/846fbbc57c60223f12bf4795ea6404982d57709e/motoman_gp8_support/urdf/gp8_macro.xacro
        p.coordinates.z += 330;
    } else {
        VIAM_SDK_LOG(warn) << "No pose offset applied for model: " << model_name;
    }

    return p;
}

void YaskawaArm::stop(const ProtoStruct&) {
    // worth logging. viam-server calls this when a session expires, so this is how a move gets
    // stopped when a client disconnects instead of cancelling, and it takes much longer than our
    // own cancel paths.
    VIAM_SDK_LOG(info) << "stop: stop API called for group " << group_index_;
    // Tell the move why it is ending before we stop the arm. The monitor checks the abort reason
    // at the top of its next tick, so it reports this instead of noticing the goal ended early and
    // reporting that the arm ran out of trajectory, which says nothing about what happened. We
    // cannot be more specific than "the stop API": viam-server calls it for a client stop, for a
    // session expiring, and on the way into a reconfigure, and none of that reaches us here.
    robot_->abort_moves(group_index_, "move stopped by the arm's stop API");
    // Nothing to stop when disconnected. Don't throw: the SDK calls stop() inside RemoveResource and
    // fails the removal if it throws, leaving this arm alive in the module.
    if (robot_->is_disconnected()) {
        VIAM_SDK_LOG(info) << "stop: controller is disconnected, nothing to stop";
        return;
    }
    if (!robot_->stop(group_index_)) {
        // we were not checking this before. Add a log to see how often it occurs
        VIAM_SDK_LOG(warn) << "stop did not error but did not return as stopped";
    }
}

ProtoStruct YaskawaArm::do_command(const ProtoStruct& command) {
    // Read-only version check: report running vs expected build id, no flashing.
    if (command.find("firmware_status") != command.end()) {
        const std::shared_lock rlock{config_mutex_};
        return firmware_status_();
    }

    if (command.find("flash_firmware") == command.end()) {
        return ProtoStruct{};  // no recognized command
    }

    // An explicit flash_firmware do_command is a deliberate operator action, so always force the
    // upload (skip the version gate) and always reboot. The version-gated path is flash_on_start.
    const std::unique_lock wlock{config_mutex_};
    return flash_firmware_(/*force=*/true);
}

std::optional<std::string> YaskawaArm::expected_build_id_(const std::filesystem::path& firmware_path) {
    std::ifstream f(firmware_path.string() + ".version", std::ios::binary);
    if (!f) {
        return std::nullopt;
    }
    std::string id((std::istreambuf_iterator<char>(f)), {});
    const auto not_space = [](unsigned char c) { return std::isspace(c) == 0; };
    id.erase(id.begin(), std::find_if(id.begin(), id.end(), not_space));
    id.erase(std::find_if(id.rbegin(), id.rend(), not_space).base(), id.end());
    if (id.empty() || id == "unknown") {  // unstamped -> can't verify, force a flash
        return std::nullopt;
    }
    return id;
}

std::optional<std::string> YaskawaArm::running_build_id_(std::chrono::seconds timeout) const {
    using namespace std::chrono_literals;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    for (;;) {
        try {
            const auto caps = robot_->get_capabilities();
            // Empty = pre-v7 firmware (no build_id field); "unknown" = a build that skipped the
            // git-describe stamp. Both mean we can't identify the running build -> treat as unknown.
            if (caps.build_id.empty() || caps.build_id == "unknown") {
                return std::nullopt;
            }
            return caps.build_id;
        } catch (const std::exception&) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return std::nullopt;  // couldn't reach the controller in time
            }
            std::this_thread::sleep_for(1s);
        }
    }
}

ProtoStruct YaskawaArm::firmware_status_() {
    using viam::sdk::ProtoValue;
    ProtoStruct resp;
    const auto fw = resolve_firmware_path_();
    const std::optional<std::string> expected = fw ? expected_build_id_(*fw) : std::optional<std::string>{};
    const auto running = running_build_id_(std::chrono::seconds{5});
    resp["expected_id"] = ProtoValue(expected.value_or(""));
    resp["running_id"] = ProtoValue(running.value_or(""));
    resp["in_sync"] = ProtoValue(expected && running && *expected == *running);
    return resp;
}

std::optional<std::filesystem::path> YaskawaArm::resolve_firmware_path_() const {
    if (firmware_path_) {
        return std::filesystem::path{*firmware_path_};
    }
    // Fall back to the firmware bundled in the tarball. Only use it if it actually exists;
    // local builds that skip `make get-firmware` won't have it.
    auto packaged = resource_root_ / k_packaged_firmware_relpath;
    std::error_code ec;
    if (std::filesystem::exists(packaged, ec)) {
        return packaged;
    }
    return std::nullopt;
}

void YaskawaArm::start_flash_on_start_() {
    // A controller is shared across the arms of its groups, so only the primary group flashes;
    // otherwise every arm on the box would race to flash the same firmware.
    if (group_index_ != 0) {
        VIAM_SDK_LOG(info) << "flash_on_start: skipping on non-primary group " << group_index_
                           << " (the primary group's arm handles flashing)";
        return;
    }
    const auto fw_path = resolve_firmware_path_();
    if (!fw_path) {
        VIAM_SDK_LOG(warn) << "flash_on_start enabled but no firmware available "
                              "(`firmware_path` unset and no packaged firmware); skipping";
        return;
    }
    // Don't stack flashes: if one is still in flight, let it finish. The claim lives on the
    // controller, not on this arm, because a reconfigure builds a whole new arm whose members
    // start out cleared, so an arm-local flag would not see the outgoing arm's flash at all.
    if (!robot_->try_begin_flash()) {
        VIAM_SDK_LOG(info) << "flash_on_start: a firmware check is already in progress; skipping";
        return;
    }
    VIAM_SDK_LOG(info) << "flash_on_start: will check controller firmware against " << fw_path->string() << " once the controller connects";
    // Assigning over a previous jthread joins it first; that task has finished (we hold the claim),
    // so the join is immediate.
    flash_on_start_thread_ =
        std::jthread([this, robot = robot_](const std::stop_token& stop) mutable { flash_on_start_task_(stop, std::move(robot)); });
}

void YaskawaArm::flash_on_start_task_(const std::stop_token& stop, std::shared_ptr<YaskawaController> robot) {
    // The controller is handed to us rather than read off robot_, so the lock-free wait below
    // cannot race a reconfigure swapping it, and so we release the flash claim on the same
    // controller we took it from.
    const auto release_claim = make_scope_guard([&robot] { robot->end_flash(); });

    // Wait until we can make a decision: either the controller connects (then compare build ids), or
    // it proves reachable-but-protocol-mismatched (an out-of-date controller that can't complete the
    // handshake -- we can't read its build, but the mismatch means it's out of date, so flash). A
    // pre-connect build-id query reports "unknown" and would flash needlessly, hence the wait. A
    // controller that never does either (unreachable/off) is skipped. Bounded; abort on shutdown.
    constexpr auto k_connect_timeout = std::chrono::seconds{120};
    const auto deadline = std::chrono::steady_clock::now() + k_connect_timeout;
    while (!stop.stop_requested() && robot->is_disconnected() && !robot->controller_protocol_mismatch() &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds{500});
    }
    if (stop.stop_requested()) {
        return;
    }
    const bool mismatch = robot->controller_protocol_mismatch();
    if (robot->is_disconnected() && !mismatch) {
        VIAM_SDK_LOG(warn) << "flash_on_start: controller did not connect within " << k_connect_timeout.count()
                           << "s and no protocol mismatch was detected; skipping firmware check";
        return;
    }

    // Compare + flash under the config lock (flash_firmware_ tears down and rebuilds the connection).
    // On a protocol mismatch we can't read the running build to compare and the controller is
    // definitely out of date, so force the flash; when connected, let the version gate decide.
    const std::unique_lock wlock{config_mutex_};
    if (stop.stop_requested()) {
        return;
    }
    if (mismatch) {
        VIAM_SDK_LOG(info) << "flash_on_start: controller protocol mismatch detected; flashing to update firmware";
    }
    try {
        const auto res = flash_firmware_(/*force=*/mismatch);
        bool ok = false;
        bool skipped = false;
        if (const auto it = res.find("ok"); it != res.end()) {
            if (const auto* b = it->second.get<bool>()) {
                ok = *b;
            }
        }
        if (const auto it = res.find("skipped"); it != res.end()) {
            if (const auto* b = it->second.get<bool>()) {
                skipped = *b;
            }
        }
        VIAM_SDK_LOG(info) << "flash_on_start result: ok=" << ok << " skipped=" << skipped;
    } catch (const std::exception& e) {
        VIAM_SDK_LOG(warn) << "flash_on_start failed: " << e.what();
    }
}

ProtoStruct YaskawaArm::flash_firmware_(bool force) {
    using viam::sdk::ProtoValue;
    ProtoStruct resp;

    const auto fw_path_opt = resolve_firmware_path_();
    if (!fw_path_opt) {
        throw std::invalid_argument("flash_firmware: no firmware available (`firmware_path` unset and no packaged firmware found)");
    }
    const auto& fw_path = *fw_path_opt;
    std::ifstream fw_file(fw_path, std::ios::binary);
    if (!fw_file) {
        throw std::runtime_error("flash_firmware: cannot open firmware file: " + fw_path.string());
    }
    const std::vector<char> bytes(std::istreambuf_iterator<char>(fw_file), {});
    if (fw_file.bad()) {
        throw std::runtime_error("flash_firmware: error reading firmware file: " + fw_path.string());
    }
    const std::string dest = firmware_dest_name_.value_or(fw_path.filename().string());
    const std::string host = robot_->host();

    // Version-sync gate (RSDK-14150): if the controller already runs this build, skip the flash.
    // Query the running id before we tear the connection down. Unknown running/expected id (pre-v7
    // firmware, unreachable controller, or missing .version) is treated as out-of-sync -> flash.
    // On a protocol mismatch the build id is unreadable (parse_header rejects the reply) and the
    // FSM is mid-reconnect, so skip the query -- it would only race the FSM and return nothing.
    const auto expected = expected_build_id_(fw_path);
    const bool cannot_query = robot_->controller_protocol_mismatch();
    const auto running = cannot_query ? std::optional<std::string>{} : running_build_id_(std::chrono::seconds{15});
    resp["expected_id"] = ProtoValue(expected.value_or(""));
    resp["running_id"] = ProtoValue(running.value_or(""));
    VIAM_SDK_LOG(info) << "flash_firmware: controller build=" << (running ? *running : "unknown")
                       << ", firmware build=" << (expected ? *expected : "unknown") << (force ? " (force)" : "");
    if (!force && expected && running && *expected == *running) {
        resp["ok"] = ProtoValue(true);
        resp["skipped"] = ProtoValue(true);
        resp["note"] = ProtoValue("controller already running build " + *running + " (pass force to reflash)");
        VIAM_SDK_LOG(info) << "flash_firmware: controller already at build " << *running << "; skipping";
        return resp;
    }

    VIAM_SDK_LOG(info) << "flash_firmware: " << bytes.size() << " bytes as '" << dest << "' to " << host << ":"
                       << MotoPlusFlasher::k_default_port;

    // Quiesce the FSM: stops the heartbeat and the auto-recovery path that would call
    // turn_servo_power_on() and fight the servos-off precondition.
    robot_->disconnect();

    static constexpr char k_servos_on_msg[] =
        "existing app still active (rc=0x2010) - turn SERVO POWER OFF and release HOLD on the pendant, then retry";

    MotoPlusFlasher flasher{host};
    const auto del = flasher.delete_app(dest);  // rc=0x3902 ("nothing to remove") is benign
    VIAM_SDK_LOG(info) << "flash_firmware: delete -> " << del.detail;
    resp["delete_detail"] = ProtoValue(del.detail);

    // rc=0x2010 on delete means the app is still active (servo power on) and can't be replaced.
    // Don't waste a full upload — the download would fail too. Tell the operator to drop servos.
    if (del.servos_on) {
        robot_->connect();  // restore the connection we tore down
        resp["ok"] = ProtoValue(false);
        resp["error"] = ProtoValue(std::string(k_servos_on_msg));
        return resp;
    }

    const auto dl = flasher.download_app(dest, bytes, /*reboot=*/true, std::chrono::seconds{120});
    VIAM_SDK_LOG(info) << "flash_firmware: download -> " << dl.detail;
    resp["download_detail"] = ProtoValue(dl.detail);

    if (!dl.ok) {
        robot_->connect();  // restore the connection we tore down
        resp["ok"] = ProtoValue(false);
        resp["error"] = ProtoValue(dl.servos_on ? std::string(k_servos_on_msg) : std::string("download failed: " + dl.detail));
        return resp;
    }

    resp["ok"] = ProtoValue(true);

    // A successful DOWNLOAD (reboot verb) reboots the controller. Restart the FSM so it reconnects
    // in the background; do NOT block here waiting for `ready` — that would hold config_mutex_ for
    // the whole reboot and risk the do_command gRPC deadline.
    robot_->connect();
    resp["note"] = ProtoValue(std::string("controller rebooting; the module will reconnect in the background"));
    return resp;
}

ProtoStruct YaskawaArm::get_status() {
    // No config_mutex_: robot_ is fixed for this arm's lifetime (a reconfigure builds a new arm),
    // and a flash holds the lock exclusively for minutes, which is exactly when status matters.
    using viam::sdk::ProtoValue;
    const auto reasons = robot_->not_ready_reasons();

    std::vector<ProtoValue> entries;
    entries.reserve(reasons.size());
    for (const auto& r : reasons) {
        ProtoStruct entry;
        entry.emplace("reason", r.reason);
        entry.emplace("message", r.message);
        entries.emplace_back(std::move(entry));
    }

    ProtoStruct status;
    status.emplace("ready", reasons.empty());
    status.emplace("not_ready_reasons", std::move(entries));
    return status;
}

std::string YaskawaArm::request_telemetry_output_path_() const {
    if (telemetry_output_path_append_traceid_template_.empty()) {
        return telemetry_output_path_;
    }
    const auto& observer = viam::sdk::GrpcContextObserver::current();
    if (!observer) {
        return telemetry_output_path_;
    }

    std::optional<std::string> trace_id;
    if (!traceid_metadata_key_.empty()) {
        if (const auto values = observer->get_client_metadata_field_values(traceid_metadata_key_); !values.empty()) {
            trace_id = values[0];
        }
    } else if (const auto values = observer->get_client_metadata_field_values("traceparent"); !values.empty()) {
        trace_id = extract_trace_id_from_traceparent(values[0]);
    }
    if (!trace_id || trace_id->empty()) {
        return telemetry_output_path_;
    }

    const auto path = expand_telemetry_path(telemetry_output_path_, telemetry_output_path_append_traceid_template_, *trace_id);
    std::error_code ec;
    std::filesystem::create_directories(path, ec);
    if (ec) {
        VIAM_SDK_LOG(warn) << "Failed to create telemetry output directory " << path << ": " << ec.message() << " - falling back to "
                           << telemetry_output_path_;
        return telemetry_output_path_;
    }
    return path.string();
}

std::optional<YaskawaArm::TrajectoryResult> YaskawaArm::generate_trajectory_(const std::list<Eigen::VectorXd>& waypoints,
                                                                             uint32_t group_index,
                                                                             const std::string& unix_time,
                                                                             const Eigen::VectorXd& max_velocity_vec,
                                                                             const Eigen::VectorXd& max_acceleration_vec,
                                                                             std::optional<RealtimeTrajectoryLogger>& logger) {
    VIAM_SDK_LOG(info) << "move: start unix_time_ms " << unix_time << " waypoints size " << waypoints.size();

    const auto& original_waypoints = waypoints;

    auto log_failure = [&](const std::string& replay_json) {
        auto filename = std::format("{}/{}_failed_trajectory.trajex-totg-replay.json", request_telemetry_output_path_(), unix_time);
        std::ofstream json_file(filename);
        json_file << replay_json;
    };

    using namespace viam::trajex;

    totg::planner_base::config planner_cfg;

    auto velocity_limits = xvector<>::from_shape({static_cast<size_t>(max_velocity_vec.size())});
    std::ranges::copy(max_velocity_vec, velocity_limits.begin());
    planner_cfg.velocity_limits = std::move(velocity_limits);

    auto acceleration_limits = xvector<>::from_shape({static_cast<size_t>(max_acceleration_vec.size())});
    std::ranges::copy(max_acceleration_vec, acceleration_limits.begin());
    planner_cfg.acceleration_limits = std::move(acceleration_limits);

    planner_cfg.path_blend_tolerance = path_tolerance_rad_;
    planner_cfg.colinearization_ratio = collinearization_ratio_;
    planner_cfg.segment_totg = false;

    auto planner =
        totg::planner<segment_accumulator>(planner_cfg)
            .with_waypoint_provider([&](auto& p) -> totg::waypoint_accumulator {
                auto curr_joint_pos = robot_->get_group_position_velocity_torque(static_cast<uint8_t>(group_index)).position;
                auto current_pos = p.stash(eigen_waypoints_to_xarray(
                    {Eigen::VectorXd::Map(curr_joint_pos.data(), boost::numeric_cast<Eigen::Index>(curr_joint_pos.size()))}));
                auto goal_waypoints = p.stash(eigen_waypoints_to_xarray(waypoints));

                totg::waypoint_accumulator acc(*current_pos);
                acc.add_waypoints(*goal_waypoints);
                return acc;
            })
            .with_waypoint_preprocessor([&](auto&, auto& acc) { acc = totg::deduplicate_waypoints(acc, waypoint_dedup_tolerance_rad_); })
            .with_segmenter(  // NOLINTNEXTLINE(performance-unnecessary-value-param)
                [&](auto&, totg::waypoint_accumulator acc) {
                    return totg::segment_at_reversals(std::move(acc), segmentation_threshold_rad_);
                });

    if (use_new_trajectory_planner_) {
        planner.with_totg(
            [&](const auto&,
                segment_accumulator& acc,
                const totg::waypoint_accumulator& seg,
                totg::trajectory&& traj,
                std::chrono::microseconds elapsed) {
                acc.total_waypoints += seg.size();
                acc.total_duration += traj.duration().count();
                acc.total_arc_length += static_cast<double>(traj.path().length());
                acc.total_generation_time += std::chrono::duration<double>(elapsed).count();
                ++acc.segment_count;

                if (acc.total_duration > max_trajectory_duration_secs_) {
                    throw std::runtime_error(
                        std::format("total trajectory duration exceeds maximum allowed duration: {:.1f} s so far, "
                                    "max_trajectory_duration_secs is {} s",
                                    acc.total_duration,
                                    max_trajectory_duration_secs_));
                }

                auto sampler = totg::uniform_sampler::quantized_for_trajectory(traj, types::hertz{trajectory_sampling_freq_});

                const bool is_first_segment = (acc.segment_count == 1);
                for (const auto& sample : traj.samples(sampler) | std::views::drop(is_first_segment ? 0 : 1)) {
                    const auto absolute_time = acc.cumulative_time + std::chrono::duration<double>(sample.time.count());
                    auto secs = std::chrono::floor<std::chrono::seconds>(absolute_time);
                    auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(absolute_time - secs);
                    acc.samples.push_back(
                        make_trajectory_point(sample.configuration,
                                              sample.velocity,
                                              {static_cast<uint32_t>(secs.count()), static_cast<uint32_t>(nanos.count())}));
                }

                acc.cumulative_time += std::chrono::duration<double>(traj.duration());

                VIAM_SDK_LOG(info) << "trajex/totg segment generated, waypoints: " << seg.size()
                                   << ", duration: " << traj.duration().count() << "s, samples: " << acc.samples.size()
                                   << ", arc length: " << traj.path().length();
            },
            [&](const auto& p, const segment_accumulator& acc, const totg::waypoint_accumulator& seg, const std::exception& e) {
                std::stringstream message;
                message << "trajectory generation with trajex failed with an exception"
                        << ", waypoints: " << acc.total_waypoints << ", exception: " << e.what();
                if (use_legacy_trajectory_planner_) {
                    VIAM_SDK_LOG(warn) << message.str();
                } else {
                    VIAM_SDK_LOG(error) << message.str();
                }
                log_failure(p.serialize_for_replay(seg, e.what()));
            });
    }

    if (use_legacy_trajectory_planner_) {
        planner.with_legacy(
            [&](const auto&,
                segment_accumulator& acc,
                const totg::waypoint_accumulator& seg,
                Path&&,
                Trajectory&& traj,
                std::chrono::microseconds elapsed) {
                const double duration = traj.getDuration();

                if (!std::isfinite(duration)) {
                    throw std::runtime_error("trajectory.getDuration() was not a finite number");
                }
                if (duration > max_trajectory_duration_secs_) {
                    throw std::runtime_error(std::format("trajectory.getDuration() {:.1f} s exceeds max_trajectory_duration_secs {} s",
                                                         duration,
                                                         max_trajectory_duration_secs_));
                }
                if (duration < k_default_min_timestep_sec) {
                    VIAM_SDK_LOG(debug) << "duration of move is too small, assuming arm is at goal";
                    return;
                }

                if (acc.samples.empty()) {
                    acc.samples.push_back(make_trajectory_point(traj.getPosition(0.0), traj.getVelocity(0.0), {0, 0}));
                }

                sampling_func(acc.samples, duration, trajectory_sampling_freq_, [&](const double t, const double) {
                    const auto absolute_time = acc.cumulative_time + std::chrono::duration<double>(t);
                    auto secs = std::chrono::floor<std::chrono::seconds>(absolute_time);
                    auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(absolute_time - secs);
                    return make_trajectory_point(traj.getPosition(t),
                                                 traj.getVelocity(t),
                                                 {static_cast<uint32_t>(secs.count()), static_cast<uint32_t>(nanos.count())});
                });

                acc.cumulative_time += std::chrono::duration<double>(duration);
                acc.total_waypoints += seg.size();
                acc.total_duration += duration;
                acc.total_generation_time += std::chrono::duration<double>(elapsed).count();
                ++acc.segment_count;
            },
            [&](const auto& p, const segment_accumulator&, const totg::waypoint_accumulator& seg, const std::exception& e) {
                log_failure(p.serialize_for_replay(seg, e.what()));
            });
    }

    auto result = planner.execute([&](const auto& p, auto trajex_out, auto legacy_out) -> std::optional<segment_accumulator> {
        if (trajex_out.receiver) {
            auto& acc = *trajex_out.receiver;
            VIAM_SDK_LOG(info) << "trajex/totg trajectory generated, total waypoints: " << acc.total_waypoints
                               << ", total duration: " << acc.total_duration << "s, total samples: " << acc.samples.size()
                               << ", total arc length: " << acc.total_arc_length << ", generation_time: " << acc.total_generation_time
                               << "s";
            return std::move(trajex_out.receiver);
        }

        if (legacy_out.receiver) {
            VIAM_SDK_LOG(info) << "trajectory generation uses legacy generator";
            return std::move(legacy_out.receiver);
        }

        if (legacy_out.error) {
            std::rethrow_exception(legacy_out.error);
        }
        if (trajex_out.error) {
            std::rethrow_exception(trajex_out.error);
        }

        if (p.processed_waypoint_count() < 2) {
            return std::nullopt;
        }
        throw std::runtime_error("both trajectory generators failed");
    });

    if (!result || result->samples.empty()) {
        return std::nullopt;
    }

    auto& samples = result->samples;

    if (logger.has_value()) {
        logger->set_max_velocity(max_velocity_vec);
        logger->set_max_acceleration(max_acceleration_vec);
        logger->set_waypoints(original_waypoints);
        logger->extend_planned_trajectory(samples, static_cast<int>(max_velocity_vec.size()));
    }

    VIAM_SDK_LOG(debug) << "total trajectory points: " << samples.size();

    return TrajectoryResult{std::move(samples), {}};
}

YaskawaArm::~YaskawaArm() {
    // Stop the background flash_on_start task before tearing down the controller it uses.
    // request_stop() only breaks the task's wait-for-connect loop; it does NOT interrupt an
    // in-progress flash (the flasher's delete/download are synchronous, bounded by their own
    // ~120s timeout). So if teardown races an active flash, this join blocks until the flash
    // finishes -- intentional: interrupting a firmware write mid-download would leave the
    // controller with no valid app (delete has already run).
    if (flash_on_start_thread_.joinable()) {
        flash_on_start_thread_.request_stop();
        flash_on_start_thread_.join();
    }
    try {
        // Just drop our reference. The controller is shared between the arms on one host, and a
        // reconfigure builds the replacement arm before this one is destroyed, so disconnecting
        // here would tear down a connection that somebody else is still using, and nothing would
        // ever build it back. ~YaskawaController disconnects when the last arm lets go.
        robot_.reset();
    } catch (...) {
        const auto unconditional_abort = make_scope_guard([] { std::abort(); });
        try {
            throw;
        } catch (const std::exception& ex) {
            VIAM_SDK_LOG(error) << "YaskawaArm dtor failed with a std::exception - module service will terminate: " << ex.what();
        } catch (...) {
            VIAM_SDK_LOG(error) << "YaskawaArm dtor failed with an unknown exception - module service will terminate";
        }
    }
}

bool YaskawaArm::is_moving() {
    return robot_->get_robot_status().is_group_moving(group_index_);
}
