#include "utils.hpp"

#include <chrono>
#include <cmath>
#include <format>
#include <iomanip>
#include <iterator>
#include <map>
#include <ranges>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <boost/algorithm/string.hpp>
#include <boost/numeric/conversion/cast.hpp>

#include <Eigen/Dense>
#include <viam/lib/robot_socket.hpp>
#include <viam/sdk/common/kinematics.hpp>
#include <viam/sdk/common/proto_value.hpp>

namespace {
/// Convert a string log level to the LogLevel enum
/// @param level_str The string log level
/// @return The corresponding LogLevel enum value (defaults to INFO)
viam::yaskawa::LogLevel string_to_log_level(const std::string& level_str) {
    if (level_str == "debug") {
        return viam::yaskawa::LogLevel::DEBUG;
    }
    if (level_str == "info") {
        return viam::yaskawa::LogLevel::INFO;
    }
    if (level_str == "warn" || level_str == "warning") {
        return viam::yaskawa::LogLevel::WARNING;
    }
    if (level_str == "error") {
        return viam::yaskawa::LogLevel::ERROR;
    }
    if (level_str == "critical" || level_str == "fatal") {
        return viam::yaskawa::LogLevel::CRITICAL;
    }
    // Default to WARNING
    return viam::yaskawa::LogLevel::INFO;
}

// the sdk stub already checked the time ordering and the size of each point, so all we have left
// to check is that the caller is talking about this arm's joints.
void check_streamed_arity(const std::vector<double>& src, std::size_t dof, const char* field) {
    if (src.size() != dof) {
        throw std::invalid_argument(std::format("trajectory point {} has {} joints, arm has {}", field, src.size(), dof));
    }
}

// written as "not within" rather than "over" so that a NaN fails the check instead of slipping
// past it.
void check_streamed_limits(std::chrono::microseconds time,
                           const std::vector<double>& values,
                           const Eigen::VectorXd& limits,
                           const char* field,
                           const char* units) {
    for (std::size_t i = 0; i < values.size(); ++i) {
        const auto limit = limits[static_cast<Eigen::Index>(i)];
        if (!(std::abs(values[i]) <= limit)) {
            throw std::invalid_argument(std::format("trajectory point at time {} joint {} {} {} {} exceeds limit {} {}",
                                                    std::chrono::duration<double>(time),
                                                    i,
                                                    field,
                                                    values[i],
                                                    units,
                                                    limit,
                                                    units));
        }
    }
}
}  // namespace

void configure_logger(const viam::sdk::ResourceConfig& cfg) {
    const viam::yaskawa::LogLevel level = string_to_log_level(viam::sdk::to_string(cfg.get_log_level()));

    auto logger = std::make_shared<ViamSdkLogger>(level);

    viam::yaskawa::set_global_logger(logger);
}

/// Transform a vector using the inverse of a rotation matrix
/// @param vector The vector to transform
/// @param rotation_matrix The rotation matrix (applied in transpose/inverse)
/// @return The transformed vector
Eigen::Vector3d transform_vector(const Eigen::Vector3d& vector, const Eigen::Matrix3d& rotation_matrix) {
    return rotation_matrix.transpose() * vector;
}

std::string unix_time_iso8601() {
    namespace chrono = std::chrono;
    std::stringstream stream;

    const auto now = chrono::system_clock::now();
    const auto seconds_part = chrono::duration_cast<chrono::seconds>(now.time_since_epoch());
    const auto tt = chrono::system_clock::to_time_t(chrono::system_clock::time_point{seconds_part});
    const auto delta_us = chrono::duration_cast<chrono::microseconds>(now.time_since_epoch() - seconds_part);

    struct tm buf;
    auto* ret = gmtime_r(&tt, &buf);
    if (ret == nullptr) {
        throw std::runtime_error("failed to convert time to iso8601");
    }
    stream << std::put_time(&buf, "%FT%T");
    stream << "." << std::setw(6) << std::setfill('0') << delta_us.count() << "Z";

    return stream.str();
}

std::optional<std::string> extract_trace_id_from_traceparent(std::string_view traceparent) {
    std::vector<std::string_view> parts;
    boost::split(parts, traceparent, boost::is_any_of("-"));  // NOLINT(clang-analyzer-cplusplus.NewDeleteLeaks)

    if (parts.size() != 4 || parts[0] != "00" || parts[1].size() != 32 || parts[2].size() != 16 || parts[3].size() != 2) {
        return std::nullopt;
    }
    return std::string(parts[1]);
}

std::filesystem::path expand_telemetry_path(const std::filesystem::path& base_path,
                                            const std::string& traceid_template,
                                            const std::string& trace_id) {
    return base_path / boost::replace_all_copy(traceid_template, "{trace_id}", trace_id);
}

std::string parse_telemetry_traceid_template(const viam::sdk::ResourceConfig& cfg) {
    const auto it = cfg.attributes().find("telemetry_output_path_append_traceid");
    if (it == cfg.attributes().end()) {
        return {};
    }
    if (const auto* s = it->second.get<std::string>()) {
        if (s->find("{trace_id}") == std::string::npos) {
            throw std::invalid_argument("`telemetry_output_path_append_traceid` template string must contain `{trace_id}`");
        }
        return *s;
    }
    if (const auto* b = it->second.get<bool>()) {
        return *b ? "{trace_id}" : "";
    }
    throw std::invalid_argument("`telemetry_output_path_append_traceid` must be a boolean or a template string containing `{trace_id}`");
}

size_t validate_joint_limit_attribute(const viam::sdk::ResourceConfig& cfg, const std::string& attribute) {
    using viam::sdk::ProtoValue;

    const auto& attributes = cfg.attributes();
    auto it = attributes.find(attribute);
    if (it == attributes.end()) {
        throw std::invalid_argument(std::format("attribute `{}` is required", attribute));
    }

    const auto& value = it->second;

    if (const auto* scalar = value.get<double>()) {
        if (*scalar <= 0.0) {
            throw std::invalid_argument(std::format("attribute `{}` must be strictly positive, got {}", attribute, *scalar));
        }
        return 1;
    }

    if (const auto* arr = value.get<std::vector<ProtoValue>>()) {
        if (arr->empty()) {
            throw std::invalid_argument(std::format("attribute `{}` array must not be empty", attribute));
        }
        for (size_t i = 0; i < arr->size(); ++i) {
            const auto* elem = (*arr)[i].get<double>();
            if (!elem) {
                throw std::invalid_argument(std::format("attribute `{}` element {} is not a number", attribute, i));
            }
            if (*elem <= 0.0) {
                throw std::invalid_argument(
                    std::format("attribute `{}` element {} must be strictly positive, got {}", attribute, i, *elem));
            }
        }
        return arr->size();
    }

    throw std::invalid_argument(std::format("attribute `{}` must be a number or array of numbers", attribute));
}

Eigen::Index number_of_dof_configured(const viam::sdk::ResourceConfig& config, const std::string& attr_a, const std::string& attr_b) {
    auto dim_of = [&](const std::string& attr) -> Eigen::Index {
        const auto& value = config.attributes().at(attr);
        if (value.get<double>()) {
            return -1;
        }
        const auto* vec = value.get<std::vector<viam::sdk::ProtoValue>>();
        if (!vec) {
            throw std::invalid_argument(std::format("attribute `{}` is neither a number nor an array", attr));
        }
        return static_cast<Eigen::Index>(vec->size());
    };
    auto dim_a = dim_of(attr_a);
    auto dim_b = dim_of(attr_b);
    if (dim_a == -1 && dim_b == -1) {
        return k_default_dof;
    }
    if (dim_a == -1) {
        return dim_b;
    }
    if (dim_b == -1) {
        return dim_a;
    }
    return std::max(dim_a, dim_b);
}

Eigen::VectorXd read_limit_vector(const viam::sdk::ResourceConfig& config, const std::string& attribute, Eigen::Index target_dof) {
    const auto& value = config.attributes().at(attribute);
    if (const auto* scalar = value.get<double>()) {
        return Eigen::VectorXd::Constant(target_dof, *scalar);
    }
    const auto* arr_ptr = value.get<std::vector<viam::sdk::ProtoValue>>();
    if (!arr_ptr) {
        throw std::invalid_argument(std::format("attribute `{}` is neither a number nor an array", attribute));
    }
    const auto& arr = *arr_ptr;
    const auto n_dof = static_cast<Eigen::Index>(arr.size());
    if (n_dof != target_dof) {
        throw std::runtime_error(std::format(
            "the attribute {} number of dof : {} is not equal to the configured number of dof : {}", attribute, n_dof, target_dof));
    }
    Eigen::VectorXd result(n_dof);
    for (size_t i = 0; i < arr.size(); ++i) {
        const auto* elem = arr[i].get<double>();
        if (!elem) {
            throw std::invalid_argument(std::format("attribute `{}` element {} is not a number", attribute, i));
        }
        result[static_cast<Eigen::Index>(i)] = *elem;
    }
    return result;
}

void narrow_to_configured_limits(viam::sdk::KinematicModel& model,
                                 const Eigen::VectorXd& velocity_rad_per_sec,
                                 const Eigen::VectorXd& acceleration_rad_per_sec2) {
    if (velocity_rad_per_sec.size() != acceleration_rad_per_sec2.size()) {
        throw std::invalid_argument(std::format("velocity limits ({} joints) and acceleration limits ({} joints) must be the same length",
                                                velocity_rad_per_sec.size(),
                                                acceleration_rad_per_sec2.size()));
    }

    // this also catches limits we never populated, since a default constructed Eigen vector is
    // empty and not a run of zeros, and zero would have been published as a real limit.
    if (std::ssize(model.joints()) != velocity_rad_per_sec.size()) {
        throw std::invalid_argument(std::format(
            "kinematic model has {} joints but {} joint limits were configured", model.joints().size(), velocity_rad_per_sec.size()));
    }

    std::map<std::string, viam::sdk::JointLimits> limits;
    for (Eigen::Index i = 0; i < velocity_rad_per_sec.size(); ++i) {
        const auto& joint = model.joints()[static_cast<std::size_t>(i)];

        // our limits are in radians, which only means something for a revolute joint. a prismatic
        // joint holds mm/s, so the degrees we convert to below would be read as millimeters.
        if (!std::holds_alternative<viam::sdk::RevoluteJoint>(joint.spec)) {
            throw std::invalid_argument(
                std::format("joint `{}` is not revolute, and joint limits are only defined here for revolute joints", joint.id));
        }

        auto& limit = limits[joint.id];
        limit.max_velocity = radians_to_degrees(velocity_rad_per_sec[i]);
        limit.max_acceleration = radians_to_degrees(acceleration_rad_per_sec2[i]);
    }

    model.narrow_joint_limits(limits);
}

viam::sdk::KinematicModel kinematic_model_for_config(viam::sdk::KinematicModel model,
                                                     const Eigen::VectorXd& velocity_rad_per_sec,
                                                     const Eigen::VectorXd& acceleration_rad_per_sec2,
                                                     double trajectory_sampling_freq_hz) {
    // validate_config_ accepts a configured DOF that disagrees with the model's joint count (a
    // scalar paired with an array of another length, for instance). that has always been served as
    // the file without limits, so we keep doing that and warn. anything else narrowing refuses is
    // left to throw.
    const auto joint_count = std::ssize(model.joints());
    if (velocity_rad_per_sec.size() != joint_count || acceleration_rad_per_sec2.size() != joint_count) {
        VIAM_SDK_LOG(warn) << "serving kinematic model `" << model.name() << "` without velocity or acceleration limits: it has "
                           << joint_count << " joints but " << velocity_rad_per_sec.size() << " velocity and "
                           << acceleration_rad_per_sec2.size() << " acceleration limits were configured";
    } else {
        narrow_to_configured_limits(model, velocity_rad_per_sec, acceleration_rad_per_sec2);
    }

    // the file may carry properties of its own, and we only mean to replace the frequency.
    auto properties = model.properties().value_or(viam::sdk::KinematicProperties{});
    properties.operating_freq_hz = trajectory_sampling_freq_hz;
    model.set_properties(properties);
    return model;
}

void apply_move_limit(Eigen::VectorXd& limits, const std::variant<double, std::vector<double>>& value) {
    struct visitor {
        Eigen::VectorXd& limits;

        void operator()(double s) const {
            if (s <= 0) {
                throw std::invalid_argument(std::format("scalar move limit must be positive, got: {}", s));
            }
            limits.setConstant(degrees_to_radians(s));
        }

        void operator()(const std::vector<double>& v) const {
            const auto dof = limits.size();
            if (static_cast<Eigen::Index>(v.size()) != dof) {
                throw std::invalid_argument(
                    std::format("move limit vector must have exactly {} elements (one per joint), got {}", dof, v.size()));
            }
            for (size_t i = 0; i < v.size(); ++i) {
                if (v[i] < 0) {
                    throw std::invalid_argument(std::format("move limit element {} cannot be negative, got: {}", i, v[i]));
                }
            }
            for (size_t i = 0; i < v.size(); ++i) {
                limits[static_cast<Eigen::Index>(i)] = degrees_to_radians(v[i]);
            }
        }
    };
    std::visit(visitor{limits}, value);
}

std::optional<double> parse_stream_limit_tolerance_ratio(const viam::sdk::ResourceConfig& cfg) {
    auto ratio = find_config_attribute<double>(cfg, "stream_limit_tolerance_ratio");
    // also rejects NaN, which would otherwise make every limit check fail.
    if (ratio && !(*ratio >= 1.0)) {
        throw std::invalid_argument(std::format("attribute `stream_limit_tolerance_ratio` must be >= 1, it is: {}", *ratio));
    }
    return ratio;
}

streamed_limits make_streamed_limits(const Eigen::VectorXd& velocity_rad_per_sec,
                                     const Eigen::VectorXd& acceleration_rad_per_sec2,
                                     double tolerance_ratio) {
    return {(radians_to_degrees(velocity_rad_per_sec) * tolerance_ratio).eval(),
            (radians_to_degrees(acceleration_rad_per_sec2) * tolerance_ratio).eval()};
}

trajectory_point_t convert_streamed_point(const viam::sdk::Arm::trajectory_point& point, const streamed_limits& limits) {
    const auto dof = static_cast<std::size_t>(limits.velocity_degs_per_sec.size());

    // the controller's queue is parameterized by velocity, so a point with only positions in it
    // does not mean anything to it. we could work out velocities by differencing the positions, but
    // that would invent a profile the caller never asked for, so require them instead.
    if (!point.constraints) {
        throw std::invalid_argument("trajectory point is missing constraints (velocities are required)");
    }

    const auto& velocities = point.constraints->velocities_degs_per_sec;
    // the controller ignores accelerations right now, but the wire struct has room for them, so
    // send whatever the caller gave us instead of dropping it.
    const auto& accelerations = point.constraints->accelerations_degs_per_sec2;

    check_streamed_arity(point.positions, dof, "positions");
    check_streamed_arity(velocities, dof, "velocities");
    if (accelerations) {
        check_streamed_arity(*accelerations, dof, "accelerations");
    }

    // the controller ignores accelerations today, but we still hold them to the configured limit
    // so a client cannot come to depend on that.
    check_streamed_limits(point.time, velocities, limits.velocity_degs_per_sec, "velocity", "deg/s");
    if (accelerations) {
        check_streamed_limits(point.time, *accelerations, limits.acceleration_degs_per_sec2, "acceleration", "deg/s^2");
    }

    trajectory_point_t pt{};
    // trajectory_point_t is a packed struct, so we have to fill its arrays one element at a time.
    // a reference or a pointer cannot bind to a packed field.
    for (std::size_t i = 0; i < dof; ++i) {
        pt.positions[i] = degrees_to_radians(point.positions[i]);
        pt.velocities[i] = degrees_to_radians(velocities[i]);
        if (accelerations) {
            pt.accelerations[i] = degrees_to_radians((*accelerations)[i]);
        }
    }

    const auto secs = std::chrono::floor<std::chrono::seconds>(point.time);
    const auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(point.time - secs);
    pt.time_from_start = {boost::numeric_cast<uint32_t>(secs.count()), boost::numeric_cast<uint32_t>(nanos.count())};
    return pt;
}

std::vector<trajectory_point_t> convert_streamed_batch(const std::vector<viam::sdk::Arm::trajectory_point>& batch,
                                                       const streamed_limits& limits) {
    const auto dof = static_cast<std::size_t>(limits.velocity_degs_per_sec.size());
    if (dof == 0 || dof > static_cast<std::size_t>(NUMBER_OF_DOF)) {
        throw std::invalid_argument(std::format("arm has {} joints, which the protocol cannot carry (max {})", dof, NUMBER_OF_DOF));
    }
    if (limits.acceleration_degs_per_sec2.size() != limits.velocity_degs_per_sec.size()) {
        throw std::invalid_argument(std::format("arm has {} velocity limits but {} acceleration limits",
                                                limits.velocity_degs_per_sec.size(),
                                                limits.acceleration_degs_per_sec2.size()));
    }
    const auto converted = batch | std::views::transform([&limits](const auto& point) { return convert_streamed_point(point, limits); });
    return {converted.begin(), converted.end()};
}

void check_streamed_spacing(const std::vector<viam::sdk::Arm::trajectory_point>& batch,
                            std::chrono::microseconds interpolation_period,
                            std::optional<std::chrono::microseconds>& previous) {
    for (const auto& point : batch) {
        if (previous) {
            const auto gap = point.time - *previous;
            if (gap < interpolation_period) {
                throw std::invalid_argument(
                    std::format("trajectory points are {} us apart, closer than the controller's {} us interpolation period",
                                gap.count(),
                                interpolation_period.count()));
            }
        }
        previous = point.time;
    }
}
