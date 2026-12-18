#pragma once

#include <atomic>
#include <boost/asio/io_context.hpp>
#include <filesystem>
#include <functional>
#include <list>
#include <memory>
#include <optional>
#include <shared_mutex>
#include <stop_token>
#include <string>

#include <Eigen/Core>
#include <thread>
#include <viam/sdk/common/kinematics.hpp>
#include <viam/sdk/components/arm.hpp>
#include <viam/sdk/config/resource.hpp>
#include <viam/sdk/registry/registry.hpp>
#include "../lib/robot_socket.hpp"

using namespace viam::sdk;
using namespace robot;

class YaskawaArm final : public Arm, public std::enable_shared_from_this<YaskawaArm> {
   public:
    /// @brief Whether the trajex/totg trajectory generator is enabled by default.
    static constexpr bool k_default_enable_new_trajectory_planner = true;

    /// @brief Whether the legacy trajectory generator is enabled by default. When the new
    /// generator is also enabled, legacy only runs if the new one fails to produce a trajectory.
    static constexpr bool k_default_enable_legacy_trajectory_planner = false;

    /// @brief Default factor by which streamed points may exceed the configured velocity and
    /// acceleration limits, to absorb numerical drift from the client's planner.
    static constexpr double k_default_stream_limit_tolerance_ratio = 1.01;

    /// @brief Default for `max_trajectory_duration_secs`: a move whose generated trajectory runs
    /// longer is rejected before any of it executes.
    static constexpr double k_default_max_trajectory_duration_secs = 600.0;

    /// @brief Returns the common ModelFamily for all implementations
    static const ModelFamily& model_family();

    /// @brief Returns a Model in the correct family for the given model name.
    static Model model(std::string model_name);

    /// @brief Returns a registration for each model of ARM supported by this
    /// class.
    static std::vector<std::shared_ptr<ModelRegistration>> create_model_registrations(boost::asio::io_context& io_context);

    explicit YaskawaArm(Model model, const Dependencies& deps, const ResourceConfig& cfg, boost::asio::io_context& io_context);
    ~YaskawaArm() override;

    void configure(const Dependencies& deps, const ResourceConfig& cfg);

    /// @brief Get the joint positions of the arm (in degrees)
    /// @param extra Any additional arguments to the method.
    /// @return a vector of joint positions of the arm in degrees
    std::vector<double> get_joint_positions(const ProtoStruct& extra) override;

    /// @brief Move to the the specified joint positions (in degrees)
    /// @param positions The joint positions in degrees to move to
    /// @param extra Any additional arguments to the method.
    void move_to_joint_positions(const std::vector<double>& positions, const ProtoStruct& extra) override;

    /// @brief Move through the specified joint positions (in degrees)
    /// @param positions The joint positions to move through
    /// @param options Optional parameters that should be obeyed during the motion
    /// @param extra Any additional arguments to the method.
    void move_through_joint_positions(const std::vector<std::vector<double>>& positions,
                                      const MoveOptions& options,
                                      const viam::sdk::ProtoStruct& extra) override;

    /// @brief Run a stream of joint waypoints, in order, that are already time parameterized.
    /// @param batch_source Call this to get the next batch of waypoints.
    /// @param update_handler Called for each update this arm sends back.
    /// @param extra Any additional arguments to the method.
    /// @return How the stream ended.
    stream_outcome move_through_joint_positions_streamed(const std::function<std::optional<std::vector<trajectory_point>>()>& batch_source,
                                                         const std::function<bool(trajectory_update)>& update_handler,
                                                         const viam::sdk::ProtoStruct& extra) override;

    /// @brief Get the cartesian pose of the end effector
    /// @param extra Any additional arguments to the method.
    /// @return Pose of the end effector with respect to the arm base.
    pose get_end_position(const ProtoStruct& extra) override;

    /// @brief Reports if the arm is in motion.
    bool is_moving() override;

    /// @brief Get the kinematic model of the arm, which is the shipped model file for this arm
    /// model with the configured speed and acceleration limits on its joints.
    /// @param options Unused, since the shipped model files carry no meshes.
    /// @param extra Any additional arguments to the method.
    ///
    /// We do not override the deprecated get_kinematics on purpose. The model files are no longer
    /// SVA, so there is no raw file to serve, and viam-server from v1.15.0 writes the SVA bytes
    /// its own clients still read from this model. An older viam-server gets no kinematics from us.
    ::viam::sdk::KinematicModel get_kinematic_model(const ::viam::sdk::kinematics_options& options, const ProtoStruct& extra) override;

    /// @brief Stops the Arm.
    /// @param extra Extra arguments to pass to the resource's `stop` method.
    void stop(const ProtoStruct& extra) override;

    /// @brief This is being used as a proxy to move_to_joint_positions except
    /// with support for multiple waypoints
    /// @param command Will contain a std::vector<std::vector<double>> called
    /// positions that will contain joint waypoints
    ProtoStruct do_command(const ProtoStruct& command) override;

    /// @brief Get the status of the arm.
    ProtoStruct get_status() override;

    /// @brief Get the optional features supported by the arm. Manual mode is not
    /// software-reachable (teach mode requires the pendant keyswitch), and
    /// move_to_position is unimplemented.
    Arm::properties get_properties(const ProtoStruct&) override {
        return {false, false};
    }

    // --------------- UNIMPLEMENTED FUNCTIONS ---------------
    void move_to_position(const pose&, const ProtoStruct&) override {
        throw std::runtime_error("unimplemented");
    }

    void set_manual_mode(bool, std::chrono::seconds, const ProtoStruct&) override {
        throw std::runtime_error("unimplemented");
    }

    bool get_manual_mode(const ProtoStruct&) override {
        throw std::runtime_error("unimplemented");
    }

    // the arm server within RDK will reconstruct the geometries from the
    // kinematics and joint positions if left unimplemented
    std::vector<GeometryConfig> get_geometries(const ProtoStruct&) override {
        throw std::runtime_error("unimplemented");
    }
    /// @brief Returns `3DModel`s associated with the calling arm
    /// @return A map of `3DModel`s associated with the calling arm
    std::map<std::string, mesh> get_3d_models(const ProtoStruct&) override {
        throw std::runtime_error("unimplemented");
    }

    const std::string& telemetry_output_path() const {
        return telemetry_output_path_;
    }

   private:
    void configure_(const Dependencies& deps, const ResourceConfig& config);

    // The telemetry directory for the move being handled. With
    // `telemetry_output_path_append_traceid` set, this is the configured path plus the expanded
    // template, using the trace-id from the current request (from `traceid_metadata_key`, or the
    // traceparent header when that is unset). Falls back to the configured path when there is no
    // request context or trace-id. Must be called on the gRPC handler thread, the only place the
    // request metadata is visible.
    std::string request_telemetry_output_path_() const;

    // Flash the configured firmware to the controller. Precondition: caller holds config_mutex_
    // (do_command), or the object is not yet shared (configure_ at startup). Tears down and
    // rebuilds the FSM connection.
    ProtoStruct flash_firmware_(bool force);

    // Resolve which firmware to flash: the configured `firmware_path` if set, otherwise the
    // firmware bundled in the module tarball (if present). std::nullopt if neither is available.
    std::optional<std::filesystem::path> resolve_firmware_path_() const;

    // Firmware version-sync (RSDK-14150). expected = the `.version` sidecar next to the resolved
    // firmware; running = the controller's reported capabilities build_id (with a bounded wait for
    // the connection). firmware_status_ reports both without flashing.
    static std::optional<std::string> expected_build_id_(const std::filesystem::path& firmware_path);
    std::optional<std::string> running_build_id_(std::chrono::seconds timeout) const;
    ProtoStruct firmware_status_();

    // flash_on_start (default on): run the version-gated flash in the background. Deferred so it
    // doesn't block configure_/startup, and so the build-id compare waits for the controller to
    // actually connect (a pre-connect query reports "unknown" and would trigger a needless flash).
    // Only the primary group (group_index_ == 0) runs it, so multiple arms sharing one controller
    // don't flash concurrently.
    void start_flash_on_start_();
    void flash_on_start_task_(const std::stop_token& stop, std::shared_ptr<YaskawaController> robot);

    template <template <typename> typename lock_type>
    void check_configured_(const lock_type<std::shared_mutex>&);

    template <template <typename> typename lock_type>
    void stop_(const lock_type<std::shared_mutex>&);

    struct TrajectoryResult {
        std::vector<trajectory_point_t> samples;
        std::vector<tolerance_t> tolerance;
    };

    std::optional<TrajectoryResult> generate_trajectory_(const std::list<Eigen::VectorXd>& waypoints,
                                                         uint32_t group_index,
                                                         const std::string& unix_time,
                                                         const Eigen::VectorXd& max_velocity_vec,
                                                         const Eigen::VectorXd& max_acceleration_vec,
                                                         std::optional<RealtimeTrajectoryLogger>& logger);

    const Model model_;

    std::shared_mutex config_mutex_;
    std::shared_ptr<YaskawaController> robot_;
    uint32_t group_index_{0};
    Eigen::VectorXd velocity_limits_;
    Eigen::VectorXd acceleration_limits_;
    double trajectory_sampling_freq_{3.0};
    ::viam::sdk::KinematicModel kinematic_model_;
    double waypoint_dedup_tolerance_rad_{1e-3};
    bool use_new_trajectory_planner_{k_default_enable_new_trajectory_planner};
    bool use_legacy_trajectory_planner_{k_default_enable_legacy_trajectory_planner};
    double path_tolerance_rad_{0.1};
    std::optional<double> collinearization_ratio_;
    double segmentation_threshold_rad_{0.005};
    double stream_limit_tolerance_ratio_{k_default_stream_limit_tolerance_ratio};
    double max_trajectory_duration_secs_{k_default_max_trajectory_duration_secs};
    std::optional<double> threshold_;
    boost::asio::io_context& io_context_;
    std::filesystem::path resource_root_;
    std::string telemetry_output_path_;
    std::string telemetry_output_path_append_traceid_template_;
    std::string traceid_metadata_key_;

    // Firmware flashing (do_command "flash_firmware"): path to the MotoPlus .out on the host and
    // the optional on-controller name (defaults to the file's basename).
    std::optional<std::string> firmware_path_;
    std::optional<std::string> firmware_dest_name_;

    // Background flash_on_start task. Stacking is guarded by a claim on the controller
    // (try_begin_flash), since that outlives the arm across a reconfigure. The thread is declared
    // last so it is joined before the members it uses (robot_, config_mutex_) are destroyed.
    std::jthread flash_on_start_thread_;
};
