#define BOOST_TEST_MODULE ControllerIntegrationTest

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnull-dereference"
#include <boost/asio.hpp>
#include <boost/test/unit_test.hpp>
#pragma GCC diagnostic pop
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <list>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <json/json.h>
#include <Eigen/Dense>
#include <viam/sdk/config/resource.hpp>

#include "../robot_socket.hpp"
#include "fake_server.hpp"

#include "protocol.h"

constexpr int k_dof = 6;

viam::sdk::ResourceConfig make_config(uint16_t tcp_port, bool enable_auto_error_recovery = true) {
    viam::sdk::ProtoStruct attrs;
    attrs["host"] = viam::sdk::ProtoValue(std::string("127.0.0.1"));
    attrs["speed_rad_per_sec"] = viam::sdk::ProtoValue(1.0);
    attrs["acceleration_rad_per_sec2"] = viam::sdk::ProtoValue(1.0);
    attrs["tcp_port"] = viam::sdk::ProtoValue(static_cast<double>(tcp_port));
    attrs["enable_auto_error_recovery"] = viam::sdk::ProtoValue(enable_auto_error_recovery);
    return {"arm", "test-arm", "", std::move(attrs), "rdk:component:arm", viam::sdk::Model("test", "test", "test")};
}

// Parameterized fixture: pass a server group config (default = single 6-DOF robot).
template <const auto& ServerConfig = test::k_single_robot>
struct TestFixture {
    boost::asio::io_context io_ctx;
    std::thread io_thread;
    test::ServerPorts ports;
    test::FakeServer server;
    std::shared_ptr<robot::YaskawaController> controller;

    TestFixture() : ports(test::FakeServer::allocate_ports()), server(ports, ServerConfig) {
        io_thread = std::thread([this]() {
            auto guard = boost::asio::make_work_guard(io_ctx);
            io_ctx.run();
        });
        controller = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
    }

    ~TestFixture() {
        if (controller) {
            try {
                controller->disconnect();
            } catch (...) {
                LOGGING(debug) << "caught unknown exception";
            }
        }
        controller.reset();
        io_ctx.stop();
        if (io_thread.joinable()) {
            io_thread.join();
        }
    }

    void connect() {
        server.robot().mode = ROBOT_MODE_REMOTE;
        server.start_udp_status_pump(10);
        controller->connect().get();
        test::wait_for_connected(controller);
    }

    void reconnect() {
        std::exchange(controller, {})->disconnect();
        controller = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
        connect();
    }

    // Helper: build a waypoint list with a single target offset from zero.
    // The mock starts all joints at 0, so this moves each joint by `offset` radians.
    static std::list<Eigen::VectorXd> make_waypoints(double offset = 0.1) {
        Eigen::VectorXd target = Eigen::VectorXd::Constant(k_dof, offset);
        return {target};
    }

    // helper: build the smallest trajectory we can, two points, starting at 0 and ending at offset.
    static std::vector<trajectory_point_t> make_samples(double offset = 0.1) {
        std::vector<trajectory_point_t> samples;

        trajectory_point_t start{};
        start.time_from_start = {0, 0};
        samples.push_back(start);

        trajectory_point_t end{};
        for (int i = 0; i < k_dof; ++i) {
            end.positions[i] = offset;
        }
        end.time_from_start = {1, 0};
        samples.push_back(end);

        return samples;
    }

    // helper: build simple trajectory samples and call execute_trajectory on the given group.
    std::unique_ptr<robot::GoalRequestHandle> do_move(uint32_t group_index = 0, double offset = 0.1) {
        test::drive_mock_to_ready(controller);
        auto stream = std::make_shared<robot::MoveStream>(make_samples(offset));
        stream->close();
        return controller->execute_trajectory(group_index, k_dof, std::move(stream), {}, 3.0);
    }

    // helper: give the same trajectory to the streamed path, so a test can call extend, close or
    // abort on a move that is running or about to be.
    robot::YaskawaController::streamed_move start_streamed_move(uint32_t group_index = 0, double offset = 0.1) {
        test::drive_mock_to_ready(controller);
        return controller->enqueue_streamed_move_request(group_index, k_dof, make_samples(offset), {}, 3.0);
    }

    // helper: wait until the mock says the goal is active, so a test acts on a move that is really
    // running instead of racing the fsm.
    bool wait_for_goal_active(uint32_t group_index = 0, std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (server.robot().groups[group_index].current_goal_state == GOAL_STATE_ACTIVE) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }
};

// Owns a scratch telemetry directory for tests that hand a RealtimeTrajectoryLogger to a move.
struct TelemetryDir {
    std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        ("controller_telemetry_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

    TelemetryDir() {
        std::filesystem::create_directories(path);
    }

    ~TelemetryDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }

    std::filesystem::path log_path(const std::string& timestamp) const {
        return path / "trajectory_logs" / (timestamp + "_gp12_realtime_trajectory.json");
    }

    // The logger writes its file when the goal monitor thread lets go of it, which can land just
    // after the move's completion future is ready. Poll until the file parses, since we can also
    // catch it after the truncate but before the write finishes.
    Json::Value wait_and_parse(const std::string& timestamp, std::chrono::milliseconds timeout = std::chrono::seconds(5)) const {
        const auto file = log_path(timestamp);
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        const Json::CharReaderBuilder builder;
        std::string errs;
        while (std::chrono::steady_clock::now() < deadline) {
            if (std::ifstream in(file); in.is_open()) {
                Json::Value root;
                if (Json::parseFromStream(builder, in, &root, &errs)) {
                    return root;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        BOOST_FAIL("trajectory log was never written in full: " << file << " (last parse error: " << errs << ")");
        return {};
    }
};

using ControllerFixture = TestFixture<>;
using GantryFixture = TestFixture<test::k_gantry_r1_b1>;
using DualArmFixture = TestFixture<test::k_dual_arm>;

// ==================== Suite 1: Basic Communication ====================

BOOST_AUTO_TEST_SUITE(basic_communication)

BOOST_FIXTURE_TEST_CASE(connect_disconnect, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    BOOST_CHECK_GE(server.robot().connection_count, 1U);
    controller->disconnect();
    // Allow server to notice the disconnect
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
}

BOOST_FIXTURE_TEST_CASE(heartbeat_running, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    BOOST_CHECK_GT(server.robot().last_heartbeat, 0);
}

BOOST_FIXTURE_TEST_CASE(servo_power_on, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    controller->turn_servo_power_on();
    BOOST_CHECK_EQUAL(server.robot().servo_power_on, 1);
}

BOOST_FIXTURE_TEST_CASE(reset_errors, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Put the mock into error state
    server.robot().in_error = true;
    server.robot().error_count = 1;
    server.robot().error_codes[0] = 99;
    // Wait for the status pump to propagate the error state to the controller
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    controller->reset_errors();
    BOOST_CHECK_EQUAL(server.robot().in_error, false);
    BOOST_CHECK_EQUAL(server.robot().error_count, 0);
}

BOOST_FIXTURE_TEST_CASE(set_motion_mode, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    controller->setMotionMode(1);
    BOOST_CHECK_EQUAL(server.robot().motion_mode, 1);
}

BOOST_FIXTURE_TEST_CASE(stop_motion, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    controller->turn_servo_power_on();
    controller->send_test_trajectory();
    BOOST_CHECK(server.robot().groups[0].in_motion);
    bool stopped = controller->stop(0);
    BOOST_CHECK(stopped);
    BOOST_CHECK(!server.robot().groups[0].in_motion);
}

BOOST_FIXTURE_TEST_CASE(test_trajectory_command, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    controller->turn_servo_power_on();
    controller->send_test_trajectory();
    BOOST_CHECK_EQUAL(server.robot().groups[0].trajectory_active, 1);
}

BOOST_FIXTURE_TEST_CASE(test_error_command, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    BOOST_CHECK_THROW(controller->send_test_error_command(), std::runtime_error);
}

BOOST_FIXTURE_TEST_CASE(get_robot_status, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Override the fixture's mode=REMOTE so we can observe the mock's default.
    server.robot().mode = 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto status = controller->get_robot_status();
    BOOST_CHECK_EQUAL(status.mode, 1);
    BOOST_CHECK(!status.e_stopped);
}

BOOST_FIXTURE_TEST_CASE(get_position_velocity_torque, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Set known positions on mock
    for (int i = 0; i < k_dof; ++i) {
        server.robot().groups[0].positions[i] = i * 10.0;
    }
    // Wait for pump to push the new values
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto pvt = controller->get_group_position_velocity_torque(0);
    for (int i = 0; i < k_dof; ++i) {
        BOOST_CHECK_CLOSE(pvt.position[static_cast<size_t>(i)], i * 10.0, 1e-6);
    }
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 2: Goal/Trajectory Lifecycle ====================

BOOST_AUTO_TEST_SUITE(goal_trajectory_lifecycle)

BOOST_FIXTURE_TEST_CASE(move_simple, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto handle = do_move();
    auto state = handle->wait();
    BOOST_CHECK_EQUAL(state, GOAL_STATE_SUCCEEDED);
}

BOOST_FIXTURE_TEST_CASE(move_get_status, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto handle = do_move();
    auto status = handle->get_status().get();
    BOOST_CHECK(status.state == GOAL_STATE_ACTIVE || status.state == GOAL_STATE_SUCCEEDED);
    handle->wait();
}

BOOST_FIXTURE_TEST_CASE(move_cancel, ControllerFixture, *boost::unit_test::timeout(30)) {
    connect();
    // Use a larger offset so the trajectory takes longer, giving us time to cancel
    auto handle = do_move(0, 1.0);
    // Brief pause so the goal is accepted and active
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    handle->cancel();
    auto state = handle->wait();
    BOOST_CHECK(state == GOAL_STATE_CANCELLED || state == GOAL_STATE_ABORTED);
}

BOOST_FIXTURE_TEST_CASE(cancel_after_completion, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto handle = do_move();
    auto state = handle->wait();
    BOOST_CHECK_EQUAL(state, GOAL_STATE_SUCCEEDED);
    // Cancel after completion must not crash
    BOOST_CHECK_NO_THROW(handle->cancel());
}

BOOST_FIXTURE_TEST_CASE(full_move_lifecycle, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto handle = do_move();
    BOOST_CHECK_EQUAL(handle->wait(), GOAL_STATE_SUCCEEDED);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 2b: Streamed Move Lifecycle ====================
//
// These cover what a streamed move and the goal monitor promise each other. Priming, end of
// stream, aborting, and what a producer sees once the move is over.
//
// They cannot cover adding points to a goal that is already running. The real controller merges a
// second MSG_MOVE_GOAL into the active goal's queue, but the mock just rejects it, since
// mock_robot_accept_goal refuses while a goal is ACTIVE. The move_large_offset case has the same
// problem. So every trajectory here fits in the first chunk. We have run that path on hardware,
// including partial accepts, but nothing tests it. To fix that the mock needs to merge an append
// into an ACTIVE goal the way the firmware does.

BOOST_AUTO_TEST_SUITE(streamed_move_lifecycle)

// we have to prime a streamed move because the fsm worker thread sends the first chunk, and that
// thread also sends the heartbeat, so it can never sit there waiting on a producer.
BOOST_FIXTURE_TEST_CASE(streamed_move_requires_priming, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    BOOST_CHECK_THROW(controller->enqueue_streamed_move_request(0, k_dof, {}, {}, 3.0), std::invalid_argument);
}

// one point is not a trajectory, it just says where the motion starts, which is where the arm
// already is. the controller will not open a goal with fewer than k_min_goal_points, so we catch
// this here instead of sending a goal the firmware is going to reject.
BOOST_FIXTURE_TEST_CASE(streamed_move_rejects_single_point_prime, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    auto samples = make_samples();
    samples.resize(1);
    BOOST_REQUIRE_LT(samples.size(), robot::k_min_goal_points);

    BOOST_CHECK_THROW(controller->enqueue_streamed_move_request(0, k_dof, std::move(samples), {}, 3.0), std::invalid_argument);
}

// the mock says its interpolation period is 4ms, so it cannot take points faster than 250 Hz.
// sampling faster than that asks it for more points per cycle than it can run, and the arm would
// go through the trajectory faster than we timed it for instead of failing.
BOOST_FIXTURE_TEST_CASE(move_rejects_sampling_faster_than_interpolation, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    BOOST_CHECK_EQUAL(controller->interpolation_period(0).count(), 4000);
    BOOST_CHECK_THROW(controller->enqueue_streamed_move_request(0, k_dof, make_samples(), {}, 300.0), std::invalid_argument);

    auto samples = make_samples();
    BOOST_CHECK_THROW(controller->enqueue_move_request(0, k_dof, std::move(samples), {}, 300.0), std::invalid_argument);

    // right at the limit still works, so we should not reject it.
    BOOST_CHECK_NO_THROW(controller->enqueue_streamed_move_request(0, k_dof, make_samples(), {}, 250.0));
}

BOOST_FIXTURE_TEST_CASE(streamed_move_completes_after_close, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto move = start_streamed_move();

    BOOST_CHECK(move.stream->close());
    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    BOOST_CHECK_NO_THROW(move.completion.get());

    // everything we primed made it to the controller as one goal.
    auto* echoed = mock_robot_echo_trajectory(&server.robot(), 0);
    BOOST_REQUIRE(echoed != nullptr);
    BOOST_CHECK_EQUAL(echoed->trajectory_size, 2U);
}

// nobody has a streamed move's whole trajectory up front, so the goal monitor records each point
// as it takes it off the stream, and samples the arm while the move runs.
BOOST_FIXTURE_TEST_CASE(streamed_move_logs_planned_trajectory, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);
    const TelemetryDir telemetry;
    const std::string timestamp = "streamed";

    auto move = controller->enqueue_streamed_move_request(
        0, k_dof, make_samples(), {}, 3.0, robot::RealtimeTrajectoryLogger(telemetry.path.string(), timestamp, "gp12", 0));
    BOOST_REQUIRE(move.stream->close());
    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    BOOST_REQUIRE_NO_THROW(move.completion.get());

    const auto root = telemetry.wait_and_parse(timestamp);
    BOOST_REQUIRE(root["planned_trajectory"].isArray());
    BOOST_REQUIRE_EQUAL(root["planned_trajectory"].size(), 2U);
    BOOST_CHECK_CLOSE(root["planned_trajectory"][1]["time_from_start_sec"].asDouble(), 1.0, 1e-6);
    BOOST_CHECK_CLOSE(root["planned_trajectory"][1]["positions_rad"][0].asDouble(), 0.1, 1e-6);
    BOOST_CHECK_GT(root["realtime_samples"].size(), 0U);
    BOOST_CHECK(root.isMember("goal_accepted_timestamps_ms"));
}

// a unary move records its plan before it is enqueued, so the goal monitor must not record the
// same points again as it takes them.
BOOST_FIXTURE_TEST_CASE(unary_move_logs_planned_trajectory_once, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);
    const TelemetryDir telemetry;
    const std::string timestamp = "unary";

    auto samples = make_samples();
    robot::RealtimeTrajectoryLogger logger(telemetry.path.string(), timestamp, "gp12", 0);
    logger.extend_planned_trajectory(samples, k_dof);

    auto completion = controller->enqueue_move_request(0, k_dof, std::move(samples), {}, 3.0, std::move(logger));
    BOOST_REQUIRE(completion.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    BOOST_REQUIRE_NO_THROW(completion.get());

    const auto root = telemetry.wait_and_parse(timestamp);
    BOOST_REQUIRE(root["planned_trajectory"].isArray());
    BOOST_CHECK_EQUAL(root["planned_trajectory"].size(), 2U);
    BOOST_CHECK_GT(root["realtime_samples"].size(), 0U);
}

// the arm running out of points only means the move is done if the producer said the trajectory
// was over. otherwise the arm ran out early and we have to report that instead of calling it a
// clean finish.
BOOST_FIXTURE_TEST_CASE(unclosed_stream_fails_when_the_arm_runs_out, ControllerFixture, *boost::unit_test::timeout(20)) {
    connect();
    auto move = start_streamed_move();

    // never close the stream. the goal gets to SUCCEEDED while the producer is still supposedly
    // feeding it, and the monitor fails the move.
    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(15)) == std::future_status::ready);
    BOOST_CHECK_EXCEPTION(move.completion.get(), std::runtime_error, [](const std::runtime_error& ex) {
        return std::string(ex.what()).find("ended earlier than expected") != std::string::npos;
    });
}

// aborting is how a producer says its move is never going to finish, for example the rpc was
// cancelled or a later point was malformed. the reason it gives is what the caller gets back,
// whether the abort lands before the fsm sends the move or after the goal is already running.
BOOST_FIXTURE_TEST_CASE(abort_fails_the_move_with_its_reason, ControllerFixture, *boost::unit_test::timeout(20)) {
    connect();
    auto move = start_streamed_move(0, 1.0);

    move.stream->abort("producer gave up");

    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(15)) == std::future_status::ready);
    BOOST_CHECK_EXCEPTION(move.completion.get(), std::runtime_error, [](const std::runtime_error& ex) {
        return std::string(ex.what()).find("producer gave up") != std::string::npos;
    });
}

// aborting once the goal is running is the case where we actually have to stop the arm. the
// monitor sees it on its next tick, stops the group, and fails the move. the case above usually
// happens before we send the move, where bailing out is all we need to do.
BOOST_FIXTURE_TEST_CASE(abort_mid_flight_stops_the_arm, ControllerFixture, *boost::unit_test::timeout(20)) {
    connect();
    auto move = start_streamed_move(0, 1.0);

    BOOST_REQUIRE(wait_for_goal_active());
    BOOST_REQUIRE(server.robot().groups[0].in_motion);

    move.stream->abort("producer faulted mid-stream");

    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(15)) == std::future_status::ready);
    BOOST_CHECK_EXCEPTION(move.completion.get(), std::runtime_error, [](const std::runtime_error& ex) {
        return std::string(ex.what()).find("producer faulted mid-stream") != std::string::npos;
    });
    BOOST_CHECK(!server.robot().groups[0].in_motion);
}

// whoever stops the arm can say why, and the client's move fails with that reason rather than with
// the monitor's account of what it saw, which is that the goal ended with points left over.
BOOST_FIXTURE_TEST_CASE(abort_moves_reports_the_callers_reason, ControllerFixture, *boost::unit_test::timeout(20)) {
    connect();
    auto move = start_streamed_move(0, 1.0);

    BOOST_REQUIRE(wait_for_goal_active());

    controller->abort_moves(0, "move stopped by the arm's stop API");

    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(15)) == std::future_status::ready);
    BOOST_CHECK_EXCEPTION(move.completion.get(), std::runtime_error, [](const std::runtime_error& ex) {
        return std::string(ex.what()).find("move stopped by the arm's stop API") != std::string::npos;
    });
    BOOST_CHECK(!server.robot().groups[0].in_motion);
}

// aborting a group that is not moving is a no-op, so a stop that races the end of a move does not
// have to check first.
BOOST_FIXTURE_TEST_CASE(abort_moves_on_an_idle_group_does_nothing, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    BOOST_CHECK_NO_THROW(controller->abort_moves(0, "nothing to stop"));
}

// once the move is over we finish the stream, so a producer that is still feeding it hears about
// it from extend and close instead of piling points into a buffer nobody is going to read.
BOOST_FIXTURE_TEST_CASE(producer_learns_the_move_is_over, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto move = start_streamed_move();

    BOOST_REQUIRE(move.stream->close());
    BOOST_REQUIRE(move.completion.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    BOOST_REQUIRE_NO_THROW(move.completion.get());

    BOOST_CHECK(move.stream->finished());
    BOOST_CHECK(!move.stream->extend(make_samples(0.2)));
    BOOST_CHECK(!move.stream->close());
}

// we reject a streamed move up front for the same reasons we reject a unary one. the fsm decides
// whether the arm can move at all, not the stream.
BOOST_FIXTURE_TEST_CASE(streamed_move_rejects_when_e_stopped, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    server.robot().e_stopped = true;
    test::wait_for_state(controller, "independent(");

    BOOST_CHECK_THROW(controller->enqueue_streamed_move_request(0, k_dof, make_samples(), {}, 3.0), std::runtime_error);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 3: Trajectory Corner Cases ====================

BOOST_AUTO_TEST_SUITE(trajectory_corner_cases)

BOOST_FIXTURE_TEST_CASE(move_to_current_position, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Target is (near) current position — move() should detect this and succeed immediately
    auto handle = do_move(0, 0.0);
    BOOST_CHECK_EQUAL(handle->wait(), GOAL_STATE_SUCCEEDED);
}

BOOST_FIXTURE_TEST_CASE(move_small_offset, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto handle = do_move(0, 0.05);
    BOOST_CHECK_EQUAL(handle->wait(), GOAL_STATE_SUCCEEDED);
}

BOOST_FIXTURE_TEST_CASE(move_large_offset, ControllerFixture, *boost::unit_test::timeout(30)) {
    connect();
    // Larger offset but still fits in one chunk (mock doesn't support streaming)
    auto handle = do_move(0, 0.5);
    BOOST_CHECK_EQUAL(handle->wait(), GOAL_STATE_SUCCEEDED);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 4: Connectivity Robustness ====================

BOOST_AUTO_TEST_SUITE(connectivity_robustness)

BOOST_AUTO_TEST_CASE(connection_refused, *boost::unit_test::timeout(15)) {
    auto ports = test::FakeServer::allocate_ports();

    boost::asio::io_context io_ctx;
    auto io_thread = std::thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    auto ctrl = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
    // The FSM connects asynchronously and retries indefinitely; with no server on the
    // configured port, it stays in state_disconnected_. Give it a few cycles to attempt
    // and fail at least once, then verify we never left disconnected.
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    BOOST_CHECK(ctrl->describe_state().starts_with("disconnected"));
    ctrl->disconnect();

    io_ctx.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

BOOST_FIXTURE_TEST_CASE(client_disconnect_reconnect, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    controller->turn_servo_power_on();
    BOOST_CHECK_EQUAL(server.robot().servo_power_on, 1);

    reconnect();

    controller->turn_servo_power_on();
    BOOST_CHECK_EQUAL(server.robot().servo_power_on, 1);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 5: Error Handling ====================

BOOST_AUTO_TEST_SUITE(error_handling)

BOOST_FIXTURE_TEST_CASE(error_propagation, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    try {
        controller->send_test_error_command();
        BOOST_FAIL("Expected exception");
    } catch (const std::runtime_error& e) {
        std::string msg = e.what();
        BOOST_CHECK(msg.find("MSG_TEST_ERROR_COMMAND") != std::string::npos || msg.find("error") != std::string::npos);
    }
}

BOOST_FIXTURE_TEST_CASE(error_reset_then_operate, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Trigger error
    BOOST_CHECK_THROW(controller->send_test_error_command(), std::runtime_error);

    // Wait for error state to propagate via UDP pump
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Reset and operate
    controller->reset_errors();
    // Wait for reset to propagate
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    controller->turn_servo_power_on();
    BOOST_CHECK_EQUAL(server.robot().servo_power_on, 1);

    controller->send_test_trajectory();
    BOOST_CHECK_EQUAL(server.robot().groups[0].trajectory_active, 1);
}

BOOST_FIXTURE_TEST_CASE(move_rejects_when_e_stopped, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Simulate e-stop and let UDP propagate so the FSM transitions to
    // `independent(estop, ...)`. The FSM's enqueue_move_request rejects from
    // any independent state with a human-required bit set (k_estop is one),
    // which is the production path for e-stop rejection. The IsReady() gate
    // inside turn_servo_power_on/setMotionMode was removed in this PR — the
    // FSM is now the single authority on whether a move can be issued.
    server.robot().e_stopped = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::vector<trajectory_point_t> samples;
    {
        trajectory_point_t start{};
        start.time_from_start = {0, 0};
        samples.push_back(start);
        trajectory_point_t end{};
        for (int i = 0; i < k_dof; ++i) {
            end.positions[i] = 0.1;
        }
        end.time_from_start = {1, 0};
        samples.push_back(end);
    }
    BOOST_CHECK_THROW(controller->enqueue_move_request(0, k_dof, std::move(samples), {}, 3.0), std::runtime_error);
}

// when the controller rejects a later chunk it keeps running the points it already queued, so the
// monitor has to stop the arm itself before it fails the move. the mock rejects any MSG_MOVE_GOAL
// while a goal is ACTIVE and leaves that goal running, which is the same thing the controller does
// with a chunk it will not take.
BOOST_FIXTURE_TEST_CASE(rejected_chunk_stops_the_arm, ControllerFixture, *boost::unit_test::timeout(30)) {
    connect();
    test::drive_mock_to_ready(controller);

    // more than one 200-point chunk, so there is a second chunk to reject.
    std::vector<trajectory_point_t> samples(250);
    for (size_t i = 0; i < samples.size(); ++i) {
        samples[i].time_from_start = {static_cast<uint32_t>(i), 0};
        for (int j = 0; j < k_dof; ++j) {
            samples[i].positions[j] = 0.001 * static_cast<double>(i);
        }
    }
    auto stream = std::make_shared<robot::MoveStream>(std::move(samples));
    stream->close();
    auto handle = controller->execute_trajectory(0, k_dof, std::move(stream), {}, 3.0);

    BOOST_CHECK_THROW(handle->wait(), std::runtime_error);
    // the mock finishes every goal 1s after accepting it, whatever the timestamps say. normally the
    // rejection and stop land well inside that and the goal ends ABORTED, but a starved runner can let
    // it reach SUCCEEDED first, which fails the move through the early-completion path instead. either
    // way the arm must not still be running once the move has failed.
    BOOST_CHECK_NE(server.robot().groups[0].current_goal_state, GOAL_STATE_ACTIVE);
    BOOST_CHECK_EQUAL(server.robot().groups[0].in_motion, 0);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 5a: Robot Status Parsing ====================

BOOST_AUTO_TEST_SUITE(robot_status_parsing)

namespace {

robot::Message robot_status_message(size_t code_slots, const std::vector<int32_t>& active_codes, int32_t size) {
    std::vector<uint8_t> payload;
    auto append = [&payload](const auto& value) {
        const auto* bytes = reinterpret_cast<const uint8_t*>(&value);
        payload.insert(payload.end(), bytes, bytes + sizeof(value));
    };
    append(int64_t{1234});
    append(int32_t{ROBOT_MODE_REMOTE});
    append(uint8_t{0});  // e_stopped
    append(uint8_t{1});  // drives_powered
    append(uint8_t{0});  // motion_possible
    append(uint8_t{0});  // in_motion
    append(uint8_t{1});  // in_error
    for (size_t i = 0; i < code_slots; ++i) {
        append(i < active_codes.size() ? active_codes[i] : int32_t{0});
    }
    append(size);
    return robot::Message(MSG_ROBOT_STATUS, std::move(payload));
}

}  // namespace

BOOST_AUTO_TEST_CASE(parses_the_motoplus_firmware_layout) {
    const robot::RobotStatusMessage status(robot_status_message(5, {4321, 380}, 2));
    BOOST_CHECK_EQUAL(status.mode, ROBOT_MODE_REMOTE);
    BOOST_CHECK(status.in_error);
    BOOST_CHECK(status.error_codes == (std::vector<int32_t>{4321, 380}));
}

BOOST_AUTO_TEST_CASE(parses_the_full_protocol_layout) {
    const robot::RobotStatusMessage status(robot_status_message(MAX_ALARM_COUNT + 1, {4321}, 1));
    BOOST_CHECK(status.error_codes == (std::vector<int32_t>{4321}));
}

BOOST_AUTO_TEST_CASE(rejects_a_payload_matching_neither_layout) {
    BOOST_CHECK_THROW(robot::RobotStatusMessage(robot_status_message(8, {}, 0)), std::runtime_error);
}

BOOST_AUTO_TEST_CASE(rejects_a_count_larger_than_the_code_slots) {
    BOOST_CHECK_THROW(robot::RobotStatusMessage(robot_status_message(5, {}, 6)), std::runtime_error);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 5b: FSM Wake-Up ====================

BOOST_AUTO_TEST_SUITE(fsm_wake_up)

// Force the FSM into state_independent_(k_in_error) and verify that enqueueing
// a move triggers the wake-up path: handle_move_request calls reset_errors,
// the mock clears in_error, upgrade_downgrade transitions to ready on the next
// tick, and the move dispatches and completes successfully.
//
// `enable_auto_error_recovery` is disabled so we exercise the move-triggered
// wake-up path in isolation rather than the passive 3-strikes reset path in
// upgrade_downgrade.
BOOST_AUTO_TEST_CASE(move_wakes_arm_from_in_error, *boost::unit_test::timeout(15)) {
    auto ports = test::FakeServer::allocate_ports();
    test::FakeServer server(ports);

    boost::asio::io_context io_ctx;
    auto io_thread = std::thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    viam::sdk::ProtoStruct attrs;
    attrs["host"] = viam::sdk::ProtoValue(std::string("127.0.0.1"));
    attrs["speed_rad_per_sec"] = viam::sdk::ProtoValue(1.0);
    attrs["acceleration_rad_per_sec2"] = viam::sdk::ProtoValue(1.0);
    attrs["tcp_port"] = viam::sdk::ProtoValue(static_cast<double>(ports.tcp_port));
    attrs["enable_auto_error_recovery"] = viam::sdk::ProtoValue(false);
    viam::sdk::ResourceConfig config(
        "arm", "test-arm", "", std::move(attrs), "rdk:component:arm", viam::sdk::Model("test", "test", "test"));

    server.robot().mode = ROBOT_MODE_REMOTE;
    server.start_udp_status_pump(10);
    auto controller = std::make_shared<robot::YaskawaController>(io_ctx, config);
    controller->connect().get();
    test::wait_for_connected(controller);
    // Drive the mock into a state the FSM will see as ready (mock starts with
    // drives_powered=0, motion_possible=0, so the FSM would otherwise stick in
    // independent(servo_off, motion_blocked)).
    test::drive_mock_to_ready(controller);
    BOOST_REQUIRE_EQUAL(controller->describe_state(), "ready");

    // Drop the arm into in_error and wait for the FSM to land in independent(in_error).
    server.robot().in_error = true;
    server.robot().error_count = 1;
    server.robot().error_codes[0] = 42;
    test::wait_for_state(controller, "independent(in_error");
    BOOST_TEST_INFO("state before move: " << controller->describe_state());
    BOOST_REQUIRE(controller->describe_state().starts_with("independent(in_error"));

    // Enqueue a move via the FSM. The wake-up path should fire, clear in_error
    // via reset_errors, transition to ready, and dispatch.
    std::vector<trajectory_point_t> samples;
    {
        trajectory_point_t start{};
        start.time_from_start = {0, 0};
        samples.push_back(start);
        trajectory_point_t end{};
        for (int i = 0; i < k_dof; ++i) {
            end.positions[i] = 0.1;
        }
        end.time_from_start = {1, 0};
        samples.push_back(end);
    }
    auto fut = controller->enqueue_move_request(0, k_dof, std::move(samples), {}, 3.0);
    BOOST_REQUIRE(fut.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    BOOST_CHECK_NO_THROW(fut.get());
    BOOST_CHECK_EQUAL(server.robot().in_error, false);

    controller->disconnect();
    io_ctx.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

// A failed wake-up must not poison later moves while the not-ready mask stays the same.
// The first servo-on never powers the drives (on the real controller, a servo-on refused while
// a safety condition is active), so the arm stays independent(servo_off, motion_blocked) and the
// first move fails. The second move must wake the arm again rather than fail without trying.
BOOST_AUTO_TEST_CASE(move_retries_wake_up_after_a_failed_one, *boost::unit_test::timeout(40)) {
    auto ports = test::FakeServer::allocate_ports();
    test::FakeServer server(ports);

    boost::asio::io_context io_ctx;
    auto io_thread = std::thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    server.robot().mode = ROBOT_MODE_REMOTE;
    server.start_udp_status_pump(10);
    auto controller = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
    controller->connect().get();
    test::wait_for_connected(controller);
    test::wait_for_state(controller, "independent(servo_off, motion_blocked)");
    BOOST_REQUIRE_EQUAL(controller->describe_state(), "independent(servo_off, motion_blocked)");

    fault_rule_t stall_servo_on{};
    stall_servo_on.fault = FAULT_UNRESPONSIVE;
    stall_servo_on.trigger = TRIGGER_ON_MESSAGE_TYPE;
    stall_servo_on.trigger_message_type = MSG_TURN_SERVO_POWER_ON;
    stall_servo_on.one_shot = true;
    server.inject_rule(stall_servo_on);

    auto make_move = [] {
        std::vector<trajectory_point_t> samples;
        trajectory_point_t start{};
        start.time_from_start = {0, 0};
        samples.push_back(start);
        trajectory_point_t end{};
        for (int i = 0; i < k_dof; ++i) {
            end.positions[i] = 0.1;
        }
        end.time_from_start = {1, 0};
        samples.push_back(end);
        return samples;
    };

    auto first = controller->enqueue_move_request(0, k_dof, make_move(), {}, 3.0);
    BOOST_REQUIRE(first.wait_for(std::chrono::seconds(15)) == std::future_status::ready);
    BOOST_CHECK_THROW(first.get(), std::exception);
    BOOST_REQUIRE_EQUAL(controller->describe_state(), "independent(servo_off, motion_blocked)");

    auto second = controller->enqueue_move_request(0, k_dof, make_move(), {}, 3.0);
    BOOST_REQUIRE(second.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    BOOST_CHECK_NO_THROW(second.get());

    controller->disconnect();
    io_ctx.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

// When the controller refuses servo power, the move must fail with the controller's reason
// (e.g. a PFL safety stop), not a generic "bits did not clear", and the next move must try again.
BOOST_AUTO_TEST_CASE(move_error_names_why_the_controller_refused_servo_power, *boost::unit_test::timeout(30)) {
    auto ports = test::FakeServer::allocate_ports();
    test::FakeServer server(ports);

    boost::asio::io_context io_ctx;
    auto io_thread = std::thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    server.robot().mode = ROBOT_MODE_REMOTE;
    server.start_udp_status_pump(10);
    auto controller = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
    controller->connect().get();
    test::wait_for_connected(controller);
    test::wait_for_state(controller, "independent(servo_off, motion_blocked)");
    BOOST_REQUIRE_EQUAL(controller->describe_state(), "independent(servo_off, motion_blocked)");

    const std::string refusal = "servo power refused: A PFL event has occurred. Please return the robot to a safe state "
                                "(mpSetServoPower 0x3450)";
    server.refuse_next_servo_power_on(refusal);

    auto make_move = [] {
        std::vector<trajectory_point_t> samples;
        trajectory_point_t start{};
        start.time_from_start = {0, 0};
        samples.push_back(start);
        trajectory_point_t end{};
        for (int i = 0; i < k_dof; ++i) {
            end.positions[i] = 0.1;
        }
        end.time_from_start = {1, 0};
        samples.push_back(end);
        return samples;
    };

    auto first = controller->enqueue_move_request(0, k_dof, make_move(), {}, 3.0);
    BOOST_REQUIRE(first.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    std::string error;
    try {
        first.get();
    } catch (const std::exception& ex) {
        error = ex.what();
    }
    BOOST_TEST_INFO("move error: " << error);
    BOOST_CHECK(error.find(refusal) != std::string::npos);

    auto second = controller->enqueue_move_request(0, k_dof, make_move(), {}, 3.0);
    BOOST_REQUIRE(second.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    BOOST_CHECK_NO_THROW(second.get());

    controller->disconnect();
    io_ctx.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 5b: Not-Ready Reasons ====================

BOOST_AUTO_TEST_SUITE(not_ready_reasons)

namespace {

std::vector<std::string> reason_codes(const std::vector<robot::YaskawaController::not_ready_reason>& reasons) {
    std::vector<std::string> codes;
    for (const auto& r : reasons) {
        codes.push_back(r.reason);
    }
    return codes;
}

// The FSM publishes its mask once per cycle, so poll until the reasons settle on `expected`.
std::vector<std::string> wait_for_reasons(const std::shared_ptr<robot::YaskawaController>& controller,
                                          const std::vector<std::string>& expected,
                                          std::chrono::milliseconds timeout = std::chrono::seconds(3)) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    auto codes = reason_codes(controller->not_ready_reasons());
    while (codes != expected && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        codes = reason_codes(controller->not_ready_reasons());
    }
    return codes;
}

}  // namespace

BOOST_FIXTURE_TEST_CASE(conditions_the_module_clears_are_not_reasons, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    // The mock starts with servo power off and motion not possible, which a move wakes from.
    test::wait_for_state(controller, "independent(servo_off, motion_blocked)");
    BOOST_REQUIRE_EQUAL(controller->describe_state(), "independent(servo_off, motion_blocked)");
    BOOST_CHECK(controller->not_ready_reasons().empty());

    test::drive_mock_to_ready(controller);
    BOOST_CHECK(controller->not_ready_reasons().empty());
}

BOOST_FIXTURE_TEST_CASE(estop_is_a_reason, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    server.robot().e_stopped = true;
    BOOST_CHECK(wait_for_reasons(controller, {"estop"}) == std::vector<std::string>{"estop"});

    server.robot().e_stopped = false;
    BOOST_CHECK(wait_for_reasons(controller, {}).empty());
}

BOOST_FIXTURE_TEST_CASE(pendant_out_of_remote_is_operator_control, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    for (const auto& [mode, mode_name] : {std::pair{ROBOT_MODE_TEACH, "teach"}, std::pair{ROBOT_MODE_PLAY, "play"}}) {
        BOOST_TEST_CONTEXT("mode " << mode_name) {
            server.robot().mode = mode;
            BOOST_CHECK(wait_for_reasons(controller, {"operator_control"}) == std::vector<std::string>{"operator_control"});
            const auto reasons = controller->not_ready_reasons();
            BOOST_REQUIRE_EQUAL(reasons.size(), 1U);
            BOOST_CHECK_EQUAL(reasons[0].message, std::string("the pendant is in ") + mode_name + " mode");
            server.robot().mode = ROBOT_MODE_REMOTE;
            BOOST_CHECK(wait_for_reasons(controller, {}).empty());
        }
    }
}

BOOST_FIXTURE_TEST_CASE(estop_and_operator_control_together, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    server.robot().e_stopped = true;
    server.robot().mode = ROBOT_MODE_TEACH;
    const std::vector<std::string> expected{"estop", "operator_control"};
    BOOST_CHECK(wait_for_reasons(controller, expected) == expected);
}

// A flash tears the FSM down with disconnect() and rebuilds it with connect(), the same as here.
BOOST_FIXTURE_TEST_CASE(disconnected_replaces_every_other_reason, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);
    server.robot().e_stopped = true;
    BOOST_REQUIRE(wait_for_reasons(controller, {"estop"}) == std::vector<std::string>{"estop"});

    controller->disconnect();
    BOOST_CHECK(reason_codes(controller->not_ready_reasons()) == std::vector<std::string>{"disconnected"});

    controller->connect().get();
    BOOST_CHECK(wait_for_reasons(controller, {"estop"}) == std::vector<std::string>{"estop"});
}

// TCP heartbeats keep succeeding here, so only the age of the last packet gives it away.
BOOST_FIXTURE_TEST_CASE(stopped_status_updates_are_disconnected, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    server.stop_udp_status_pump();
    BOOST_CHECK(wait_for_reasons(controller, {"disconnected"}, std::chrono::seconds(5)) == std::vector<std::string>{"disconnected"});
    BOOST_CHECK_EQUAL(controller->describe_state(), "ready");

    server.start_udp_status_pump(10);
    BOOST_CHECK(wait_for_reasons(controller, {}).empty());
}

BOOST_FIXTURE_TEST_CASE(invalid_datagrams_do_not_stop_status_updates, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    protocol_header_t header{};
    header.magic_number = PROTOCOL_MAGIC_NUMBER;
    header.version = PROTOCOL_VERSION;
    header.message_type = MSG_ROBOT_STATUS;
    header.payload_length = 0;

    boost::asio::ip::udp::socket sender(io_ctx, boost::asio::ip::udp::v4());
    const boost::asio::ip::udp::endpoint module(boost::asio::ip::address_v4::loopback(), server.ctx()->client.registered_udp_port);
    sender.send_to(boost::asio::buffer("junk", 4), module);
    sender.send_to(boost::asio::buffer(&header, sizeof(header)), module);

    // An e-stop only shows up if packets after the invalid ones are still being read.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    server.robot().e_stopped = true;
    BOOST_CHECK(wait_for_reasons(controller, {"estop"}) == std::vector<std::string>{"estop"});
}

BOOST_FIXTURE_TEST_CASE(connecting_reports_no_false_reasons, ControllerFixture, *boost::unit_test::timeout(15)) {
    server.robot().mode = ROBOT_MODE_REMOTE;
    server.start_udp_status_pump(10);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    auto codes = reason_codes(controller->not_ready_reasons());
    while (!codes.empty() && std::chrono::steady_clock::now() < deadline) {
        BOOST_REQUIRE(codes == std::vector<std::string>{"disconnected"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        codes = reason_codes(controller->not_ready_reasons());
    }
    BOOST_CHECK(codes.empty());
}

BOOST_FIXTURE_TEST_CASE(refused_error_resets_become_a_fault, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    test::drive_mock_to_ready(controller);

    server.reject_message(MSG_RESET_ERRORS);
    server.robot().in_error = true;
    BOOST_CHECK(wait_for_reasons(controller, {"fault"}) == std::vector<std::string>{"fault"});

    server.robot().in_error = false;
    BOOST_CHECK(wait_for_reasons(controller, {}).empty());
}

BOOST_FIXTURE_TEST_CASE(unresettable_error_is_a_fault_without_auto_recovery, ControllerFixture, *boost::unit_test::timeout(15)) {
    std::exchange(controller, {})->disconnect();
    controller = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port, false));
    connect();
    test::drive_mock_to_ready(controller);

    server.reject_message(MSG_RESET_ERRORS);
    server.robot().in_error = true;
    test::wait_for_state(controller, "independent(in_error");
    // Nothing has tried a reset yet, and a move would.
    BOOST_CHECK(controller->not_ready_reasons().empty());

    auto move = controller->enqueue_move_request(0, k_dof, make_samples(), {}, 3.0);
    BOOST_REQUIRE(move.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    BOOST_CHECK_THROW(move.get(), std::runtime_error);
    BOOST_CHECK(wait_for_reasons(controller, {"fault"}) == std::vector<std::string>{"fault"});
    BOOST_CHECK_THROW(controller->enqueue_move_request(0, k_dof, make_samples(), {}, 3.0), std::runtime_error);

    server.robot().in_error = false;
    BOOST_CHECK(wait_for_reasons(controller, {}).empty());
}

BOOST_FIXTURE_TEST_CASE(move_after_a_failed_wake_up_tries_again, ControllerFixture, *boost::unit_test::timeout(20)) {
    connect();
    test::wait_for_state(controller, "independent(servo_off, motion_blocked)");

    server.reject_message(MSG_TURN_SERVO_POWER_ON);
    auto failed = controller->enqueue_move_request(0, k_dof, make_samples(), {}, 3.0);
    BOOST_REQUIRE(failed.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    BOOST_CHECK_THROW(failed.get(), std::runtime_error);
    BOOST_CHECK(controller->not_ready_reasons().empty());

    server.accept_all_messages();
    auto move = controller->enqueue_move_request(0, k_dof, make_samples(), {}, 3.0);
    BOOST_REQUIRE(move.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    BOOST_CHECK_NO_THROW(move.get());
}

BOOST_AUTO_TEST_CASE(outdated_firmware_says_how_to_fix_it, *boost::unit_test::timeout(15)) {
    using boost::asio::ip::tcp;
    const auto ports = test::FakeServer::allocate_ports();

    boost::asio::io_context server_ctx;
    tcp::acceptor acceptor(server_ctx, tcp::endpoint(boost::asio::ip::address_v4::loopback(), ports.tcp_port));
    tcp::socket peer(server_ctx);
    std::thread server_thread([&]() {
        try {
            acceptor.accept(peer);
            protocol_header_t header{};
            boost::asio::read(peer, boost::asio::buffer(&header, sizeof(header)));
            header.version = PROTOCOL_VERSION + 1;
            header.payload_length = 0;
            boost::asio::write(peer, boost::asio::buffer(&header, sizeof(header)));
        } catch (const std::exception& e) {
            LOGGING(error) << "outdated firmware server: " << e.what();
        }
    });

    boost::asio::io_context io_ctx;
    auto io_thread = std::thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    auto ctrl = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
    server_thread.join();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!ctrl->controller_protocol_mismatch() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto reasons = ctrl->not_ready_reasons();
    BOOST_REQUIRE_EQUAL(reasons.size(), 1U);
    BOOST_CHECK_EQUAL(reasons[0].reason, "disconnected");
    BOOST_CHECK_EQUAL(reasons[0].message,
                      "controller firmware is out of date (protocol version mismatch); flash it with the flash_firmware command");

    ctrl->disconnect();
    io_ctx.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

BOOST_AUTO_TEST_CASE(unreachable_controller_is_disconnected, *boost::unit_test::timeout(15)) {
    auto ports = test::FakeServer::allocate_ports();

    boost::asio::io_context io_ctx;
    auto io_thread = std::thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    auto ctrl = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ports.tcp_port));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    BOOST_CHECK(reason_codes(ctrl->not_ready_reasons()) == std::vector<std::string>{"disconnected"});

    // Also covers a controller whose FSM has been torn down.
    ctrl->disconnect();
    BOOST_CHECK(reason_codes(ctrl->not_ready_reasons()) == std::vector<std::string>{"disconnected"});

    io_ctx.stop();
    if (io_thread.joinable()) {
        io_thread.join();
    }
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 6: Multi-Group Support ====================

BOOST_AUTO_TEST_SUITE(multi_group_support)

BOOST_FIXTURE_TEST_CASE(multi_group_server_construction, GantryFixture, *boost::unit_test::timeout(5)) {
    // Verify multi-group FakeServer stores correct group configuration
    BOOST_CHECK_EQUAL(server.num_groups(), 2);
    BOOST_CHECK_EQUAL(server.group_config(0).num_axes, 6);
    BOOST_CHECK_EQUAL(server.group_config(0).group_type, GROUP_TYPE_ROBOT);
    BOOST_CHECK_EQUAL(server.group_config(1).num_axes, 1);
    BOOST_CHECK_EQUAL(server.group_config(1).group_type, GROUP_TYPE_BASE);
}

BOOST_FIXTURE_TEST_CASE(capabilities_single_group, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto caps = controller->get_capabilities();
    BOOST_CHECK_EQUAL(caps.protocol_version, PROTOCOL_VERSION);
    BOOST_CHECK_EQUAL(caps.num_groups, 1);
    BOOST_CHECK_EQUAL(caps.groups[0].num_axes, 6);
    BOOST_CHECK_EQUAL(caps.groups[0].group_type, GROUP_TYPE_ROBOT);
}

BOOST_FIXTURE_TEST_CASE(capabilities_multi_group, GantryFixture, *boost::unit_test::timeout(15)) {
    connect();
    auto caps = controller->get_capabilities();
    BOOST_CHECK_EQUAL(caps.protocol_version, PROTOCOL_VERSION);
    BOOST_CHECK_EQUAL(caps.num_groups, 2);
    BOOST_CHECK_EQUAL(caps.groups[0].num_axes, 6);
    BOOST_CHECK_EQUAL(caps.groups[0].group_type, GROUP_TYPE_ROBOT);
    BOOST_CHECK_EQUAL(caps.groups[1].num_axes, 1);
    BOOST_CHECK_EQUAL(caps.groups[1].group_type, GROUP_TYPE_BASE);
}

BOOST_FIXTURE_TEST_CASE(multi_group_status_positions, GantryFixture, *boost::unit_test::timeout(15)) {
    // Set distinguishable positions per group
    for (int i = 0; i < 6; ++i) {
        server.robot().groups[0].positions[i] = (i + 1) * 1.0;
    }
    server.robot().groups[1].positions[0] = 10.0;

    connect();
    // Wait for pump to push status
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto pvt = controller->get_group_position_velocity_torque(0);
    BOOST_CHECK_GT(pvt.num_axes, static_cast<uint8_t>(0));
}

BOOST_FIXTURE_TEST_CASE(multi_group_robot_status, GantryFixture, *boost::unit_test::timeout(15)) {
    connect();
    // Override the fixture's mode=REMOTE so we can observe the mock's default.
    server.robot().mode = 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto status = controller->get_robot_status();
    // Controller-wide robot status (not per-group)
    BOOST_CHECK_EQUAL(status.mode, 1);
    BOOST_CHECK(!status.e_stopped);
}

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 6.5: Group Validation Cache (RSDK-13930) ====================

BOOST_AUTO_TEST_SUITE(group_validation_cache)

// Known group_index passes validation: the cache was populated from the capabilities response
// at connect time, and the lookup finds the entry without a roundtrip. `stop` is used as a
// probe because it's the simplest group-keyed call the mock fully supports; the test only
// cares that validate_group_ doesn't throw.
BOOST_FIXTURE_TEST_CASE(known_group_passes, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    BOOST_CHECK_NO_THROW(controller->stop(0));
}

// Unknown group_index throws a structured error including the known-groups list. Critically
// the message comes from the client-side validate_group_ before any TCP request fires — so
// the server's generic VIAM_ERROR_INVALID_PAYLOAD doesn't surface.
BOOST_FIXTURE_TEST_CASE(unknown_group_throws_structured, ControllerFixture, *boost::unit_test::timeout(15)) {
    connect();
    try {
        controller->stop(99);
        BOOST_FAIL("expected validate_group_ to throw on unknown group_index");
    } catch (const std::runtime_error& ex) {
        const std::string what = ex.what();
        BOOST_CHECK(what.find("group_index 99 is not configured") != std::string::npos);
        BOOST_CHECK(what.find("known groups: 0") != std::string::npos);
    }
}

// Multi-group cache: gantry fixture advertises group 0 (robot) and group 1 (base track).
// Both should pass validation; anything else should not.
BOOST_FIXTURE_TEST_CASE(multi_group_cache, GantryFixture, *boost::unit_test::timeout(15)) {
    connect();
    BOOST_CHECK_NO_THROW(controller->stop(0));
    BOOST_CHECK_NO_THROW(controller->stop(1));
    BOOST_CHECK_THROW(controller->stop(2), std::runtime_error);
}

// Cache-clearing-on-disconnect and cache-repopulate-on-reconnect were here, but neither
// can observe the property via the public API now that `check_connected_()` gates first:
// after disconnect the connection gate throws before any cache lookup, and the populate
// path is verified transitively by `known_group_passes` (which would fail if connect's
// cache populate were broken). The clear-on-disconnect invariant is enforced structurally
// in `disconnect()`; a runtime test that could observe it would have to either lean on
// the deprecated `checkGroupIndex` shim or set up a reconnect-with-different-server
// scenario — both larger than the property warrants.

BOOST_AUTO_TEST_SUITE_END()

// ==================== Suite 7: Dual-Arm Motion ====================

BOOST_AUTO_TEST_SUITE(dual_arm_motion)

// Scenario 1: Sequential moves on two different groups
BOOST_FIXTURE_TEST_CASE(sequential_dual_group_moves, DualArmFixture, *boost::unit_test::timeout(30)) {
    connect();

    // Move group 0
    auto handle0 = do_move(0, 0.1);
    BOOST_CHECK_EQUAL(handle0->wait(), GOAL_STATE_SUCCEEDED);

    // Move group 1
    auto handle1 = do_move(1, 0.1);
    BOOST_CHECK_EQUAL(handle1->wait(), GOAL_STATE_SUCCEEDED);
}

// Scenario 2: Parallel moves on two different groups (must NOT throw "move in progress")
BOOST_FIXTURE_TEST_CASE(parallel_dual_group_moves, DualArmFixture, *boost::unit_test::timeout(30)) {
    connect();
    controller->turn_servo_power_on();
    controller->setMotionMode(1);

    auto handle0 = do_move(0, 0.2);
    auto handle1 = do_move(1, 0.2);

    BOOST_CHECK_EQUAL(handle0->wait(), GOAL_STATE_SUCCEEDED);
    BOOST_CHECK_EQUAL(handle1->wait(), GOAL_STATE_SUCCEEDED);
}

// Scenario 3: Partial cancel — cancel group 0, group 1 continues
BOOST_FIXTURE_TEST_CASE(partial_cancel_dual_group, DualArmFixture, *boost::unit_test::timeout(30)) {
    connect();
    controller->turn_servo_power_on();
    controller->setMotionMode(1);

    // Use larger offsets so trajectories take longer, giving us time to cancel
    auto handle0 = do_move(0, 1.0);
    auto handle1 = do_move(1, 1.0);

    // Wait briefly then cancel group 0
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    handle0->cancel();

    auto state0 = handle0->wait();
    BOOST_CHECK(state0 == GOAL_STATE_CANCELLED || state0 == GOAL_STATE_ABORTED);

    // Group 1 should complete successfully
    BOOST_CHECK_EQUAL(handle1->wait(), GOAL_STATE_SUCCEEDED);
}

// Scenario 4: Full disconnect during dual-group motion
BOOST_FIXTURE_TEST_CASE(disconnect_during_dual_group_motion, DualArmFixture, *boost::unit_test::timeout(30)) {
    connect();
    controller->turn_servo_power_on();
    controller->setMotionMode(1);

    auto handle0 = do_move(0, 1.0);
    auto handle1 = do_move(1, 1.0);

    // Let both goals start
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // Disconnect — should not crash or hang
    controller->disconnect();
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // Reconnect and verify clean state
    reconnect();
    controller->turn_servo_power_on();
    BOOST_CHECK_EQUAL(server.robot().servo_power_on, 1);

    // New move should work
    auto handle_new = do_move(0, 0.1);
    BOOST_CHECK_EQUAL(handle_new->wait(), GOAL_STATE_SUCCEEDED);
}

BOOST_AUTO_TEST_SUITE_END()

BOOST_AUTO_TEST_SUITE(shared_controller)

// The arms of one controller share it through the registry, so one arm being destroyed must leave
// the connection alone. This used to break on reconfigure: the outgoing arm's destructor
// disconnected the controller the incoming arm had already picked up, and nothing rebuilt the FSM,
// so the new arm reported `disconnected` for as long as it lived.
BOOST_AUTO_TEST_CASE(one_holder_leaving_does_not_disconnect_the_others, *boost::unit_test::timeout(30)) {
    boost::asio::io_context io_ctx;
    std::thread io_thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });

    {
        const auto ports = test::FakeServer::allocate_ports();
        test::FakeServer server(ports);
        server.robot().mode = ROBOT_MODE_REMOTE;
        server.start_udp_status_pump(10);

        const auto cfg = make_config(ports.tcp_port);
        auto first = robot::YaskawaController::get_or_create(io_ctx, cfg);
        auto second = robot::YaskawaController::get_or_create(io_ctx, cfg);
        BOOST_CHECK_EQUAL(first.get(), second.get());

        test::wait_for_connected(first);
        BOOST_REQUIRE(!second->is_disconnected());

        first.reset();  // the arm that created it goes away

        BOOST_CHECK(!second->is_disconnected());
        BOOST_CHECK_NO_THROW(second->get_robot_status());

        second->disconnect();
    }

    io_ctx.stop();
    io_thread.join();
}

BOOST_AUTO_TEST_SUITE_END()

BOOST_AUTO_TEST_SUITE(teardown)

// Teardown while the FSM is stuck in a TCP connect must not wait for the connect timeout. A listener
// with a full accept queue (listen(1) plus two connections nobody accepts) makes Linux drop the next
// SYN, so the controller's connect hangs deterministically.
BOOST_AUTO_TEST_CASE(disconnect_does_not_wait_on_a_hanging_connect, *boost::unit_test::timeout(30)) {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    BOOST_REQUIRE_EQUAL(::bind(listen_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
    BOOST_REQUIRE_EQUAL(::listen(listen_fd, 1), 0);
    socklen_t len = sizeof(addr);
    BOOST_REQUIRE_EQUAL(::getsockname(listen_fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
    std::array<int, 2> fillers{};
    for (int& fd : fillers) {
        fd = ::socket(AF_INET, SOCK_STREAM, 0);
        BOOST_REQUIRE_EQUAL(::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
    }

    boost::asio::io_context io_ctx;
    std::thread io_thread([&io_ctx]() {
        auto guard = boost::asio::make_work_guard(io_ctx);
        io_ctx.run();
    });
    {
        auto controller = std::make_shared<robot::YaskawaController>(io_ctx, make_config(ntohs(addr.sin_port)));
        std::this_thread::sleep_for(std::chrono::milliseconds(500));  // let the FSM get stuck in the connect
        BOOST_REQUIRE(controller->is_disconnected());

        const auto start = std::chrono::steady_clock::now();
        controller->disconnect();
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
        BOOST_CHECK_LT(elapsed.count(), 1000);
    }
    io_ctx.stop();
    io_thread.join();
    for (const int fd : fillers) {
        ::close(fd);
    }
    ::close(listen_fd);
}

BOOST_AUTO_TEST_SUITE_END()
