#include "robot_socket.hpp"
#include <algorithm>
#include <boost/asio/any_io_executor.hpp>
#include <boost/asio/awaitable.hpp>
#include <boost/asio/buffer.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/deferred.hpp>
#include <boost/asio/detached.hpp>
#include <boost/asio/experimental/awaitable_operators.hpp>
#include <boost/asio/read.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <boost/asio/write.hpp>
#include <boost/numeric/conversion/cast.hpp>
#include <boost/range/adaptor/copied.hpp>
#include <boost/range/adaptor/transformed.hpp>
#include <boost/range/algorithm/copy.hpp>
#include <boost/range/algorithm/for_each.hpp>
#include <boost/range/begin.hpp>
#include <boost/range/end.hpp>
#include <boost/regex.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <format>
#include <fstream>
#include <future>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <ranges>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>
#include <viam/lib/logger.hpp>
#include "protocol.h"
#include "scope_guard.hpp"

#include <viam/module/utils.hpp>
#include <viam/sdk/common/proto_value.hpp>

namespace {

using viam::ScopeGuard;
constexpr auto k_socket_timeout = std::chrono::seconds(5);

}  // namespace

namespace robot {

using namespace boost::asio;

constexpr size_t k_chunk_size = 200;  // controller cannot exceed 200 points per message

MoveStream::MoveStream(std::vector<trajectory_point_t> samples)
    : pending_(std::make_move_iterator(samples.begin()), std::make_move_iterator(samples.end())) {}

bool MoveStream::extend(const std::vector<trajectory_point_t>& points) {
    const std::lock_guard lock{mutex_};
    if (finished_ || closed_) {
        return false;
    }
    pending_.insert(pending_.end(), points.begin(), points.end());
    return true;
}

bool MoveStream::close() {
    const std::lock_guard lock{mutex_};
    if (finished_) {
        return false;
    }
    closed_ = true;
    return true;
}

void MoveStream::abort(std::string_view message) {
    const std::lock_guard lock{mutex_};
    if (finished_) {
        return;
    }
    closed_ = true;
    if (!abort_reason_) {
        abort_reason_ = std::string{message};
    }
}

bool MoveStream::finished() const {
    const std::lock_guard lock{mutex_};
    return finished_;
}

std::vector<trajectory_point_t> MoveStream::take(std::size_t max_points) {
    const std::lock_guard lock{mutex_};
    const auto count = std::min(max_points, pending_.size());
    std::vector<trajectory_point_t> points;
    points.reserve(count);
    std::move(pending_.begin(), std::next(pending_.begin(), static_cast<ptrdiff_t>(count)), std::back_inserter(points));
    pending_.erase(pending_.begin(), std::next(pending_.begin(), static_cast<ptrdiff_t>(count)));
    return points;
}

bool MoveStream::closed() const {
    const std::lock_guard lock{mutex_};
    return closed_;
}

bool MoveStream::drained() const {
    const std::lock_guard lock{mutex_};
    return closed_ && pending_.empty();
}

std::size_t MoveStream::pending_count() const {
    const std::lock_guard lock{mutex_};
    return pending_.size();
}

std::optional<std::string> MoveStream::abort_reason() const {
    const std::lock_guard lock{mutex_};
    return abort_reason_;
}

void MoveStream::finish() {
    const std::lock_guard lock{mutex_};
    finished_ = true;
    pending_.clear();
}

/// Parse cartesian position from a protocol message
/// Validates message type and payload size before extracting position data
CartesianPosition::CartesianPosition(const Message& msg) {
    // Validate message type
    if ((msg.header.message_type != MSG_GET_CART) && (msg.header.message_type != MSG_FROM_JOINT_TO_CART)) {
        throw std::runtime_error(
            std::format("wrong message status type expected MSG_GET_CART or "
                        "MSG_FROM_JOINT_TO_CART had {}",
                        msg.header.message_type));
    }

    // Validate payload size to prevent buffer overruns
    if (msg.payload.size() != sizeof(cartesian_payload_t)) {
        throw std::runtime_error(std::format(
            "incorrect cartesian payload size: expected {} bytes, got {} bytes", sizeof(cartesian_payload_t), msg.payload.size()));
    }

    // Safe deserialization: verify alignment before reinterpret_cast
    if (reinterpret_cast<uintptr_t>(msg.payload.data()) % alignof(cartesian_payload_t) != 0) {
        throw std::runtime_error("cartesian payload data is not properly aligned");
    }

    const cartesian_payload_t* cart_coord = reinterpret_cast<const cartesian_payload_t*>(msg.payload.data());
    x = cart_coord->cartesianCoord[0];
    y = cart_coord->cartesianCoord[1];
    z = cart_coord->cartesianCoord[2];
    rx = cart_coord->cartesianCoord[3];
    ry = cart_coord->cartesianCoord[4];
    rz = cart_coord->cartesianCoord[5];
}
CartesianPosition::CartesianPosition(const CartesianPosition& other) {
    x = other.x;
    y = other.y;
    z = other.z;
    rx = other.rx;
    ry = other.ry;
    rz = other.rz;
}

/// currently only used in example/main.cpp
std::string CartesianPosition::toString() const {
    return std::format(" ({},{},{}) - ({},{},{}) ", x, y, z, rx, ry, rz);
}
/// Parse joint angle position from a protocol message
/// Validates message type and payload size before extracting angle data
AnglePosition::AnglePosition(const Message& msg) {
    // Validate message type
    if (!(msg.header.message_type == MSG_FROM_CART_TO_JOINT)) {
        throw std::runtime_error(std::format("wrong message status type expected MSG_FROM_CART_TO_JOINT had {}", msg.header.message_type));
    }

    // Validate payload size to prevent buffer overruns
    if (msg.payload.size() != sizeof(position_angle_degree_payload_t)) {
        throw std::runtime_error(std::format(
            "incorrect angle payload size: expected {} bytes, got {} bytes", sizeof(position_angle_degree_payload_t), msg.payload.size()));
    }

    // Safe deserialization: verify alignment before reinterpret_cast
    if (reinterpret_cast<uintptr_t>(msg.payload.data()) % alignof(position_angle_degree_payload_t) != 0) {
        throw std::runtime_error("angle payload data is not properly aligned");
    }

    const position_angle_degree_payload_t* retPos = reinterpret_cast<const position_angle_degree_payload_t*>(msg.payload.data());
    pos.reserve(8);
    boost::copy(retPos->positionAngleDegree, std::back_inserter(pos));
}
AnglePosition::AnglePosition(std::vector<double> posRad) {
    std::transform(posRad.begin(), posRad.end(), posRad.begin(), [](double d) -> double { return d * (180.0 / M_PI); });
    pos.reserve(8);
    boost::copy(posRad, std::back_inserter(pos));
}
void AnglePosition::toRad() {
    std::transform(pos.begin(), pos.end(), pos.begin(), [](double d) -> double { return d * (M_PI / 180.0); });
}
/// Convert angle position to string representation
/// Validates that the position vector has at least 6 dimensions before
/// formatting.
/// currently only used in example/main.cpp
std::string AnglePosition::toString() {
    // Validate that we have at least 6 joint angles
    if (pos.size() < 6) {
        std::ostringstream buffer;
        buffer << "AnglePosition[invalid: only " << pos.size() << " dimensions, expected at least 6]";
        return buffer.str();
    }

    // Format the first 6 joint angles (standard for 6-axis robot)
    return std::format(
        "AnglePosition[{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}] (degrees)", pos[0], pos[1], pos[2], pos[3], pos[4], pos[5]);
}

StatusMessage::StatusMessage(const Message& msg) {
    if (msg.header.message_type != MSG_ROBOT_POSITION_VELOCITY_TORQUE) {
        throw std::runtime_error(
            std::format("wrong message status type expected {} had {}", (int)MSG_ROBOT_POSITION_VELOCITY_TORQUE, msg.header.message_type));
    }
    if (msg.header.payload_length != msg.payload.size()) {
        throw std::runtime_error("incorrect status size");
    }

    // v6 layout: [group_index:1][group_type:1][timestamp:8][num_axes:1][4×MAX_AXES doubles]
    const uint8_t* data = msg.payload.data();
    std::memcpy(&group_index, data, sizeof(group_index));
    data += sizeof(group_index);

    std::memcpy(&group_type, data, sizeof(group_type));
    data += sizeof(group_type);

    std::memcpy(&timestamp, data, sizeof(timestamp));
    data += sizeof(timestamp);

    std::memcpy(&num_axes, data, sizeof(num_axes));
    data += sizeof(num_axes);

    if (num_axes > MAX_AXES) {
        throw std::runtime_error(std::format("status num_axes {} exceeds MAX_AXES {}", static_cast<int>(num_axes), MAX_AXES));
    }

    std::array<double, static_cast<size_t>(4) * MAX_AXES> arrays{};
    std::memcpy(arrays.data(), data, sizeof(arrays));
    const auto axes = static_cast<size_t>(num_axes);

    position.assign(arrays.begin(), arrays.begin() + axes);
    velocity.assign(arrays.begin() + MAX_AXES, arrays.begin() + MAX_AXES + axes);
    torque.assign(arrays.begin() + (static_cast<size_t>(2) * MAX_AXES), arrays.begin() + (static_cast<size_t>(2) * MAX_AXES) + axes);
    position_corrected.assign(arrays.begin() + (static_cast<size_t>(3) * MAX_AXES),
                              arrays.begin() + (static_cast<size_t>(3) * MAX_AXES) + axes);
}

RobotStatusMessage::RobotStatusMessage(const Message& msg) {
    if (msg.header.message_type != MSG_ROBOT_STATUS) {
        throw std::runtime_error(
            std::format("wrong message status type expected {} had {}", (int)MSG_ROBOT_STATUS, msg.header.message_type));
    }
    if (msg.header.payload_length != msg.payload.size()) {
        throw std::runtime_error("incorrect status size");
    }

    // MotoPlus defines its own MAX_ALARM_COUNT (4), which wins over protocol.h's `#ifndef` default
    // of 16 in the firmware build. The firmware therefore sends 5 code slots, not the 17 this module
    // compiles in, so both payload sizes are valid on the wire.
    constexpr size_t k_motoplus_code_slots = 5;
    constexpr size_t k_protocol_code_slots = MAX_ALARM_COUNT + 1;
    constexpr auto payload_bytes = [](size_t code_slots) {
        return offsetof(robot_status_payload_t, error_codes) + ((code_slots + 1) * sizeof(int32_t));
    };
    static_assert(payload_bytes(k_protocol_code_slots) == sizeof(robot_status_payload_t));
    size_t code_slots = 0;
    if (msg.payload.size() == payload_bytes(k_motoplus_code_slots)) {
        code_slots = k_motoplus_code_slots;
    } else if (msg.payload.size() == payload_bytes(k_protocol_code_slots)) {
        code_slots = k_protocol_code_slots;
    } else {
        throw std::runtime_error(std::format("robot status payload is {} bytes, expected {} or {}",
                                             msg.payload.size(),
                                             payload_bytes(k_motoplus_code_slots),
                                             payload_bytes(k_protocol_code_slots)));
    }

    const uint8_t* data = msg.payload.data();
    std::memcpy(&ts, data, sizeof(ts));
    data += sizeof(ts);

    std::memcpy(&mode, data, sizeof(mode));
    data += sizeof(mode);

    uint8_t raw = 0;
    std::memcpy(&raw, data, sizeof(raw));
    e_stopped = (raw != 0);
    data += sizeof(raw);

    std::memcpy(&raw, data, sizeof(raw));
    drives_powered = (raw != 0);
    data += sizeof(raw);

    std::memcpy(&raw, data, sizeof(raw));
    motion_possible = (raw != 0);
    data += sizeof(raw);

    std::memcpy(&in_motion, data, sizeof(in_motion));
    data += sizeof(in_motion);

    std::memcpy(&raw, data, sizeof(raw));
    in_error = (raw != 0);
    data += sizeof(raw);

    const uint8_t* codes = data;
    data += sizeof(int32_t) * code_slots;
    int32_t active_count = 0;
    std::memcpy(&active_count, data, sizeof(active_count));
    if (active_count < 0 || static_cast<size_t>(active_count) > code_slots) {
        throw std::runtime_error(std::format("robot status reports {} active codes in {} slots", active_count, code_slots));
    }
    error_codes.resize(static_cast<size_t>(active_count));
    std::memcpy(error_codes.data(), codes, sizeof(int32_t) * error_codes.size());
}

CheckGroupMessage::CheckGroupMessage(const Message& msg) {
    if (msg.header.message_type != MSG_CHECK_GROUP) {
        throw std::runtime_error(
            std::format("wrong message status type expected {} had {}", (int)MSG_CHECK_GROUP, msg.header.message_type));
    }

    // Validate payload size to prevent buffer overruns
    if (msg.payload.size() != sizeof(boolean_payload_t)) {
        throw std::runtime_error(std::format(
            "incorrect boolean_payload_t payload size: expected {} bytes, got {} bytes", sizeof(boolean_payload_t), msg.payload.size()));
    }

    // Safe deserialization: verify alignment before reinterpret_cast
    if (reinterpret_cast<uintptr_t>(msg.payload.data()) % alignof(boolean_payload_t) != 0) {
        throw std::runtime_error("boolean payload data is not properly aligned");
    }

    const boolean_payload_t* group_check = reinterpret_cast<const boolean_payload_t*>(msg.payload.data());
    is_known_group = group_check->value;
}

CapabilitiesMessage::CapabilitiesMessage(const Message& msg) {
    if (msg.header.message_type != MSG_CAPABILITIES) {
        throw std::runtime_error(
            std::format("wrong message type: expected {} had {}", static_cast<int>(MSG_CAPABILITIES), msg.header.message_type));
    }
    if (msg.payload.size() < sizeof(uint8_t) * 2) {
        throw std::runtime_error("capabilities payload too small");
    }

    const uint8_t* data = msg.payload.data();
    protocol_version = *data++;
    num_groups = *data++;

    if (num_groups > MAX_GROUPS) {
        throw std::runtime_error(std::format("capabilities num_groups {} exceeds MAX_GROUPS {}", num_groups, MAX_GROUPS));
    }

    groups.resize(num_groups);
    for (uint8_t i = 0; i < num_groups; ++i) {
        const auto* cap = reinterpret_cast<const group_capability_t*>(data + (i * sizeof(group_capability_t)));
        groups[i].group_id = cap->group_id;
        groups[i].group_type = cap->group_type;
        groups[i].group_sub_index = cap->group_sub_index;
        groups[i].num_axes = cap->num_axes;
        groups[i].axis_types.assign(cap->axis_types, cap->axis_types + cap->num_axes);
        groups[i].base_axis_motion.assign(cap->base_axis_motion, cap->base_axis_motion + cap->num_axes);
        groups[i].interpolation_period_us = cap->interpolation_period_us;
    }

    // build_id (PROTOCOL_VERSION 7+) follows the fixed groups[MAX_GROUPS] array. Pre-v7 firmware
    // sends a shorter payload without it, so leave build_id empty (caller treats that as unknown).
    if (msg.payload.size() >= sizeof(capabilities_payload_t)) {
        const auto* full = reinterpret_cast<const capabilities_payload_t*>(msg.payload.data());
        build_id.assign(full->build_id, strnlen(full->build_id, sizeof(full->build_id)));
    }
}

Message::Message(message_type_t type, std::vector<uint8_t>&& data) : payload(std::move(data)) {
    header.magic_number = PROTOCOL_MAGIC_NUMBER;
    header.version = PROTOCOL_VERSION;
    header.message_type = static_cast<uint8_t>(type);
    header.timestamp_ms =
        (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    header.payload_length = static_cast<uint32_t>(payload.size());
}
Message::Message(protocol_header_t header, std::vector<uint8_t>&& payload) : header(header), payload(std::move(payload)) {}

Message::Message(Message&& msg) noexcept : header(std::move(msg.header)), payload(std::move(msg.payload)) {}
Message::Message(const Message& msg) : payload(msg.payload) {
    std::memcpy(&header, &msg.header, sizeof(protocol_header_t));
}
Message& Message::operator=(const Message& other) {
    if (this == &other) {
        return *this;
    }
    this->header = other.header;
    this->payload.clear();
    this->payload = other.payload;
    return *this;
}

std::ostream& operator<<(std::ostream& os, const Message& msg) {
    os << "Message{type=" << static_cast<int>(msg.header.message_type) << ", timestamp=" << msg.header.timestamp_ms
       << ", payload_length=" << msg.header.payload_length << ", magic=0x" << std::hex << msg.header.magic_number << std::dec
       << ", version=" << static_cast<int>(msg.header.version) << "}";
    return os;
}

// get_error checks the message for an error and returns the appropriate error message based on the result.
std::string Message::get_error(message_type_t expected_type) const {
    if (header.message_type == expected_type) {
        return "";
    }

    if (header.message_type == MSG_ERROR) {
        error_payload_t err_msg{};
        std::memcpy(&err_msg, payload.data(), std::min(payload.size(), sizeof(err_msg)));
        // Parse both error_code and message string from error_payload_t for better diagnostics.
        // The original code only returned err_msg.message which could be empty on some errors.
        int32_t code = err_msg.error_code;
        std::string msg = std::format("received error code {}", code);
        if (err_msg.message[0] != '\0') {
            err_msg.message[sizeof(err_msg.message) - 1] = '\0';
            msg += std::format(": {}", err_msg.message);
        }
        return msg;
    }

    return std::format("unexpected message type expected {} got {}", static_cast<const int&>(expected_type), header.message_type);
}

// TcpRobotSocket Implementation
TcpRobotSocket::TcpRobotSocket(boost::asio::io_context& io_context, const std::string& host, uint16_t port)
    : RobotSocketBase(io_context, host, port), session_(std::make_shared<Session>(io_context, io_context.get_executor())) {}

TcpRobotSocket::~TcpRobotSocket() {
    try {
        disconnect();
    } catch (const std::exception& ex) {
        LOGGING(error) << "error while closing TCP connection" << ex.what();
    }
}

std::future<void> TcpRobotSocket::connect() {
    auto promise = std::make_shared<std::promise<void>>();
    auto future = promise->get_future();
    co_spawn(
        io_context_,
        [this, promise]() mutable -> awaitable<void> {
            try {
                ip::tcp::resolver resolver(io_context_);
                LOGGING(debug) << "connecting to " << host_ << ":" << port_;
                auto endpoints = co_await resolver.async_resolve(host_, std::to_string(port_), use_awaitable);
                co_await async_connect(session_->socket_, endpoints, use_awaitable);

                connected_ = true;
                co_spawn(io_context_, process_requests(session_), detached);

                promise->set_value();
            } catch (const std::exception& e) {
                connected_ = false;
                promise->set_exception(std::current_exception());
            }
        },
        detached);
    return future;
}

std::future<Message> TcpRobotSocket::send_request(Message request) {
    std::promise<Message> promise;
    auto future = promise.get_future();
    if (!connected_) {
        promise.set_exception(std::make_exception_ptr(std::runtime_error("Not connected")));
    } else {
        session_->queue_->push(std::make_pair(std::move(request), std::move(promise)));
    }
    return future;
}

void TcpRobotSocket::disconnect() {
    // Not gated on connected_: closing the socket also aborts an in-flight async_connect, so
    // teardown does not have to wait out the connect timeout.
    connected_ = false;
    session_->queue_->close();
    session_->queue_->clear();
    if (session_->socket_.is_open()) {
        session_->socket_.close();
    }
}

awaitable<void> TcpRobotSocket::process_requests(std::shared_ptr<Session> session) {
    try {
        while (true) {
            auto [result, error] = co_await session->queue_->async_pop(boost::asio::use_awaitable);
            if (error) {
                LOGGING(debug) << "TCP process_requests: queue error: " << error.message();
                break;
            }
            if (!result) {
                LOGGING(error) << "TCP process_requests: queue returned empty result";
                break;
            }
            auto request_pair = std::move(result.value());
            try {
                // Send request
                std::vector<uint8_t> buffer;
                buffer.resize(sizeof(protocol_header_t) + request_pair.first.payload.size());

                std::memcpy(buffer.data(), &request_pair.first.header, sizeof(protocol_header_t));
                if (!request_pair.first.payload.empty()) {
                    std::memcpy(
                        buffer.data() + sizeof(protocol_header_t), request_pair.first.payload.data(), request_pair.first.payload.size());
                }
                co_await async_write(session->socket_, boost::asio::buffer(buffer), use_awaitable);
                // Try to read response
                std::vector<uint8_t> header_buffer(sizeof(protocol_header_t));
                co_await async_read(session->socket_, boost::asio::buffer(header_buffer), use_awaitable);

                const protocol_header_t header = parse_header(header_buffer);
                std::vector<uint8_t> payload_buffer(header.payload_length);

                if (header.payload_length > 0) {
                    co_await async_read(session->socket_, boost::asio::buffer(payload_buffer), use_awaitable);
                }
                auto response = Message(header, std::move(payload_buffer));

                request_pair.second.set_value(response);

            } catch (const std::exception& e) {
                request_pair.second.set_exception(std::current_exception());
            }
        }
    } catch (const boost::system::system_error& e) {
        if (e.code() == boost::asio::error::operation_aborted) {
            LOGGING(debug) << "TCP process_requests: socket closed";
        } else {
            LOGGING(error) << "TCP process_requests: system error: " << e.what();
        }
    } catch (const std::exception& ex) {
        LOGGING(error) << "TCP process_requests: unexpected error: " << ex.what();
    } catch (...) {
        LOGGING(error) << "TCP process_requests: unknown exception";
    }
}

protocol_header_t RobotSocketBase::parse_header(const std::vector<uint8_t>& buffer) {
    if (buffer.size() < sizeof(protocol_header_t)) {
        throw std::runtime_error("Invalid message: too short");
    }
    protocol_header_t header;
    std::memcpy(&header, buffer.data(), sizeof(protocol_header_t));
    if (header.magic_number != PROTOCOL_MAGIC_NUMBER) {
        throw std::runtime_error("Invalid message: wrong magic number");
    }
    if (header.version != PROTOCOL_VERSION) {
        throw protocol_version_mismatch_error(std::format(
            "protocol version mismatch: client={} controller={} — update controller firmware", PROTOCOL_VERSION, header.version));
    }
    return header;
}

// UdpRobotSocket Implementation
UdpRobotSocket::UdpRobotSocket(boost::asio::io_context& io_context, std::shared_ptr<State> state)
    : RobotSocketBase(io_context, "127.0.0.1", 0), robot_state_(std::move(state)) {}

UdpRobotSocket::~UdpRobotSocket() {
    try {
        disconnect();
    } catch (const std::exception& ex) {
        LOGGING(error) << "error while closing UDP connection" << ex.what();
    }
}

std::future<void> UdpRobotSocket::connect() {
    auto promise = std::make_shared<std::promise<void>>();
    auto future = promise->get_future();
    try {
        session_ = std::make_shared<Session>(io_context_, robot_state_);
        session_->socket_.open(ip::udp::v4());
        session_->socket_.bind(ip::udp::endpoint(ip::udp::v4(), 0));

        connected_ = true;
        co_spawn(io_context_, receive_messages(session_), detached);

        promise->set_value();
    } catch (const std::exception& e) {
        connected_ = false;
        promise->set_exception(std::current_exception());
    }

    return future;
}

std::future<Message> UdpRobotSocket::send_request(Message /* request */) {
    std::promise<Message> promise;
    auto future = promise.get_future();
    promise.set_exception(std::make_exception_ptr(std::runtime_error("UDP socket is read-only")));
    return future;
}

void UdpRobotSocket::disconnect() {
    if (connected_) {
        connected_ = false;
        robot_state_->in_error.store(true);
        if (session_) {
            const std::lock_guard lock(session_->status_mutex_);
            auto err = std::make_exception_ptr(std::runtime_error("UDP socket disconnected"));
            for (auto& slot : session_->group_status_) {
                if (auto* sp = std::get_if<SafePromise>(&slot)) {
                    sp->set_exception(err);
                }
                slot = std::monostate{};
            }
            if (auto* sp = std::get_if<SafePromise>(&session_->robot_status_)) {
                sp->set_exception(err);
            }
            session_->robot_status_ = std::monostate{};
        }
        if (session_ && session_->socket_.is_open()) {
            session_->socket_.close();
        }
    }
}

std::future<Message> UdpRobotSocket::request_from_cache_(std::array<CacheSlot, MAX_GROUPS>& cache, uint8_t group_index) {
    if (!connected_) {
        throw std::runtime_error("UDP socket is disconnected");
    }
    if (group_index >= MAX_GROUPS) {
        throw std::runtime_error("group_index out of range");
    }
    const std::lock_guard lock(session_->status_mutex_);
    auto& slot = cache[group_index];
    return std::visit(
        cacheVisitor{
            [&](std::monostate&) -> std::future<Message> {
                SafePromise sp;
                auto future = sp.get_future();
                slot = std::move(sp);
                return future;
            },
            [&](Message& msg) -> std::future<Message> {
                std::promise<Message> p;
                p.set_value(msg);
                return p.get_future();
            },
            // SafePromise branch is only reachable before the first UDP packet arrives.
            // After that, the slot permanently holds Message (peek semantics).
            [&](SafePromise&) -> std::future<Message> { throw std::runtime_error("another caller is already waiting on this cache slot"); },
        },
        slot);
}

void UdpRobotSocket::save_to_cache_(std::array<CacheSlot, MAX_GROUPS>& cache, uint8_t group_index, const Message& msg) {
    auto& slot = cache[group_index];
    std::visit(cacheVisitor{
                   [&](std::monostate&) { slot = msg; },
                   [&](Message&) { slot = msg; },
                   [&](SafePromise& sp) {
                       sp.set_value(msg);
                       slot = msg;
                   },
               },
               slot);
}

std::future<Message> UdpRobotSocket::request_from_single_cache_(CacheSlot& slot) {
    if (!connected_) {
        throw std::runtime_error("UDP socket is disconnected");
    }
    const std::lock_guard lock(session_->status_mutex_);
    return std::visit(
        cacheVisitor{
            [&](std::monostate&) -> std::future<Message> {
                SafePromise sp;
                auto future = sp.get_future();
                slot = std::move(sp);
                return future;
            },
            [&](Message& msg) -> std::future<Message> {
                std::promise<Message> p;
                p.set_value(msg);
                return p.get_future();
            },
            [&](SafePromise&) -> std::future<Message> { throw std::runtime_error("another caller is already waiting on this cache slot"); },
        },
        slot);
}

void UdpRobotSocket::save_to_single_cache_(CacheSlot& slot, const Message& msg) {
    std::visit(cacheVisitor{
                   [&](std::monostate&) { slot = msg; },
                   [&](Message&) { slot = msg; },
                   [&](SafePromise& sp) {
                       sp.set_value(msg);
                       slot = msg;
                   },
               },
               slot);
}

std::future<Message> UdpRobotSocket::get_group_status(uint8_t group_index) {
    return request_from_cache_(session_->group_status_, group_index);
}

std::future<Message> UdpRobotSocket::get_robot_status() {
    return request_from_single_cache_(session_->robot_status_);
}

uint16_t UdpRobotSocket::get_local_port() const {
    if (session_ && session_->socket_.is_open()) {
        return session_->socket_.local_endpoint().port();
    }
    return 0;
}

awaitable<void> UdpRobotSocket::receive_messages(std::shared_ptr<Session> session) {
    try {
        while (true) {
            std::vector<uint8_t> buffer(8192);
            ip::udp::endpoint sender_endpoint;
            const size_t bytes_received =
                co_await session->socket_.async_receive_from(boost::asio::buffer(buffer), sender_endpoint, use_awaitable);

            // Caught per datagram: anything can send to this port, and leaving the loop would stop
            // status updates for as long as the connection lasts.
            try {
                buffer.resize(bytes_received);
                const Message message = parse_message(buffer);

                if (message.header.message_type == MSG_ROBOT_POSITION_VELOCITY_TORQUE) {
                    uint8_t group_index = 0;
                    if (!message.payload.empty()) {
                        group_index = message.payload[0];
                    }
                    if (group_index < MAX_GROUPS) {
                        const std::lock_guard lock(session->status_mutex_);
                        save_to_cache_(session->group_status_, group_index, message);
                    }
                } else if (message.header.message_type == MSG_ROBOT_STATUS) {
                    // Before the cache, so a mask the FSM computes from the cached packet is never
                    // newer than the state not_ready_reasons reads alongside it.
                    session->robot_state_->UpdateState(RobotStatusMessage(message));
                    const std::lock_guard lock(session->status_mutex_);
                    save_to_single_cache_(session->robot_status_, message);
                }
            } catch (const std::exception& e) {
                LOGGING(warning) << "UDP receive_messages: dropping invalid datagram: " << e.what();
            }
        }
    } catch (const boost::system::system_error& e) {
        if (e.code() == boost::asio::error::operation_aborted) {
            LOGGING(debug) << "UDP receive_messages: socket closed";
        } else {
            session->robot_state_->in_error.store(true);
            LOGGING(error) << "UDP receive_messages: system error: " << e.what();
        }
    } catch (const std::exception& e) {
        session->robot_state_->in_error.store(true);
        LOGGING(error) << "UDP receive_messages: unexpected error: " << e.what();
    } catch (...) {
        session->robot_state_->in_error.store(true);
        LOGGING(error) << "UDP receive_messages: unknown exception";
    }
}

Message UdpRobotSocket::parse_message(const std::vector<uint8_t>& buffer) {
    if (buffer.size() < sizeof(protocol_header_t)) {
        throw std::runtime_error("Invalid message: too short");
    }

    Message message;
    std::memcpy(&message.header, buffer.data(), sizeof(protocol_header_t));

    if (message.header.magic_number != PROTOCOL_MAGIC_NUMBER) {
        throw std::runtime_error(std::format(
            "invalid message: wrong magic number expected: {:X} got: {:X}", PROTOCOL_MAGIC_NUMBER, (int)message.header.magic_number));
    }

    if (message.header.payload_length > 0) {
        if (buffer.size() < sizeof(protocol_header_t) + message.header.payload_length) {
            throw std::runtime_error(std::format("Invalid message: payload too short expected {} had {}",
                                                 (int)message.header.payload_length,
                                                 buffer.size() - sizeof(protocol_header_t)));
        }

        message.payload.resize(message.header.payload_length);
        std::memcpy(message.payload.data(), buffer.data() + sizeof(protocol_header_t), message.header.payload_length);
    }

    return message;
}

// UdpBroadcastListener Implementation
UdpBroadcastListener::UdpBroadcastListener(boost::asio::io_context& io_context, uint16_t port) : io_context_(io_context), port_(port) {}

UdpBroadcastListener::~UdpBroadcastListener() {
    stop();
}

void UdpBroadcastListener::start() {
    if (started_) {
        return;  // Already running
    }

    try {
        session_ = std::make_shared<Session>(io_context_);
        session_->socket_.open(udp::v4());
        session_->socket_.set_option(udp::socket::reuse_address(true));
        session_->socket_.bind(udp::endpoint(udp::v4(), port_));
        started_ = true;
        co_spawn(io_context_, receive_broadcasts(session_), detached);

        LOGGING(info) << "UDP broadcast listener started on port " << port_;
    } catch (const std::exception& e) {
        started_ = false;
        LOGGING(error) << "Failed to start UDP broadcast listener: " << e.what();
        throw;
    }
}

void UdpBroadcastListener::stop() {
    if (!started_) {
        return;  // Already stopped
    }
    started_ = false;
    try {
        if (session_ && session_->socket_.is_open()) {
            session_->socket_.close();
        }
        LOGGING(info) << "UDP broadcast listener stopped";
    } catch (const std::exception& e) {
        LOGGING(error) << "Error stopping UDP broadcast listener: " << e.what();
    }
}

boost::asio::awaitable<void> UdpBroadcastListener::receive_broadcasts(std::shared_ptr<Session> session) {
    using namespace boost::asio::experimental::awaitable_operators;
    try {
        while (true) {
            udp::endpoint sender_endpoint;
            auto timer = boost::asio::steady_timer(session->socket_.get_executor());
            timer.expires_after(std::chrono::milliseconds(200));
            // Receive broadcast message
            auto result =
                co_await(timer.async_wait(use_awaitable) ||
                         session->socket_.async_receive_from(boost::asio::buffer(session->recv_buffer_), sender_endpoint, use_awaitable));

            if (std::holds_alternative<std::size_t>(result)) {
                const size_t bytes_received = std::get<std::size_t>(result);
                if (bytes_received > 0) {
                    // Null-terminate the buffer to ensure safe string operations
                    const std::size_t str_pos = std::min(bytes_received, session->recv_buffer_.size() - 1);
                    session->recv_buffer_[str_pos] = '\0';

                    // Process the data through the log parser
                    if (session->log_parser_) {
                        session->log_parser_->process_data(session->recv_buffer_.data());
                    }
                } else {
                    session->log_parser_->flush();
                }
            } else {
                session->log_parser_->flush();
            }
        }
    } catch (const boost::system::system_error& e) {
        if (e.code() == boost::asio::error::operation_aborted) {
            LOGGING(debug) << "UDP broadcast listener: socket closed";
        } else {
            LOGGING(error) << "UDP broadcast listener: system error: " << e.what();
        }
    } catch (const std::exception& e) {
        LOGGING(error) << "UDP broadcast listener: unexpected error: " << e.what();
    } catch (...) {
        LOGGING(error) << "UDP broadcast listener: unknown exception";
    }
    if (session->log_parser_) {
        session->log_parser_->flush();
    }
}

// Robot Implementation
YaskawaController::YaskawaController(boost::asio::io_context& io_context, const viam::sdk::ResourceConfig& config)
    : io_context_(io_context), robot_state_(std::make_shared<State>()) {
    host_ = find_config_attribute<std::string>(config, "host").value();

    auto tcp_port = find_config_attribute<double>(config, "tcp_port");
    tcp_port_ = tcp_port ? static_cast<uint16_t>(*tcp_port) : static_cast<uint16_t>(TCP_PORT);
    tcp_socket_ = std::make_shared<TcpRobotSocket>(io_context_, host_, tcp_port_);
    broadcast_listener_ = std::make_unique<UdpBroadcastListener>(io_context_);
    // Diagnostic listener: independent of TCP/UDP control sockets, runs for controller lifetime.
    broadcast_listener_->start();

    enable_auto_error_recovery_ = find_config_attribute<bool>(config, "enable_auto_error_recovery").value_or(true);

    // FSM connects asynchronously and retries indefinitely; the resource stands up immediately,
    // API calls fail until the FSM reaches a connected state.
    fsm_ = state_::create(this);
}

YaskawaController::~YaskawaController() {
    try {
        disconnect();
    } catch (...) {
        LOGGING(debug) << "caught unknown exception";
    }
}

namespace {
std::mutex s_registry_mutex;
std::map<std::string, std::weak_ptr<YaskawaController>> s_controller_registry;
}  // namespace

std::shared_ptr<YaskawaController> YaskawaController::get_or_create(boost::asio::io_context& io_context,
                                                                    const viam::sdk::ResourceConfig& config) {
    auto host_attr = find_config_attribute<std::string>(config, "host");
    if (!host_attr) {
        throw std::runtime_error("host attribute is required");
    }
    // Key on the port as well as the host, since two controllers on one box are two different
    // controllers, and handing an arm the one listening on the other port would silently point it
    // at the wrong robot.
    const auto port = find_config_attribute<double>(config, "tcp_port");
    const auto key = std::format("{}:{}", *host_attr, port ? static_cast<uint16_t>(*port) : static_cast<uint16_t>(TCP_PORT));

    const std::lock_guard lock(s_registry_mutex);
    // The registry stores weak_ptr — if the controller is still alive (held by YaskawaArm
    // instances), lock() returns the existing shared_ptr. A new controller is only created
    // if all references were released (weak_ptr expired).
    auto it = s_controller_registry.find(key);
    if (it != s_controller_registry.end()) {
        if (auto existing = it->second.lock()) {
            return existing;
        }
        s_controller_registry.erase(it);
    }
    auto ctrl = std::make_shared<YaskawaController>(io_context, config);
    s_controller_registry[key] = ctrl;
    return ctrl;
}

void YaskawaController::establish_connections_(std::stop_token token) {
    // Cancellation: the stop_callback below closes the sockets, which fails the op in flight, and
    // between ops we check the token so a cancelled attempt does not start the next one.
    // TODO(RSDK-14029) replace polled stop_token with boost::asio cancellation — the blocking
    // ops below are already asio coroutines, so a cancellation_signal could abort them in-flight
    // instead of needing manual checks between each.
    const auto check_cancel = [&]() {
        if (token.stop_requested()) {
            throw std::runtime_error("connect cancelled");
        }
    };

    // Tear down any stale connection. No-op on the first call (sockets have not connected yet).
    // On reconnect, this drops the dead session before we replace tcp_socket_, since
    // TcpRobotSocket can't be reused after disconnect.
    {
        const std::lock_guard lock{socket_mutex_};
        if (auto stale = std::exchange(udp_socket_, {})) {
            stale->disconnect();
        }
        if (auto stale = std::exchange(tcp_socket_, {})) {
            stale->disconnect();
        }
        tcp_socket_ = std::make_shared<TcpRobotSocket>(io_context_, host_, tcp_port_);
    }
    auto tcp = tcp_socket_locked_();
    const std::stop_callback on_stop{token, [&] {
                                         tcp->disconnect();
                                         if (auto udp = udp_socket_locked_()) {
                                             udp->disconnect();
                                         }
                                     }};

    try {
        check_cancel();
        auto tcp_future = tcp->connect();
        if (tcp_future.wait_for(k_socket_timeout) != std::future_status::ready) {
            throw std::runtime_error("TCP connect timed out");
        }
        tcp_future.get();

        check_cancel();
        // Capabilities handshake: verify protocol version and discover controller groups. A version
        // mismatch means the controller is reachable but its firmware is out of date; record that so
        // the flash-on-start task can distinguish it from an unreachable controller and reflash.
        auto caps = [&] {
            try {
                return get_capabilities();
            } catch (const protocol_version_mismatch_error&) {
                controller_protocol_mismatch_.store(true, std::memory_order_release);
                throw;
            }
        }();
        controller_protocol_mismatch_.store(false, std::memory_order_release);
        LOGGING(info) << "controller capabilities: protocol_version=" << static_cast<int>(caps.protocol_version)
                      << " num_groups=" << static_cast<int>(caps.num_groups);
        for (const auto& grp : caps.groups) {
            LOGGING(info) << "  group " << static_cast<int>(grp.group_id) << ": type=" << static_cast<int>(grp.group_type)
                          << " axes=" << static_cast<int>(grp.num_axes) << " interpolation_us=" << grp.interpolation_period_us;
        }
        {
            const std::unique_lock lock{known_groups_mutex_};
            known_groups_.clear();
            known_groups_.reserve(caps.groups.size());
            for (const auto& grp : caps.groups) {
                known_groups_.push_back(grp);
            }
        }

        check_cancel();
        auto udp = std::make_shared<UdpRobotSocket>(io_context_, robot_state_);
        {
            const std::lock_guard lock{socket_mutex_};
            udp_socket_ = udp;
        }
        auto udp_future = udp->connect();
        if (udp_future.wait_for(k_socket_timeout) != std::future_status::ready) {
            throw std::runtime_error("UDP connect timed out");
        }
        udp_future.get();

        check_cancel();
        register_udp_port(udp->get_local_port());
        // Verify the UDP path works end-to-end by requesting one robot status frame and
        // waiting for the response. Surfaces UDP connectivity failures here rather than on
        // the first real read. Uses the gate-less helper because the FSM is still in
        // state_disconnected_ at this point.
        (void)get_robot_status_blocking_();

        check_cancel();
        // Force-restart the broadcast listener. It runs continuously since construction, but if
        // the OS closed its socket (e.g., network interface drop) the coroutine dies while
        // `started_` stays true — `start()` alone would no-op. A network failure that killed
        // broadcast would also have killed the control sockets, so we piggyback on reconnect.
        broadcast_listener_->stop();
        broadcast_listener_->start();
    } catch (...) {
        tcp->disconnect();
        if (auto udp = udp_socket_locked_()) {
            udp->disconnect();
        }
        throw;
    }
}

std::future<void> YaskawaController::connect() {
    // The constructor already spins up the FSM, which owns connection lifecycle and reconnects
    // asynchronously. This method is a backwards-compat shim for callers (example/test) that
    // expect a `connect()` entry point; in production it is a no-op. The fallback below would
    // only fire if `fsm_` had been reset (e.g., by a prior `disconnect()`).
    return std::async(std::launch::async, [this]() {
        if (!fsm_) {
            fsm_ = state_::create(this);
        }
    });
}

std::shared_ptr<TcpRobotSocket> YaskawaController::tcp_socket_locked_() const {
    const std::lock_guard lock{socket_mutex_};
    return tcp_socket_;
}

std::shared_ptr<UdpRobotSocket> YaskawaController::udp_socket_locked_() const {
    const std::lock_guard lock{socket_mutex_};
    return udp_socket_;
}

Message YaskawaController::send_request_timed_(Message request, std::chrono::milliseconds timeout) {
    const auto type = request.header.message_type;
    auto socket = tcp_socket_locked_();
    if (!socket) {
        throw std::runtime_error(std::format("message {} failed: no TCP connection", static_cast<int>(type)));
    }
    auto future = socket->send_request(std::move(request));
    if (future.wait_for(timeout) != std::future_status::ready) {
        throw std::runtime_error(
            std::format("message {} timed out after {}ms waiting for the controller", static_cast<int>(type), timeout.count()));
    }
    return future.get();
}

bool YaskawaController::try_begin_flash() {
    bool expected = false;
    return flash_in_flight_.compare_exchange_strong(expected, true);
}

void YaskawaController::end_flash() {
    flash_in_flight_.store(false);
}

void YaskawaController::disconnect() {
    LOGGING(info) << "Yaskawa Controller disconnecting";
    controller_protocol_mismatch_.store(false, std::memory_order_release);
    // Ask the FSM to stop, then close the sockets, and only then join its worker thread. The order
    // matters: the worker can be part way through a request when we get here, and closing the
    // socket is what fails that request and lets the worker reach the end of its cycle. Joining
    // first would mean waiting on a thread that is waiting on the socket we have not closed yet.
    if (fsm_) {
        fsm_->request_shutdown();
    }
    if (auto udp = udp_socket_locked_()) {
        udp->disconnect();
    }
    if (auto tcp = tcp_socket_locked_()) {
        tcp->disconnect();
    }
    fsm_.reset();
    // Only now: until the worker is joined, its last event could publish a mask over this.
    status_mask_.store(std::nullopt, std::memory_order_release);
    if (broadcast_listener_) {
        broadcast_listener_->stop();
    }
    {
        const std::unique_lock lock{known_groups_mutex_};
        known_groups_.clear();
    }
}

GoalStatusMessage YaskawaController::get_goal_status(int32_t goal_id) {
    std::vector<uint8_t> payload(sizeof(cancel_goal_payload_t));
    cancel_goal_payload_t* req = reinterpret_cast<cancel_goal_payload_t*>(payload.data());
    req->goal_id = goal_id;

    auto msg = send_request_timed_(Message(MSG_GET_GOAL_STATUS, std::move(payload)));
    if (msg.header.message_type == MSG_ERROR) {
        throw std::runtime_error(std::format("received an error message while getting status for goal id {}", goal_id));
    }
    return GoalStatusMessage(msg);
}

void YaskawaController::cancel_goal(int32_t goal_id) {
    std::vector<uint8_t> payload(sizeof(cancel_goal_payload_t));
    cancel_goal_payload_t* req = reinterpret_cast<cancel_goal_payload_t*>(payload.data());
    req->goal_id = goal_id;
    auto msg = send_request_timed_(Message(MSG_CANCEL_GOAL, std::move(payload)));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("an error occurred while cancelling goal id {}: {}", goal_id, err));
    }
    LOGGING(debug) << "MSG_CANCEL_GOAL: " << msg;
}

void YaskawaController::setMotionMode(uint8_t mode) {
    check_connected_();
    std::vector<uint8_t> payload(sizeof(motion_mode_payload_t));
    motion_mode_payload_t* req = reinterpret_cast<motion_mode_payload_t*>(payload.data());
    req->motion_mode = mode;

    auto msg = send_request_timed_(Message(MSG_SET_MOTION_MODE, std::move(payload)));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("failed to set motion mode: {}", err));
    }
    LOGGING(debug) << "MSG_SET_MOTION_MODE: " << msg;
}

void YaskawaController::check_connected_() const {
    // Fixed message rather than describe_state(): the lock-free is_disconnected() and the
    // mutex-protected describe_state() can disagree across a transition.
    if (is_disconnected()) {
        throw std::runtime_error("arm is in state `disconnected`");
    }
}

void YaskawaController::send_test_trajectory() {
    check_connected_();
    auto msg = send_request_timed_(Message(MSG_TEST_TRAJECTORY_COMMAND));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("failed to send MSG_TEST_TRAJECTORY_COMMAND: {}", err));
    }
    LOGGING(debug) << "MSG_TEST_TRAJECTORY_COMMAND: " << msg;
}

void YaskawaController::turn_servo_power_on() {
    check_connected_();
    auto msg = send_request_timed_(Message(MSG_TURN_SERVO_POWER_ON));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("failed to turn on arm servo power: {}", err));
    }
    LOGGING(debug) << "MSG_TURN_SERVO_POWER_ON: " << msg;
}

void YaskawaController::send_heartbeat() {
    auto msg = send_request_timed_(Message(MSG_HEARTBEAT));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("failed to send heartbeat: {}", err));
    }
    //    LOGGING(debug) << "MSG_HEARTBEAT: " << msg;
}

void YaskawaController::send_test_error_command() {
    auto msg = send_request_timed_(Message(MSG_TEST_ERROR_COMMAND));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("failed to send MSG_TEST_ERROR_COMMAND: {}", err));
    }
    LOGGING(debug) << "MSG_TEST_ERROR_COMMAND: " << msg;
}

void YaskawaController::get_error_info() {
    // currently unimplemented
    auto msg = send_request_timed_(Message(MSG_GET_ERROR_INFO));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("message {} failed: {}", static_cast<const int&>(MSG_GET_ERROR_INFO), err));
    }
    LOGGING(debug) << "MSG_GET_ERROR_INFO: " << msg;
}

StatusMessage YaskawaController::get_group_position_velocity_torque(uint8_t group_index) {
    check_connected_();
    validate_group_(group_index);
    auto udp = udp_socket_locked_();
    if (!udp) {
        throw std::runtime_error(std::format("get_group_position_velocity_torque(group {}): no UDP connection", group_index));
    }
    auto future = udp->get_group_status(group_index);
    if (future.wait_for(k_socket_timeout) != std::future_status::ready) {
        throw std::runtime_error(std::format("get_group_position_velocity_torque(group {}) timed out", group_index));
    }
    return StatusMessage(future.get());
}

RobotStatusMessage YaskawaController::get_robot_status_blocking_() {
    auto udp = udp_socket_locked_();
    if (!udp) {
        throw std::runtime_error("UDP status request failed: no UDP connection");
    }
    auto future = udp->get_robot_status();
    if (future.wait_for(k_socket_timeout) != std::future_status::ready) {
        throw std::runtime_error("UDP status request timed out");
    }
    return RobotStatusMessage(future.get());
}

RobotStatusMessage YaskawaController::get_robot_status() {
    check_connected_();
    return get_robot_status_blocking_();
}

void YaskawaController::register_udp_port(uint16_t port) {
    std::vector<uint8_t> payload(sizeof(udp_port_registration_v2_payload_t));
    auto* port_payload = reinterpret_cast<udp_port_registration_v2_payload_t*>(payload.data());
    port_payload->udp_port = port;
    port_payload->protocol_version = PROTOCOL_VERSION;

    auto msg = send_request_timed_(Message(MSG_REGISTER_UDP_PORT, std::move(payload)));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("message {} failed: {}", static_cast<const int&>(MSG_REGISTER_UDP_PORT), err));
    }
    LOGGING(info) << "UDP port registration response: " << msg;
}

void YaskawaController::reset_errors() {
    check_connected_();
    auto msg = send_request_timed_(Message(MSG_RESET_ERRORS));
    const auto err = msg.get_error(MSG_OK);
    if (!err.empty()) {
        throw std::runtime_error(std::format("message {} failed: {}", static_cast<const int&>(MSG_RESET_ERRORS), err));
    }
    LOGGING(debug) << "MSG_RESET_ERRORS: " << msg;
}

GoalAcceptedMessage YaskawaController::send_goal_(uint32_t group_index,
                                                  uint32_t axes_controlled,
                                                  const std::vector<trajectory_point_t>& trajectory,
                                                  const std::vector<tolerance_t>& tolerance) {
    std::vector<uint8_t> payload;
    payload.reserve((sizeof(uint32_t) * 4) + (trajectory.size() * sizeof(trajectory_point_t)) + (tolerance.size() * sizeof(tolerance_t)));

    auto append_to = [&](auto obj) {
        const uint8_t* as_bytes = reinterpret_cast<const uint8_t*>(&obj);
        payload.insert(payload.end(), as_bytes, as_bytes + sizeof(obj));
    };

    append_to(axes_controlled);
    append_to(group_index);
    append_to(static_cast<uint32_t>(trajectory.size()));
    boost::for_each(trajectory, append_to);
    append_to(static_cast<uint32_t>(tolerance.size()));
    boost::for_each(tolerance, append_to);

    return GoalAcceptedMessage(send_request_timed_(Message(MSG_MOVE_GOAL, std::move(payload))));
}

// Precondition: the arm must already be motion-ready (servos powered, trajectory mode set,
// no alarms). The FSM's state_ready_::handle_move_request is the canonical caller and
// guarantees this; direct callers (example program, integration tests) must perform their
// own reset_errors/turn_servo_power_on/setMotionMode sequence before invoking this.
std::unique_ptr<GoalRequestHandle> YaskawaController::execute_trajectory(uint32_t group_index,
                                                                         uint32_t axes_controlled,
                                                                         std::shared_ptr<MoveStream> stream,
                                                                         const std::vector<tolerance_t>& tolerance,
                                                                         double trajectory_sampling_freq,
                                                                         std::optional<RealtimeTrajectoryLogger> logger,
                                                                         std::function<bool()> async_cancel_monitor,
                                                                         bool log_taken_points) {
    if (!stream) {
        throw std::runtime_error("execute_trajectory: no trajectory stream");
    }
    // the producer can give up before the fsm ever sends the move, either because the client
    // cancelled or because a later point was malformed. bail out before we command any motion,
    // since the monitor thread's abort check only helps once the goal is already running.
    if (const auto abort_reason = stream->abort_reason()) {
        throw std::runtime_error(*abort_reason);
    }
    LOGGING(debug) << "execute_trajectory: group=" << group_index << " pending=" << stream->pending_count()
                   << " closed=" << stream->closed();

    validate_group_(group_index);
    if (group_index >= MAX_GROUPS) {
        throw std::runtime_error(std::format("group_index {} exceeds MAX_GROUPS ({})", group_index, MAX_GROUPS));
    }

    // Per-group lock: only one move per group at a time, different groups can move in parallel.
    bool expected = false;
    if (!group_move_in_progress_[group_index].compare_exchange_strong(expected, true)) {
        throw std::runtime_error(std::format("an actuation is already in progress on group {}", group_index));
    }
    LOGGING(debug) << "execute_trajectory: acquired move lock for group " << group_index;

    // the scope guard clears the per group lock on any way out, and finishes the stream so a
    // producer still feeding a streamed move finds out it is over.
    // Dismissed after the monitoring thread is successfully created (which takes over cleanup responsibility).
    ScopeGuard cleanup{[this, group_index, stream]() {
        stream->finish();
        group_move_in_progress_[group_index] = false;
    }};

    // send the first chunk. staged holds what is left over from the last time we pulled from the
    // stream, so points we have taken but the controller has not accepted yet. the controller needs
    // at least two points to open a goal, so a streamed move has to prime the stream before it gets
    // here.
    auto staged = stream->take(k_chunk_size);
    if (staged.empty()) {
        throw std::runtime_error("execute_trajectory: trajectory stream has no points to start from");
    }
    // recorded as soon as they are taken, before the controller sees them, so a goal the
    // controller rejects still leaves its points in the log.
    if (log_taken_points && logger.has_value()) {
        logger->extend_planned_trajectory(staged, static_cast<int>(axes_controlled));
    }
    const auto first_end = staged.size();
    LOGGING(debug) << "execute_trajectory: sending first chunk, group=" << group_index << " points=" << first_end;
    auto accepted = send_goal_(group_index, axes_controlled, staged, tolerance);

    // If the controller reports 0 or a value exceeding what we sent, assume the entire chunk was consumed.
    // This handles firmware that doesn't set num_trajectory_accepted (field may be uninitialized).
    const size_t raw = accepted.num_trajectory_accepted;
    size_t accepted_count = raw;
    if (raw == 0 || raw > first_end) {
        LOGGING(warning) << "controller reported " << raw << " points accepted (sent " << first_end << "), assuming all accepted";
        accepted_count = first_end;
    }
    staged.erase(staged.begin(), std::next(staged.begin(), static_cast<ptrdiff_t>(accepted_count)));

    LOGGING(debug) << "execute_trajectory: first chunk sent, goal_id=" << accepted.goal_id << " accepted=" << accepted_count << "/"
                   << first_end;
    if (logger.has_value()) {
        logger->set_goal_accepted_timestamp(accepted.timestamp_ms);
    }

    auto promise = std::promise<goal_state_t>();
    auto handle = std::make_unique<GoalRequestHandle>(accepted.goal_id, shared_from_this(), promise.get_future());

    // Derive poll interval from trajectory sampling frequency
    constexpr auto k_logging_freq = 250;
    LOGGING(debug) << "execute_trajectory: spawning monitor thread, staged=" << staged.size() << " pending=" << stream->pending_count()
                   << " async_cancel_monitor=" << (async_cancel_monitor ? "installed" : "absent");
    // Single thread handles both chunk streaming and goal monitoring
    std::thread([promise = std::move(promise),
                 self = weak_from_this(),
                 goal_id = accepted.goal_id,
                 group_index,
                 stream,
                 staged = std::move(staged),
                 goal_status_polling_trigger = (k_logging_freq / static_cast<uint64_t>(trajectory_sampling_freq)),
                 axes_controlled,
                 logger = std::move(logger),
                 async_cancel_monitor = std::move(async_cancel_monitor),
                 log_taken_points]() mutable {
        // the scope guard clears the per group lock when this thread exits, whether it worked or
        // not, and finishes the stream so a producer still feeding it stops.
        const ScopeGuard thread_cleanup{[&self, &stream, group_index]() {
            LOGGING(debug) << "monitor thread exiting: releasing move lock for group " << group_index;
            stream->finish();
            if (auto shared = self.lock()) {
                shared->group_move_in_progress_[group_index] = false;
            }
        }};
        try {
            const auto poll_interval = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / k_logging_freq));
            constexpr size_t queue_threshold = 50;
            uint64_t iteration = 0;
            while (true) {
                std::this_thread::sleep_for(poll_interval);
                auto shared = self.lock();
                if (!shared) {
                    LOGGING(error) << "cancelling goal monitor thread : the socket was destroyed!";
                    return;
                }

                // a caller can kill a move that is already running in two ways. the async monitor
                // sees a cancelled grpc context, or for a streamed move the producer aborts the
                // stream because it hit an error or was torn down. both stop the arm and fail the
                // move.
                const auto abort_reason = stream->abort_reason();
                const bool async_cancelled = async_cancel_monitor && async_cancel_monitor();
                if (abort_reason || async_cancelled) {
                    LOGGING(info) << "group " << group_index
                                  << " cancelling move: trigger=" << (abort_reason ? "stream abort" : "async cancel monitor")
                                  << " reason=" << abort_reason.value_or("gRPC context cancelled") << " staged=" << staged.size()
                                  << " pending=" << stream->pending_count();
                    try {
                        if (!shared->stop(group_index)) {
                            LOGGING(warning) << "stop on cancellation did not return as stopped";
                        }
                    } catch (const std::exception& e) {
                        LOGGING(warning) << "stop on cancellation threw: " << e.what();
                    }
                    throw std::runtime_error(abort_reason.value_or("move cancelled by caller"));
                }

                // capture robot status at k_logging_freq Hz
                if (logger.has_value()) {
                    try {
                        logger->append_realtime_sample(shared->get_group_position_velocity_torque(static_cast<uint8_t>(group_index)));
                    } catch (const std::exception& e) {
                        LOGGING(warning) << "Failed to log realtime sample: " << e.what();
                    }
                }
                // Check the goal status @goal_status_polling_trigger Hz
                if (iteration++ % goal_status_polling_trigger == 0) {
                    const auto status_msg = shared->get_goal_status(goal_id);
                    LOGGING(debug) << "group " << group_index << " goal status poll: state=" << static_cast<int>(status_msg.state)
                                   << " queue=" << status_msg.current_queue_size << " staged=" << staged.size()
                                   << " pending=" << stream->pending_count();

                    switch (status_msg.state) {
                        case GOAL_STATE_ACTIVE:
                            // give the controller more points when its queue is getting low. for a
                            // unary move that just drains a trajectory we already have. for a
                            // streamed move it also picks up whatever the producer added since the
                            // last tick.
                            if (staged.empty()) {
                                staged = stream->take(k_chunk_size);
                                if (log_taken_points && logger.has_value()) {
                                    logger->extend_planned_trajectory(staged, static_cast<int>(axes_controlled));
                                }
                            }
                            if (!staged.empty()) {
                                LOGGING(debug) << "queue size: " << status_msg.current_queue_size << " points";
                                if (status_msg.current_queue_size <= queue_threshold) {
                                    LOGGING(debug) << "sending chunk: " << staged.size() << " points";

                                    const auto chunk_accepted = shared->send_goal_(group_index, axes_controlled, staged, {});
                                    LOGGING(debug) << "chunk accepted: " << chunk_accepted.num_trajectory_accepted << " points";
                                    // if the controller only took some of them then its queue
                                    // filled up, so keep the rest staged and offer it again next
                                    // tick.
                                    const auto consumed =
                                        std::min(static_cast<size_t>(chunk_accepted.num_trajectory_accepted), staged.size());
                                    staged.erase(staged.begin(), std::next(staged.begin(), static_cast<ptrdiff_t>(consumed)));
                                }
                            }
                            break;
                        case GOAL_STATE_SUCCEEDED: {
                            // the arm finished the trajectory we gave it. that is only the end of
                            // the move if we have nothing left to send and the producer has closed
                            // the stream. otherwise the arm ran out of points early, either because
                            // we did not keep it fed or, for a streamed move, because the producer
                            // could not keep up.
                            //
                            // we do not give it a grace period on purpose. once the arm has stopped
                            // partway through, the motion is already wrong, and waiting to see if
                            // more points turn up would only pick how long we stand still before
                            // saying so. the downside is that a streamed producer that stalls once
                            // for long enough to drain the controller's queue loses the whole move
                            // and has to reissue it from wherever the arm ended up. if that turns
                            // out to be too fragile, the fix is to buffer more trajectory ahead of
                            // the arm, not to keep going once the arm has stopped.
                            const auto unsent = staged.size() + stream->pending_count();
                            LOGGING(debug) << "goal SUCCEEDED: unsent=" << unsent << " closed=" << stream->closed();
                            if (unsent > 0 || !stream->closed()) {
                                std::string stop_detail;
                                try {
                                    if (!shared->stop(group_index)) {
                                        LOGGING(warning) << "stop returned false while handling early goal completion";
                                    }
                                } catch (const std::exception& e) {
                                    stop_detail = std::format(", stop failed: {}", e.what());
                                }
                                throw std::runtime_error(std::format(
                                    "goal failed - arm motion ended earlier than expected with {} trajectory points left to process{}",
                                    unsent,
                                    stop_detail));
                            }
                            if (shared->get_robot_status().is_group_moving(group_index)) {
                                break;
                            }
                            promise.set_value_at_thread_exit(status_msg.state);
                            return;
                        }
                        case GOAL_STATE_PENDING:
                            break;
                        case GOAL_STATE_CANCELLED:
                            LOGGING(debug) << "goal CANCELLED";
                            promise.set_value_at_thread_exit(GOAL_STATE_CANCELLED);
                            return;
                        case GOAL_STATE_ABORTED:
                            LOGGING(debug) << "goal ABORTED";
                            throw std::runtime_error(std::format("goal aborted: {}", status_msg.abort_message));
                    }
                }
            }
        } catch (std::exception& e) {
            // the controller keeps running its queued points until told to stop. stopping twice is harmless,
            // and the move lock is still held, so this cannot stop a move that started after this one.
            if (auto shared = self.lock()) {
                try {
                    if (!shared->stop(group_index)) {
                        LOGGING(warning) << "group " << group_index << " stop after move failure did not return as stopped";
                    }
                } catch (const std::exception& stop_error) {
                    LOGGING(warning) << "group " << group_index << " stop after move failure threw: " << stop_error.what()
                                     << " (move failed with: " << e.what() << ")";
                }
            }
            try {
                promise.set_exception_at_thread_exit(std::current_exception());
            } catch (...) {
                LOGGING(debug) << "caught unknown exception";
            }
        }
    }).detach();

    // Thread was successfully created and detached — thread_cleanup now owns the
    // responsibility of clearing group_move_in_progress_[group_index], so dismiss the outer guard.
    cleanup.dismiss();
    return handle;
}

std::future<Message> YaskawaController::echo_trajectory() {
    // Echo trajectory command has no payload
    auto socket = tcp_socket_locked_();
    if (!socket) {
        throw std::runtime_error("echo_trajectory failed: no TCP connection");
    }
    return socket->send_request(Message(MSG_ECHO_TRAJECTORY));
}
bool YaskawaController::stop(uint32_t group_index) {
    check_connected_();
    validate_group_(group_index);
    std::vector<uint8_t> payload(sizeof(group_id_t));
    group_id_t* id = reinterpret_cast<group_id_t*>(payload.data());
    id->group_id = static_cast<int32_t>(group_index);
    auto msg = send_request_timed_(Message(MSG_STOP_MOTION, std::move(payload)));
    const auto err = msg.get_error(MSG_STOP_MOTION);
    if (!err.empty()) {
        throw std::runtime_error(std::format("failed to stop arm motion: {}", err));
    }
    LOGGING(debug) << "MSG_STOP_MOTION: " << msg;
    // Validate payload size to prevent buffer overruns
    if (msg.payload.size() != sizeof(boolean_payload_t)) {
        throw std::runtime_error(std::format(
            "incorrect MSG_STOP_MOTION payload size: expected {} bytes, got {} bytes", sizeof(boolean_payload_t), msg.payload.size()));
    }

    // Safe deserialization: verify alignment before reinterpret_cast
    if (reinterpret_cast<uintptr_t>(msg.payload.data()) % alignof(boolean_payload_t) != 0) {
        throw std::runtime_error("boolean payload data is not properly aligned");
    }

    const boolean_payload_t* is_stopped = reinterpret_cast<const boolean_payload_t*>(msg.payload.data());
    return is_stopped->value;
}
CartesianPosition YaskawaController::getCartPosition(uint32_t group_index) {
    check_connected_();
    validate_group_(group_index);
    std::vector<uint8_t> payload(sizeof(group_id_t));
    group_id_t* id = reinterpret_cast<group_id_t*>(payload.data());
    id->group_id = static_cast<int32_t>(group_index);
    return CartesianPosition(send_request_timed_(Message(MSG_GET_CART, std::move(payload))));
}
AnglePosition YaskawaController::cartPosToAngle(uint32_t group_index, CartesianPosition& pos) {
    check_connected_();
    validate_group_(group_index);
    std::vector<uint8_t> payload(sizeof(cartesian_payload_t));
    cartesian_payload_t* cid = reinterpret_cast<cartesian_payload_t*>(payload.data());
    cid->group_id = static_cast<int32_t>(group_index);
    cid->cartesianCoord[0] = pos.x;
    cid->cartesianCoord[1] = pos.y;
    cid->cartesianCoord[2] = pos.z;
    cid->cartesianCoord[3] = pos.rx;
    cid->cartesianCoord[4] = pos.ry;
    cid->cartesianCoord[5] = pos.rz;
    return AnglePosition(send_request_timed_(Message(MSG_FROM_CART_TO_JOINT, std::move(payload))));
}
CartesianPosition YaskawaController::angleToCartPos(uint32_t group_index, AnglePosition& pos) {
    check_connected_();
    validate_group_(group_index);
    std::vector<uint8_t> payload(sizeof(position_angle_degree_payload_t));
    position_angle_degree_payload_t* pid = reinterpret_cast<position_angle_degree_payload_t*>(payload.data());
    pid->group_id = static_cast<int32_t>(group_index);
    pid->positionAngleDegree[0] = pos.pos[0];
    pid->positionAngleDegree[1] = pos.pos[1];
    pid->positionAngleDegree[2] = pos.pos[2];
    pid->positionAngleDegree[3] = pos.pos[3];
    pid->positionAngleDegree[4] = pos.pos[4];
    pid->positionAngleDegree[5] = pos.pos[5];
    return CartesianPosition(send_request_timed_(Message(MSG_FROM_JOINT_TO_CART, std::move(payload))));
}

bool YaskawaController::is_status_command(message_type_t type) {
    return type == MSG_ROBOT_POSITION_VELOCITY_TORQUE || type == MSG_ROBOT_STATUS;
}

// Shim around the cache for any external callers still on the deprecated API. Returns the
// cached answer; never makes a server roundtrip. `false` means either "the group is not in
// the cache" or "the cache is empty because we haven't completed a connect yet" — callers
// can't distinguish the two cases via this API. Group-keyed methods on the controller go
// through `validate_group_` instead, which throws a structured error that does distinguish.
bool YaskawaController::checkGroupIndex(uint32_t group_index) {
    if (group_index > std::numeric_limits<uint8_t>::max()) {
        return false;
    }
    const std::shared_lock lock{known_groups_mutex_};
    return find_group_(static_cast<uint8_t>(group_index)) != nullptr;
}

const GroupCapability* YaskawaController::find_group_(uint8_t group_id) const {
    const auto it = std::ranges::find(known_groups_, group_id, &GroupCapability::group_id);
    return it == known_groups_.end() ? nullptr : &*it;
}

std::chrono::microseconds YaskawaController::interpolation_period(uint32_t group_index) const {
    validate_group_(group_index);
    const std::shared_lock lock{known_groups_mutex_};
    const auto* group = find_group_(static_cast<uint8_t>(group_index));
    if (group == nullptr) {
        // validate_group_ said the group was there, so we lost the connection in between and the
        // cache has been cleared. say that, rather than blaming the interpolation period.
        throw std::runtime_error(std::format("lost the controller connection while reading capabilities for group_index {}", group_index));
    }
    if (group->interpolation_period_us <= 0) {
        throw std::runtime_error(std::format("controller did not report an interpolation period for group_index {}", group_index));
    }
    return std::chrono::microseconds{group->interpolation_period_us};
}

void YaskawaController::validate_sampling_freq_(uint32_t group_index, double sampling_freq_hz) const {
    const auto period = interpolation_period(group_index);
    const auto max_hz = 1e6 / static_cast<double>(period.count());
    if (sampling_freq_hz > max_hz) {
        throw std::invalid_argument(
            std::format("trajectory sampling frequency {} Hz exceeds what group_index {} can execute: the controller interpolates every "
                        "{} us, so it cannot consume points faster than {} Hz",
                        sampling_freq_hz,
                        group_index,
                        period.count(),
                        max_hz));
    }
}

void YaskawaController::validate_group_(uint32_t group_index) const {
    const std::shared_lock lock{known_groups_mutex_};
    // Protocol stores group_id as uint8_t, so anything outside that range can't possibly
    // match a cached entry. Check explicitly so a wide value (e.g. 256 with the same low byte
    // as a real group) doesn't silently wrap to a false positive.
    if (group_index <= std::numeric_limits<uint8_t>::max() && find_group_(static_cast<uint8_t>(group_index)) != nullptr) {
        return;
    }
    // Build "[0, 1]" style summary of what *is* configured. When the cache is empty, the
    // wording reflects that we haven't yet reached a state where caps are known — typically
    // the controller hasn't completed its first connection. Once RSDK-13931 routes direct
    // reads through the FSM, this case will be handled at the FSM gate before we ever land
    // here; until then the explicit message is still better than the server's opaque error.
    std::string known;
    if (known_groups_.empty()) {
        known = "controller capabilities not yet available";
    } else {
        known = "known groups: ";
        for (size_t i = 0; i < known_groups_.size(); ++i) {
            if (i > 0) {
                known += ", ";
            }
            known += std::to_string(static_cast<int>(known_groups_[i].group_id));
        }
    }
    throw std::runtime_error(std::format("group_index {} is not configured on this controller ({})", group_index, known));
}

CapabilitiesMessage YaskawaController::get_capabilities() {
    auto msg = send_request_timed_(Message(MSG_GET_CAPABILITIES));
    const auto err = msg.get_error(MSG_CAPABILITIES);
    if (!err.empty()) {
        throw std::runtime_error(std::format("MSG_GET_CAPABILITIES failed: {}", err));
    }
    return CapabilitiesMessage(msg);
}

// GoalStatusMessage implementation
GoalStatusMessage::GoalStatusMessage(const Message& msg) {
    if (msg.header.message_type != MSG_GOAL_STATUS) {
        throw std::runtime_error(std::format("wrong message type expected {} had {}", (int)MSG_GOAL_STATUS, msg.header.message_type));
    }
    if (msg.payload.size() != sizeof(goal_status_payload_t)) {
        throw std::runtime_error(
            std::format("incorrect goal status payload size expected {} had {}", sizeof(goal_status_payload_t), msg.payload.size()));
    }

    const goal_status_payload_t* payload = reinterpret_cast<const goal_status_payload_t*>(msg.payload.data());
    goal_id = payload->goal_id;
    state = static_cast<goal_state_t>(payload->state);
    current_queue_size = payload->current_queue_size;
    progress = payload->progress;
    timestamp_ms = payload->timestamp_ms;
    abort_message = std::string(payload->abort_message);
}

// GoalAcceptedMessage implementation
GoalAcceptedMessage::GoalAcceptedMessage(const Message& msg) {
    if (msg.header.message_type != MSG_GOAL_ACCEPTED) {
        auto detail = msg.get_error(MSG_GOAL_ACCEPTED);
        throw std::runtime_error(
            detail.empty()
                ? std::format("wrong message type expected {} had {}", static_cast<int>(MSG_GOAL_ACCEPTED), msg.header.message_type)
                : detail);
    }
    if (msg.payload.size() != sizeof(goal_accepted_payload_t)) {
        throw std::runtime_error(
            std::format("incorrect goal accepted payload size expected {} had {}", sizeof(goal_accepted_payload_t), msg.payload.size()));
    }

    const goal_accepted_payload_t* payload = reinterpret_cast<const goal_accepted_payload_t*>(msg.payload.data());
    goal_id = payload->goal_id;
    num_trajectory_accepted = payload->num_trajectory_accepted;
    timestamp_ms = payload->timestamp_ms;
}

// GoalHandle implementation
GoalRequestHandle::GoalRequestHandle(int32_t goal_id,
                                     const std::shared_ptr<YaskawaController>& controller,
                                     std::shared_future<goal_state_t> completion_future)
    : goal_id_(goal_id), is_done_(false), controller_(controller), completion_future_(std::move(completion_future)) {}

goal_state_t GoalRequestHandle::wait() {
    return completion_future_.get();
}

std::optional<goal_state_t> GoalRequestHandle::wait_for(std::chrono::milliseconds timeout) {
    if (completion_future_.wait_for(timeout) == std::future_status::ready) {
        return completion_future_.get();
    }
    return std::nullopt;
}

std::future<GoalStatusMessage> GoalRequestHandle::get_status() {
    return std::async(std::launch::async, [this]() mutable -> GoalStatusMessage {
        auto shared = controller_.lock();
        if (!shared) {
            throw std::runtime_error("YaskawaController no longer exists");
        }

        return shared->get_goal_status(goal_id_);
    });
}

void GoalRequestHandle::cancel() {
    auto shared = controller_.lock();
    if (!shared) {
        return;
    }
    try {
        shared->cancel_goal(goal_id_);
    } catch (const std::exception& e) {
        // Cancel may fail if the goal already completed or the connection dropped.
        // This is expected when cancel races with goal completion.
        LOGGING(warning) << "cancel_goal(" << goal_id_ << ") failed: " << e.what();
    }
}

bool GoalRequestHandle::is_done() const {
    return completion_future_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
}

State::State() : e_stopped(false), in_motion(0), drive_powered(false), in_error(true), mode(ROBOT_MODE_UNKNOWN) {}
void State::UpdateState(const RobotStatusMessage& msg) {
    const bool prev_e_stopped = e_stopped.load();
    const bool prev_in_error = in_error.load();
    const bool prev_drive_powered = drive_powered.load();
    const uint8_t prev_in_motion = in_motion.load();
    const int prev_mode = mode.load();

    e_stopped.store(msg.e_stopped);
    in_error.store(msg.in_error);
    drive_powered.store(msg.drives_powered);
    in_motion.store(msg.in_motion);
    mode.store((robot_mode_t)msg.mode);
    last_update.store(std::chrono::steady_clock::now(), std::memory_order_release);

    if (prev_e_stopped != msg.e_stopped || prev_in_error != msg.in_error || prev_drive_powered != msg.drives_powered ||
        prev_in_motion != msg.in_motion || prev_mode != msg.mode) {
        LOGGING(debug) << "UpdateState: e_stopped " << prev_e_stopped << "->" << msg.e_stopped << " in_error " << prev_in_error << "->"
                       << msg.in_error << " drives_powered " << prev_drive_powered << "->" << msg.drives_powered << " in_motion 0x"
                       << std::hex << static_cast<int>(prev_in_motion) << "->0x" << static_cast<int>(msg.in_motion) << std::dec << " mode "
                       << prev_mode << "->" << msg.mode;
    }

    // Logged here rather than in the FSM so the codes reach the log before auto-recovery's
    // reset_errors() clears them: the FSM only acts on status packets that have already passed
    // through here.
    // Look up codes in the YRC1000 Alarm Codes manual (178644); 4000+ are minor alarms.
    if (msg.error_codes != last_error_codes) {
        if (msg.error_codes.empty()) {
            LOGGING(info) << "controller alarms cleared";
        } else {
            std::string codes;
            for (const int32_t code : msg.error_codes) {
                codes += std::format(" {}", code);
            }
            LOGGING(warning) << "controller alarm/error codes active:" << codes << " (in_error=" << msg.in_error << ")";
        }
        last_error_codes = msg.error_codes;
    }
}
}  // namespace robot
