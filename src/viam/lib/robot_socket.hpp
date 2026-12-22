#pragma once

#include <array>
#include <atomic>
#include <boost/asio.hpp>
#include <boost/asio/any_completion_handler.hpp>
#include <boost/asio/any_io_executor.hpp>
#include <boost/asio/async_result.hpp>
#include <boost/asio/awaitable.hpp>
#include <boost/asio/post.hpp>
#include <boost/system/detail/error_code.hpp>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <shared_mutex>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include <third_party/trajectories/Path.h>
#include <Eigen/Core>
#include <viam/sdk/config/resource.hpp>
#include <viam/sdk/log/logging.hpp>

#include "protocol.h"

#include "logger.hpp"
#include "trajectory_logger.hpp"

template <typename T>
[[nodiscard]] constexpr decltype(auto) degrees_to_radians(T&& degrees) {
    return std::forward<T>(degrees) * (M_PI / 180.0);
}

template <typename T>
[[nodiscard]] constexpr decltype(auto) radians_to_degrees(T&& radians) {
    return std::forward<T>(radians) * (180.0 / M_PI);
}

namespace robot {

/// Thread-safe asynchronous queue with Boost.Asio integration
/// Supports async waiting for items to become available
/// @tparam T The type of items stored in the queue
template <typename T>
class AsyncQueue : public std::enable_shared_from_this<AsyncQueue<T>> {
    struct private_ {
        explicit private_() = default;
    };

   private:
    std::queue<T> queue_;
    mutable std::mutex mutex_;
    boost::asio::any_io_executor executor_;
    std::atomic<bool> closed_;
    struct PendingPopOperation {
        boost::asio::any_completion_handler<void(std::optional<T>, boost::system::error_code)> handler_;
    };
    std::queue<PendingPopOperation> pending_;
    void notify_one() {
        if (!pending_.empty() && !queue_.empty()) {
            auto op = std::move(pending_.front());
            pending_.pop();
            auto item = std::move(queue_.front());
            queue_.pop();
            boost::asio::post(executor_, [handler = std::move(op.handler_), item = std::move(item)]() mutable {
                handler(std::move(item), boost::system::error_code());
            });
        }
    }

   public:
    explicit AsyncQueue(private_, boost::asio::any_io_executor exec) : executor_(std::move(exec)) {};
    static auto create(boost::asio::any_io_executor exec) {
        return std::make_shared<AsyncQueue<T>>(private_{}, std::move(exec));
    };
    // This is somewhat an issue to use standard emplace if there is a pending op,
    // indeed c++17 wants a reference back however we are removing the item
    // immediately so in our case emplace returns void
    template <class... Args>
    void emplace(Args&&... args) {
        if (closed_) {
            throw std::runtime_error("cannot emplace on closed queue");
        }
        {
            std::scoped_lock lock{mutex_};
            queue_.emplace(std::forward<Args>(args)...);
            notify_one();
        }
    }
    void push(T&& value) {
        if (closed_) {
            throw std::runtime_error("cannot push on closed queue");
        }
        {
            const std::scoped_lock lock{mutex_};
            queue_.push(std::move(value));
            notify_one();
        }
    }
    void push(const T& value) {
        if (closed_) {
            throw std::runtime_error("cannot push on closed queue");
        }
        {
            const std::scoped_lock lock{mutex_};
            queue_.push(std::move(value));
            notify_one();
        }
    }

    T pop() {
        if (closed_) {
            throw std::runtime_error("cannot pop on closed queue");
        }
        {
            const std::scoped_lock lock{mutex_};
            T value = std::move(queue_.front());
            queue_.pop();
            return value;
        }
    }

    template <typename CompletionToken>
    auto async_pop(CompletionToken&& token) {
        // Closed/destroyed states are reported via the completion handler with
        // `operation_aborted`, never via synchronous throw or silent handler drop. Dropping
        // the handler hangs the awaiting coroutine forever; throwing surfaces in callers as
        // `unexpected error: cannot pop on closed queue` even though it's a normal shutdown
        // race during reconnect.
        return boost::asio::async_initiate<CompletionToken, void(std::optional<T>, boost::system::error_code ec)>(
            [weak = this->weak_from_this()](auto&& handler) mutable {
                auto self = weak.lock();
                if (!self) {
                    // Queue destroyed before init completed. We can't post on the executor
                    // (it lived inside the queue, now gone), so the handler runs inline on
                    // whichever thread is initiating the async op. Safe here because the
                    // caller is awaiting via `co_await`, no locks are held at this point,
                    // and inline resumption of the coroutine is acceptable for an error
                    // completion.
                    handler(std::nullopt, boost::asio::error::operation_aborted);
                    return;
                }
                const std::scoped_lock lock{self->mutex_};
                if (self->closed_) {
                    boost::asio::post(self->executor_, [h = std::forward<decltype(handler)>(handler)]() mutable {
                        h(std::nullopt, boost::asio::error::operation_aborted);
                    });
                    return;
                }
                if (!self->queue_.empty()) {
                    T item = std::move(self->queue_.front());
                    self->queue_.pop();
                    boost::asio::post(self->executor_,
                                      [handler = std::forward<decltype(handler)>(handler), item = std::move(item)]() mutable {
                                          handler(std::make_optional(std::move(item)), boost::system::error_code());
                                      });
                } else {
                    self->pending_.push(PendingPopOperation{std::forward<decltype(handler)>(handler)});
                }
            },
            token);
    }
    size_t size() const {
        const std::scoped_lock lock{mutex_};
        return queue_.size();
    }
    bool empty() const {
        const std::scoped_lock lock{mutex_};
        return queue_.empty();
    }
    bool is_closed() const {
        return closed_;
    }
    void close() {
        closed_.store(true);
    }
    void clear() {
        const std::scoped_lock lock{mutex_};
        while (!pending_.empty()) {
            auto ops = std::move(pending_.front());
            // probably incorrect, if io_context is already cancelled we might not be
            // able to post todo look for a better implementation
            boost::asio::post(
                executor_, [handler = std::move(ops.handler_)]() mutable { handler(std::nullopt, boost::asio::error::operation_aborted); });
            pending_.pop();
        }
        while (!queue_.empty()) {
            queue_.pop();
        }
    }
};

struct Message {
    protocol_header_t header;
    std::vector<uint8_t> payload;

    Message() = default;
    Message(message_type_t type, std::vector<uint8_t>&& data = {});
    Message(protocol_header_t header, std::vector<uint8_t>&& payload);
    Message(Message&& msg) noexcept;
    Message(const Message&);
    Message& operator=(const Message&);
    std::string get_error(message_type_t expected_type) const;

    friend std::ostream& operator<<(std::ostream& os, const Message& msg);
};

struct CartesianPosition {
    double x, y, z;
    double rx, ry, rz;
    CartesianPosition() = default;
    CartesianPosition(const Message&);
    CartesianPosition(const CartesianPosition&);
    std::string toString() const;
};

struct AnglePosition {
    std::vector<double> pos;
    AnglePosition() = default;
    AnglePosition(const Message&);
    AnglePosition(std::vector<double> posRad);
    std::string toString();
    void toRad();
};

struct StatusMessage {
    uint8_t group_index{0};        // 1 byte - which group this status is for
    uint8_t group_type{0};         // 1 byte - group_type_t
    int64_t timestamp{0};          // 8 bytes
    uint8_t num_axes{0};           // 1 byte
    std::vector<double> position;  // 8 * 8 = 64 bytes
    std::vector<double> velocity;  // 8 * 8 = 64 bytes
    std::vector<double> torque;    // 8 * 8 = 64 bytes
    std::vector<double> position_corrected;

    StatusMessage() = default;
    StatusMessage(const Message&);
};

struct RobotStatusMessage {
    int64_t ts{0};                // 8 bytes - timestamp
    int mode{0};                  // 4 bytes - robot mode
    bool e_stopped{false};        // 1 byte - estop status
    bool drives_powered{false};   // 1 byte - drive power status
    bool motion_possible{false};  // 1 byte - motion enabled
    uint8_t in_motion{0};         // 1 byte - bitfield: bit N = group N is moving
    bool in_error{false};         // 1 byte - error status
    // Only the active alarm/error codes; the unused slots on the wire are dropped.
    std::vector<int32_t> error_codes;

    /// Returns true if the specified group is currently moving.
    bool is_group_moving(uint32_t group_index) const {
        return (in_motion >> group_index) & 1U;
    }

    RobotStatusMessage() = default;
    RobotStatusMessage(const Message&);
};

struct CheckGroupMessage {
    bool is_known_group = false;
    CheckGroupMessage() = default;
    CheckGroupMessage(const Message&);
};

struct GroupCapability {
    uint8_t group_id{0};
    uint8_t group_type{0};
    uint8_t group_sub_index{0};
    uint8_t num_axes{0};
    std::vector<uint8_t> axis_types;
    std::vector<int8_t> base_axis_motion;
    int32_t interpolation_period_us{0};
};

struct CapabilitiesMessage {
    uint8_t protocol_version{0};
    uint8_t num_groups{0};
    std::vector<GroupCapability> groups;
    std::string build_id;  // firmware git-describe id; empty for pre-v7 firmware (no build_id field)

    CapabilitiesMessage() = default;
    CapabilitiesMessage(const Message&);
};

struct State {
    std::atomic<bool> e_stopped;
    std::atomic<uint8_t> in_motion;  // bitfield: bit N = group N is moving
    std::atomic<bool> drive_powered;
    std::atomic<bool> in_error;
    std::atomic<robot_mode_t> mode;  // robot_mode_t (0=unknown, 1=teach, 2=play, 3=remote)
    // When the last status packet arrived; the epoch until the first one.
    std::atomic<std::chrono::steady_clock::time_point> last_update{std::chrono::steady_clock::time_point{}};
    // Written and read only by UpdateState, which runs solely on the UDP receive coroutine.
    std::vector<int32_t> last_error_codes;
    explicit State();
    void UpdateState(const RobotStatusMessage& msg);
};

struct GoalStatusMessage {
    int32_t goal_id;
    goal_state_t state;
    uint32_t current_queue_size;
    double progress;
    int64_t timestamp_ms;
    std::string abort_message;

    GoalStatusMessage() = default;
    GoalStatusMessage(const Message& msg);
};

struct GoalAcceptedMessage {
    int32_t goal_id;
    uint32_t num_trajectory_accepted;
    int64_t timestamp_ms;

    GoalAcceptedMessage() = default;
    GoalAcceptedMessage(const Message& msg);
};

// Thrown by parse_header when a message's protocol version doesn't match the module's
// PROTOCOL_VERSION. Distinguished from a generic connect failure so callers can tell a
// reachable-but-out-of-date controller (which a firmware flash fixes) from an unreachable one.
struct protocol_version_mismatch_error : std::runtime_error {
    using std::runtime_error::runtime_error;
};

class RobotSocketBase {
   public:
    RobotSocketBase(boost::asio::io_context& io_context, const std::string& host, uint16_t port)
        : io_context_(io_context), host_(host), port_(port) {}

    virtual ~RobotSocketBase() = default;

    virtual std::future<void> connect() = 0;
    virtual std::future<Message> send_request(Message request) = 0;
    virtual void disconnect() = 0;

    bool is_connected() const {
        return connected_.load();
    }

   protected:
    // TODO(RSDK-12628) make these variables private
    // NOLINTBEGIN(misc-non-private-member-variables-in-classes)
    boost::asio::io_context& io_context_;
    std::string host_;
    uint16_t port_;
    std::atomic<bool> connected_{false};
    // NOLINTEND(misc-non-private-member-variables-in-classes)

    static protocol_header_t parse_header(const std::vector<uint8_t>& buffer);
};

class TcpRobotSocket : public RobotSocketBase {
   public:
    TcpRobotSocket(boost::asio::io_context& io_context, const std::string& host = "127.0.0.1", uint16_t port = TCP_PORT);
    ~TcpRobotSocket() override;

    std::future<void> connect() override;
    std::future<Message> send_request(Message request) override;
    void disconnect() final;

   private:
    using tcp = boost::asio::ip::tcp;

    struct Session {
        tcp::socket socket_;
        std::shared_ptr<AsyncQueue<std::pair<Message, std::promise<Message>>>> queue_;
        Session(boost::asio::io_context& io_context, boost::asio::any_io_executor exec)
            : socket_(io_context), queue_(AsyncQueue<std::pair<Message, std::promise<Message>>>::create(std::move(exec))) {}
    };

    std::shared_ptr<Session> session_;

    static boost::asio::awaitable<void> process_requests(std::shared_ptr<Session> session);
};

// RAII wrapper around std::promise that prevents std::terminate on unfulfilled destruction.
// If the promise is destroyed without being fulfilled, the destructor sets a descriptive exception.
class SafePromise {
    std::promise<Message> promise_;
    bool fulfilled_ = false;

   public:
    SafePromise() = default;
    SafePromise(SafePromise&& other) noexcept : promise_(std::move(other.promise_)), fulfilled_(other.fulfilled_) {
        other.fulfilled_ = true;
    }
    SafePromise& operator=(SafePromise&& other) noexcept {
        if (this != &other) {
            promise_ = std::move(other.promise_);
            fulfilled_ = other.fulfilled_;
            other.fulfilled_ = true;
        }
        return *this;
    }

    void set_value(Message msg) {
        if (!fulfilled_) {
            promise_.set_value(std::move(msg));
            fulfilled_ = true;
        }
    }

    void set_exception(std::exception_ptr e) {
        if (!fulfilled_) {
            promise_.set_exception(std::move(e));
            fulfilled_ = true;
        }
    }

    std::future<Message> get_future() {
        return promise_.get_future();
    }

    ~SafePromise() {
        if (!fulfilled_) {
            try {
                promise_.set_exception(std::make_exception_ptr(std::runtime_error("status not received before disconnect")));
            } catch (...) {
                LOGGING(debug) << "caught unknown exception";
            }
        }
    }
};

template <class... Ts>
struct cacheVisitor : Ts... {
    using Ts::operator()...;
};

class UdpRobotSocket : public RobotSocketBase {
   public:
    UdpRobotSocket(boost::asio::io_context& io_context, std::shared_ptr<State> state);
    ~UdpRobotSocket() override;

    std::future<void> connect() override;
    std::future<Message> send_request(Message request) override;
    void disconnect() final;

    std::future<Message> get_group_status(uint8_t group_index);
    std::future<Message> get_robot_status();
    uint16_t get_local_port() const;

   private:
    using udp = boost::asio::ip::udp;
    using CacheSlot = std::variant<std::monostate, Message, SafePromise>;

    struct Session {
        udp::socket socket_;
        mutable std::mutex status_mutex_;
        std::array<CacheSlot, MAX_GROUPS> group_status_;
        CacheSlot robot_status_;
        std::shared_ptr<State> robot_state_;
        Session(boost::asio::io_context& io_context, std::shared_ptr<State> state) : socket_(io_context), robot_state_(std::move(state)) {}
    };

    std::shared_ptr<State> robot_state_;
    std::shared_ptr<Session> session_;

    std::future<Message> request_from_cache_(std::array<CacheSlot, MAX_GROUPS>& cache, uint8_t group_index);
    std::future<Message> request_from_single_cache_(CacheSlot& slot);
    static void save_to_cache_(std::array<CacheSlot, MAX_GROUPS>& cache, uint8_t group_index, const Message& msg);
    static void save_to_single_cache_(CacheSlot& slot, const Message& msg);
    static boost::asio::awaitable<void> receive_messages(std::shared_ptr<Session> session);
    static Message parse_message(const std::vector<uint8_t>& buffer);
};

class UdpBroadcastListener {
   public:
    explicit UdpBroadcastListener(boost::asio::io_context& io_context, uint16_t port = 21789);
    ~UdpBroadcastListener();

    void start();
    void stop();

   private:
    using udp = boost::asio::ip::udp;

    struct Session {
        udp::socket socket_;
        std::array<char, 1024> recv_buffer_{};
        std::unique_ptr<viam::yaskawa::ViamControllerLogParser> log_parser_;
        explicit Session(boost::asio::io_context& io_context)
            : socket_(io_context), log_parser_(std::make_unique<viam::yaskawa::ViamControllerLogParser>()) {}
    };

    boost::asio::io_context& io_context_;
    uint16_t port_;
    bool started_{false};
    std::shared_ptr<Session> session_;

    static boost::asio::awaitable<void> receive_broadcasts(std::shared_ptr<Session> session);
};

class GoalRequestHandle;

/// The fewest points the controller will open a goal with. This is
/// MIN_NUMBER_OF_POINTS_PER_TRAJECTORY in the MotoPlus firmware, and the wire protocol does not
/// send it to us, so we have to keep our own copy. If we send fewer the controller rejects the
/// goal with VIAM_ERROR_TRAJ_EMPTY. One point on its own is just where the trajectory starts,
/// which is where the arm already is, so there is no motion in it.
inline constexpr std::size_t k_min_goal_points = 2;

/// The trajectory for a single move, handed from whoever produced it to the goal monitor that
/// feeds it to the controller. A unary move fills one in and closes it before the move is even
/// enqueued. A streamed move keeps adding to it while the arm is already running.
///
/// The producer and the consumer use this at the same time, so every method takes the lock. For a
/// streamed move the producer is a grpc handler thread and the consumer is the goal monitor thread
/// that execute_trajectory spawns. We do not bound the number of points we hold. The controller's
/// queue and the monitor's queue_threshold decide how fast the arm gets fed, so a producer that
/// outruns the arm just makes this buffer bigger.
///
/// A stream only moves in one direction, from open, to closed once the producer says it is done
/// sending, to finished once the consumer is done with it. The consumer finishes a stream whether
/// it used all the points, hit a fault, or was cancelled. After that extend and close return false
/// instead of throwing, which is how the producer finds out that the monitor already ended the
/// move without it.
class MoveStream {
   public:
    /// Start a stream, with the points we already have if we have any. Either way the stream is
    /// open, so a unary move has to call close() once it has handed over its whole trajectory.
    explicit MoveStream(std::vector<trajectory_point_t> samples = {});

    /// Add more points. Returns false and drops the points if the stream was closed, or if the
    /// consumer has already finished the move.
    bool extend(const std::vector<trajectory_point_t>& points);

    /// Say that we are done sending points. Returns false if the consumer already finished the
    /// move.
    bool close();

    /// Close the stream and say why it is never going to finish normally, for example the client
    /// cancelled or sent a malformed point. The monitor picks this up on its next tick, stops the
    /// arm, and fails the move with the message. This does nothing once the consumer has finished
    /// the move. We keep the first reason we are given, so the caller hears about whatever went
    /// wrong first.
    void abort(std::string_view message);

    /// True once the consumer is done with this stream, so extend and close no longer do
    /// anything.
    bool finished() const;

    /// Take up to max_points points off the front of the buffer.
    std::vector<trajectory_point_t> take(std::size_t max_points);

    /// True once the producer has said it is done sending points.
    bool closed() const;

    /// True when the producer is done sending and we have taken every point it sent.
    bool drained() const;

    /// How many points the producer has sent that we have not taken yet.
    std::size_t pending_count() const;

    /// The message from abort, if the producer aborted the stream.
    std::optional<std::string> abort_reason() const;

    /// Mark the stream as done. Safe to call more than once. The goal monitor calls this on every
    /// path out so that a producer still feeding this move stops.
    void finish();

   private:
    mutable std::mutex mutex_;
    std::deque<trajectory_point_t> pending_;
    bool closed_{false};
    bool finished_{false};
    std::optional<std::string> abort_reason_;
};

class YaskawaController : public std::enable_shared_from_this<YaskawaController> {
   public:
    explicit YaskawaController(boost::asio::io_context& io_context, const viam::sdk::ResourceConfig& config);
    ~YaskawaController();

    std::future<void> connect();
    void disconnect();
    const std::string& host() const {
        return host_;
    }
    uint16_t tcp_port() const {
        return tcp_port_;
    }

    // FSM state accessors
    std::string describe_state() const;
    bool is_any_moving() const;
    bool is_disconnected() const;
    // True when the last connection attempt reached the controller but failed the capabilities
    // handshake on a protocol version mismatch (i.e. the controller firmware is out of date).
    // Set in establish_connections_, cleared on a successful handshake and on disconnect().
    bool controller_protocol_mismatch() const {
        return controller_protocol_mismatch_.load(std::memory_order_acquire);
    }
    std::future<void> enqueue_move_request(uint32_t group_index,
                                           uint32_t axes_controlled,
                                           std::vector<trajectory_point_t> samples,
                                           std::vector<tolerance_t> tolerance,
                                           double trajectory_sampling_freq,
                                           std::optional<RealtimeTrajectoryLogger> logger = std::nullopt,
                                           std::function<bool()> async_cancel_monitor = nullptr);

    /// A streamed move: the stream to keep feeding, and the future that completes when the arm
    /// finishes (or fails) the trajectory.
    struct streamed_move {
        std::shared_ptr<MoveStream> stream;
        std::future<void> completion;
    };

    /// Enqueue a move whose trajectory is still arriving. `initial_samples` primes the stream so
    /// the first goal can go out the moment the FSM dispatches the move: it must hold at least
    /// `k_min_goal_points`, since the FSM worker thread cannot block waiting on a remote producer
    /// (it also drives heartbeats) and the controller will not open a goal with fewer. Throws
    /// std::invalid_argument if it holds fewer. Every later point goes in through
    /// `MoveStream::extend`, and the producer must eventually `close` (or `abort`) the stream.
    streamed_move enqueue_streamed_move_request(uint32_t group_index,
                                                uint32_t axes_controlled,
                                                const std::vector<trajectory_point_t>& initial_samples,
                                                std::vector<tolerance_t> tolerance,
                                                double trajectory_sampling_freq,
                                                std::optional<RealtimeTrajectoryLogger> logger = std::nullopt,
                                                std::function<bool()> async_cancel_monitor = nullptr);

    /// Abort whatever `group_index` is moving, giving the caller's reason. The monitor picks it up
    /// on its next tick, stops the arm, and fails the move with that message, so the client hears
    /// why its move ended instead of the generic "motion ended earlier than expected" it gets when
    /// a goal just stops underneath us. Does nothing if the group is not moving. Keeps the first
    /// reason if the move was already aborted.
    void abort_moves(uint32_t group_index, std::string_view reason);

    void send_test_trajectory();
    void turn_servo_power_on();
    void send_heartbeat();
    void send_test_error_command();
    void get_error_info();
    StatusMessage get_group_position_velocity_torque(uint8_t group_index);
    RobotStatusMessage get_robot_status();
    void register_udp_port(uint16_t port);
    void reset_errors();
    std::future<Message> echo_trajectory();  // currently unused and unimplemented on the controller
    GoalStatusMessage get_goal_status(int32_t id);
    void cancel_goal(int32_t id);
    bool stop(uint32_t group_index);
    void setMotionMode(uint8_t mode);
    CartesianPosition getCartPosition(uint32_t group_index);
    AnglePosition cartPosToAngle(uint32_t group_index, CartesianPosition& pos);
    CartesianPosition angleToCartPos(uint32_t group_index, AnglePosition& pos);
    /// @deprecated The capabilities cache populated during connection is the source of truth
    /// for group enumeration. New code should call `validate_group_` (private, throws a
    /// structured error if the group is unknown) instead of asking the server. Kept as a
    /// shim returning the cached answer to avoid breaking any external callers in this PR;
    /// will be removed in a follow-up sweep.
    [[deprecated("use validate_group_ via group-keyed methods; the cache is now authoritative")]]
    bool checkGroupIndex(uint32_t group_index);
    CapabilitiesMessage get_capabilities();

    /// How often the group can take a trajectory point, which the controller tells us during the
    /// capabilities handshake. The controller moves its interpolation forward by at least this much
    /// every cycle, so it cannot run points that are closer together than this. Throws if we do not
    /// know the group, which includes the case where we have not finished connecting yet.
    std::chrono::microseconds interpolation_period(uint32_t group_index) const;

    /// Start executing `stream` on the arm. The first chunk goes out synchronously (so a
    /// rejected goal is reported to the caller as a throw), and a monitor thread then polls the
    /// goal, feeds further chunks as the controller's queue drains, and completes the returned
    /// handle. `stream` must already hold at least two points; a streamed move guarantees that
    /// through `enqueue_streamed_move_request`'s `initial_samples`.
    ///
    /// When `log_taken_points` is set, every point taken off `stream` is appended to the logger's
    /// planned trajectory. A streamed move needs this because no one has its whole trajectory up
    /// front. A unary move leaves it unset, since it records its plan before it is enqueued.
    std::unique_ptr<GoalRequestHandle> execute_trajectory(uint32_t group_index,
                                                          uint32_t axes_controlled,
                                                          std::shared_ptr<MoveStream> stream,
                                                          const std::vector<tolerance_t>& tolerance,
                                                          double trajectory_sampling_freq,
                                                          std::optional<RealtimeTrajectoryLogger> logger = std::nullopt,
                                                          std::function<bool()> async_cancel_monitor = nullptr,
                                                          bool log_taken_points = false);

    /// Factory: returns an existing controller for the same host, or creates a new one.
    static std::shared_ptr<YaskawaController> get_or_create(boost::asio::io_context& io_context, const viam::sdk::ResourceConfig& config);

    /// How long we wait for the controller to answer a request before giving up on it. Every
    /// request uses this, so a controller that stops answering costs us one timeout rather than
    /// wedging whichever thread asked.
    static constexpr std::chrono::seconds k_request_timeout{5};

    /// Claim the right to flash this controller's firmware, or return false if someone else
    /// already holds it. The claim lives on the controller rather than on an arm because the
    /// controller is shared per host, and because a reconfigure builds a whole new arm whose
    /// members start out cleared. Call `end_flash` when done, ideally through a scope guard.
    bool try_begin_flash();
    void end_flash();

    /// One reason the arm will not accept a move. Clients branch on `reason`; `message` is for
    /// people and its wording may change.
    struct not_ready_reason {
        std::string reason;
        std::string message;
    };

    /// Why a move would be rejected right now, or empty when one would be accepted. Conditions the
    /// module clears itself before a move (servo power, motion mode, a resettable error) are not
    /// reasons. Also not ready when the controller has stopped sending status updates, though a move
    /// is still accepted then. Reads only what the FSM has already published to this object, so it never waits on
    /// the controller and is safe while a flash tears down and rebuilds the FSM.
    std::vector<not_ready_reason> not_ready_reasons() const;

   private:
    class state_;
    friend class state_;

    boost::asio::io_context& io_context_;
    std::string host_;
    uint16_t tcp_port_;
    std::shared_ptr<State> robot_state_;

    // The sockets are shared_ptr, and every user takes a copy under socket_mutex_ before using
    // one, because a reconnect replaces them while other threads are still mid-request. The copy
    // keeps the old socket alive until that request is done with it.
    std::shared_ptr<TcpRobotSocket> tcp_socket_;
    std::shared_ptr<UdpRobotSocket> udp_socket_;
    mutable std::mutex socket_mutex_;
    std::unique_ptr<UdpBroadcastListener> broadcast_listener_;

    std::shared_ptr<TcpRobotSocket> tcp_socket_locked_() const;
    std::shared_ptr<UdpRobotSocket> udp_socket_locked_() const;

    /// Send a request and wait for the answer, giving up after `timeout`. Throws if the socket is
    /// gone, if the controller does not answer in time, or with whatever the socket reported.
    /// Every TCP request goes through here so that no caller can block forever on a controller
    /// that has stopped talking, which matters most for the FSM worker thread, since it holds the
    /// FSM lock for its whole cycle and shutdown has to wait for it.
    Message send_request_timed_(Message request, std::chrono::milliseconds timeout = k_request_timeout);

    // Group enumeration cached from the capabilities handshake. Populated in
    // `establish_connections_` after `get_capabilities()` succeeds, cleared in `disconnect()`.
    // Writes happen on the FSM connection thread (rare — once per connect); reads happen on
    // whichever thread calls a group-keyed public method. shared_mutex lets concurrent readers
    // proceed without contention; the lookup itself is a few comparisons over a small vector.
    std::vector<GroupCapability> known_groups_;
    mutable std::shared_mutex known_groups_mutex_;

    // Per-group move locking: prevents concurrent moves on the same group
    // while allowing parallel moves on different groups.
    std::array<std::atomic<bool>, MAX_GROUPS> group_move_in_progress_{};

    // When true (default), state_independent_::upgrade_downgrade auto-calls reset_errors() on
    // the in_error bit. Opt-out lets operators inspect a pendant error before it's cleared. The
    // active wake-up path (a queued move request) always resets regardless.
    bool enable_auto_error_recovery_{true};

    void establish_connections_(std::stop_token token);

    // Throws `std::runtime_error("arm is in state \`disconnected\`")` if the FSM is in
    // the disconnected state. Called at the entry of every public method that issues TCP/UDP
    // traffic, so user-facing errors are FSM-shaped instead of leaking socket-level failures.
    // The FSM's wake-up path (which calls `turn_servo_power_on` / `setMotionMode` from
    // `state_independent_`) is unaffected because by definition the FSM isn't in
    // `state_disconnected_` when it dispatches those.
    void check_connected_() const;

    // Internal-only: fetch the robot status with a fixed timeout, no FSM gate. Used by both
    // the public `get_robot_status()` (which wraps this with `check_connected_()`) and by
    // `establish_connections_` during the UDP-path smoke test, which fires before the FSM
    // has transitioned out of `state_disconnected_` and so can't use the gated entry point.
    RobotStatusMessage get_robot_status_blocking_();

    // Throws std::runtime_error with a structured message if `group_index` is not in the
    // capabilities-cache populated during connection. Called at the entry of every group-keyed
    // public method so misconfigured arms fail loudly with the known-groups list rather than
    // surfacing the server's generic `VIAM_ERROR_INVALID_PAYLOAD`.
    void validate_group_(uint32_t group_index) const;

    /// Find a cached group by its protocol id, or null if we do not have one. The caller has to
    /// hold known_groups_mutex_ already, and cannot hang on to the pointer after releasing it,
    /// since a disconnect clears the cache.
    const GroupCapability* find_group_(uint8_t group_id) const;

    /// Reject a sampling frequency that the controller cannot keep up with. If we sample faster
    /// than the interpolation period then the controller has to take more than one point per cycle,
    /// and the arm ends up running the trajectory faster than we timed it for.
    void validate_sampling_freq_(uint32_t group_index, double sampling_freq_hz) const;

    std::unique_ptr<state_> fsm_;

    // Set by establish_connections_ when the capabilities handshake fails on a protocol version
    // mismatch; cleared on a successful handshake and on disconnect(). Read lock-free by
    // controller_protocol_mismatch() from other threads (e.g. the flash-on-start task).
    std::atomic<bool> controller_protocol_mismatch_{false};

    // Held while someone is flashing this controller; see try_begin_flash.
    std::atomic<bool> flash_in_flight_{false};

    // What not_ready_reasons reports, published by the FSM in publish_status_. It lives here rather
    // than on the FSM because disconnect() destroys fsm_ and connect() rebuilds it from another
    // thread, so a status read must never go through fsm_. This is the FSM's not-ready mask (0 when
    // ready), or empty while disconnected or before the first status of a connection is evaluated.
    // One atomic, so a reader cannot pair one state's connectedness with another's mask.
    std::atomic<std::optional<uint8_t>> status_mask_{std::nullopt};

    // How old the last status packet can be before not_ready_reasons stops trusting it.
    static constexpr std::chrono::seconds k_status_max_age{2};

    static bool is_status_command(message_type_t type);
    Message create_status_response_from_cache(message_type_t requested_type) const;
    GoalAcceptedMessage send_goal_(uint32_t group_index,
                                   uint32_t axes_controlled,
                                   const std::vector<trajectory_point_t>& trajectory,
                                   const std::vector<tolerance_t>& tolerance);
};

class GoalRequestHandle {
   public:
    GoalRequestHandle(int32_t goal_id,
                      const std::shared_ptr<YaskawaController>& controller,
                      std::shared_future<goal_state_t> completion_future);
    goal_state_t wait();
    std::optional<goal_state_t> wait_for(std::chrono::milliseconds);
    void cancel();
    std::future<GoalStatusMessage> get_status();
    bool is_done() const;

   private:
    int32_t goal_id_;
    std::atomic<bool> is_done_;
    std::weak_ptr<YaskawaController> controller_;
    std::shared_future<goal_state_t> completion_future_;
    mutable std::mutex mutex_;
};

class YaskawaController::state_ {
    struct private_ {};

   public:
    explicit state_(private_, YaskawaController* controller);
    ~state_();

    static std::unique_ptr<state_> create(YaskawaController* controller);

    /// Tell the worker thread to stop, without waiting for it. The caller can then tear down what
    /// the worker might be blocked on before calling shutdown() to join it.
    void request_shutdown();

    /// Request the stop and join the worker thread. Safe to call more than once.
    void shutdown();

    std::string describe() const;
    bool is_any_moving() const;
    bool is_disconnected() const;

    /// The reasons a connected controller with this not-ready mask would reject a move; see
    /// YaskawaController::not_ready_reasons. `mode` is the pendant mode, which only words the
    /// message for a pendant out of remote.
    static std::vector<not_ready_reason> reasons_for_mask(uint8_t mask, robot_mode_t mode);

    std::future<void> enqueue_move_request(uint32_t group_index,
                                           uint32_t axes_controlled,
                                           std::shared_ptr<MoveStream> stream,
                                           std::vector<tolerance_t> tolerance,
                                           double trajectory_sampling_freq,
                                           std::optional<RealtimeTrajectoryLogger> logger = std::nullopt,
                                           std::function<bool()> async_cancel_monitor = nullptr,
                                           bool log_taken_points = false);

    void abort_moves(uint32_t group_index, std::string_view reason);

   private:
    // ---------------------------------------------------------------
    // Not-ready reason bitmask
    // ---------------------------------------------------------------
    using not_ready_mask = uint8_t;
    static constexpr not_ready_mask k_in_error = 0b00000001;        // auto-recoverable: reset_errors()
    static constexpr not_ready_mask k_servo_off = 0b00000010;       // auto-recoverable: turn_servo_power_on()
    static constexpr not_ready_mask k_motion_blocked = 0b00000100;  // auto-recoverable: setMotionMode(RUN)
    static constexpr not_ready_mask k_major_alarm = 0b00001000;     // human-required: physical panel
    static constexpr not_ready_mask k_estop = 0b00010000;           // human-required: release button
    static constexpr not_ready_mask k_not_remote = 0b00100000;      // human-required: pendant

    static constexpr not_ready_mask k_auto_recoverable_mask = k_in_error | k_servo_off | k_motion_blocked;

    static std::string describe_not_ready_mask_(not_ready_mask mask);

    // ---------------------------------------------------------------
    // State forward declarations
    // ---------------------------------------------------------------
    struct state_disconnected_;
    friend struct state_disconnected_;

    struct state_independent_;
    friend struct state_independent_;

    struct state_ready_;
    friend struct state_ready_;

    using state_variant_ = std::variant<state_disconnected_, state_independent_, state_ready_>;

    // ---------------------------------------------------------------
    // Events (defined before states so they can be stored by value in states)
    // ---------------------------------------------------------------
    struct event_connection_established_ {
        static std::string_view name();
        std::string_view describe() const;
    };

    struct event_connection_lost_ {
        static event_connection_lost_ heartbeat_failure();

        static std::string_view name();
        std::string_view describe() const;

       private:
        enum class reason : uint8_t {
            k_heartbeat_failure,
        };
        explicit event_connection_lost_(reason r);
        reason reason_code_;
    };

    struct event_not_ready_detected_ {
        static std::string_view name();
        std::string_view describe() const;
        not_ready_mask mask;
    };

    struct event_ready_detected_ {
        static std::string_view name();
        std::string_view describe() const;
    };

    using event_variant_ =
        std::variant<event_connection_established_, event_connection_lost_, event_not_ready_detected_, event_ready_detected_>;

    // ---------------------------------------------------------------
    // Catch-all event handler base (logs unexpected events)
    // ---------------------------------------------------------------
    template <typename T>
    class state_event_handler_base_ {
       public:
        template <typename Event>
        std::optional<state_variant_> handle_event(state_&, Event&& event);

       private:
        friend T;
        state_event_handler_base_() = default;
    };

    // ---------------------------------------------------------------
    // state_connected_ is *not* a state the FSM ever holds in `current_state_` — only
    // disconnected/independent/ready appear in `state_variant_`. It exists solely as a
    // shared base for the two connected sub-states (independent, ready), holding logic
    // that's identical across them. Each sub-state inherits via `using state_connected_::foo;`
    // and overrides only what differs. Implementations live in
    // `yaskawa_controller_state_connected.cpp`.
    // ---------------------------------------------------------------
    struct state_connected_ {
        std::chrono::milliseconds get_timeout() const;
        std::optional<event_variant_> send_heartbeat(state_&);
    };

    // ---------------------------------------------------------------
    // State: DISCONNECTED
    // ---------------------------------------------------------------
    struct state_disconnected_ : public state_event_handler_base_<state_disconnected_> {
        state_disconnected_() = default;
        explicit state_disconnected_(event_connection_lost_ triggering_event);

        static std::string_view name();
        std::string describe() const;
        std::chrono::milliseconds get_timeout() const;

        std::optional<event_variant_> upgrade_downgrade(state_&);
        std::optional<event_variant_> handle_move_request(state_&) const;
        std::optional<event_variant_> send_heartbeat(state_&);

        std::optional<state_variant_> handle_event(state_&, event_connection_established_);
        std::optional<state_variant_> handle_event(state_&, event_connection_lost_);
        using state_event_handler_base_<state_disconnected_>::handle_event;

       private:
        void connect_(state_&, std::stop_token);

        int reconnect_attempts_{0};

        // Last error message we logged. Reconnect failures are deduped against this so the
        // log stays quiet when the same failure repeats, but surfaces any new failure mode
        // (e.g., "TCP connect timed out" → "protocol version mismatch") on the next attempt.
        std::string last_logged_error_;

        // Async connect: `pending_connection_` is from a packaged_task (non-blocking destructor,
        // unlike std::async) running on `pending_thread_`, whose stop_token
        // establish_connections_ polls for cancellation.
        std::future<void> pending_connection_;
        std::jthread pending_thread_;

        std::optional<event_connection_lost_> triggering_event_;
    };

    // ---------------------------------------------------------------
    // State: INDEPENDENT
    // ---------------------------------------------------------------
    struct state_independent_ : public state_event_handler_base_<state_independent_>, public state_connected_ {
        explicit state_independent_(not_ready_mask reasons);

        static std::string_view name();
        std::string describe() const;
        using state_connected_::get_timeout;
        using state_connected_::send_heartbeat;

        std::optional<event_variant_> upgrade_downgrade(state_&);
        std::optional<event_variant_> handle_move_request(state_&);

        std::optional<state_variant_> handle_event(state_&, event_connection_lost_);
        std::optional<state_variant_> handle_event(state_&, event_not_ready_detected_);
        std::optional<state_variant_> handle_event(state_&, event_ready_detected_);
        using state_event_handler_base_<state_independent_>::handle_event;

        not_ready_mask reasons_;
        // False while `reasons_` is the placeholder a new connection starts with, rather than
        // something the controller reported.
        bool status_evaluated_{true};
        int recovery_attempts_{0};
        // Tracks the move-request wake-up. Each auto-recoverable bit set in `reasons_` triggers
        // its corresponding recovery call (reset_errors / turn_servo_power_on / setMotionMode)
        // exactly once; we then wait up to `wakeup_grace_cycles_remaining_` FSM cycles for the
        // controller's status to reflect the cleared bits over UDP. If a recovery call fails, or
        // the grace period elapses with any auto-recoverable bit still set, the pending moves are
        // failed and `wakeup_attempted_` is left false, so the next move request gets a fresh
        // attempt. All three fields also reset whenever `reasons_` changes (see upgrade_downgrade).
        bool wakeup_attempted_{false};
        int wakeup_grace_cycles_remaining_{0};
    };

    // ---------------------------------------------------------------
    // State: READY
    // ---------------------------------------------------------------
    struct state_ready_ : public state_event_handler_base_<state_ready_>, public state_connected_ {
        state_ready_() = default;

        static std::string_view name();
        std::string describe() const;
        using state_connected_::get_timeout;
        using state_connected_::send_heartbeat;

        std::optional<event_variant_> upgrade_downgrade(state_&);
        std::optional<event_variant_> handle_move_request(state_&);

        std::optional<state_variant_> handle_event(state_&, event_connection_lost_);
        std::optional<state_variant_> handle_event(state_&, event_not_ready_detected_);
        using state_event_handler_base_<state_ready_>::handle_event;
    };

    // ---------------------------------------------------------------
    // Move request (orthogonal to FSM state). Fields match execute_trajectory's parameters —
    // state_ready_::handle_move_request forwards them onto the controller.
    // ---------------------------------------------------------------
    struct move_request {
        uint32_t group_index{0};
        uint32_t axes_controlled{0};
        // The trajectory, whether it arrived all at once (unary) or is still arriving (streamed).
        // Shared with the goal monitor thread once the move is dispatched, and, for a streamed
        // move, with the producer that keeps extending it.
        std::shared_ptr<MoveStream> stream;
        std::vector<tolerance_t> tolerance;
        double trajectory_sampling_freq{0.0};
        std::optional<RealtimeTrajectoryLogger> logger;
        std::function<bool()> async_cancel_monitor;
        bool log_taken_points{false};
        std::unique_ptr<GoalRequestHandle> handle;
        std::promise<void> completion;

        void complete_success();
        void complete_error(std::string_view message);
    };

    // ---------------------------------------------------------------
    // Core FSM machinery (called from run_() under mutex_)
    // ---------------------------------------------------------------
    void emit_event_(event_variant_&& event);

    template <typename Event>
    void emit_event_(Event&& event);

    /// Copy the current state's not-ready mask to the controller for not_ready_reasons.
    void publish_status_();

    std::chrono::milliseconds get_timeout_() const;
    static std::string describe_state_(const state_variant_& sv);

    void upgrade_downgrade_();
    void handle_move_request_();
    void send_heartbeat_();

    void run_();

    // ---------------------------------------------------------------
    // Fields
    // ---------------------------------------------------------------
    YaskawaController* const controller_;

    mutable std::mutex mutex_;
    state_variant_ current_state_{state_disconnected_{}};
    // Mirror of "is current_state_ a state_disconnected_?" — updated under mutex_ on every
    // transition in emit_event_, but readable without locking. Lets methods that the FSM
    // itself calls (turn_servo_power_on, setMotionMode, etc. during wake-up) gate on
    // connection state without re-entering mutex_, which would deadlock since the FSM
    // worker thread holds it for the whole cycle.
    std::atomic<bool> is_disconnected_atomic_{true};
    std::thread worker_thread_;
    std::condition_variable worker_wakeup_cv_;
    // Atomic so request_shutdown() can set it without taking mutex_, which the worker holds for
    // its whole cycle. If we needed the lock to ask the worker to stop, we could not ask while it
    // was busy, which is exactly when we need to.
    std::atomic<bool> shutdown_requested_{false};
    // Set under mutex_ when something wants the next cycle to run now rather than at the next
    // timeout, currently only a newly queued move request. Cleared by the worker when it wakes.
    bool wakeup_pending_{false};

    std::list<move_request> move_requests_;
};

// ---------------------------------------------------------------
// state_event_handler_base_ catch-all: log and ignore unknown events
// ---------------------------------------------------------------
template <typename T>
template <typename Event>
std::optional<YaskawaController::state_::state_variant_> YaskawaController::state_::state_event_handler_base_<T>::handle_event(
    state_&, Event&& /*event*/) {
    VIAM_SDK_LOG(warn) << "state `" << T::name() << "` received unexpected event `" << Event::name() << "`";
    return std::nullopt;
}

}  // namespace robot
