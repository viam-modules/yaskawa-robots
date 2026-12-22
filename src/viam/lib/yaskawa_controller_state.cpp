#include "robot_socket.hpp"

#include <format>
#include <stdexcept>

using namespace robot;

// ---------------------------------------------------------------
// state_::constructor / destructor / create / shutdown
// ---------------------------------------------------------------

YaskawaController::state_::state_(private_, YaskawaController* controller) : controller_(controller) {}

YaskawaController::state_::~state_() {
    shutdown();
}

std::unique_ptr<YaskawaController::state_> YaskawaController::state_::create(YaskawaController* controller) {
    auto state = std::make_unique<state_>(private_{}, controller);
    state->worker_thread_ = std::thread{&state_::run_, state.get()};
    return state;
}

void YaskawaController::state_::request_shutdown() {
    // No lock: the worker holds mutex_ for its whole cycle, so taking it here would mean we could
    // only ask the worker to stop while it was already idle. The flag is atomic and the wait below
    // has no predicate, so the worst a missed notify costs us is one timeout.
    shutdown_requested_.store(true, std::memory_order_release);
    // TODO(RSDK-13808) try jthread and stop_token
    worker_wakeup_cv_.notify_all();
}

void YaskawaController::state_::shutdown() {
    request_shutdown();
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
}

// ---------------------------------------------------------------
// Worker thread
// ---------------------------------------------------------------

void YaskawaController::state_::run_() {
    std::unique_lock lock{mutex_};
    while (!shutdown_requested_.load(std::memory_order_acquire)) {
        try {
            upgrade_downgrade_();
            handle_move_request_();
            send_heartbeat_();
        } catch (const std::exception& ex) {
            LOGGING(warning) << "[fsm] " << controller_->host() << ": exception in worker thread: " << ex.what();
        } catch (...) {
            LOGGING(warning) << "[fsm] " << controller_->host() << ": unknown exception in worker thread";
        }
        // The predicate is what makes a notify that arrives before we get here still count. We
        // hold mutex_ for the whole cycle, so request_shutdown cannot take it to notify us safely,
        // and without the predicate its notify lands while we are still working and is lost, which
        // costs teardown a full timeout. Move requests set wakeup_pending_ under the lock for the
        // same reason.
        worker_wakeup_cv_.wait_for(
            lock, get_timeout_(), [this] { return shutdown_requested_.load(std::memory_order_acquire) || wakeup_pending_; });
        wakeup_pending_ = false;
    }
}

// ---------------------------------------------------------------
// FSM core helpers
// ---------------------------------------------------------------

void YaskawaController::state_::emit_event_(event_variant_&& event) {
    auto new_state = std::visit(
        [&](auto& current_state) -> std::optional<state_variant_> {
            const auto pre = describe_state_(current_state_);
            auto next =
                std::visit([&](auto&& ev) { return current_state.handle_event(*this, std::forward<decltype(ev)>(ev)); }, std::move(event));
            if (next) {
                LOGGING(info) << "[fsm] " << controller_->host() << ": state transition `" << pre << "` -> `" << describe_state_(*next)
                              << "`";
            }
            return next;
        },
        current_state_);

    if (new_state) {
        current_state_ = std::move(*new_state);
    }

    const bool disconnected = std::holds_alternative<state_disconnected_>(current_state_);
    is_disconnected_atomic_.store(disconnected, std::memory_order_release);

    // Published after every event, not only on transitions, since independent updates its mask in
    // place.
    publish_status_();
}

void YaskawaController::state_::publish_status_() {
    std::optional<not_ready_mask> mask;
    if (const auto* indep = std::get_if<state_independent_>(&current_state_)) {
        if (indep->status_evaluated_) {
            mask = indep->reasons_;
        }
    } else if (std::holds_alternative<state_ready_>(current_state_)) {
        mask = not_ready_mask{0};
    }
    controller_->status_mask_.store(mask, std::memory_order_release);
}

template <typename Event>
void YaskawaController::state_::emit_event_(Event&& event) {
    emit_event_(event_variant_{std::forward<Event>(event)});
}

std::chrono::milliseconds YaskawaController::state_::get_timeout_() const {
    return std::visit([](const auto& s) { return s.get_timeout(); }, current_state_);
}

std::string YaskawaController::state_::describe_state_(const state_variant_& sv) {
    return std::visit([](const auto& s) { return s.describe(); }, sv);
}

std::string YaskawaController::state_::describe_not_ready_mask_(not_ready_mask mask) {
    if (mask == 0) {
        return "none";
    }
    std::string result;
    auto append = [&](not_ready_mask r, std::string_view label) {
        if (mask & r) {
            if (!result.empty()) {
                result += ", ";
            }
            result += label;
        }
    };
    append(k_in_error, "in_error");
    append(k_servo_off, "servo_off");
    append(k_motion_blocked, "motion_blocked");
    append(k_major_alarm, "major_alarm");
    append(k_estop, "estop");
    append(k_not_remote, "not_remote");
    return result;
}

// ---------------------------------------------------------------
// Cycle dispatch (called from run_() under mutex_)
// ---------------------------------------------------------------

void YaskawaController::state_::upgrade_downgrade_() {
    auto ev = std::visit([this](auto& s) { return s.upgrade_downgrade(*this); }, current_state_);
    if (ev) {
        emit_event_(std::move(*ev));
    }
    // The first status after a connect can match the mask independent started with, which emits no
    // event but still makes that mask real.
    publish_status_();
}

void YaskawaController::state_::handle_move_request_() {
    auto ev = std::visit([this](auto& s) { return s.handle_move_request(*this); }, current_state_);
    if (ev) {
        emit_event_(std::move(*ev));
    }
}

void YaskawaController::state_::send_heartbeat_() {
    auto ev = std::visit([this](auto& s) { return s.send_heartbeat(*this); }, current_state_);
    if (ev) {
        emit_event_(std::move(*ev));
    }
}

// ---------------------------------------------------------------
// Public accessors
// ---------------------------------------------------------------

std::string YaskawaController::state_::describe() const {
    const std::lock_guard lock{mutex_};
    return describe_state_(current_state_);
}

bool YaskawaController::state_::is_any_moving() const {
    const std::lock_guard lock{mutex_};
    return std::any_of(
        move_requests_.begin(), move_requests_.end(), [](const move_request& req) { return req.handle && !req.handle->is_done(); });
}

bool YaskawaController::state_::is_disconnected() const {
    // Lock-free: the atomic mirror is updated under mutex_ in emit_event_ on every state
    // transition, but reads don't need the lock. Callers inside the FSM cycle (e.g.
    // wake-up steps) can ask "are we disconnected?" without re-entering mutex_, which the
    // worker thread holds for the whole cycle.
    return is_disconnected_atomic_.load(std::memory_order_acquire);
}

std::vector<YaskawaController::not_ready_reason> YaskawaController::state_::reasons_for_mask(uint8_t mask, robot_mode_t mode) {
    // Only the bits a person must clear: enqueue_move_request accepts a move with any of the others
    // set, and the wake-up clears them.
    std::vector<not_ready_reason> reasons;
    if (mask & k_estop) {
        reasons.push_back({.reason = "estop", .message = "an emergency stop is engaged"});
    }
    if (mask & k_not_remote) {
        // The mode comes from a newer packet than the mask, so it can already read remote (or
        // unknown) while the mask still says otherwise; those get the general message.
        std::string message = "the pendant is not in remote mode";
        if (mode == ROBOT_MODE_TEACH) {
            message = "the pendant is in teach mode";
        } else if (mode == ROBOT_MODE_PLAY) {
            message = "the pendant is in play mode";
        }
        reasons.push_back({.reason = "operator_control", .message = std::move(message)});
    }
    if (mask & k_major_alarm) {
        reasons.push_back({.reason = "fault",
                           .message = "the controller has an alarm the module could not reset "
                                      "(the module logs the active alarm codes)"});
    }
    return reasons;
}

std::future<void> YaskawaController::state_::enqueue_move_request(uint32_t group_index,
                                                                  uint32_t axes_controlled,
                                                                  std::shared_ptr<MoveStream> stream,
                                                                  std::vector<tolerance_t> tolerance,
                                                                  double trajectory_sampling_freq,
                                                                  std::optional<RealtimeTrajectoryLogger> logger,
                                                                  std::function<bool()> async_cancel_monitor,
                                                                  bool log_taken_points) {
    std::future<void> future;
    {
        const std::lock_guard lock{mutex_};
        // Accept from ready (immediate dispatch) and from independent if all set reasons are
        // auto-recoverable (state_independent_::handle_move_request will wake the arm). Reject
        // from disconnected, or from independent with human-required bits set.
        if (std::holds_alternative<state_disconnected_>(current_state_)) {
            throw std::runtime_error(std::format("cannot move: arm is in state `{}`", describe_state_(current_state_)));
        }
        if (const auto* indep = std::get_if<state_independent_>(&current_state_); indep && (indep->reasons_ & ~k_auto_recoverable_mask)) {
            throw std::runtime_error(std::format("cannot move: arm is in state `{}`", describe_state_(current_state_)));
        }
        auto& req = move_requests_.emplace_back(move_request{
            .group_index = group_index,
            .axes_controlled = axes_controlled,
            .stream = std::move(stream),
            .tolerance = std::move(tolerance),
            .trajectory_sampling_freq = trajectory_sampling_freq,
            .logger = std::move(logger),
            .async_cancel_monitor = std::move(async_cancel_monitor),
            .log_taken_points = log_taken_points,
            .handle = {},
            .completion = {},
        });
        future = req.completion.get_future();
        wakeup_pending_ = true;
    }
    worker_wakeup_cv_.notify_one();
    return future;
}

void YaskawaController::state_::abort_moves(uint32_t group_index, std::string_view reason) {
    const std::lock_guard lock{mutex_};
    for (auto& req : move_requests_) {
        if (req.group_index == group_index && req.stream) {
            req.stream->abort(reason);
        }
    }
}

// ---------------------------------------------------------------
// YaskawaController FSM delegation
// ---------------------------------------------------------------

std::string YaskawaController::describe_state() const {
    if (!fsm_) {
        return "uninitialized";
    }
    return fsm_->describe();
}

bool YaskawaController::is_any_moving() const {
    if (!fsm_) {
        return false;
    }
    return fsm_->is_any_moving();
}

bool YaskawaController::is_disconnected() const {
    // No FSM means we've never finished constructing, which is functionally equivalent to
    // "disconnected" from the caller's perspective — we can't reach the controller.
    return !fsm_ || fsm_->is_disconnected();
}

std::vector<YaskawaController::not_ready_reason> YaskawaController::not_ready_reasons() const {
    // One reason while the connection is down: nothing else about the arm is known then.
    const auto mask = status_mask_.load(std::memory_order_acquire);
    if (!mask) {
        if (controller_protocol_mismatch()) {
            return {{.reason = "disconnected",
                     .message = "controller firmware is out of date (protocol version mismatch); "
                                "flash it with the flash_firmware command"}};
        }
        return {{.reason = "disconnected", .message = "not connected to the controller; reconnecting"}};
    }
    // The mask comes from the last status packet, and the TCP heartbeat that keeps us connected says
    // nothing about whether those packets are still arriving.
    if (std::chrono::steady_clock::now() - robot_state_->last_update.load(std::memory_order_acquire) > k_status_max_age) {
        return {{.reason = "disconnected", .message = "the controller has stopped sending status updates"}};
    }
    // robot_state_ is set once at construction and updated in place by the UDP receiver, so
    // reading its mode needs no lock and does not touch fsm_.
    return state_::reasons_for_mask(*mask, robot_state_->mode.load(std::memory_order_acquire));
}

std::future<void> YaskawaController::enqueue_move_request(uint32_t group_index,
                                                          uint32_t axes_controlled,
                                                          std::vector<trajectory_point_t> samples,
                                                          std::vector<tolerance_t> tolerance,
                                                          double trajectory_sampling_freq,
                                                          std::optional<RealtimeTrajectoryLogger> logger,
                                                          std::function<bool()> async_cancel_monitor) {
    validate_group_(group_index);
    validate_sampling_freq_(group_index, trajectory_sampling_freq);
    if (!fsm_) {
        throw std::runtime_error("controller FSM not initialized");
    }
    // a unary move already has its whole trajectory, so close the stream as soon as we have seeded
    // it. the monitor has to know nothing else is coming, or it reads the end of the trajectory as
    // us failing to keep the arm fed.
    auto stream = std::make_shared<MoveStream>(std::move(samples));
    stream->close();
    return fsm_->enqueue_move_request(group_index,
                                      axes_controlled,
                                      std::move(stream),
                                      std::move(tolerance),
                                      trajectory_sampling_freq,
                                      std::move(logger),
                                      std::move(async_cancel_monitor));
}

YaskawaController::streamed_move YaskawaController::enqueue_streamed_move_request(uint32_t group_index,
                                                                                  uint32_t axes_controlled,
                                                                                  const std::vector<trajectory_point_t>& initial_samples,
                                                                                  std::vector<tolerance_t> tolerance,
                                                                                  double trajectory_sampling_freq,
                                                                                  std::optional<RealtimeTrajectoryLogger> logger,
                                                                                  std::function<bool()> async_cancel_monitor) {
    validate_group_(group_index);
    validate_sampling_freq_(group_index, trajectory_sampling_freq);
    if (!fsm_) {
        throw std::runtime_error("controller FSM not initialized");
    }
    if (initial_samples.size() < k_min_goal_points) {
        throw std::invalid_argument(std::format(
            "streamed move must be primed with at least {} trajectory points, got {}", k_min_goal_points, initial_samples.size()));
    }

    // seed the stream with the primer and leave it open, the producer still has points to send.
    // nobody has the whole trajectory up front, so the goal monitor records the planned trajectory
    // as it takes points off the stream.
    auto stream = std::make_shared<MoveStream>(initial_samples);
    auto completion = fsm_->enqueue_move_request(group_index,
                                                 axes_controlled,
                                                 stream,
                                                 std::move(tolerance),
                                                 trajectory_sampling_freq,
                                                 std::move(logger),
                                                 std::move(async_cancel_monitor),
                                                 /*log_taken_points=*/true);
    return {std::move(stream), std::move(completion)};
}

void YaskawaController::abort_moves(uint32_t group_index, std::string_view reason) {
    if (!fsm_) {
        return;
    }
    fsm_->abort_moves(group_index, reason);
}

// ---------------------------------------------------------------
// move_request
// ---------------------------------------------------------------

// both of these finish the stream. it is already finished if the goal monitor ran, but we can also
// fail a request before we ever send it, for example if the fsm lost the connection or went not
// ready. a streamed producer needs to hear about that from extend and close returning false,
// instead of feeding a move that is never going to run.
void YaskawaController::state_::move_request::complete_success() {
    if (stream) {
        stream->finish();
    }
    completion.set_value();
}

void YaskawaController::state_::move_request::complete_error(std::string_view message) {
    if (stream) {
        stream->finish();
    }
    completion.set_exception(std::make_exception_ptr(std::runtime_error(std::string(message))));
}
