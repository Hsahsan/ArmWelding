#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

// Deterministic controller core, independent of SOEM and wall-clock sleeps.
// Only START_TARGETS can leave disabled STANDBY and enable torque / BK.
struct DriveFeedback {
    int32_t position = 0;
    uint16_t status = 0;
    uint16_t error = 0;
    bool enabled() const { return (status & 0x006f) == 0x0027; }
    // Lichuan LC10E Er.730 (encoder battery low warning): Bit 7 Warning=1, Bit 3 Fault=0, 0x603F=0x7305.
    // Drive remains operational (Ready/Enabled); real faults (Bit 3=1 or any other error code) still block motion.
    bool battery_warning_only() const {
        return !(status & 0x0008) && (status & 0x0080) && error == 0x7305;
    }
    bool fault() const { return (status & 8) || (error && !battery_warning_only()); }
};
struct StartRequest {
    uint32_t id = 0;
    int rpm = 0;
    std::vector<int32_t> targets;
};
struct PathRequest {
    uint32_t id = 0;
    int rpm = 0;
    std::vector<std::vector<int32_t>> waypoints;
};
constexpr int max_motor_rpm = 500;
constexpr int max_path_waypoints = 400;

inline bool parse_start_request(const std::string &line, int axes, StartRequest &request) {
    std::istringstream input(line);
    std::string verb, extra;
    int count = 0;
    int64_t id = 0, value = 0;
    StartRequest parsed;
    if (!(input >> verb >> id >> parsed.rpm >> count) || verb != "START_TARGETS"
        || id <= 0 || id > UINT32_MAX || count != axes || count < 1 || count > 6
        || parsed.rpm < 1 || parsed.rpm > max_motor_rpm) return false;
    parsed.id = uint32_t(id);
    for (int i = 0; i < count; ++i) {
        if (!(input >> value) || value < INT32_MIN || value > INT32_MAX) return false;
        parsed.targets.push_back(int32_t(value));
    }
    if (input >> extra) return false;
    request = parsed;
    return true;
}

inline bool parse_blend_request(const std::string &line, int axes, int &rpm_out, std::vector<int32_t> &targets_out) {
    std::istringstream input(line);
    std::string verb, extra;
    int rpm_val = 0, count = 0;
    int64_t value = 0;
    std::vector<int32_t> parsed;
    if (!(input >> verb >> rpm_val >> count) || verb != "BLEND_TARGETS"
        || count != axes || count < 1 || count > 6
        || rpm_val < 1 || rpm_val > max_motor_rpm) return false;
    for (int i = 0; i < count; ++i) {
        if (!(input >> value) || value < INT32_MIN || value > INT32_MAX) return false;
        parsed.push_back(int32_t(value));
    }
    if (input >> extra) return false;
    rpm_out = rpm_val;
    targets_out = std::move(parsed);
    return true;
}

inline bool parse_path_request(const std::string &line, int axes, PathRequest &request) {
    std::istringstream input(line);
    std::string verb, extra;
    int count = 0, wp_count = 0;
    int64_t id = 0, value = 0;
    PathRequest parsed;
    if (!(input >> verb >> id >> parsed.rpm >> count >> wp_count) || verb != "START_PATH"
        || id <= 0 || id > UINT32_MAX || count != axes || count < 1 || count > 6
        || parsed.rpm < 1 || parsed.rpm > max_motor_rpm
        || wp_count < 1 || wp_count > max_path_waypoints) return false;
    parsed.id = uint32_t(id);
    parsed.waypoints.reserve(size_t(wp_count));
    for (int w = 0; w < wp_count; ++w) {
        std::vector<int32_t> wp;
        wp.reserve(size_t(count));
        for (int i = 0; i < count; ++i) {
            if (!(input >> value) || value < INT32_MIN || value > INT32_MAX) return false;
            wp.push_back(int32_t(value));
        }
        parsed.waypoints.push_back(std::move(wp));
    }
    if (input >> extra) return false;
    request = std::move(parsed);
    return true;
}

class StartController {
public:
    enum class State { Standby, Enabling, BrakeWait, Active, FreeDrive, Stopping, BrakeEngage, Fault, Resetting };
    enum class Phase { Idle, ClearAck, BlendClearAck, NewSetpoint, Moving, Halting, Holding,
                       CspSettle, CspRun, CspFinish };
    struct Output {
        uint16_t control = 0;
        int32_t target = 0;
        Phase phase = Phase::Idle;
        int64_t since = 0;
        int64_t progress_anchor = 0;
        int64_t progress_since = 0;
        int64_t completion_budget = 0;
        int64_t near_since = -1;
        int8_t mode = 1;
        double speed_ratio = 1.0;
    };
    std::vector<Output> outputs;
    State state = State::Standby;
    uint32_t request_id = 0;
    int rpm = 25;
    bool free_drive_requested = false;
    bool rearm_from_active = false;
    std::string reason;

    StartController(int count, int release_ms, int engage_ms)
        : outputs(count), release_ns(int64_t(release_ms) * 1000000),
          engage_ns(int64_t(engage_ms + 100) * 1000000) {}

    const char *state_name() const {
        switch (state) {
        case State::Standby: return "STANDBY";
        case State::Enabling: return "ENABLING";
        case State::BrakeWait: return "BRAKE_WAIT";
        case State::Active: return "ACTIVE";
        case State::FreeDrive: return "FREE_DRIVE";
        case State::Stopping: return "STOPPING";
        case State::BrakeEngage: return "BRAKE_ENGAGE";
        case State::Resetting: return "RESETTING";
        default: return "FAULT";
        }
    }
    bool busy() const {
        if (state != State::Standby && state != State::Active && state != State::FreeDrive && state != State::Fault) return true;
        return std::any_of(outputs.begin(), outputs.end(), [](const Output &o) {
            return o.phase != Phase::Idle && o.phase != Phase::Holding;
        });
    }
    bool settled_disabled() const { return state == State::Standby || state == State::Fault; }
    bool pending() const { return !pending_targets.empty() || !pending_path.empty(); }

    bool validate_start(const StartRequest &request, const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        reason.clear();
        if (request.id <= request_id) return reject("stale_request");
        if ((state != State::Standby && state != State::Active && state != State::FreeDrive) || busy()) return reject("controller_busy_or_faulted");
        if (!wkc_ok || feedback.size() != outputs.size()) return reject("feedback_invalid");
        if (request.targets.size() != outputs.size() || request.rpm < 1 || request.rpm > max_motor_rpm) return reject("invalid_target_or_speed");
        for (const auto &f : feedback) {
            if (f.fault()) return reject("drive_fault");
            const auto status = f.status & 0x006f;
            if (status != 0x0040 && status != 0x0021 && status != 0x0023 && status != 0x0027)
                return reject("drive_not_ready");
        }
        return true;
    }

    bool validate_path(const PathRequest &request, const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        reason.clear();
        if (request.id <= request_id) return reject("stale_request");
        if ((state != State::Standby && state != State::Active && state != State::FreeDrive) || busy()) return reject("controller_busy_or_faulted");
        if (!wkc_ok || feedback.size() != outputs.size()) return reject("feedback_invalid");
        if (request.waypoints.empty() || int(request.waypoints.size()) > max_path_waypoints
            || request.rpm < 1 || request.rpm > max_motor_rpm) return reject("invalid_target_or_speed");
        for (const auto &wp : request.waypoints) {
            if (wp.size() != outputs.size()) return reject("invalid_target_or_speed");
        }
        for (const auto &f : feedback) {
            if (f.fault()) return reject("drive_fault");
            const auto status = f.status & 0x006f;
            if (status != 0x0040 && status != 0x0021 && status != 0x0023 && status != 0x0027)
                return reject("drive_not_ready");
        }
        return true;
    }

    bool validate_free_drive(const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        reason.clear();
        if ((state != State::Standby && state != State::Active && state != State::FreeDrive) || busy())
            return reject("controller_busy_or_faulted");
        if (!wkc_ok || feedback.size() != outputs.size()) return reject("feedback_invalid");
        for (const auto &f : feedback) {
            if (f.fault()) return reject("drive_fault");
            const auto status = f.status & 0x006f;
            if (status != 0x0040 && status != 0x0021 && status != 0x0023 && status != 0x0027)
                return reject("drive_not_ready");
        }
        return true;
    }

    bool start(const StartRequest &request, int64_t now, const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        if (!validate_start(request, feedback, wkc_ok)) return false;
        request_id = request.id;
        rpm = request.rpm;
        pending_targets = request.targets;
        pending_path.clear();
        clear_csp_buffers();
        free_drive_requested = false;
        failed = false;
        // Retain Halt when restarting an enabled drive: clearing it before the
        // replacement setpoint is accepted can resume the previous PP target.
        hold(feedback, 0x010f);
        const bool enabled = std::all_of(feedback.begin(), feedback.end(), [](const DriveFeedback &f) { return f.enabled(); });
        rearm_from_active = (state == State::Active) && enabled;
        state = enabled ? State::BrakeWait : State::Enabling;
        enable_step = 0;
        since = now;
        brake_wait_started = now;
        saw_unreleased_brake = false;
        return true;
    }

    bool start_path(const PathRequest &request, int64_t now, const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        if (!validate_path(request, feedback, wkc_ok)) return false;
        request_id = request.id;
        rpm = request.rpm;
        pending_targets.clear();
        pending_path = request.waypoints;
        clear_csp_buffers();
        free_drive_requested = false;
        failed = false;
        hold(feedback, 0x010f);
        const bool enabled = std::all_of(feedback.begin(), feedback.end(), [](const DriveFeedback &f) { return f.enabled(); });
        rearm_from_active = (state == State::Active) && enabled;
        state = enabled ? State::BrakeWait : State::Enabling;
        enable_step = 0;
        since = now;
        brake_wait_started = now;
        saw_unreleased_brake = false;
        return true;
    }

    bool set_free_drive(bool enable, int64_t now, const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        reason.clear();
        if (!enable) {
            if (state == State::FreeDrive) {
                free_drive_requested = false;
                state = State::Active;
                for (size_t i = 0; i < outputs.size(); ++i)
                    outputs[i] = {0x010f, feedback[i].position, Phase::Holding, 0, 0, 0, 0, -1, 1};
                return true;
            }
            if (free_drive_requested && (state == State::Enabling || state == State::BrakeWait)) {
                stop(now, feedback, false);
                return true;
            }
            return state == State::Standby || state == State::Active;
        }
        if (!validate_free_drive(feedback, wkc_ok)) return false;
        if (state == State::FreeDrive) return true;
        pending_targets.clear();
        pending_path.clear();
        clear_csp_buffers();
        free_drive_requested = true;
        rearm_from_active = false;
        failed = false;
        hold(feedback, 0x010f);
        const bool enabled = std::all_of(feedback.begin(), feedback.end(), [](const DriveFeedback &f) { return f.enabled(); });
        state = enabled ? State::BrakeWait : State::Enabling;
        enable_step = 0;
        since = now;
        brake_wait_started = now;
        saw_unreleased_brake = false;
        return true;
    }

    void stop(int64_t now, const std::vector<DriveFeedback> &feedback, bool shutdown = false) {
        pending_targets.clear();
        pending_path.clear();
        clear_csp_buffers();
        free_drive_requested = false;
        if (shutdown || state == State::Enabling || state == State::BrakeWait || state == State::Resetting || state == State::FreeDrive) {
            disable(now, feedback, false, "cancelled");
        } else if (state == State::Active) {
            for (size_t i = 0; i < outputs.size(); ++i) {
                const int32_t stop_pos = (outputs[i].mode == 8 && i < feedback.size())
                    ? feedback[i].position : outputs[i].target;
                outputs[i] = {0x010f, stop_pos, Phase::Halting, now, 0, 0, 0, -1, 1, 1.0};
            }
        }
    }
    bool step(int axis, int64_t delta, int speed, int64_t now, const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        if (state != State::Active || !wkc_ok || speed < 1 || speed > max_motor_rpm || axis < 0 || axis >= int(outputs.size())
            || delta < INT32_MIN || delta > INT32_MAX)
            return reject("step_requires_started_servo");
        if (feedback[axis].fault() || !feedback[axis].enabled()) return reject("drive_not_enabled");
        const int64_t target = int64_t(feedback[axis].position) + delta;
        if (target < INT32_MIN || target > INT32_MAX) return reject("target_overflow");
        rpm = speed;
        arm(outputs[axis], int32_t(target), now);
        return true;
    }

    // Smooth on-the-fly waypoint blending while ACTIVE (Change Set Immediately, no Halt, no BrakeWait).
    bool blend_targets(const std::vector<int32_t> &targets, int speed, int64_t now,
                       const std::vector<DriveFeedback> &feedback, bool wkc_ok) {
        reason.clear();
        if (state != State::Active || !wkc_ok || speed < 1 || speed > max_motor_rpm
            || targets.size() != outputs.size() || feedback.size() != outputs.size())
            return reject("blend_requires_active_servo");
        for (size_t i = 0; i < outputs.size(); ++i) {
            if (feedback[i].fault() || !feedback[i].enabled()) return reject("drive_not_enabled");
            if (outputs[i].phase == Phase::Halting || outputs[i].phase == Phase::Holding)
                return reject("blend_blocked_by_halt");
        }
        rpm = speed;
        const auto ratios = compute_speed_ratios(targets, feedback);
        for (size_t i = 0; i < outputs.size(); ++i) {
            if (feedback[i].status & 0x1000) {
                outputs[i] = {0x002f, targets[i], Phase::BlendClearAck, now, 0, 0, 0, -1, 1, ratios[i]};
            } else {
                outputs[i] = {0x003f, targets[i], Phase::NewSetpoint, now, 0, 0, 0, -1, 1, ratios[i]};
            }
        }
        return true;
    }
    bool reset(int64_t now, const std::vector<DriveFeedback> &feedback) {
        if (!settled_disabled()) return reject("stop_and_disconnect_before_reset");
        pending_targets.clear();
        pending_path.clear();
        csp_pending_waypoints.clear();
        csp_points.clear();
        csp_cum_len.clear();
        hold(feedback, 0x0080);
        state = State::Resetting;
        since = now;
        return true;
    }

    void fail_brake_release(int64_t now, const std::vector<DriveFeedback> &feedback) {
        if (state == State::BrakeWait || state == State::Enabling) {
            disable(now, feedback, true, "brake_release_failed");
        }
    }

    void tick(int64_t now, const std::vector<DriveFeedback> &feedback, bool wkc_ok,
              bool brake_released = true, bool brake_locked = true) {
        if (feedback.size() != outputs.size()) return;
        const bool fault = std::any_of(feedback.begin(), feedback.end(), [](const DriveFeedback &f) { return f.fault(); });
        if (state != State::Stopping && state != State::BrakeEngage && state != State::Fault && state != State::Resetting) {
            if (!wkc_ok || fault) disable(now, feedback, true, fault ? "drive_fault" : "wkc_mismatch");
        }
        if (state == State::Standby || state == State::Fault) { hold(feedback, 0); return; }
        if (state == State::Stopping) {
            hold(feedback, 0x010f);
            for (size_t i = 0; i < outputs.size(); ++i)
                if (!feedback[i].enabled() || feedback[i].fault()) outputs[i].control = 0;
            if (now - since >= 350000000LL) {
                state = State::BrakeEngage;
                since = now;
                brake_engage_started = now;
                if (brake_locked) hold(feedback, 0);
            }
            return;
        }
        if (state == State::BrakeEngage) {
            if (!brake_locked && now - brake_engage_started < 2000000000LL) {
                hold(feedback, 0x010f);
                for (size_t i = 0; i < outputs.size(); ++i)
                    if (!feedback[i].enabled() || feedback[i].fault()) outputs[i].control = 0;
                since = now;
                return;
            }
            hold(feedback, 0);
            if (now - since >= engage_ns) state = failed ? State::Fault : State::Standby;
            return;
        }
        if (state == State::Resetting) {
            hold(feedback, now - since < 200000000LL ? 0x0080 : 0);
            if (now - since >= 300000000LL && !fault) state = State::Standby;
            else if (now - since >= 1000000000LL) { state = State::Fault; reason = "fault_reset_failed"; }
            return;
        }
        if (state == State::Enabling) {
            static constexpr uint16_t commands[] = {0x0106, 0x0107, 0x010f};
            static constexpr uint16_t statuses[] = {0x0021, 0x0023, 0x0027};
            hold(feedback, commands[enable_step]);
            const bool reached = std::all_of(feedback.begin(), feedback.end(), [&](const DriveFeedback &f) {
                return (f.status & 0x006f) == statuses[enable_step];
            });
            if (reached) {
                since = now;
                if (++enable_step == 3) {
                    state = State::BrakeWait;
                    brake_wait_started = now;
                    saw_unreleased_brake = false;
                }
            } else if (now - since >= 3000000000LL) disable(now, feedback, true, "enable_timeout");
            return;
        }
        if (state == State::BrakeWait) {
            if (!std::all_of(feedback.begin(), feedback.end(), [](const DriveFeedback &f) { return f.enabled(); })) {
                disable(now, feedback, true, "enable_lost"); return;
            }
            hold(feedback, 0x010f);
            if (!brake_released) {
                saw_unreleased_brake = true;
                since = now;
                if (now - brake_wait_started >= 3000000000LL) {
                    disable(now, feedback, true, "brake_release_timeout");
                }
                return;
            }
            if (saw_unreleased_brake) {
                saw_unreleased_brake = false;
                since = now;
            }
            if (now - since >= release_ns) {
                if (free_drive_requested) {
                    free_drive_requested = false;
                    state = State::FreeDrive;
                    for (size_t i = 0; i < outputs.size(); ++i)
                        outputs[i] = {0x000f, feedback[i].position, Phase::Idle, 0, 0, 0, 0, -1, 4};
                    return;
                }
                if (!pending_path.empty()) {
                    csp_pending_waypoints = std::move(pending_path);
                    pending_path.clear();
                    csp_points.clear();
                    csp_settle_started = now;
                    for (size_t i = 0; i < outputs.size(); ++i) {
                        outputs[i] = {0x000f, feedback[i].position, Phase::CspSettle, now, 0, 0, 0, -1, 8, 1.0};
                    }
                    state = State::Active;
                    return;
                }
                // Targets cannot survive STOP/fault/timeout; only a live request reaches here.
                if (pending_targets.size() != outputs.size()) { disable(now, feedback, true, "target_cancelled"); return; }
                const auto ratios = compute_speed_ratios(pending_targets, feedback);
                for (size_t i = 0; i < outputs.size(); ++i) {
                    arm(outputs[i], pending_targets[i], now);
                    outputs[i].speed_ratio = ratios[i];
                }
                pending_targets.clear();
                state = State::Active;
            }
            return;
        }
        if (state == State::FreeDrive) {
            for (size_t i = 0; i < outputs.size(); ++i) {
                if (!feedback[i].enabled()) { disable(now, feedback, true, "enable_lost"); return; }
                outputs[i] = {0x000f, feedback[i].position, Phase::Idle, 0, 0, 0, 0, -1, 4};
            }
            return;
        }
        if (state == State::Active) {
            if (!outputs.empty() && (outputs[0].phase == Phase::CspSettle
                                     || outputs[0].phase == Phase::CspRun
                                     || outputs[0].phase == Phase::CspFinish)) {
                tick_csp(now, feedback);
                return;
            }
            for (size_t i = 0; i < outputs.size(); ++i) {
                auto &o = outputs[i]; const auto &f = feedback[i];
                if (!f.enabled()) { disable(now, feedback, true, "enable_lost"); return; }
                switch (o.phase) {
                case Phase::Idle: o.control = 0x000f; o.target = f.position; break;
                case Phase::ClearAck:
                    o.control = 0x010f;
                    if (!(f.status & 0x1000)) { o.control = 0x003f; o.phase = Phase::NewSetpoint; o.since = now; }
                    else if (now - o.since >= 500000000LL) { disable(now, feedback, true, "clear_ack_timeout"); return; }
                    break;
                case Phase::BlendClearAck:
                    o.control = 0x002f;
                    if (!(f.status & 0x1000)) { o.control = 0x003f; o.phase = Phase::NewSetpoint; o.since = now; }
                    else if (now - o.since >= 500000000LL) { disable(now, feedback, true, "clear_ack_timeout"); return; }
                    break;
                case Phase::NewSetpoint:
                    o.control = 0x003f;
                    if (f.status & 0x1000) begin_moving(o, f, now);
                    else if (now - o.since >= 1000000000LL) { disable(now, feedback, true, "setpoint_ack_timeout"); return; }
                    break;
                case Phase::Moving:
                    o.control = 0x002f;
                    if ((f.status & 0x0400) && distance_to(o, f) < 256) {
                        o = {0x000f, o.target, Phase::Idle, 0};
                    } else {
                        const int64_t distance = distance_to(o, f);
                        if (now - o.since >= o.completion_budget) {
                            disable(now, feedback, true, "motion_timeout"); return;
                        }
                        // Only cumulative motion toward the target counts;
                        // encoder noise and movement away cannot extend this.
                        if (o.progress_anchor - distance >= minimum_progress) {
                            o.progress_anchor = distance;
                            o.progress_since = now;
                        }
                        // Once inside the final 32 command units, target-reached
                        // must arrive within 3s, even if noise crosses the edge.
                        if (distance < minimum_progress && o.near_since < 0) o.near_since = now;
                        if ((o.near_since >= 0 && now - o.near_since >= progress_window_ns)
                            || (o.near_since < 0 && now - o.progress_since >= progress_window_ns)) {
                            disable(now, feedback, true, "motion_no_progress"); return;
                        }
                    }
                    break;
                case Phase::Halting:
                    o.control = 0x010f;
                    if (now - o.since >= 350000000LL) o = {0x010f, f.position, Phase::Holding, 0};
                    break;
                case Phase::Holding:
                    o.control = 0x010f;
                    o.target = f.position;
                    break;
                case Phase::CspSettle:
                case Phase::CspRun:
                case Phase::CspFinish:
                    break;
                }
            }
        }
    }
private:
    static constexpr int64_t minimum_progress = 32;
    static constexpr int64_t progress_window_ns = 3000000000LL;
    static constexpr int64_t csp_settle_ns = 20000000LL;   // 20 ms (5× 4 ms cycles) mode 1->8 settle with 0 step
    static constexpr int64_t csp_finish_min_ns = 60000000LL; // 60 ms filter settle at final waypoint
    static constexpr int64_t csp_finish_max_ns = 1000000000LL; // 1.0 s max settle headroom for P05.04/06 filter at 500 RPM
    int64_t release_ns, engage_ns, since = 0;
    int64_t brake_wait_started = 0, brake_engage_started = 0;
    bool saw_unreleased_brake = false;
    int enable_step = 0;
    bool failed = false;
    std::vector<int32_t> pending_targets;
    std::vector<std::vector<int32_t>> pending_path;
    std::vector<std::vector<int32_t>> csp_pending_waypoints;
    std::vector<std::vector<int32_t>> csp_points;
    std::vector<double> csp_cum_len;
    int64_t csp_settle_started = 0;
    int64_t csp_start_ns = 0;
    int64_t csp_finish_started = 0;
    double csp_total_len = 0.0;
    double csp_vp = 0.0;
    double csp_ta = 0.0;
    double csp_da = 0.0;
    double csp_tc = 0.0;
    double csp_total_s = 0.0;
    int64_t csp_max_tick_step = 4000;

    void begin_csp_run(int64_t now, const std::vector<DriveFeedback> &feedback) {
        const size_t n = outputs.size();
        csp_points.clear();
        csp_cum_len.clear();
        std::vector<int32_t> start_pt(n);
        for (size_t i = 0; i < n; ++i) start_pt[i] = feedback[i].position;
        csp_points.push_back(start_pt);
        csp_cum_len.push_back(0.0);
        for (const auto &wp : csp_pending_waypoints) {
            if (wp.size() != n) continue;
            int64_t seg_max = 0;
            double sum_sq = 0.0;
            for (size_t i = 0; i < n; ++i) {
                const int64_t diff = int64_t(wp[i]) - int64_t(csp_points.back()[i]);
                seg_max = std::max<int64_t>(seg_max, std::llabs(diff));
                sum_sq += double(diff) * double(diff);
            }
            if (seg_max > 0) {
                csp_points.push_back(wp);
                // Smooth C^inf L2 pulse arc-length (>= seg_max so no motor exceeds rpm, zero handoff kinks).
                csp_cum_len.push_back(csp_cum_len.back() + std::sqrt(sum_sq));
            }
        }
        csp_pending_waypoints.clear();
        csp_total_len = csp_cum_len.back();
        if (csp_points.size() < 2 || csp_total_len <= 1.0) {
            csp_finish_started = now;
            for (size_t i = 0; i < n; ++i)
                outputs[i] = {0x000f, csp_points.back()[i], Phase::CspFinish, now, 0, 0, 0, -1, 8, 1.0};
            return;
        }
        const double v_max = std::max(2184.0, double(rpm) * 131072.0 / 60.0);
        const double a_eff = std::min(350000.0, v_max / 0.25);
        if (csp_total_len >= v_max * (v_max / a_eff)) {
            csp_vp = v_max;
            csp_ta = csp_vp / a_eff;
            csp_da = 0.5 * csp_vp * csp_ta;
            csp_tc = (csp_total_len - 2.0 * csp_da) / csp_vp;
            csp_total_s = 2.0 * csp_ta + csp_tc;
        } else {
            csp_ta = std::max(0.12, std::sqrt(csp_total_len / a_eff));
            csp_vp = csp_total_len / csp_ta;
            csp_da = 0.5 * csp_total_len;
            csp_tc = 0.0;
            csp_total_s = 2.0 * csp_ta;
        }
        // Per-tick clamp: 3× nominal 4ms step at peak speed (guards against clock jumps without limiting S-curve).
        csp_max_tick_step = std::max<int64_t>(4000, int64_t(csp_vp * 0.012) + 500);
        csp_start_ns = now;
        for (size_t i = 0; i < n; ++i)
            outputs[i] = {0x000f, start_pt[i], Phase::CspRun, now, 0, 0, 0, -1, 8, 1.0};
    }

    double eval_csp_distance(double t) const {
        constexpr double pi = 3.14159265358979323846;
        if (t <= 0.0) return 0.0;
        if (t >= csp_total_s) return csp_total_len;
        if (t <= csp_ta) {
            const double u = t / csp_ta;
            return 0.5 * csp_vp * csp_ta * (u - std::sin(pi * u) / pi);
        }
        if (t < csp_ta + csp_tc) {
            return csp_da + csp_vp * (t - csp_ta);
        }
        const double w = std::max(0.0, (csp_total_s - t) / csp_ta);
        return csp_total_len - 0.5 * csp_vp * csp_ta * (w - std::sin(pi * w) / pi);
    }

    void tick_csp(int64_t now, const std::vector<DriveFeedback> &feedback) {
        const size_t n = outputs.size();
        for (size_t i = 0; i < n; ++i) {
            if (!feedback[i].enabled()) { disable(now, feedback, true, "enable_lost"); return; }
        }
        const Phase ph = outputs[0].phase;
        if (ph == Phase::CspSettle) {
            for (size_t i = 0; i < n; ++i) {
                outputs[i].mode = 8;
                outputs[i].control = 0x000f;
                outputs[i].target = feedback[i].position;
            }
            if (now - csp_settle_started >= csp_settle_ns) {
                begin_csp_run(now, feedback);
            }
            return;
        }
        if (ph == Phase::CspRun) {
            const double elapsed_s = std::max(0.0, double(now - csp_start_ns) * 1e-9);
            const double s = eval_csp_distance(elapsed_s);
            auto it = std::upper_bound(csp_cum_len.begin() + 1, csp_cum_len.end(), s);
            size_t seg = (it == csp_cum_len.end()) ? (csp_cum_len.size() - 1) : size_t(it - csp_cum_len.begin());
            const double seg_len = csp_cum_len[seg] - csp_cum_len[seg - 1];
            const double alpha = seg_len > 0.0 ? std::clamp((s - csp_cum_len[seg - 1]) / seg_len, 0.0, 1.0) : 1.0;
            for (size_t i = 0; i < n; ++i) {
                const double p0 = double(csp_points[seg - 1][i]);
                const double p1 = double(csp_points[seg][i]);
                int64_t desired = std::llround(p0 + alpha * (p1 - p0));
                const int64_t prev = int64_t(outputs[i].target);
                const int64_t delta = std::clamp(desired - prev, -csp_max_tick_step, csp_max_tick_step);
                const int64_t clamped = std::clamp<int64_t>(prev + delta, INT32_MIN, INT32_MAX);
                outputs[i].mode = 8;
                outputs[i].control = 0x000f;
                outputs[i].target = int32_t(clamped);
            }
            if (elapsed_s >= csp_total_s) {
                bool at_cmd_end = true;
                for (size_t i = 0; i < n; ++i) {
                    if (outputs[i].target != csp_points.back()[i]) { at_cmd_end = false; break; }
                }
                if (at_cmd_end) {
                    csp_finish_started = now;
                    for (size_t i = 0; i < n; ++i) {
                        outputs[i].phase = Phase::CspFinish;
                        outputs[i].target = csp_points.back()[i];
                    }
                }
            }
            return;
        }
        // Phase::CspFinish: hold final exact waypoint in CSP while drive S-curve filter settles, then return to PP Idle.
        const auto &final_pt = csp_points.back();
        bool all_settled = true;
        for (size_t i = 0; i < n; ++i) {
            outputs[i].mode = 8;
            outputs[i].control = 0x000f;
            outputs[i].target = final_pt[i];
            if (std::llabs(int64_t(feedback[i].position) - int64_t(final_pt[i])) > 500) all_settled = false;
        }
        const int64_t wait_ns = now - csp_finish_started;
        if ((all_settled && wait_ns >= csp_finish_min_ns) || wait_ns >= csp_finish_max_ns) {
            bool within_tol = true;
            for (size_t i = 0; i < n; ++i) {
                if (std::llabs(int64_t(feedback[i].position) - int64_t(final_pt[i])) > 8000) within_tol = false;
            }
            if (!within_tol) {
                disable(now, feedback, true, "motion_no_progress");
                return;
            }
            csp_points.clear();
            csp_cum_len.clear();
            for (size_t i = 0; i < n; ++i) {
                outputs[i] = {0x000f, feedback[i].position, Phase::Idle, 0, 0, 0, 0, -1, 1, 1.0};
            }
        }
    }
    bool reject(const char *message) { reason = message; return false; }
    void clear_csp_buffers() {
        csp_pending_waypoints.clear();
        csp_points.clear();
        csp_cum_len.clear();
    }
    void hold(const std::vector<DriveFeedback> &feedback, uint16_t cw) {
        for (size_t i = 0; i < outputs.size(); ++i) outputs[i] = {cw, feedback[i].position, Phase::Idle, 0};
    }
    static void arm(Output &o, int32_t target, int64_t now) { o = {0x010f, target, Phase::ClearAck, now}; }
    static std::vector<double> compute_speed_ratios(const std::vector<int32_t> &targets,
                                                    const std::vector<DriveFeedback> &feedback) {
        std::vector<double> ratios(targets.size(), 1.0);
        int64_t max_dist = 0;
        for (size_t i = 0; i < targets.size() && i < feedback.size(); ++i) {
            max_dist = std::max<int64_t>(max_dist, int64_t(std::llabs(int64_t(targets[i]) - int64_t(feedback[i].position))));
        }
        if (max_dist <= 0) return ratios;
        for (size_t i = 0; i < targets.size() && i < feedback.size(); ++i) {
            const int64_t dist = std::llabs(int64_t(targets[i]) - int64_t(feedback[i].position));
            ratios[i] = dist > 0 ? std::clamp(double(dist) / double(max_dist), 0.02, 1.0) : 1.0;
        }
        return ratios;
    }
    static int64_t distance_to(const Output &o, const DriveFeedback &f) {
        return std::llabs(int64_t(f.position) - o.target);
    }
    static void begin_moving(Output &o, const DriveFeedback &f, int64_t now) {
        o.control = 0x002f;
        o.phase = Phase::Moving;
        o.since = o.progress_since = now;
        o.progress_anchor = distance_to(o, f);
        // Use a conservative floor of the minimum valid 1 motor RPM, so an
        // operator slowdown cannot invalidate the fixed completion deadline.
        // Full signed-32 position spans fit this multiply in signed 64 bits.
        constexpr int64_t minimum_speed = 131072 / 60;
        const int64_t travel_ns = (o.progress_anchor * 1000000000LL + minimum_speed - 1) / minimum_speed;
        o.completion_budget = 2 * travel_ns + 10000000000LL;
        o.near_since = o.progress_anchor < minimum_progress ? now : -1;
    }
    void disable(int64_t now, const std::vector<DriveFeedback> &feedback, bool fault, const char *message) {
        pending_targets.clear();
        pending_path.clear();
        csp_pending_waypoints.clear();
        csp_points.clear();
        csp_cum_len.clear();
        free_drive_requested = false;
        rearm_from_active = false;
        if (state == State::Stopping || state == State::BrakeEngage) { failed = failed || fault; return; }
        failed = fault; reason = message; since = now; state = State::Stopping;
        hold(feedback, 0x010f);
        for (size_t i = 0; i < outputs.size(); ++i)
            if (!feedback[i].enabled() || feedback[i].fault()) outputs[i].control = 0;
    }
};
