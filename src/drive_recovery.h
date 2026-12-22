#pragma once
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

// LC-E manual 9.1.2 / 4.x: Er.730 / Er.731 / Er.980 encoder battery fault reports 0x7305 in 0x603F.
constexpr uint16_t lc_e_encoder_battery_error = 0x7305;

// Trigger P0D.01 (0x200D:02) = 1 -> 0 alarm reset pulse via SDO.
template<class Write, class PauseMs>
bool reset_drive_alarm(Write write, PauseMs pause_ms)
{
    if (!write(0x200D, 0x02, uint16_t(1))) return false;
    pause_ms(100);
    if (!write(0x200D, 0x02, uint16_t(0))) return false;
    pause_ms(100);
    return true;
}

// Reset Er.731 / multi-turn absolute encoder fault:
// P0D.20 (0x200D:15) = 2 -> 0 (reset fault + multi-turn data), followed by P0D.01 = 1 -> 0.
template<class Write, class PauseMs>
bool reset_encoder_battery_fault(Write write, PauseMs pause_ms)
{
    if (!write(0x200D, 0x15, uint16_t(2))) return false;
    pause_ms(150);
    if (!write(0x200D, 0x15, uint16_t(0))) return false;
    pause_ms(50);
    return reset_drive_alarm(write, pause_ms);
}

// Save ONLY DO2 brake function (P04.04 = 9 / BK) and polarity (P04.05 = 1) into drive EEPROM.
// Uses P0C.13 (0x200C:0E) = 1 -> write -> 0 and verifies global override gates remain 0.
// Intentionally NEVER touches P02.01 (0x2002:02) or DO1 weld settings.
template<class Read, class Write, class PauseMs>
bool save_brake_config_eeprom(Read read, Write write, PauseMs pause_ms)
{
    uint16_t source = 0, forced = 0;
    if (!read(0x2004, 0x17, source) || !read(0x200D, 0x12, forced)
        || source != 0 || forced != 0) {
        return false;
    }
    if (!write(0x200C, 0x0E, uint16_t(1))) return false;
    pause_ms(20);

    bool ok = true;
    uint16_t logic = 0, function = 0, eeprom_save = 0;
    if (!write(0x2004, 0x06, uint16_t(1))) {
        ok = false;
    } else {
        pause_ms(50);
        if (!read(0x2004, 0x06, logic) || logic != 1) ok = false;
    }
    if (ok) {
        if (!write(0x2004, 0x05, uint16_t(9))) {
            ok = false;
        } else {
            pause_ms(100);
            if (!read(0x2004, 0x05, function) || function != 9) ok = false;
        }
    }

    const bool restore_write_ok = write(0x200C, 0x0E, uint16_t(0));
    pause_ms(50);
    const bool restore_read_ok = read(0x200C, 0x0E, eeprom_save) && eeprom_save == 0;
    return ok && restore_write_ok && restore_read_ok;
}

struct FaultResetRequest {
    std::vector<uint16_t> slave_errors;
    std::vector<uint16_t> slave_statuses;
};

struct FaultResetEvent {
    bool ok = false;
    std::vector<int> battery_reset_slaves;
};

// Executes blocking SDO drive alarm / Er.731 reset on a non-RT worker thread
// so the 4 ms SCHED_FIFO PDO loop never stalls waiting on mailbox SDO replies.
class AsyncFaultResetWorker {
public:
    using WorkerFn = std::function<FaultResetEvent(const FaultResetRequest &)>;
    using InitFn = std::function<void()>;

    explicit AsyncFaultResetWorker(WorkerFn fn, InitFn init_fn = {})
        : fn_(std::move(fn)), init_fn_(std::move(init_fn))
    {
        thread_ = std::thread([this]() { run(); });
    }

    ~AsyncFaultResetWorker() { stop(); }

    AsyncFaultResetWorker(const AsyncFaultResetWorker &) = delete;
    AsyncFaultResetWorker &operator=(const AsyncFaultResetWorker &) = delete;

    bool request(FaultResetRequest req)
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (stop_ || active_ || pending_) return false;
        pending_req_ = std::move(req);
        pending_ = true;
        cv_.notify_one();
        return true;
    }

    bool busy() const
    {
        std::lock_guard<std::mutex> lock(mu_);
        return active_ || pending_;
    }

    std::vector<FaultResetEvent> poll_events()
    {
        std::lock_guard<std::mutex> lock(mu_);
        std::vector<FaultResetEvent> out;
        out.swap(events_);
        return out;
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (joined_) return;
            stop_ = true;
            cv_.notify_all();
        }
        if (thread_.joinable()) thread_.join();
        std::lock_guard<std::mutex> lock(mu_);
        joined_ = true;
    }

private:
    void run()
    {
        if (init_fn_) init_fn_();
        while (true) {
            FaultResetRequest req;
            {
                std::unique_lock<std::mutex> lock(mu_);
                cv_.wait(lock, [this]() { return stop_ || pending_; });
                if (stop_) return;
                req = std::move(pending_req_);
                pending_ = false;
                active_ = true;
            }
            FaultResetEvent ev = fn_ ? fn_(req) : FaultResetEvent{};
            {
                std::lock_guard<std::mutex> lock(mu_);
                events_.push_back(std::move(ev));
                active_ = false;
            }
        }
    }

    WorkerFn fn_;
    InitFn init_fn_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    bool stop_ = false;
    bool pending_ = false;
    bool active_ = false;
    bool joined_ = false;
    FaultResetRequest pending_req_;
    std::vector<FaultResetEvent> events_;
    std::thread thread_;
};
