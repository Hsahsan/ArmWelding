#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

// LC-E manual 4.3.2 / 8.2.13 / 8.3 (0x200D:12, 0x60FE:01, 0x60FE:02, 0x200B:06):
// CN2 Pin 13 (DO1A = +24V) / Pin 14 (DO1B -> Relay Y7, COM input = GND, NO weld trigger)
// wired on Servo Driver J6 (Slave 6).
// Live hardware log proved P04.02/P04.03 do not toggle DO1 while J6 is ACTIVE/enabled (sw=0637).
// Therefore, with explicit user approval for Slave 6 (J6) only:
// - Weld ON : 0x60FE:02 = 0x00020000 (Bit 17 = DO1 ONLY; Bit 18 = DO2 brake stays 0),
//             0x60FE:01 = 0x00020000 (auto-checks P0B.05 bit 1 == 0 -> optocoupler ON / +24V;
//                                     falls back to 0x00000000 if raw-level inverted),
//             0x200D:12 (P0D.17) = 4 (EtherCAT forced DO, Running setting / Effective immediately).
// - Brake guard: monitors live P0B.05 (0x200B:06) bit 2 (DO2 brake) before & after enabling 0x200D:12=4;
//                if bit 2 ever changes, immediately rolls back 0x200D:12=0 / 0x60FE=0 and fails safely.
// - Weld OFF / PRE-OP / Disconnect: restores 0x60FE:01=0, 0x60FE:02=0, 0x200D:12=0, P04.02=0, P04.03=0.
// Never touches 0x2004:17 (verified == 0) or DO2 brake parameters (0x2004:05/06).
constexpr int weld_slave_id = 6;
constexpr uint16_t weld_force_mode_ethercat = 4u;
constexpr uint32_t weld_do1_bit = (1u << 17); // 0x00020000: DO1 in 0x60FE:01 & 0x60FE:02
constexpr uint32_t weld_do2_bit = (1u << 18); // 0x00040000: DO2 in 0x60FE:01 & 0x60FE:02 (preserved from P0B.05)
constexpr uint16_t do_mon_do1_mask = 0x0002u; // P0B.05 bit 1: 0 = optocoupler ON (+24V), 1 = OFF (0V)
constexpr uint16_t do_mon_do2_mask = 0x0004u; // P0B.05 bit 2: J6 DO2 mechanical brake monitor

struct WeldApplyResult {
    bool ok = false;
    uint16_t force_mode = 0;
    uint32_t phys_mask = 0;
    uint32_t phys_out = 0;
    int do_mon_before = -1; // Live P0B.05 (0x200B:06) DO monitor bitmask before write (-1 if unreadable)
    int do_mon_after = -1;  // Live P0B.05 (0x200B:06) DO monitor bitmask after write (-1 if unreadable)
    std::string reason;
};

// PRE-OP helper for Slave 6 only: if a prior session left P0D.17 == 4 (our EtherCAT DO mode),
// cleanly release 0x60FE and reset P0D.17 -> 0 before configure_do2_brake runs.
// Unexpected modes (1/2/3) are never modified so configure_do2_brake rejects safely.
template<class Read16, class Write16, class Write32, class PauseMs>
bool clear_stale_ethercat_weld_mode(Read16 read16, Write16 write16, Write32 write32, PauseMs pause_ms)
{
    uint16_t source = 0, forced = 0;
    if (!read16(0x2004, 0x17, source) || !read16(0x200D, 0x12, forced)) return false;
    if (source != 0) return false;
    if (forced == 0) return true;
    if (forced != weld_force_mode_ethercat) return false;
    (void)write32(0x60FE, 0x01, uint32_t(0));
    (void)write32(0x60FE, 0x02, uint32_t(0));
    if (!write16(0x200D, 0x12, uint16_t(0))) return false;
    pause_ms(20);
    return read16(0x200D, 0x12, forced) && forced == 0;
}

template<class Read16, class Write16, class Read32, class Write32, class PauseMs>
WeldApplyResult set_do1_weld_output_ethercat(bool enable, Read16 read16, Write16 write16,
                                             Read32 read32, Write32 write32, PauseMs pause_ms)
{
    WeldApplyResult res{};
    uint16_t source = 0, forced = 0, fn = 0, logic = 0, mon = 0;
    if (!read16(0x2004, 0x17, source) || !read16(0x200D, 0x12, forced)) {
        res.reason = "sdo_read_failed";
        return res;
    }
    if (source != 0 || (forced != 0 && forced != weld_force_mode_ethercat)) {
        res.reason = "unsafe_do_source";
        return res;
    }
    const bool have_mon = read16(0x200B, 0x06, mon);
    if (have_mon) res.do_mon_before = int(mon);
    const uint16_t brake_bit_before = uint16_t(mon & do_mon_do2_mask);

    auto rollback_off = [&]() {
        (void)write32(0x60FE, 0x01, uint32_t(0));
        (void)write32(0x60FE, 0x02, uint32_t(0));
        (void)write16(0x200D, 0x12, uint16_t(0));
        pause_ms(20);
    };

    if (!enable) {
        uint32_t cur_out = 0, cur_mask = 0;
        if (!read32(0x60FE, 0x01, cur_out) || !read32(0x60FE, 0x02, cur_mask)) {
            res.reason = "sdo_60fe_read_failed";
            return res;
        }
        if (!read16(0x2004, 0x03, fn) || !read16(0x2004, 0x04, logic)) {
            res.reason = "sdo_2004_read_failed";
            return res;
        }
        const bool wrote_any = (cur_out != 0) || (cur_mask != 0) || (forced != 0) || (logic != 0) || (fn != 0);
        if (cur_out != 0 && !write32(0x60FE, 0x01, uint32_t(0))) {
            res.reason = "sdo_60fe_write_failed";
            return res;
        }
        if (cur_mask != 0 && !write32(0x60FE, 0x02, uint32_t(0))) {
            res.reason = "sdo_60fe_write_failed";
            return res;
        }
        if (forced != 0 && !write16(0x200D, 0x12, uint16_t(0))) {
            res.reason = "sdo_200d_write_failed";
            return res;
        }
        if (logic != 0 && !write16(0x2004, 0x04, uint16_t(0))) {
            res.reason = "sdo_2004_write_failed";
            return res;
        }
        if (fn != 0 && !write16(0x2004, 0x03, uint16_t(0))) {
            res.reason = "sdo_2004_write_failed";
            return res;
        }
        if (!wrote_any) {
            if (have_mon) res.do_mon_after = int(mon);
            res.ok = true;
            return res;
        }
        pause_ms(20);
        uint32_t rb_out = 1, rb_mask = 1;
        const bool verified = read16(0x200D, 0x12, forced) && forced == 0
            && read32(0x60FE, 0x01, rb_out) && rb_out == 0
            && read32(0x60FE, 0x02, rb_mask) && rb_mask == 0
            && read16(0x2004, 0x03, fn) && fn == 0
            && read16(0x2004, 0x04, logic) && logic == 0
            && read16(0x2004, 0x17, source) && source == 0;
        if (read16(0x200B, 0x06, mon)) res.do_mon_after = int(mon);
        res.ok = verified;
        if (!verified) res.reason = "readback_mismatch";
        return res;
    }

    // Weld ON: 0x200D:12=4 takes over DO0..DO2 on LC10E (unmasked bits default to opto OFF / P0B.05 bit=1).
    // Mirror the live J6 DO2 brake bit (P0B.05 bit 2 == 0 -> opto ON) into Bit 18 so DO2 NEVER glitches,
    // while driving Bit 17 = 1 to turn DO1 optocoupler ON (P0B.05 bit 1 == 0 -> +24V -> Relay Y7 ON).
    if (!read16(0x2004, 0x03, fn) || !read16(0x2004, 0x04, logic)) {
        res.reason = "sdo_2004_read_failed";
        return res;
    }
    if (logic != 0 && !write16(0x2004, 0x04, uint16_t(0))) {
        res.reason = "sdo_2004_write_failed";
        return res;
    }
    if (fn != 0 && !write16(0x2004, 0x03, uint16_t(0))) {
        res.reason = "sdo_2004_write_failed";
        return res;
    }

    const bool preserve_do2_opto_on = have_mon && (brake_bit_before == 0);
    const uint32_t brake_preserve_bit = preserve_do2_opto_on ? weld_do2_bit : 0u;
    const uint32_t target_mask = weld_do1_bit | brake_preserve_bit;
    uint32_t target_out = weld_do1_bit | brake_preserve_bit;
    if (!write32(0x60FE, 0x02, target_mask) || !write32(0x60FE, 0x01, target_out)) {
        res.reason = "sdo_60fe_write_failed";
        return res;
    }
    if (forced != weld_force_mode_ethercat && !write16(0x200D, 0x12, weld_force_mode_ethercat)) {
        rollback_off();
        res.reason = "sdo_200d_write_failed";
        return res;
    }
    pause_ms(25);

    if (have_mon && read16(0x200B, 0x06, mon)) {
        res.do_mon_after = int(mon);
        // Guard: J6 DO2 brake bit (bit 2) MUST match its exact pre-weld state.
        if ((mon & do_mon_do2_mask) != brake_bit_before) {
            rollback_off();
            res.reason = "do2_brake_bit_changed";
            return res;
        }
        // In P0B.05, bit 1 == 0 means DO1 optocoupler ON (+24V on DO1B -> Relay Y7 ON).
        // If Bit 17 == 1 left bit 1 == 1 (optocoupler still OFF), try raw-level Bit 17 == 0.
        if ((mon & do_mon_do1_mask) != 0) {
            target_out = brake_preserve_bit;
            if (!write32(0x60FE, 0x01, target_out)) {
                rollback_off();
                res.reason = "sdo_60fe_write_failed";
                return res;
            }
            pause_ms(25);
            if (read16(0x200B, 0x06, mon)) {
                res.do_mon_after = int(mon);
                if ((mon & do_mon_do2_mask) != brake_bit_before) {
                    rollback_off();
                    res.reason = "do2_brake_bit_changed";
                    return res;
                }
                if ((mon & do_mon_do1_mask) != 0) {
                    rollback_off();
                    res.reason = "do1_bit_not_activated";
                    return res;
                }
            }
        }
    }

    uint32_t rb_out = 0xFFFFFFFFu, rb_mask = 0;
    const bool verified = read16(0x200D, 0x12, forced) && forced == weld_force_mode_ethercat
        && read32(0x60FE, 0x02, rb_mask) && rb_mask == target_mask
        && read32(0x60FE, 0x01, rb_out) && rb_out == target_out
        && read16(0x2004, 0x17, source) && source == 0;
    if (!verified) {
        rollback_off();
        res.reason = "readback_mismatch";
        return res;
    }
    res.ok = true;
    res.force_mode = weld_force_mode_ethercat;
    res.phys_mask = target_mask;
    res.phys_out = target_out;
    return res;
}

// Non-blocking worker for DO1 SDO writes so the 4 ms DC SYNC0 PDO loop never stalls.
class AsyncWeldWorker {
public:
    struct Event {
        bool ok = false;
        bool enable = false;
        uint16_t force_mode = 0;
        uint32_t phys_mask = 0;
        uint32_t phys_out = 0;
        int do_mon_before = -1;
        int do_mon_after = -1;
        std::string reason;
    };

    explicit AsyncWeldWorker(std::function<WeldApplyResult(bool)> apply_fn,
                             std::function<void()> thread_init_fn = {})
        : apply_fn_(std::move(apply_fn)),
          thread_init_fn_(std::move(thread_init_fn)),
          worker_([this]() { run(); })
    {}

    explicit AsyncWeldWorker(std::function<bool(bool)> simple_apply_fn,
                             std::function<void()> thread_init_fn = {})
        : apply_fn_([fn = std::move(simple_apply_fn)](bool en) -> WeldApplyResult {
              WeldApplyResult r{};
              r.ok = fn ? fn(en) : false;
              return r;
          }),
          thread_init_fn_(std::move(thread_init_fn)),
          worker_([this]() { run(); })
    {}

    ~AsyncWeldWorker() { stop(); }

    AsyncWeldWorker(const AsyncWeldWorker &) = delete;
    AsyncWeldWorker &operator=(const AsyncWeldWorker &) = delete;

    void request(bool enable)
    {
        desired_atomic_.store(enable, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stop_) return;
            desired_ = enable;
            has_pending_ = true;
        }
        cv_.notify_one();
    }

    bool busy() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return has_pending_ || in_flight_;
    }

    bool active() const { return actual_.load(std::memory_order_acquire); }
    bool desired() const { return desired_atomic_.load(std::memory_order_acquire); }

    std::deque<Event> poll_events()
    {
        std::deque<Event> out;
        std::lock_guard<std::mutex> lock(mutex_);
        out.swap(events_);
        return out;
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

private:
    void run()
    {
        if (thread_init_fn_) thread_init_fn_();
        while (true) {
            bool target = false;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this]() { return has_pending_ || stop_; });
                if (!has_pending_ && stop_) break;
                target = desired_;
                has_pending_ = false;
                in_flight_ = true;
            }
            const WeldApplyResult res = apply_fn_ ? apply_fn_(target) : WeldApplyResult{};
            actual_.store(res.ok ? target : false, std::memory_order_release);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                events_.push_back({res.ok, target, res.force_mode, res.phys_mask, res.phys_out,
                                   res.do_mon_before, res.do_mon_after, res.reason});
                in_flight_ = false;
            }
        }
    }

    std::function<WeldApplyResult(bool)> apply_fn_;
    std::function<void()> thread_init_fn_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    bool has_pending_ = false;
    bool in_flight_ = false;
    bool desired_ = false;
    bool stop_ = false;
    std::atomic<bool> actual_{false};
    std::atomic<bool> desired_atomic_{false};
    std::deque<Event> events_;
    std::thread worker_;
};
