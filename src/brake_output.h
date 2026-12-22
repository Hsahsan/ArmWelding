#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

// LC-E manual 4.5.2 / 8.2.4 (page 40): DO2 = FunOUT.9 (BK) on 0x2004:05 (P04.04) / 0x2004:06 (P04.05).
// Hardware polarity verified on 6-axis robot (optocoupler ON = relay OFF/locked, optocoupler OFF = relay ON/released):
// - EEPROM & Boot / Connect / Standby (BK=0, P04.05=1): optocoupler ON -> relay OFF -> brake LOCKED (safe).
// - LC10E firmware quirk observed on hardware: before enabling from Standby in OP, P04.05 must be primed
//   0 -> (50 ms) -> 1 in OP while disabled (SW=0250) so the drive's DO2 BK output actually releases on Enable.
constexpr uint16_t brake_do2_logic = 1;

// Run while disabled, before OP/enable. Do not override global DO sources or
// forced DI/DO settings: those could affect other machine outputs or inputs.
// LC10E firmware requires P04.05 to be written 0 -> (pause) -> 1 in PRE-OP
// after booting from EEPROM P04.05=1 so DO2 BK releases reliably on Start.
template<class Read, class Write, class PauseMs>
bool configure_do2_brake(Read read, Write write, PauseMs pause_ms)
{
    uint16_t source = 0, forced = 0, function = 0, logic = 0;
    if (!read(0x2004, 0x17, source) || !read(0x200D, 0x12, forced)
        || source != 0 || forced != 0) return false;
    if (!read(0x2004, 0x05, function) || !read(0x2004, 0x06, logic)) return false;
    if (function != 9 && !write(0x2004, 0x05, uint16_t(9))) return false;
    if (logic != 0) {
        if (!write(0x2004, 0x06, uint16_t(0))) return false;
        pause_ms(150);
        if (!read(0x2004, 0x06, logic) || logic != 0) return false;
    }
    if (!write(0x2004, 0x06, brake_do2_logic)) return false;
    pause_ms(50);
    return read(0x2004, 0x05, function) && function == 9
        && read(0x2004, 0x06, logic) && logic == brake_do2_logic
        && read(0x2004, 0x17, source) && source == 0
        && read(0x200D, 0x12, forced) && forced == 0;
}

template<class Read, class Write>
bool configure_do2_brake(Read read, Write write)
{
    return configure_do2_brake(read, write, [](int) {});
}

// Re-latch DO2 BK polarity in OP while servo is disabled (SW=0250): P04.05 = 0 -> pause -> 1.
// Never touches EEPROM (0x200C:0E), P02.01 (0x2002:02), DO1 weld (0x2004:03/04), or global overrides.
template<class Read, class Write, class PauseMs>
bool prime_do2_brake_in_op(Read read, Write write, PauseMs pause_ms)
{
    uint16_t source = 0, forced = 0, function = 0, logic = 0;
    if (!read(0x2004, 0x17, source) || !read(0x200D, 0x12, forced)
        || source != 0 || forced != 0) return false;
    if (!read(0x2004, 0x05, function) || function != 9) return false;
    if (!write(0x2004, 0x06, uint16_t(0))) return false;
    pause_ms(50);
    if (!read(0x2004, 0x06, logic) || logic != 0) return false;
    if (!write(0x2004, 0x06, brake_do2_logic)) return false;
    pause_ms(20);
    return read(0x2004, 0x06, logic) && logic == brake_do2_logic;
}

// Non-blocking worker for OP-state DO2 P04.05 prime pulse so the 4 ms DC SYNC0 PDO loop never stalls.
class AsyncBrakePrimeWorker {
public:
    explicit AsyncBrakePrimeWorker(std::function<bool()> prime_fn,
                                   std::function<void()> thread_init_fn = {})
        : prime_fn_(std::move(prime_fn)),
          thread_init_fn_(std::move(thread_init_fn)),
          worker_([this]() { run(); })
    {}

    ~AsyncBrakePrimeWorker() { stop(); }

    AsyncBrakePrimeWorker(const AsyncBrakePrimeWorker &) = delete;
    AsyncBrakePrimeWorker &operator=(const AsyncBrakePrimeWorker &) = delete;

    bool request()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_ || pending_ || in_flight_) return false;
        pending_ = true;
        cv_.notify_one();
        return true;
    }

    bool busy() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return pending_ || in_flight_;
    }

    std::deque<bool> poll_events()
    {
        std::deque<bool> out;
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
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this]() { return pending_ || stop_; });
                if (!pending_ && stop_) break;
                pending_ = false;
                in_flight_ = true;
            }
            const bool ok = prime_fn_ ? prime_fn_() : false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                events_.push_back(ok);
                in_flight_ = false;
            }
        }
    }

    std::function<bool()> prime_fn_;
    std::function<void()> thread_init_fn_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<bool> events_;
    bool pending_ = false;
    bool in_flight_ = false;
    bool stop_ = false;
    std::thread worker_;
};
