// Offline DO2 configuration, drive recovery (Er.731 P0D.20=2 -> P0D.01=1), and DO1 weld output tests; no SOEM, NIC, or hardware.
#include "brake_output.h"
#include "drive_recovery.h"
#include "weld_output.h"
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <map>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

using Key = std::pair<uint16_t, uint8_t>;
struct FakeDrive {
    std::map<Key, uint16_t> values{{{0x2004, 0x17}, 0}, {{0x200D, 0x12}, 0},
                                 {{0x2004, 0x05}, 3}, {{0x2004, 0x06}, 0}};
    std::vector<Key> writes;
    bool fail_read = false, fail_write = false, ignore_write = false;
    int read_count = 0, fail_at_read = 0;
    bool configure() {
        return configure_do2_brake(
            [&](uint16_t index, uint8_t sub, uint16_t &value) {
                ++read_count;
                if (fail_read || read_count == fail_at_read || !values.count({index, sub})) return false;
                value = values[{index, sub}];
                return true;
            },
            [&](uint16_t index, uint8_t sub, uint16_t value) {
                writes.push_back({index, sub});
                if (fail_write) return false;
                if (!ignore_write) values[{index, sub}] = value;
                return true;
            });
    }
};
int main() {
    FakeDrive drive;
    assert(drive.configure());
    assert((drive.writes == std::vector<Key>{{0x2004, 0x05}, {0x2004, 0x06}}));
    assert((drive.values[{0x2004, 0x05}] == 9));
    assert((drive.values[{0x2004, 0x06}] == 1));
    drive.writes.clear();
    // When P04.05 is already 1 (e.g. booted from EEPROM), configure pulses 0 -> 1 in PRE-OP.
    assert(drive.configure());
    assert((drive.writes == std::vector<Key>{{0x2004, 0x06}, {0x2004, 0x06}}));
    assert((drive.values[{0x2004, 0x06}] == 1));
    for (int forced = 1; forced <= 4; ++forced) {
        FakeDrive unsafe;
        unsafe.values[{0x200D, 0x12}] = forced;
        assert(!unsafe.configure() && unsafe.writes.empty());
    }
    FakeDrive external;
    external.values[{0x2004, 0x17}] = 1;
    assert(!external.configure() && external.writes.empty());
    FakeDrive write_error;
    write_error.fail_write = true;
    assert(!write_error.configure());
    FakeDrive mismatch;
    mismatch.ignore_write = true;
    assert(!mismatch.configure());
    // Fail every initial/readback SDO read in turn; each must reject enable.
    for (int read = 1; read <= 8; ++read) {
        FakeDrive unreadable;
        unreadable.fail_at_read = read;
        assert(!unreadable.configure());
    }
    // Weld DO1 output via EtherCAT 0x200D:12=4 + 0x60FE Bit17 (J6 / Slave 6 ONLY) with live P0B.05 DO2 brake guard.
    assert(weld_slave_id == 6);
    FakeDrive weld_drive;
    weld_drive.values[{0x2004, 0x03}] = 5;
    weld_drive.values[{0x2004, 0x04}] = 1;
    uint16_t base_mon = 0x1E; // 0x1E: DO2 bit2=1 (opto OFF); 0x1A: DO2 bit2=0 (opto ON, observed live!)
    weld_drive.values[{0x200B, 0x06}] = base_mon;
    std::map<Key, uint32_t> u32_vals{{{0x60FE, 0x01}, 0u}, {{0x60FE, 0x02}, 0u}};
    bool simulate_raw_zero_on = false;
    bool simulate_brake_disturb = false;
    bool simulate_do1_stuck = false;
    auto update_sim_mon = [&]() {
        uint16_t mon = base_mon;
        if (weld_drive.values[{0x200D, 0x12}] == 4u) {
            // Match exact live LC10E hardware behavior observed in hmi_events.log (0x1A -> 0x05):
            // under 0x200D:12=4, DO0..DO2 default to bit=1 (opto OFF) unless their 60FE mask+out bit is set.
            mon = 0x07; // DO0=1, DO1=1, DO2=1
            if (!simulate_do1_stuck && (u32_vals[{0x60FE, 0x02}] & weld_do1_bit)) {
                const bool bit17 = (u32_vals[{0x60FE, 0x01}] & weld_do1_bit) != 0;
                const bool opto_on = simulate_raw_zero_on ? !bit17 : bit17;
                if (opto_on) mon &= uint16_t(~do_mon_do1_mask);
            }
            if ((u32_vals[{0x60FE, 0x02}] & weld_do2_bit) && (u32_vals[{0x60FE, 0x01}] & weld_do2_bit)) {
                mon &= uint16_t(~do_mon_do2_mask);
            }
            if (simulate_brake_disturb) mon ^= do_mon_do2_mask;
        }
        weld_drive.values[{0x200B, 0x06}] = mon;
    };
    auto read_fn = [&](uint16_t idx, uint8_t sub, uint16_t &val) {
        if (!weld_drive.values.count({idx, sub})) return false;
        val = weld_drive.values[{idx, sub}];
        return true;
    };
    auto write_fn = [&](uint16_t idx, uint8_t sub, uint16_t val) {
        weld_drive.writes.push_back({idx, sub});
        weld_drive.values[{idx, sub}] = val;
        update_sim_mon();
        return true;
    };
    auto read32_fn = [&](uint16_t idx, uint8_t sub, uint32_t &val) {
        if (!u32_vals.count({idx, sub})) return false;
        val = u32_vals[{idx, sub}];
        return true;
    };
    auto write32_fn = [&](uint16_t idx, uint8_t sub, uint32_t val) {
        weld_drive.writes.push_back({idx, sub});
        u32_vals[{idx, sub}] = val;
        update_sim_mon();
        return true;
    };

    // Stale 0x200D:12==4 from prior crash clears cleanly; unexpected mode 2 is rejected.
    weld_drive.values[{0x200D, 0x12}] = 4;
    assert(clear_stale_ethercat_weld_mode(read_fn, write_fn, write32_fn, [](int) {}));
    assert((weld_drive.values[{0x200D, 0x12}] == 0));
    weld_drive.values[{0x200D, 0x12}] = 2;
    assert(!clear_stale_ethercat_weld_mode(read_fn, write_fn, write32_fn, [](int) {}));
    weld_drive.values[{0x200D, 0x12}] = 0;

    assert(weld_drive.configure());
    weld_drive.writes.clear();

    // 1a) base_mon=0x1E (DO2 bit2=1): 0x60FE:02=0x00020000, 0x60FE:01=0x00020000 -> DO1 bit1 1->0, DO2 bit2 stays 1 (0x05).
    const WeldApplyResult on_res = set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(on_res.ok && on_res.force_mode == 4 && on_res.phys_mask == weld_do1_bit && on_res.phys_out == weld_do1_bit);
    assert(on_res.do_mon_before == 0x1E && on_res.do_mon_after == 0x05);
    assert((weld_drive.values[{0x2004, 0x05}] == 9) && (weld_drive.values[{0x2004, 0x06}] == 1));
    const WeldApplyResult off_res = set_do1_weld_output_ethercat(false, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(off_res.ok && off_res.do_mon_before == 0x05 && off_res.do_mon_after == 0x1E);
    assert((weld_drive.values[{0x200D, 0x12}] == 0) && (u32_vals[{0x60FE, 0x01}] == 0u) && (u32_vals[{0x60FE, 0x02}] == 0u));
    // Already-clean OFF state must perform ZERO SDO writes (keeps J6 PRE-OP identical to J1-J5).
    weld_drive.writes.clear();
    const WeldApplyResult clean_off = set_do1_weld_output_ethercat(false, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(clean_off.ok && clean_off.do_mon_before == 0x1E && clean_off.do_mon_after == 0x1E && weld_drive.writes.empty());

    // 1b) base_mon=0x1A (DO2 bit2=0, exact live hardware log case!): mirrors Bit 18 (0x00060000) so DO2 bit2 stays 0 (0x01)!
    base_mon = 0x1A;
    weld_drive.values[{0x200B, 0x06}] = base_mon;
    const WeldApplyResult on_1a = set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(on_1a.ok && on_1a.force_mode == 4 && on_1a.phys_mask == (weld_do1_bit | weld_do2_bit)
           && on_1a.phys_out == (weld_do1_bit | weld_do2_bit));
    assert(on_1a.do_mon_before == 0x1A && on_1a.do_mon_after == 0x01);
    assert((on_1a.do_mon_after & do_mon_do1_mask) == 0 && (on_1a.do_mon_after & do_mon_do2_mask) == 0);
    const WeldApplyResult off_1a = set_do1_weld_output_ethercat(false, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(off_1a.ok && off_1a.do_mon_before == 0x01 && off_1a.do_mon_after == 0x1A);
    base_mon = 0x1E;
    weld_drive.values[{0x200B, 0x06}] = base_mon;

    // 2) Auto-polarity fallback: if Bit 17 == 1 leaves opto OFF, tries Bit 17 == 0 and succeeds when bit1 flips 1->0.
    simulate_raw_zero_on = true;
    const WeldApplyResult inv_res = set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(inv_res.ok && inv_res.phys_out == 0u && inv_res.do_mon_after == 0x05);
    assert(set_do1_weld_output_ethercat(false, read_fn, write_fn, read32_fn, write32_fn, [](int) {}).ok);
    simulate_raw_zero_on = false;

    // 3) Safety guard: if 0x200D:12=4 disturbs DO2 brake bit (bit 2), immediately rolls back to 0x200D:12=0!
    simulate_brake_disturb = true;
    const WeldApplyResult brk_res = set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(!brk_res.ok && brk_res.reason == "do2_brake_bit_changed");
    assert((weld_drive.values[{0x200D, 0x12}] == 0) && (u32_vals[{0x60FE, 0x02}] == 0u));
    simulate_brake_disturb = false;

    // 4) Unresponsive DO1 guard: if neither 0x00020000 nor 0x00000000 activates bit1, rolls back cleanly.
    simulate_do1_stuck = true;
    const WeldApplyResult stuck_res = set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {});
    assert(!stuck_res.ok && stuck_res.reason == "do1_bit_not_activated");
    assert((weld_drive.values[{0x200D, 0x12}] == 0) && (u32_vals[{0x60FE, 0x02}] == 0u));
    simulate_do1_stuck = false;

    // 5) Unsafe 0x2004:17 != 0 or unexpected 0x200D:12 == 2 rejects without writing.
    weld_drive.writes.clear();
    weld_drive.values[{0x2004, 0x17}] = 1;
    assert(!set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {}).ok && weld_drive.writes.empty());
    weld_drive.values[{0x2004, 0x17}] = 0;
    weld_drive.values[{0x200D, 0x12}] = 2;
    assert(!set_do1_weld_output_ethercat(true, read_fn, write_fn, read32_fn, write32_fn, [](int) {}).ok && weld_drive.writes.empty());
    weld_drive.values[{0x200D, 0x12}] = 0;

    // AsyncWeldWorker offline tests: non-blocking ON/OFF, coalescing rapid requests, failure handling, clean stop.
    auto wait_until = [](auto pred) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!pred()) {
            assert(std::chrono::steady_clock::now() < deadline);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    {
        // 1. Asynchronous ON request emits Event{true, true} and sets active() == true.
        std::vector<bool> seen;
        AsyncWeldWorker w1([&](bool en) {
            seen.push_back(en);
            return true;
        });
        w1.request(true);
        wait_until([&]() { return !w1.busy() && w1.active(); });
        auto ev1 = w1.poll_events();
        assert(ev1.size() == 1 && ev1[0].ok && ev1[0].enable);
        assert((seen == std::vector<bool>{true}));
        w1.stop();

        // 2. Rapid ON followed by OFF while first write is blocked coalesces cleanly to OFF.
        std::mutex m;
        std::condition_variable cv;
        bool first_entered = false;
        bool allow_first = false;
        std::vector<bool> seq;
        AsyncWeldWorker w2([&](bool en) {
            seq.push_back(en);
            if (en && seq.size() == 1) {
                std::unique_lock<std::mutex> lk(m);
                first_entered = true;
                cv.notify_all();
                cv.wait(lk, [&]() { return allow_first; });
            }
            return true;
        });
        w2.request(true);
        {
            std::unique_lock<std::mutex> lk(m);
            cv.wait(lk, [&]() { return first_entered; });
        }
        w2.request(false);
        assert(w2.busy() && !w2.desired());
        {
            std::lock_guard<std::mutex> lk(m);
            allow_first = true;
        }
        cv.notify_all();
        wait_until([&]() { return !w2.busy() && !w2.active(); });
        auto ev2 = w2.poll_events();
        assert(ev2.size() == 2 && ev2.back().ok && !ev2.back().enable);
        assert((seq == std::vector<bool>{true, false}));
        w2.stop();

        // 3. Failed apply_fn emits Event{false, true} and keeps active() == false.
        AsyncWeldWorker w3([](bool) { return false; });
        w3.request(true);
        wait_until([&]() { return !w3.busy(); });
        assert(!w3.active());
        auto ev3 = w3.poll_events();
        assert(ev3.size() == 1 && !ev3[0].ok && ev3[0].enable);
        w3.stop();
    }

    // save_brake_config_eeprom offline tests: P04.04=9 & P04.05=1 saved via P0C.13=1->0, P02.01 untouched.
    {
        using WriteRecord = std::pair<Key, uint16_t>;
        std::map<Key, uint16_t> eep_vals{
            {{0x2004, 0x17}, 0}, {{0x200D, 0x12}, 0},
            {{0x2004, 0x05}, 3}, {{0x2004, 0x06}, 0},
            {{0x200C, 0x0E}, 0}, {{0x2002, 0x02}, 42}
        };
        std::vector<WriteRecord> eep_writes;
        auto eread = [&](uint16_t idx, uint8_t sub, uint16_t &val) {
            if (!eep_vals.count({idx, sub})) return false;
            val = eep_vals[{idx, sub}];
            return true;
        };
        auto ewrite = [&](uint16_t idx, uint8_t sub, uint16_t val) {
            eep_writes.push_back({{idx, sub}, val});
            eep_vals[{idx, sub}] = val;
            return true;
        };
        assert(save_brake_config_eeprom(eread, ewrite, [](int) {}));
        assert((eep_writes == std::vector<WriteRecord>{
            {{0x200C, 0x0E}, 1},
            {{0x2004, 0x06}, 1},
            {{0x2004, 0x05}, 9},
            {{0x200C, 0x0E}, 0}
        }));
        assert((eep_vals[{0x2004, 0x05}] == 9));
        assert((eep_vals[{0x2004, 0x06}] == 1));
        assert((eep_vals[{0x200C, 0x0E}] == 0));
        assert((eep_vals[{0x2002, 0x02}] == 42)); // P02.01 NEVER touched.

        // Unsafe global override must reject before touching 0x200C:0E.
        eep_writes.clear();
        eep_vals[{0x2004, 0x17}] = 1;
        assert(!save_brake_config_eeprom(eread, ewrite, [](int) {}) && eep_writes.empty());
        eep_vals[{0x2004, 0x17}] = 0;
        eep_vals[{0x200D, 0x12}] = 1;
        assert(!save_brake_config_eeprom(eread, ewrite, [](int) {}) && eep_writes.empty());
        eep_vals[{0x200D, 0x12}] = 0;

        // Mid-flight write failure on P04.04 must still restore P0C.13 = 0.
        eep_writes.clear();
        auto fail_p0404_write = [&](uint16_t idx, uint8_t sub, uint16_t val) {
            eep_writes.push_back({{idx, sub}, val});
            if (idx == 0x2004 && sub == 0x05) return false;
            eep_vals[{idx, sub}] = val;
            return true;
        };
        assert(!save_brake_config_eeprom(eread, fail_p0404_write, [](int) {}));
        assert((eep_vals[{0x200C, 0x0E}] == 0));
        assert((eep_writes.back() == WriteRecord{{0x200C, 0x0E}, 0}));
    }

    // OP-state P04.05 0->1 prime pulse tests (re-latches DO2 BK polarity before Enable).
    {
        std::vector<uint16_t> logic_writes;
        auto pread = [&](uint16_t idx, uint8_t sub, uint16_t &val) {
            if (!weld_drive.values.count({idx, sub})) return false;
            val = weld_drive.values[{idx, sub}];
            return true;
        };
        auto pwrite = [&](uint16_t idx, uint8_t sub, uint16_t val) {
            if (idx == 0x2004 && sub == 0x06) logic_writes.push_back(val);
            weld_drive.values[{idx, sub}] = val;
            return true;
        };
        assert(prime_do2_brake_in_op(pread, pwrite, [](int) {}));
        assert((logic_writes == std::vector<uint16_t>{0, 1}));
        assert((weld_drive.values[{0x2004, 0x06}] == 1));

        AsyncBrakePrimeWorker pw([]() { return true; });
        assert(pw.request());
        wait_until([&]() { return !pw.busy(); });
        auto pev = pw.poll_events();
        assert(pev.size() == 1 && pev[0]);
        pw.stop();
    }

    // Drive recovery helpers (Er.731 P0D.20=2 -> P0D.01=1) and AsyncFaultResetWorker offline tests.
    {
        using WriteRecord = std::pair<Key, uint16_t>;
        std::vector<WriteRecord> writes;
        std::vector<int> pauses;
        auto rec_write = [&](uint16_t idx, uint8_t sub, uint16_t val) {
            writes.push_back({{idx, sub}, val});
            return true;
        };
        auto rec_pause = [&](int ms) { pauses.push_back(ms); };

        assert(reset_drive_alarm(rec_write, rec_pause));
        assert((writes == std::vector<WriteRecord>{{{0x200D, 0x02}, 1}, {{0x200D, 0x02}, 0}}));
        assert((pauses == std::vector<int>{100, 100}));

        writes.clear();
        pauses.clear();
        assert(reset_encoder_battery_fault(rec_write, rec_pause));
        assert((writes == std::vector<WriteRecord>{
            {{0x200D, 0x15}, 2}, {{0x200D, 0x15}, 0},
            {{0x200D, 0x02}, 1}, {{0x200D, 0x02}, 0}}));
        assert((pauses == std::vector<int>{150, 50, 100, 100}));

        for (int fail_at = 1; fail_at <= 4; ++fail_at) {
            int count = 0;
            std::vector<WriteRecord> partial;
            const bool ok = reset_encoder_battery_fault(
                [&](uint16_t idx, uint8_t sub, uint16_t val) {
                    ++count;
                    partial.push_back({{idx, sub}, val});
                    return count != fail_at;
                },
                [](int) {});
            assert(!ok && int(partial.size()) == fail_at);
        }

        std::mutex fm;
        std::condition_variable fcv;
        bool entered = false, allow_finish = false;
        AsyncFaultResetWorker fw([&](const FaultResetRequest &req) -> FaultResetEvent {
            assert((req.slave_errors == std::vector<uint16_t>{0x7305, 0}));
            assert((req.slave_statuses == std::vector<uint16_t>{0x0258, 0x0250}));
            std::unique_lock<std::mutex> lk(fm);
            entered = true;
            fcv.notify_all();
            fcv.wait(lk, [&]() { return allow_finish; });
            return {true, {1}};
        });
        assert(fw.request({{0x7305, 0}, {0x0258, 0x0250}}));
        {
            std::unique_lock<std::mutex> lk(fm);
            fcv.wait(lk, [&]() { return entered; });
        }
        assert(fw.busy());
        assert(!fw.request({{0}, {0x0250}}));
        {
            std::lock_guard<std::mutex> lk(fm);
            allow_finish = true;
        }
        fcv.notify_all();
        wait_until([&]() { return !fw.busy(); });
        auto fev = fw.poll_events();
        assert(fev.size() == 1 && fev[0].ok && (fev[0].battery_reset_slaves == std::vector<int>{1}));
        fw.stop();
    }

    puts("brake_output_test: PASS (BK mapping P04.04=9/P04.05=1, save_brake_config_eeprom without P02.01, Er.731 reset, AsyncFaultResetWorker, DO1 weld isolation, AsyncWeldWorker)");
}
