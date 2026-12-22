// Offline startup fault injection; no SOEM, NIC, or hardware.
#include "profile_sdo.h"
#include <cassert>
#include <cstdio>
#include <vector>

enum class Fault { none, write_zero, write_negative, read_zero, read_negative,
                   short_read, long_read, wrong_value };

struct FakeProfileBus {
    Fault fault = Fault::none;
    int fault_at = 0;
    int settings_seen = 0, writes = 0, reads = 0;
    std::vector<uint16_t> attempted;
    VerifiedSdoWrite last;

    bool configure()
    {
        return configure_profile_sdos([&](const ProfileSdoSetting &setting) {
            ++settings_seen;
            attempted.push_back(setting.index);
            uint8_t stored[4]{};
            const bool inject = settings_seen == fault_at;
            last = verified_sdo_write(setting.size, setting.value,
                [&](int size, uint8_t *bytes) {
                    ++writes;
                    assert(size == setting.size);
                    for (int i = 0; i < size; ++i) {
                        assert(bytes[i] == uint8_t(setting.value >> (8 * i)));
                        stored[i] = bytes[i];
                    }
                    if (inject && fault == Fault::write_zero) return 0;
                    if (inject && fault == Fault::write_negative) return -1;
                    return 1;
                },
                [&](int &size, uint8_t *bytes) {
                    ++reads;
                    assert(size == 4); // Advertised buffer capacity.
                    for (int i = 0; i < setting.size; ++i) bytes[i] = stored[i];
                    size = setting.size;
                    if (inject && fault == Fault::read_zero) return 0;
                    if (inject && fault == Fault::read_negative) return -1;
                    if (inject && fault == Fault::short_read) --size;
                    if (inject && fault == Fault::long_read) ++size;
                    if (inject && fault == Fault::wrong_value) bytes[0] ^= 1;
                    return 1;
                });
            return last.ok();
        });
    }
};

int main()
{
    FakeProfileBus good;
    assert(good.configure());
    assert(good.writes == 10 && good.reads == 10);
    assert((good.attempted == std::vector<uint16_t>{0x6060, 0x6081, 0x607f, 0x6083,
                                                    0x6084, 0x6085, 0x605a, 0x6072,
                                                    0x2005, 0x2005}));

    const struct { Fault fault; SdoWriteFailure expected; } failures[] = {
        {Fault::write_zero, SdoWriteFailure::write_wkc},
        {Fault::write_negative, SdoWriteFailure::write_wkc},
        {Fault::read_zero, SdoWriteFailure::read_wkc},
        {Fault::read_negative, SdoWriteFailure::read_wkc},
        {Fault::short_read, SdoWriteFailure::read_size},
        {Fault::long_read, SdoWriteFailure::read_size},
        {Fault::wrong_value, SdoWriteFailure::readback},
    };
    // Every profile object must stop the actual runtime setup sequence on failure.
    for (int setting = 1; setting <= 10; ++setting) {
        for (const auto &failure : failures) {
            FakeProfileBus bus;
            bus.fault = failure.fault;
            bus.fault_at = setting;
            assert(!bus.configure());
            assert(bus.last.failure == failure.expected);
            assert(bus.settings_seen == setting && bus.writes == setting);
            const bool write_failed = failure.expected == SdoWriteFailure::write_wkc;
            assert(bus.reads == setting - int(write_failed));
        }
    }

    // Size/value validation must reject before either callback is called.
    int calls = 0;
    auto write = [&](int, uint8_t *) { ++calls; return 1; };
    auto read = [&](int &, uint8_t *) { ++calls; return 1; };
    for (int size : {-1, 0, 3, 5})
        assert(verified_sdo_write(size, 0, write, read).failure == SdoWriteFailure::invalid_argument);
    assert(verified_sdo_write(1, 256, write, read).failure == SdoWriteFailure::invalid_argument);
    assert(verified_sdo_write(2, 65536, write, read).failure == SdoWriteFailure::invalid_argument);
    assert(calls == 0);

    // Exercise all four bytes independently, including a nonzero high byte.
    const auto full_width = verified_sdo_write(4, 0x89abcdef,
        [](int size, uint8_t *bytes) {
            assert(size == 4 && bytes[0] == 0xef && bytes[1] == 0xcd &&
                   bytes[2] == 0xab && bytes[3] == 0x89);
            return 1;
        },
        [](int &size, uint8_t *bytes) {
            size = 4;
            bytes[0] = 0xef; bytes[1] = 0xcd; bytes[2] = 0xab; bytes[3] = 0x89;
            return 1;
        });
    assert(full_width.ok() && full_width.readback == 0x89abcdef);

    puts("profile_sdo_test: PASS (70 per-object fault injections, smooth accel/decel + P05.04/P05.06 S-curve filters, exact size/value, fail-fast setup)");
}
