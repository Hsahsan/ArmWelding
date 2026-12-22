#pragma once
#include <cstdint>

enum class SdoWriteFailure {
    none, invalid_argument, write_wkc, read_wkc, read_size, readback
};

struct VerifiedSdoWrite {
    SdoWriteFailure failure = SdoWriteFailure::none;
    int write_wkc = 0;
    int read_wkc = 0;
    int actual_size = 0;
    uint32_t readback = 0;

    bool ok() const { return failure == SdoWriteFailure::none; }
};

inline const char *sdo_write_failure_name(SdoWriteFailure failure)
{
    switch (failure) {
    case SdoWriteFailure::none: return "none";
    case SdoWriteFailure::invalid_argument: return "invalid_argument";
    case SdoWriteFailure::write_wkc: return "write_wkc";
    case SdoWriteFailure::read_wkc: return "read_wkc";
    case SdoWriteFailure::read_size: return "read_size";
    case SdoWriteFailure::readback: return "readback_mismatch";
    }
    return "unknown";
}

// Callbacks keep the verification used at startup testable without a mailbox.
// The read callback receives a four-byte capacity and must return the actual size.
template<class Write, class Read>
VerifiedSdoWrite verified_sdo_write(int size, uint32_t value, Write write, Read read)
{
    VerifiedSdoWrite result;
    if ((size != 1 && size != 2 && size != 4) ||
        (size < 4 && value >= (uint32_t(1) << (size * 8)))) {
        result.failure = SdoWriteFailure::invalid_argument;
        return result;
    }
    uint8_t bytes[4]{};
    for (int i = 0; i < size; ++i) bytes[i] = uint8_t(value >> (i * 8));
    result.write_wkc = write(size, bytes);
    if (result.write_wkc <= 0) {
        result.failure = SdoWriteFailure::write_wkc;
        return result;
    }
    uint8_t readback[4]{};
    result.actual_size = sizeof(readback);
    result.read_wkc = read(result.actual_size, readback);
    if (result.read_wkc <= 0) {
        result.failure = SdoWriteFailure::read_wkc;
        return result;
    }
    if (result.actual_size != size) {
        result.failure = SdoWriteFailure::read_size;
        return result;
    }
    for (int i = 0; i < size; ++i) result.readback |= uint32_t(readback[i]) << (i * 8);
    if (result.readback != value) result.failure = SdoWriteFailure::readback;
    return result;
}

struct ProfileSdoSetting {
    uint16_t index;
    uint8_t sub;
    int size;
    uint32_t value;
};

// Keep the runtime's complete PP setup in one fail-fast sequence.
template<class WriteChecked>
bool configure_profile_sdos(WriteChecked write_checked)
{
    constexpr ProfileSdoSetting settings[] = {
        {0x6060, 0, 1, 1},        // Profile Position mode.
        {0x6081, 0, 4, 8000000},  // Profile velocity ceiling, pulses/s.
        {0x607f, 0, 4, 8000000},  // Maximum profile velocity, pulses/s.
        {0x6083, 0, 4, 400000},   // Smooth profile acceleration, pulses/s^2.
        {0x6084, 0, 4, 400000},   // Smooth profile deceleration, pulses/s^2.
        {0x6085, 0, 4, 1500000},  // Controlled quick-stop deceleration, pulses/s^2.
        {0x605a, 0, 2, 2},        // Stop using the quick-stop ramp.
        {0x6072, 0, 2, 1000},     // 100.0% rated torque limit.
        {0x2005, 5, 2, 200},      // P05.04 first-order low-pass filter = 20.0 ms (0.1 ms unit).
        {0x2005, 7, 2, 500},      // P05.06 average filter (S-curve smoothing) = 50.0 ms (0.1 ms unit).
    };
    for (const auto &setting : settings)
        if (!write_checked(setting)) return false;
    return true;
}
