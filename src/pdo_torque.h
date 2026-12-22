#pragma once
#include <cstddef>
#include <cstdint>

// Observe each validated TxPDO descriptor at its actual byte offset.
struct PdoTorqueField {
    int offset = -1;

    bool observe(uint16_t index, uint8_t sub, uint8_t bits, int byte_offset)
    {
        if (index != 0x6077) return true;
        if (sub != 0 || bits != 16 || byte_offset < 0 || offset >= 0) return false;
        offset = byte_offset;
        return true;
    }
};

struct PdoTorqueSample {
    int value = 0;
    bool valid = false;
};

inline PdoTorqueSample read_pdo_torque(const uint8_t *inputs, size_t input_size,
                                     const PdoTorqueField &field, bool frame_valid)
{
    if (!frame_valid || !inputs || field.offset < 0 ||
        size_t(field.offset) + 2 > input_size) return {};
    const auto *bytes = inputs + field.offset;
    const unsigned raw = unsigned(bytes[0]) | (unsigned(bytes[1]) << 8);
    return {raw < 0x8000 ? int(raw) : int(raw) - 0x10000, true};
}
