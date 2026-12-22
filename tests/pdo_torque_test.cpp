// Offline descriptor/telemetry tests; no SOEM, NIC, or hardware.
#include "pdo_torque.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

static PdoTorqueField field_for(std::initializer_list<uint32_t> entries)
{
    PdoTorqueField field;
    int offset = 0;
    for (uint32_t entry : entries) {
        const uint8_t bits = entry & 0xff;
        assert(field.observe(entry >> 16, (entry >> 8) & 0xff, bits, offset));
        offset += bits / 8;
    }
    return field;
}

int main()
{
    // LC10E ESI: bytes 6..7 are the upper position word; torque starts at 8.
    const auto esi = field_for({0x603f0010, 0x60410010, 0x60640020, 0x60770010,
                                0x60f40020, 0x60b90010, 0x60ba0020, 0x60bc0020, 0x60fd0020});
    assert(esi.offset == 8);
    const uint8_t inputs[] = {0, 0, 0x50, 2, 0, 0, 0x34, 0x12, 0x85, 0xff};
    auto sample = read_pdo_torque(inputs, sizeof(inputs), esi, true);
    assert(sample.valid && sample.value == -123);

    // Firmware mappings may move the field, add padding, or omit torque.
    const auto first = field_for({0x60770010, 0x60640020, 0x60410010, 0x603f0010});
    assert(first.offset == 0);
    const uint8_t positive[] = {0xe8, 0x03};
    sample = read_pdo_torque(positive, sizeof(positive), first, true);
    assert(sample.valid && sample.value == 1000);
    assert(field_for({0x00000008, 0x603f0010, 0x60770010}).offset == 3);
    const auto absent = field_for({0x603f0010, 0x60410010, 0x60640020});
    assert(absent.offset == -1);

    for (const auto invalid : {read_pdo_torque(inputs, sizeof(inputs), absent, true),
                               read_pdo_torque(inputs, sizeof(inputs), esi, false),
                               read_pdo_torque(inputs, 9, esi, true),
                               read_pdo_torque(nullptr, sizeof(inputs), esi, true)})
        assert(!invalid.valid && invalid.value == 0);

    // A real zero measurement remains distinguishable from unavailable data.
    const uint8_t zero[] = {0, 0};
    sample = read_pdo_torque(zero, sizeof(zero), first, true);
    assert(sample.valid && sample.value == 0);
    const uint8_t minimum[] = {0, 0x80}, maximum[] = {0xff, 0x7f};
    assert(read_pdo_torque(minimum, 2, first, true).value == -32768);
    assert(read_pdo_torque(maximum, 2, first, true).value == 32767);

    PdoTorqueField malformed;
    assert(!malformed.observe(0x6077, 1, 16, 0));
    assert(!malformed.observe(0x6077, 0, 32, 0));
    assert(!malformed.observe(0x6077, 0, 16, -1));
    assert(malformed.observe(0x6077, 0, 16, 8));
    assert(!malformed.observe(0x6077, 0, 16, 10));
    puts("pdo_torque_test: PASS (ESI/reordered/absent fields, signed values, invalid WKC/size, malformed descriptors)");
}
