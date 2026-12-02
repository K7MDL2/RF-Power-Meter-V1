#include "RFPM_EEPROMRestore.h"
#include "RFPM_RestoreValidation.h"
#include <cassert>
#include <cstring>

using namespace RFPM_RestoreValidation;

void put_bits(uint8_t *bytes, uint32_t bits) {
    for (size_t i = 0; i < 4; ++i) bytes[i] = static_cast<uint8_t>(bits >> (8 * i));
}

int main() {
    uint8_t meter[904] = {};
    meter[0] = 'G';
    meter[3] = 20;
    const size_t numeric_offsets[] = {5, 9, 23, 27, 32, 36, 40, 44};
    for (size_t offset : numeric_offsets) std::memcpy(meter + offset, "1.00", 4);
    for (size_t band = 0; band < 21; ++band) {
        const size_t base = 64 + band * 40;
        meter[base] = 'A';
        for (size_t field = 12; field <= 32; field += 4)
            put_bits(meter + base + field, 0x3f800000u);
    }
    assert(meter_v1(meter, sizeof meter).issue == Issue::None);
    {
        RFPM_EEPROMRestore<904> staged;
        assert(staged.begin_staging(sizeof meter, sizeof meter));
        for (size_t offset = 0; offset < sizeof meter; offset += 64) {
            const size_t count = sizeof meter - offset < 64 ? sizeof meter - offset : 64;
            assert(staged.stage_chunk(offset, meter + offset, count));
            assert(staged.stage_chunk(offset, meter + offset, count));
        }
        assert(staged.finish_staging(0x5dcb9bceu, [](const uint8_t *image, size_t size) {
            return meter_v1(image, size).issue == Issue::None;
        }));
        assert(staged.state() == RFPM_EEPROMRestore<904>::State::Staged);
    }
    assert(meter_v1(nullptr, sizeof meter).issue == Issue::InvalidSize);
    assert(meter_v1(meter, sizeof meter - 1).issue == Issue::InvalidSize);
    meter[0] = 'S';
    assert(meter_v1(meter, sizeof meter).issue == Issue::Uninitialized);
    meter[0] = 'G';
    meter[3] = 21;
    assert(meter_v1(meter, sizeof meter).issue == Issue::InvalidBandIndex);
    meter[3] = 20;
    for (size_t offset : numeric_offsets) {
        std::memcpy(meter + offset, "oops", 4);
        Result invalid = meter_v1(meter, sizeof meter);
        assert(invalid.issue == Issue::InvalidNumericSetting && invalid.offset == offset);
        std::memcpy(meter + offset, "1.00", 4);
    }
    std::memcpy(meter + 5, " 1.0", 4);
    std::memcpy(meter + 9, "nan ", 4);
    assert(meter_v1(meter, sizeof meter).issue == Issue::InvalidNumericSetting);
    std::memcpy(meter + 9, "1.00", 4);
    const size_t last = 64 + 20 * 40;
    std::memset(meter + last, 'A', 12);
    Result invalid = meter_v1(meter, sizeof meter);
    assert(invalid.issue == Issue::UnterminatedBandName && invalid.offset == last);
    meter[last + 11] = 0;
    put_bits(meter + last + 12, 0x7f800000u);
    invalid = meter_v1(meter, sizeof meter);
    assert(invalid.issue == Issue::NonFiniteCalibration && invalid.offset == last + 12);
    put_bits(meter + last + 12, 0x3f800000u);
    put_bits(meter + last + 28, 0x80000000u);
    invalid = meter_v1(meter, sizeof meter);
    assert(invalid.issue == Issue::ZeroSlope && invalid.offset == last + 28);
    RFPM_EEPROMRestore<904> restore;
    assert(!restore.stage(meter, sizeof meter, sizeof meter,
                          [](const uint8_t *image, size_t size) {
                              return meter_v1(image, size).issue == Issue::None;
                          }));
    assert(restore.state() == RFPM_EEPROMRestore<904>::State::Empty);
    put_bits(meter + last + 28, 0xbf800000u);
    assert(restore.stage(meter, sizeof meter, sizeof meter,
                         [](const uint8_t *image, size_t size) {
                             return meter_v1(image, size).issue == Issue::None;
                         }));

    uint8_t rotator[18] = {};
    rotator[0] = 'G';
    rotator[2] = 1;
    assert(rotator_v1(rotator, sizeof rotator).issue == Issue::None);
    {
        RFPM_EEPROMRestore<18> staged;
        assert(staged.begin_staging(sizeof rotator, sizeof rotator));
        assert(staged.stage_chunk(0, rotator, sizeof rotator));
        assert(staged.finish_staging(0x92d024d8u, [](const uint8_t *image, size_t size) {
            return rotator_v1(image, size).issue == Issue::None;
        }));
        assert(staged.state() == RFPM_EEPROMRestore<18>::State::Staged);
    }
    assert(rotator_v1(nullptr, sizeof rotator).issue == Issue::InvalidSize);
    assert(rotator_v1(rotator, sizeof rotator - 1).issue == Issue::InvalidSize);
    rotator[0] = 0;
    assert(rotator_v1(rotator, sizeof rotator).issue == Issue::Uninitialized);
    rotator[0] = 'G';
    rotator[4] = 1;
    invalid = rotator_v1(rotator, sizeof rotator);
    assert(invalid.issue == Issue::EqualRotatorEndpoints && invalid.offset == 2);
    rotator[5] = 1;
    assert(rotator_v1(rotator, sizeof rotator).issue == Issue::None);
}
