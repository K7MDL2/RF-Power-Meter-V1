#pragma once

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace RFPM_RestoreValidation {
enum class Issue {
    None, InvalidSize, Uninitialized, InvalidBandIndex, InvalidNumericSetting,
    UnterminatedBandName, NonFiniteCalibration, ZeroSlope, EqualRotatorEndpoints
};

struct Result {
    Issue issue;
    size_t offset;
};

inline Result result(Issue issue, size_t offset) { return {issue, offset}; }

inline bool numeric_setting(const uint8_t *bytes) {
    char text[5];
    memcpy(text, bytes, 4);
    text[4] = '\0';
    char *end;
    const float value = strtof(text, &end);
    if (end == text || !isfinite(value)) return false;
    while (isspace(static_cast<unsigned char>(*end))) ++end;
    return *end == '\0';
}

inline uint32_t little_u32(const uint8_t *bytes) {
    return static_cast<uint32_t>(bytes[0]) |
           (static_cast<uint32_t>(bytes[1]) << 8) |
           (static_cast<uint32_t>(bytes[2]) << 16) |
           (static_cast<uint32_t>(bytes[3]) << 24);
}

// These checks cover known structural hazards in the meter-v1 layout only.
inline Result meter_v1(const uint8_t *image, size_t size) {
    if (image == nullptr || size != 904) return result(Issue::InvalidSize, 0);
    if (image[0] != 'G') return result(Issue::Uninitialized, 0);
    if (image[3] >= 21) return result(Issue::InvalidBandIndex, 3);

    const size_t numeric_offsets[] = {5, 9, 23, 27, 32, 36, 40, 44};
    for (size_t offset : numeric_offsets)
        if (!numeric_setting(image + offset)) return result(Issue::InvalidNumericSetting, offset);

    for (size_t band = 0; band < 21; ++band) {
        const size_t base = 64 + band * 40;
        if (memchr(image + base, '\0', 12) == nullptr)
            return result(Issue::UnterminatedBandName, base);
        for (size_t field = 12; field <= 32; field += 4) {
            const uint32_t bits = little_u32(image + base + field);
            if ((bits & 0x7f800000u) == 0x7f800000u)
                return result(Issue::NonFiniteCalibration, base + field);
            if ((field == 16 || field == 28) && (bits & 0x7fffffffu) == 0)
                return result(Issue::ZeroSlope, base + field);
        }
    }
    return result(Issue::None, 0);
}

// Equal ADC endpoints cause division by zero in rotor_position_counts().
inline Result rotator_v1(const uint8_t *image, size_t size) {
    if (image == nullptr || size != 18) return result(Issue::InvalidSize, 0);
    if (image[0] != 'G') return result(Issue::Uninitialized, 0);
    if (image[2] == image[4] && image[3] == image[5])
        return result(Issue::EqualRotatorEndpoints, 2);
    return result(Issue::None, 0);
}
}
