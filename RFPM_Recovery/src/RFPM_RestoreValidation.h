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

inline void store_little_u32(uint8_t *bytes, uint32_t value) {
    bytes[0] = static_cast<uint8_t>(value & 0xffu);
    bytes[1] = static_cast<uint8_t>((value >> 8) & 0xffu);
    bytes[2] = static_cast<uint8_t>((value >> 16) & 0xffu);
    bytes[3] = static_cast<uint8_t>((value >> 24) & 0xffu);
}

inline bool band_name_equals(const uint8_t *slot, const char *expected) {
    const size_t len = strlen(expected);
    return len < 12 && memcmp(slot, expected, len) == 0 && slot[len] == '\0';
}

inline bool band_name_all_ff(const uint8_t *slot) {
    for (size_t i = 0; i < 12; ++i) {
        if (slot[i] != 0xffu) return false;
    }
    return true;
}

inline void write_band_name(uint8_t *slot, const char *name) {
    memset(slot, 0, 12);
    const size_t len = strlen(name);
    memcpy(slot, name, len < 11 ? len : 11);
}

// Deterministically repair known legacy meter-v1 hazards (11-band to 21-band
// remapping, NaN/Inf calibration values, zero slopes, invalid numeric fields,
// out-of-range band index, and unterminated/0xFF band names) so migration can
// succeed without dividing by zero or producing NaN at runtime.
// Leaves invalid size or uninitialized (image[0] != 'G') images untouched.
inline size_t sanitize_legacy_meter_v1(uint8_t *image, size_t size) {
    if (image == nullptr || size != 904 || image[0] != 'G') return 0;
    size_t repairs = 0;

    // Detect legacy 11-band layout: slot 0 is HF, slot 1 is 50MHz/6M, and
    // slots 11..20 have uninitialized 0xFF names.
    bool legacy_11band = band_name_equals(image + 64, "HF") &&
                         (band_name_equals(image + 64 + 40, "50MHz") ||
                          band_name_equals(image + 64 + 40, "6M"));
    if (legacy_11band) {
        for (size_t band = 11; band < 21; ++band) {
            if (!band_name_all_ff(image + 64 + band * 40)) {
                legacy_11band = false;
                break;
            }
        }
    }
    if (legacy_11band) {
        static const char *const hf_names[10] = {
            "160M", "80M", "60M", "40M", "30M", "20M", "17M", "15M", "12M", "10M"
        };
        static const char *const vhf_names[10] = {
            "6M", "2M", "1.25M", "70cm", "33cm", "23cm", "13cm", "9cm", "6cm", "3cm"
        };
        // Move old bands 1..10 (50MHz..10GHz) into 21-band slots 11..20 (6M..3cm).
        for (size_t i = 0; i < 10; ++i) {
            const uint8_t *src = image + 64 + (1 + i) * 40;
            uint8_t *dst = image + 64 + (11 + i) * 40;
            memcpy(dst, src, 40);
            write_band_name(dst, vhf_names[i]);
        }
        // Populate 160M..10M (slots 1..10) with HF (slot 0) calibration & decoder data.
        const uint8_t *hf = image + 64;
        for (size_t i = 0; i < 10; ++i) {
            uint8_t *dst = image + 64 + (1 + i) * 40;
            memcpy(dst, hf, 40);
            write_band_name(dst, hf_names[i]);
        }
        // Remap selected band index from 11-band numbering to 21-band numbering.
        if (image[3] >= 1 && image[3] <= 10) {
            image[3] = static_cast<uint8_t>(image[3] + 10);
        } else if (image[3] >= 11) {
            image[3] = 0;
        }
        ++repairs;
    }

    if (image[3] >= 21) {
        image[3] = 0;
        ++repairs;
    }

    const size_t numeric_offsets[] = {5, 9, 23, 27, 32, 36, 40, 44};
    for (size_t offset : numeric_offsets) {
        if (!numeric_setting(image + offset)) {
            memcpy(image + offset, "1.00", 4);
            ++repairs;
        }
    }

    // Nominal AD8307 log-detector slope (-0.025f, IEEE-754 0xBCCCCCCD)
    const uint32_t default_slope_bits = 0xbccccccdu;
    for (size_t band = 0; band < 21; ++band) {
        const size_t base = 64 + band * 40;
        if (memchr(image + base, '\0', 12) == nullptr) {
            if (band_name_all_ff(image + base)) {
                write_band_name(image + base, "UNUSED");
            } else {
                image[base + 11] = '\0';
            }
            ++repairs;
        }
        for (size_t field = 12; field <= 32; field += 4) {
            const uint32_t bits = little_u32(image + base + field);
            const bool non_finite = (bits & 0x7f800000u) == 0x7f800000u;
            const bool is_slope = (field == 16 || field == 28);
            const bool zero_slope = is_slope && (bits & 0x7fffffffu) == 0;
            if (non_finite || zero_slope) {
                store_little_u32(image + base + field, is_slope ? default_slope_bits : 0u);
                ++repairs;
            }
        }
    }
    return repairs;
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
