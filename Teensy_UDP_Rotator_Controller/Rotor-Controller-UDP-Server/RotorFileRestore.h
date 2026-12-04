#pragma once

#include "RotorMigration.h"

namespace RotorFileRestore {
constexpr char prefix[] = "RFPM_FILE_RESTORE_V1,";
constexpr size_t image_size = RotorMigration::image_size;

enum class Outcome { Restored, Unchanged, Unknown };

inline bool decode(const char *text, uint8_t *bytes, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        const int hi = RotorMigration::hex(text[2 * i]);
        const int lo = RotorMigration::hex(text[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        bytes[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

// The request asserts that the current image was backed up. It is not authenticated.
template <typename Validate, typename Stop, typename Restore>
bool response(const char *request, size_t length, const uint8_t mac[6],
              bool &ready, RFPM_RecoveryStatus::State &state, const uint8_t current[image_size],
              Validate validate, Stop stop, Restore restore, char *output, size_t capacity,
              bool &reboot_required) {
    const size_t prefix_size = sizeof(prefix) - 1;
    reboot_required = false;
    if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
        return false;
    if (!capacity) return true;
    output[0] = '\0';
    const size_t mac_offset = prefix_size + RotorMigration::nonce_size + 1;
    const size_t current_offset = mac_offset + 12 + 1;
    const size_t candidate_offset = current_offset + image_size * 2 + 1;
    const bool probe = length == prefix_size + RotorMigration::nonce_size + 4 &&
                       memcmp(request + prefix_size + RotorMigration::nonce_size, ",CAP", 4) == 0;
    bool valid = length >= prefix_size && request[prefix_size - 1] == ',' &&
                 (probe || (length == candidate_offset + image_size * 2 &&
                            request[prefix_size + RotorMigration::nonce_size] == ',' &&
                            request[mac_offset + 12] == ',' &&
                            request[current_offset + image_size * 2] == ','));
    for (size_t i = prefix_size; valid && i < prefix_size + RotorMigration::nonce_size; ++i)
        valid = RotorMigration::hex(request[i]) >= 0;
    uint8_t requested_mac[6], expected[image_size], candidate[image_size];
    if (valid && !probe)
        valid = decode(request + mac_offset, requested_mac, sizeof requested_mac) &&
                decode(request + current_offset, expected, sizeof expected) &&
                decode(request + candidate_offset, candidate, sizeof candidate);
    const char *result = "ERROR";
    if (valid && probe) {
        result = "CAPABLE";
    } else if (valid) {
        if (memcmp(mac, requested_mac, sizeof requested_mac) != 0) result = "WRONG_DEVICE";
        else if (!ready || state != RFPM_RecoveryStatus::State::Ready) result = "BLOCKED";
        else if (memcmp(current, expected, sizeof expected) != 0) result = "MISMATCH";
        else if (!validate(candidate, sizeof candidate)) result = "INVALID";
        else {
            ready = false;
            state = RFPM_RecoveryStatus::State::Pending;
            stop();
            const Outcome outcome = restore(expected, candidate, sizeof candidate);
            if (outcome == Outcome::Restored) {
                result = "RESTORED_ACK";
                reboot_required = true;
            } else if (outcome == Outcome::Unchanged) {
                state = RFPM_RecoveryStatus::State::Ready;
                ready = true;
                result = "UNCHANGED";
            } else {
                state = RFPM_RecoveryStatus::State::Error;
                result = "UNKNOWN";
            }
        }
    }
    const int count = valid ?
        snprintf(output, capacity, "%s%.*s,%02x%02x%02x%02x%02x%02x,%s",
                 prefix, static_cast<int>(RotorMigration::nonce_size), request + prefix_size,
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], result) :
        snprintf(output, capacity, "%sERROR", prefix);
    if (count < 0 || static_cast<size_t>(count) >= capacity) {
        output[0] = '\0';
        return true;
    }
    const int suffix = snprintf(output + count, capacity - count, ",%08lx",
        static_cast<unsigned long>(RFPM_RecoveryStatus::crc32(output, count)));
    if (suffix != 9 || static_cast<size_t>(suffix) >= capacity - count) output[0] = '\0';
    return true;
}
}
