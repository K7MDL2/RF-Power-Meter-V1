#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace RFPM_RecoveryStatus {
enum class State { Unavailable, Blank, Unprovisioned, Pending, Error, InvalidImage, Ready,
                   RecoveryRequired };

constexpr char prefix[] = "RFPM_RECOVERY_V1,";
constexpr size_t nonce_size = 16;

inline const char *state_name(State state) {
    switch (state) {
        case State::Unavailable: return "UNAVAILABLE";
        case State::Blank: return "BLANK";
        case State::Unprovisioned: return "UNPROVISIONED";
        case State::Pending: return "PENDING";
        case State::Error: return "ERROR";
        case State::InvalidImage: return "INVALID_IMAGE";
        case State::Ready: return "READY";
        case State::RecoveryRequired: return "RECOVERY_REQUIRED";
    }
    return "ERROR";
}

inline uint32_t crc32(const char *data, size_t length) {
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint8_t>(data[i]);
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

// Returns false only for packets outside this protocol. Malformed requests
// receive an error without being passed to normal command handling.
inline bool response(const char *request, size_t length, const char *layout,
                     const uint8_t mac[6], State state, char *output, size_t capacity) {
    const size_t prefix_size = sizeof(prefix) - 1;
    if (length < prefix_size || memcmp(request, prefix, prefix_size) != 0) return false;
    if (capacity == 0) return true;
    output[0] = '\0';
    if (length && request[length - 1] == '\n') --length;
    bool valid = length == prefix_size + nonce_size;
    for (size_t i = prefix_size; valid && i < length; ++i) {
        const char c = request[i];
        valid = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
    }
    int count;
    if (valid) {
        count = snprintf(output, capacity, "RFPM_RECOVERY_V1,%.*s,%s,%02x%02x%02x%02x%02x%02x,%s",
                         static_cast<int>(nonce_size), request + prefix_size, layout,
                         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], state_name(state));
    } else {
        count = snprintf(output, capacity, "RFPM_RECOVERY_V1,ERROR");
    }
    if (count < 0 || static_cast<size_t>(count) >= capacity) {
        output[0] = '\0';
        return true;
    }
    const int suffix = snprintf(output + count, capacity - count, ",%08lx",
                                static_cast<unsigned long>(crc32(output, count)));
    if (suffix != 9 || static_cast<size_t>(suffix) >= capacity - count) output[0] = '\0';
    return true;
}
}
