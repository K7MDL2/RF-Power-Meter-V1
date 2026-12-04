#pragma once

#include <RFPM_RecoveryStatus.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace RotorMigration {
constexpr char prefix[] = "RFPM_MIGRATE_V1,";
constexpr size_t nonce_size = 16;
constexpr size_t image_size = 18;

enum class Outcome { Imported, AlreadyConfigured, Invalid, Mismatch, Unavailable, Unknown };

inline int hex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// The request asserts that the sender saved and verified these exact bytes.
// Neither the assertion nor the identity is authenticated.
template <typename Stop, typename Import>
bool response(const char *request, size_t length, const uint8_t mac[6],
              bool ready, RFPM_RecoveryStatus::State &state, Stop stop, Import import,
              char *output, size_t capacity, bool &reboot_required) {
    const size_t prefix_size = sizeof(prefix) - 1;
    reboot_required = false;
    if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
        return false;
    if (!capacity) return true;
    output[0] = '\0';
    const size_t mac_offset = prefix_size + nonce_size + 1;
    const size_t image_offset = mac_offset + 12 + 1;
    bool valid = length == image_offset + image_size * 2 &&
                 request[prefix_size - 1] == ',' &&
                 request[prefix_size + nonce_size] == ',' &&
                 request[mac_offset + 12] == ',';
    for (size_t i = prefix_size; valid && i < prefix_size + nonce_size; ++i)
        valid = hex(request[i]) >= 0;
    uint8_t requested_mac[6], expected[image_size];
    for (size_t i = 0; valid && i < sizeof requested_mac; ++i) {
        int hi = hex(request[mac_offset + i * 2]), lo = hex(request[mac_offset + i * 2 + 1]);
        if (hi < 0 || lo < 0) valid = false;
        else requested_mac[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    for (size_t i = 0; valid && i < sizeof expected; ++i) {
        int hi = hex(request[image_offset + i * 2]), lo = hex(request[image_offset + i * 2 + 1]);
        if (hi < 0 || lo < 0) valid = false;
        else expected[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    const char *result = "ERROR";
    if (valid) {
        if (memcmp(mac, requested_mac, sizeof requested_mac) != 0)
            result = "WRONG_DEVICE";
        else if (ready && state == RFPM_RecoveryStatus::State::Ready)
            result = "ALREADY";
        else if (ready || (state != RFPM_RecoveryStatus::State::Blank &&
                           state != RFPM_RecoveryStatus::State::Unprovisioned))
            result = "BLOCKED";
        else {
            const RFPM_RecoveryStatus::State initial = state;
            state = RFPM_RecoveryStatus::State::Pending;
            stop();
            switch (import(expected, sizeof expected)) {
                case Outcome::Imported: result = "IMPORTED_ACK"; reboot_required = true; break;
                case Outcome::Invalid: result = "INVALID"; state = initial; break;
                case Outcome::Mismatch: result = "MISMATCH"; state = initial; break;
                case Outcome::AlreadyConfigured: result = "BLOCKED"; state = RFPM_RecoveryStatus::State::Error; break;
                case Outcome::Unavailable: result = "UNAVAILABLE"; state = RFPM_RecoveryStatus::State::Error; break;
                case Outcome::Unknown: result = "UNKNOWN"; state = RFPM_RecoveryStatus::State::Error; break;
            }
        }
    }
    int count = valid ?
        snprintf(output, capacity, "%s%.*s,%02x%02x%02x%02x%02x%02x,%s",
                 prefix, static_cast<int>(nonce_size), request + prefix_size,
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
