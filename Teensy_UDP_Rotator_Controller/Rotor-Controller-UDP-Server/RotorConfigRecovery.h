#pragma once

#include "RotorMigration.h"

namespace RotorConfigRecovery {
constexpr char prefix[] = "RFPM_CONFIG_RECOVERY_V1,";

enum class Outcome { Resolved, Recovered, Unchanged, Unknown, Invalid, RecoveryRequired };

template <typename ResolveInterrupted, typename RecoverInvalid>
bool response(const char *request, size_t length, const uint8_t mac[6],
              bool &ready, RFPM_RecoveryStatus::State &state,
              ResolveInterrupted resolve_interrupted, RecoverInvalid recover_invalid,
              char *output, size_t capacity, bool &reboot_required) {
    const size_t prefix_size = sizeof(prefix) - 1;
    reboot_required = false;
    if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
        return false;
    if (!capacity) return true;
    output[0] = '\0';

    const size_t nonce_start = prefix_size;
    const size_t mac_start = nonce_start + RotorMigration::nonce_size + 1;
    const size_t operation_start = mac_start + 12 + 1;
    bool valid = length >= nonce_start + RotorMigration::nonce_size &&
                 request[prefix_size - 1] == ',';
    for (size_t i = nonce_start; valid && i < nonce_start + RotorMigration::nonce_size; ++i)
        valid = RotorMigration::hex(request[i]) >= 0;

    uint8_t requested_mac[6] = {};
    char operation[16] = {};
    size_t operation_length = 0;
    if (valid) {
        if (length == nonce_start + RotorMigration::nonce_size + 4 &&
            memcmp(request + nonce_start + RotorMigration::nonce_size, ",CAP", 4) == 0) {
            operation_length = 3;
            memcpy(operation, "CAP", 3);
        } else {
            if (length < operation_start || request[nonce_start + RotorMigration::nonce_size] != ',' ||
                request[mac_start + 12] != ',')
                valid = false;
            if (valid)
                valid = true;
            for (size_t i = 0; valid && i < sizeof requested_mac; ++i) {
                const int hi = RotorMigration::hex(request[mac_start + i * 2]);
                const int lo = RotorMigration::hex(request[mac_start + i * 2 + 1]);
                if (hi < 0 || lo < 0) valid = false;
                else requested_mac[i] = static_cast<uint8_t>((hi << 4) | lo);
            }
            if (valid) {
                operation_length = length - operation_start;
                if (operation_length >= sizeof operation) valid = false;
                else memcpy(operation, request + operation_start, operation_length);
            }
        }
    }

    const char *result = "ERROR";
    if (valid) {
        if (memcmp(mac, requested_mac, sizeof requested_mac) != 0 &&
            memcmp(operation, "CAP", 3) != 0)
            result = "WRONG_DEVICE";
        else if (operation_length == 3 && memcmp(operation, "CAP", 3) == 0) {
            result = "CAPABLE";
        } else if (state != RFPM_RecoveryStatus::State::RecoveryRequired &&
                   state != RFPM_RecoveryStatus::State::InvalidImage) {
            result = "INTERLOCK";
        } else if (operation_length == 8 && memcmp(operation, "KEEP_NEW", 8) == 0) {
            ready = false;
            state = RFPM_RecoveryStatus::State::Pending;
            const Outcome outcome = resolve_interrupted(true);
            if (outcome == Outcome::Resolved) {
                result = "RESOLVED_ACK";
                reboot_required = true;
            } else if (outcome == Outcome::Unchanged) {
                state = RFPM_RecoveryStatus::State::RecoveryRequired;
                ready = false;
                result = "UNCHANGED";
            } else {
                state = RFPM_RecoveryStatus::State::Error;
                result = "UNKNOWN";
            }
        } else if (operation_length == 8 && memcmp(operation, "KEEP_OLD", 8) == 0) {
            ready = false;
            state = RFPM_RecoveryStatus::State::Pending;
            const Outcome outcome = resolve_interrupted(false);
            if (outcome == Outcome::Resolved) {
                result = "RESOLVED_ACK";
                reboot_required = true;
            } else if (outcome == Outcome::Unchanged) {
                state = RFPM_RecoveryStatus::State::RecoveryRequired;
                ready = false;
                result = "UNCHANGED";
            } else {
                state = RFPM_RecoveryStatus::State::Error;
                result = "UNKNOWN";
            }
        } else if (operation_length == 9 && memcmp(operation, "REPAIR_V", 8) == 0 &&
                   operation[8] >= '1' && operation[8] <= '5') {
            ready = false;
            state = RFPM_RecoveryStatus::State::Pending;
            const Outcome outcome = recover_invalid(static_cast<size_t>(operation[8] - '0'));
            if (outcome == Outcome::Recovered) {
                result = "RECOVERED_ACK";
                reboot_required = true;
            } else if (outcome == Outcome::RecoveryRequired) {
                state = RFPM_RecoveryStatus::State::InvalidImage;
                result = "RECOVERY_REQUIRED";
            } else {
                state = RFPM_RecoveryStatus::State::Error;
                result = "UNKNOWN";
            }
        } else {
            result = "INVALID";
        }
    }

    char nonce[RotorMigration::nonce_size + 1];
    memcpy(nonce, request + nonce_start, RotorMigration::nonce_size);
    nonce[RotorMigration::nonce_size] = '\0';
    const int count = valid ?
        snprintf(output, capacity, "%s%s,%02x%02x%02x%02x%02x%02x,%s",
                 prefix, nonce, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], result) :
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
