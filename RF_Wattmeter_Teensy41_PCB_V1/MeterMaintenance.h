#pragma once

#include <RFPM_CRC32.h>
#include <RFPM_RecoveryStatus.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace MeterMaintenance {
constexpr size_t image_size = 904;
constexpr size_t nonce_size = 16;
constexpr uint32_t session_timeout_ms = 15000;

inline int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

inline bool decode_hex(const char *text, uint8_t *bytes, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        const int hi = hex_digit(text[2 * i]);
        const int lo = hex_digit(text[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        bytes[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

inline bool decode_u32_hex(const char *text, uint32_t &value) {
    uint32_t out = 0;
    for (size_t i = 0; i < 8; ++i) {
        const int d = hex_digit(text[i]);
        if (d < 0) return false;
        out = (out << 4) | static_cast<uint32_t>(d);
    }
    value = out;
    return true;
}

inline bool valid_nonce(const char *nonce) {
    for (size_t i = 0; i < nonce_size; ++i) {
        if (hex_digit(nonce[i]) < 0) return false;
    }
    return true;
}

inline void append_crc(char *output, size_t capacity, int count) {
    if (count < 0 || static_cast<size_t>(count) >= capacity) {
        if (capacity) output[0] = '\0';
        return;
    }
    const int suffix = snprintf(
        output + count, capacity - count, ",%08lx",
        static_cast<unsigned long>(RFPM_RecoveryStatus::crc32(output, static_cast<size_t>(count))));
    if (suffix != 9 || static_cast<size_t>(suffix) >= capacity - count) output[0] = '\0';
}

inline void format_status_reply(char *output, size_t capacity, const char *prefix,
                                const char *nonce, const uint8_t mac[6], const char *status) {
    const int count = snprintf(
        output, capacity, "%s%.*s,%02x%02x%02x%02x%02x%02x,%s",
        prefix, static_cast<int>(nonce_size), nonce,
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], status);
    append_crc(output, capacity, count);
}

inline void format_error_reply(char *output, size_t capacity, const char *prefix) {
    const int count = snprintf(output, capacity, "%sERROR", prefix);
    append_crc(output, capacity, count);
}
}  // namespace MeterMaintenance

// Chunked read-only history snapshot: RFPM_METER_HISTORY_V1,<1..5>,<START|GET|CLOSE>,<nonce>[,<offset>]
namespace MeterHistory {
constexpr char prefix[] = "RFPM_METER_HISTORY_V1,";
constexpr size_t chunk_size = 64;

template <typename Address>
class Session {
public:
    Session() : active_(false), version_(0), port_(0), last_ms_(0), image_{} {
        nonce_[0] = '\0';
    }

    void cancel() { active_ = false; }

    template <typename Load>
    bool handle(const char *request, size_t length, const Address &address, uint16_t port,
                uint32_t now, bool allowed, const uint8_t mac[6], const char *firmware,
                Load load, char *output, size_t capacity) {
        const size_t prefix_size = sizeof(prefix) - 1;
        if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
            return false;
        if (!capacity) return true;
        output[0] = '\0';
        if (active_ && static_cast<uint32_t>(now - last_ms_) >= MeterMaintenance::session_timeout_ms)
            active_ = false;
        if (length < prefix_size + 2 || request[prefix_size - 1] != ',' ||
            request[prefix_size] < '1' || request[prefix_size] > '5' ||
            request[prefix_size + 1] != ',' || strlen(request) != length) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        const size_t version = static_cast<size_t>(request[prefix_size] - '0');
        const char *command = request + prefix_size + 2;
        const char *separator = strchr(command, ',');
        if (!separator ||
            static_cast<size_t>(request + length - (separator + 1)) < MeterMaintenance::nonce_size ||
            !MeterMaintenance::valid_nonce(separator + 1)) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        const char *nonce = separator + 1;
        const char *argument = nonce + MeterMaintenance::nonce_size;
        const size_t command_size = static_cast<size_t>(separator - command);
        const bool start = command_size == 5 && memcmp(command, "START", 5) == 0;
        const bool get = command_size == 3 && memcmp(command, "GET", 3) == 0;
        const bool close = command_size == 5 && memcmp(command, "CLOSE", 5) == 0;
        if ((!start && !get && !close) || ((start || close) && *argument != '\0')) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        if (!allowed) {
            format_status(output, capacity, version, nonce, "INTERLOCK");
            return true;
        }
        if (active_ && (!(address == address_) || port != port_ || version != version_ ||
                        memcmp(nonce, nonce_, MeterMaintenance::nonce_size) != 0)) {
            format_status(output, capacity, version, nonce, "BUSY");
            return true;
        }
        if (!active_) {
            if (!start) {
                format_status(output, capacity, version, nonce, "EXPIRED");
                return true;
            }
            if (!load(version, image_, sizeof image_)) {
                format_status(output, capacity, version, nonce, "UNAVAILABLE");
                return true;
            }
            address_ = address;
            port_ = port;
            version_ = version;
            memcpy(nonce_, nonce, MeterMaintenance::nonce_size);
            nonce_[MeterMaintenance::nonce_size] = '\0';
            active_ = true;
        }
        last_ms_ = now;
        if (close) {
            active_ = false;
            format_status(output, capacity, version, nonce, "CLOSED");
            return true;
        }
        if (start) {
            format_status(output, capacity, version, nonce, "READY");
            return true;
        }
        if (*argument != ',') {
            format_status(output, capacity, version, nonce, "BAD_OFFSET");
            return true;
        }
        size_t offset = 0;
        const char *digits = argument + 1;
        if (!*digits) {
            format_status(output, capacity, version, nonce, "BAD_OFFSET");
            return true;
        }
        for (const char *p = digits; *p; ++p) {
            if (*p < '0' || *p > '9' || offset > MeterMaintenance::image_size) {
                format_status(output, capacity, version, nonce, "BAD_OFFSET");
                return true;
            }
            offset = offset * 10 + static_cast<size_t>(*p - '0');
        }
        if (offset >= MeterMaintenance::image_size || offset % chunk_size != 0) {
            format_status(output, capacity, version, nonce, "BAD_OFFSET");
            return true;
        }
        format_chunk(output, capacity, version, nonce, offset, mac, firmware);
        return true;
    }

private:
    static void format_status(char *output, size_t capacity, size_t version,
                              const char *nonce, const char *status) {
        const int count = snprintf(
            output, capacity, "%s%lu,%.*s,%s", prefix, static_cast<unsigned long>(version),
            static_cast<int>(MeterMaintenance::nonce_size), nonce, status);
        MeterMaintenance::append_crc(output, capacity, count);
    }

    void format_chunk(char *output, size_t capacity, size_t version, const char *nonce,
                      size_t offset, const uint8_t mac[6], const char *firmware) const {
        char message[256];
        const int count = snprintf(
            message, sizeof message,
            "%s%lu,%.*s,DATA,meter-file-v1,%s,%02x%02x%02x%02x%02x%02x,%lu,%lu,",
            prefix, static_cast<unsigned long>(version),
            static_cast<int>(MeterMaintenance::nonce_size), nonce, firmware,
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            static_cast<unsigned long>(MeterMaintenance::image_size),
            static_cast<unsigned long>(offset));
        if (count < 0 || static_cast<size_t>(count) >= sizeof message) {
            output[0] = '\0';
            return;
        }
        const size_t len = MeterMaintenance::image_size - offset < chunk_size ?
                           MeterMaintenance::image_size - offset : chunk_size;
        if (static_cast<size_t>(count) + len * 2 >= sizeof message) {
            output[0] = '\0';
            return;
        }
        const char hex[] = "0123456789abcdef";
        for (size_t i = 0; i < len; ++i) {
            message[count + i * 2] = hex[image_[offset + i] >> 4];
            message[count + i * 2 + 1] = hex[image_[offset + i] & 15];
        }
        message[count + len * 2] = '\0';
        const int copied = snprintf(output, capacity, "%s", message);
        MeterMaintenance::append_crc(output, capacity, copied);
    }

    bool active_;
    size_t version_;
    Address address_;
    uint16_t port_;
    uint32_t last_ms_;
    char nonce_[MeterMaintenance::nonce_size + 1];
    uint8_t image_[MeterMaintenance::image_size];
};
}  // namespace MeterHistory

// Explicit legacy EEPROM migration: RFPM_METER_MIGRATE_V1,<nonce>,<mac12>,<crc8>
namespace MeterMigration {
constexpr char prefix[] = "RFPM_METER_MIGRATE_V1,";

enum class Outcome { Imported, AlreadyConfigured, Invalid, Mismatch, Unavailable, Unknown };

// The request asserts that the sender saved and verified the legacy EEPROM image
// matching the expected CRC32. Neither the assertion nor identity is authenticated.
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
    const size_t nonce_offset = prefix_size;
    const size_t mac_offset = nonce_offset + MeterMaintenance::nonce_size + 1;
    const size_t crc_offset = mac_offset + 12 + 1;
    bool valid = length == crc_offset + 8 &&
                 request[prefix_size - 1] == ',' &&
                 request[nonce_offset + MeterMaintenance::nonce_size] == ',' &&
                 request[mac_offset + 12] == ',' &&
                 MeterMaintenance::valid_nonce(request + nonce_offset);
    uint8_t requested_mac[6] = {};
    uint32_t expected_crc = 0;
    if (valid) {
        valid = MeterMaintenance::decode_hex(request + mac_offset, requested_mac, sizeof requested_mac) &&
                MeterMaintenance::decode_u32_hex(request + crc_offset, expected_crc);
    }
    if (!valid) {
        MeterMaintenance::format_error_reply(output, capacity, prefix);
        return true;
    }
    const char *result = "ERROR";
    if (memcmp(mac, requested_mac, sizeof requested_mac) != 0) {
        result = "WRONG_DEVICE";
    } else if (ready && state == RFPM_RecoveryStatus::State::Ready) {
        result = "ALREADY";
    } else if (ready || (state != RFPM_RecoveryStatus::State::Blank &&
                         state != RFPM_RecoveryStatus::State::Unprovisioned)) {
        result = "BLOCKED";
    } else {
        const RFPM_RecoveryStatus::State initial = state;
        state = RFPM_RecoveryStatus::State::Pending;
        stop();
        switch (import(expected_crc)) {
            case Outcome::Imported: result = "IMPORTED_ACK"; reboot_required = true; break;
            case Outcome::Invalid: result = "INVALID"; state = initial; break;
            case Outcome::Mismatch: result = "MISMATCH"; state = initial; break;
            case Outcome::AlreadyConfigured: result = "BLOCKED"; state = RFPM_RecoveryStatus::State::Error; break;
            case Outcome::Unavailable: result = "UNAVAILABLE"; state = RFPM_RecoveryStatus::State::Error; break;
            case Outcome::Unknown: result = "UNKNOWN"; state = RFPM_RecoveryStatus::State::Error; break;
        }
    }
    MeterMaintenance::format_status_reply(output, capacity, prefix, request + nonce_offset, mac, result);
    return true;
}
}  // namespace MeterMigration

// Chunked RAM-staged file restore: RFPM_METER_RESTORE_V1,...
// Flash is never modified until COMMIT validates the full 904-byte image.
namespace MeterFileRestore {
constexpr char prefix[] = "RFPM_METER_RESTORE_V1,";
constexpr size_t chunk_size = 32;

enum class Outcome { Restored, Unchanged, Unknown };

template <typename Address>
class Session {
public:
    Session() : active_(false), port_(0), last_ms_(0), expected_before_crc_(0),
                expected_candidate_crc_(0), received_(0), candidate_{} {
        nonce_[0] = '\0';
    }

    void cancel() { active_ = false; }

    template <typename Validate, typename ActiveCrc, typename Restore>
    bool handle(const char *request, size_t length, const Address &address, uint16_t port,
                uint32_t now, const uint8_t mac[6], bool ready,
                RFPM_RecoveryStatus::State &state, Validate validate, ActiveCrc active_crc,
                Restore restore, char *output, size_t capacity, bool &reboot_required) {
        const size_t prefix_size = sizeof(prefix) - 1;
        reboot_required = false;
        if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
            return false;
        if (!capacity) return true;
        output[0] = '\0';
        if (active_ && static_cast<uint32_t>(now - last_ms_) >= MeterMaintenance::session_timeout_ms)
            active_ = false;
        const size_t nonce_offset = prefix_size;
        if (length < nonce_offset + MeterMaintenance::nonce_size + 2 ||
            request[prefix_size - 1] != ',' ||
            request[nonce_offset + MeterMaintenance::nonce_size] != ',' ||
            !MeterMaintenance::valid_nonce(request + nonce_offset) ||
            strlen(request) != length) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        const char *nonce = request + nonce_offset;
        const char *rest = nonce + MeterMaintenance::nonce_size + 1;
        const size_t rest_len = length - static_cast<size_t>(rest - request);

        if (rest_len == 3 && memcmp(rest, "CAP", 3) == 0) {
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "CAPABLE");
            return true;
        }
        if (rest_len == 5 && memcmp(rest, "ABORT", 5) == 0) {
            if (active_ && (!(address == address_) || port != port_ ||
                            memcmp(nonce, nonce_, MeterMaintenance::nonce_size) != 0)) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BUSY");
                return true;
            }
            active_ = false;
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "ABORTED");
            return true;
        }

        // CHUNK,<offset>,<hex>
        if (rest_len > 6 && memcmp(rest, "CHUNK,", 6) == 0) {
            if (!active_) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "EXPIRED");
                return true;
            }
            if (!(address == address_) || port != port_ ||
                memcmp(nonce, nonce_, MeterMaintenance::nonce_size) != 0) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BUSY");
                return true;
            }
            const char *offset_str = rest + 6;
            const char *comma = strchr(offset_str, ',');
            if (!comma || comma == offset_str) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BAD_OFFSET");
                return true;
            }
            size_t offset = 0;
            for (const char *p = offset_str; p < comma; ++p) {
                if (*p < '0' || *p > '9' || offset > MeterMaintenance::image_size) {
                    MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BAD_OFFSET");
                    return true;
                }
                offset = offset * 10 + static_cast<size_t>(*p - '0');
            }
            const char *hex = comma + 1;
            const size_t hex_len = length - static_cast<size_t>(hex - request);
            const size_t expected_bytes =
                offset < MeterMaintenance::image_size
                    ? (MeterMaintenance::image_size - offset < chunk_size
                           ? MeterMaintenance::image_size - offset
                           : chunk_size)
                    : 0;
            if (offset >= MeterMaintenance::image_size || offset % chunk_size != 0 ||
                offset > received_ || hex_len != expected_bytes * 2) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BAD_OFFSET");
                return true;
            }
            uint8_t chunk[chunk_size];
            if (!MeterMaintenance::decode_hex(hex, chunk, expected_bytes)) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "INVALID");
                return true;
            }
            if (offset < received_) {
                if (memcmp(candidate_ + offset, chunk, expected_bytes) != 0) {
                    MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "MISMATCH");
                    return true;
                }
            } else {
                memcpy(candidate_ + offset, chunk, expected_bytes);
                received_ += expected_bytes;
            }
            last_ms_ = now;
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "ACK");
            return true;
        }

        // <mac12>,BEGIN,<before_crc8>,<cand_crc8>  or  <mac12>,COMMIT,<before_crc8>,<cand_crc8>
        if (rest_len < 14 || rest[12] != ',') {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        uint8_t requested_mac[6] = {};
        if (!MeterMaintenance::decode_hex(rest, requested_mac, sizeof requested_mac)) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        const char *op = rest + 13;
        const size_t op_len = rest_len - 13;
        const bool is_begin = op_len == 23 && memcmp(op, "BEGIN,", 6) == 0 && op[14] == ',';
        const bool is_commit = op_len == 24 && memcmp(op, "COMMIT,", 7) == 0 && op[15] == ',';
        if (!is_begin && !is_commit) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        uint32_t before_crc = 0, cand_crc = 0;
        const size_t crc_start = is_begin ? 6 : 7;
        if (!MeterMaintenance::decode_u32_hex(op + crc_start, before_crc) ||
            !MeterMaintenance::decode_u32_hex(op + crc_start + 9, cand_crc)) {
            MeterMaintenance::format_error_reply(output, capacity, prefix);
            return true;
        }
        if (memcmp(mac, requested_mac, sizeof requested_mac) != 0) {
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "WRONG_DEVICE");
            return true;
        }
        if (!ready || state != RFPM_RecoveryStatus::State::Ready) {
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BLOCKED");
            return true;
        }
        uint32_t live_crc = 0;
        if (!active_crc(live_crc) || live_crc != before_crc) {
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "MISMATCH");
            return true;
        }

        if (is_begin) {
            if (active_ && (!(address == address_) || port != port_ ||
                            memcmp(nonce, nonce_, MeterMaintenance::nonce_size) != 0)) {
                MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BUSY");
                return true;
            }
            address_ = address;
            port_ = port;
            memcpy(nonce_, nonce, MeterMaintenance::nonce_size);
            nonce_[MeterMaintenance::nonce_size] = '\0';
            expected_before_crc_ = before_crc;
            expected_candidate_crc_ = cand_crc;
            received_ = 0;
            last_ms_ = now;
            active_ = true;
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "READY");
            return true;
        }

        // COMMIT
        if (!active_) {
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "EXPIRED");
            return true;
        }
        if (!(address == address_) || port != port_ ||
            memcmp(nonce, nonce_, MeterMaintenance::nonce_size) != 0) {
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "BUSY");
            return true;
        }
        if (before_crc != expected_before_crc_ || cand_crc != expected_candidate_crc_ ||
            received_ != MeterMaintenance::image_size ||
            RFPM_CRC32::compute(candidate_, MeterMaintenance::image_size) != cand_crc) {
            active_ = false;
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "MISMATCH");
            return true;
        }
        if (!validate(candidate_, MeterMaintenance::image_size)) {
            active_ = false;
            MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, "INVALID");
            return true;
        }
        active_ = false;
        const Outcome outcome = restore(before_crc, candidate_, MeterMaintenance::image_size);
        const char *result = "UNKNOWN";
        if (outcome == Outcome::Restored) {
            state = RFPM_RecoveryStatus::State::Pending;
            result = "RESTORED_ACK";
            reboot_required = true;
        } else if (outcome == Outcome::Unchanged) {
            result = "UNCHANGED";
        } else {
            state = RFPM_RecoveryStatus::State::Error;
            result = "UNKNOWN";
        }
        MeterMaintenance::format_status_reply(output, capacity, prefix, nonce, mac, result);
        return true;
    }

private:
    bool active_;
    Address address_;
    uint16_t port_;
    uint32_t last_ms_;
    char nonce_[MeterMaintenance::nonce_size + 1];
    uint32_t expected_before_crc_;
    uint32_t expected_candidate_crc_;
    size_t received_;
    uint8_t candidate_[MeterMaintenance::image_size];
};
}  // namespace MeterFileRestore

// Manual configuration recovery: RFPM_CONFIG_RECOVERY_V1,<nonce>,<mac12>,<KEEP_NEW|KEEP_OLD|REPAIR_V1..5>
namespace MeterConfigRecovery {
constexpr char prefix[] = "RFPM_CONFIG_RECOVERY_V1,";

enum class Outcome { Resolved, Recovered, Unchanged, Unknown, Invalid, RecoveryRequired };

template <typename Stop, typename ResolveInterrupted, typename RecoverInvalid>
bool response(const char *request, size_t length, const uint8_t mac[6],
              RFPM_RecoveryStatus::State &state, Stop stop,
              ResolveInterrupted resolve_interrupted, RecoverInvalid recover_invalid,
              char *output, size_t capacity, bool &reboot_required) {
    const size_t prefix_size = sizeof(prefix) - 1;
    reboot_required = false;
    if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
        return false;
    if (!capacity) return true;
    output[0] = '\0';

    const size_t nonce_start = prefix_size;
    const size_t mac_start = nonce_start + MeterMaintenance::nonce_size + 1;
    const size_t op_start = mac_start + 12 + 1;
    bool valid = length >= nonce_start + MeterMaintenance::nonce_size &&
                 request[prefix_size - 1] == ',' &&
                 MeterMaintenance::valid_nonce(request + nonce_start);

    uint8_t requested_mac[6] = {};
    char operation[16] = {};
    size_t op_len = 0;
    if (valid) {
        if (length == nonce_start + MeterMaintenance::nonce_size + 4 &&
            memcmp(request + nonce_start + MeterMaintenance::nonce_size, ",CAP", 4) == 0) {
            op_len = 3;
            memcpy(operation, "CAP", 3);
        } else {
            if (length < op_start || request[nonce_start + MeterMaintenance::nonce_size] != ',' ||
                request[mac_start + 12] != ',' ||
                !MeterMaintenance::decode_hex(request + mac_start, requested_mac, sizeof requested_mac)) {
                valid = false;
            } else {
                op_len = length - op_start;
                if (op_len >= sizeof operation) valid = false;
                else memcpy(operation, request + op_start, op_len);
            }
        }
    }
    if (!valid) {
        MeterMaintenance::format_error_reply(output, capacity, prefix);
        return true;
    }

    const char *result = "ERROR";
    if (op_len == 3 && memcmp(operation, "CAP", 3) == 0) {
        result = "CAPABLE";
    } else if (memcmp(mac, requested_mac, sizeof requested_mac) != 0) {
        result = "WRONG_DEVICE";
    } else if (state != RFPM_RecoveryStatus::State::RecoveryRequired &&
               state != RFPM_RecoveryStatus::State::InvalidImage) {
        result = "INTERLOCK";
    } else if (op_len == 8 && (memcmp(operation, "KEEP_NEW", 8) == 0 ||
                               memcmp(operation, "KEEP_OLD", 8) == 0)) {
        stop();
        state = RFPM_RecoveryStatus::State::Pending;
        const Outcome outcome = resolve_interrupted(operation[5] == 'N');
        if (outcome == Outcome::Resolved) {
            result = "RESOLVED_ACK";
            reboot_required = true;
        } else if (outcome == Outcome::Unchanged) {
            state = RFPM_RecoveryStatus::State::RecoveryRequired;
            result = "UNCHANGED";
        } else {
            state = RFPM_RecoveryStatus::State::Error;
            result = "UNKNOWN";
        }
    } else if (op_len == 9 && memcmp(operation, "REPAIR_V", 8) == 0 &&
               operation[8] >= '1' && operation[8] <= '5') {
        stop();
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
    MeterMaintenance::format_status_reply(output, capacity, prefix, request + nonce_start, mac, result);
    return true;
}
}  // namespace MeterConfigRecovery
