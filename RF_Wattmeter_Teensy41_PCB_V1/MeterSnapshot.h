#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

template <typename Inhibit>
class MeterFileSnapshot;

namespace MeterSnapshot {
constexpr char prefix[] = "RFPM_METER_V1,";
constexpr size_t nonce_size = 16;
constexpr size_t chunk_size = 64;
constexpr uint32_t timeout_ms = 15000;

template <typename Capture>
struct Layout {
    static const char *name() { return "meter-v1"; }
};

template <typename Inhibit>
struct Layout<MeterFileSnapshot<Inhibit>> {
    static const char *name() { return "meter-file-v1"; }
};

inline uint32_t crc32(const char *data, size_t length) {
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint8_t>(data[i]);
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

template <typename Capture, typename Address>
class Session {
public:
    explicit Session(Capture &capture, const char *session_prefix = prefix)
        : capture_(capture), prefix_(session_prefix ? session_prefix : prefix),
          prefix_size_(strlen(prefix_)), active_(false), port_(0), last_ms_(0) {
        nonce_[0] = '\0';
    }

    template <typename Read>
    void step(Read read) {
        capture_.step(read);
    }

    bool handle(const char *request, size_t length, const Address &address, uint16_t port,
                uint32_t now, size_t eeprom_size, const uint8_t mac[6], const char *firmware,
                char *output, size_t capacity) {
        if (length < prefix_size_ || memcmp(request, prefix_, prefix_size_) != 0) return false;
        output[0] = '\0';
        if (active_ && static_cast<uint32_t>(now - last_ms_) >= timeout_ms) {
            capture_.cancel();
            active_ = false;
        }
        if (strlen(request) != length) {
            format_error(output, capacity);
            return true;
        }

        const char *command = request + prefix_size_;
        const char *separator = strchr(command, ',');
        if (!separator || !valid_nonce(separator + 1)) {
            format_error(output, capacity);
            return true;
        }
        const char *nonce = separator + 1;
        const char *argument = nonce + nonce_size;
        const size_t command_size = static_cast<size_t>(separator - command);
        const bool start = command_size == 5 && memcmp(command, "START", 5) == 0;
        const bool get = command_size == 3 && memcmp(command, "GET", 3) == 0;
        const bool close = command_size == 5 && memcmp(command, "CLOSE", 5) == 0;
        if ((!start && !get && !close) || ((start || close) && *argument != '\0')) {
            format_error(output, capacity);
            return true;
        }

        if (active_ && (!(address == address_) || port != port_ ||
                        memcmp(nonce, nonce_, nonce_size) != 0)) {
            format_status(output, capacity, nonce, "BUSY");
            return true;
        }
        if (!active_) {
            if (!start) {
                format_status(output, capacity, nonce, "EXPIRED");
                return true;
            }
            address_ = address;
            port_ = port;
            memcpy(nonce_, nonce, nonce_size);
            nonce_[nonce_size] = '\0';
            active_ = true;
            capture_.begin(eeprom_size);
        }
        last_ms_ = now;
        if (close) {
            capture_.cancel();
            active_ = false;
            format_status(output, capacity, nonce, "CLOSED");
            return true;
        }
        if (get && *argument != ',') {
            format_status(output, capacity, nonce, "BAD_OFFSET");
            return true;
        }
        if (get) {
            size_t offset = 0;
            const char *digits = argument + 1;
            if (!*digits) {
                format_status(output, capacity, nonce, "BAD_OFFSET");
                return true;
            }
            for (const char *p = digits; *p; ++p) {
                if (*p < '0' || *p > '9' || offset > capture_.size()) {
                    format_status(output, capacity, nonce, "BAD_OFFSET");
                    return true;
                }
                offset = offset * 10 + static_cast<size_t>(*p - '0');
            }
            if (offset >= capture_.size() || offset % chunk_size != 0) {
                format_status(output, capacity, nonce, "BAD_OFFSET");
                return true;
            }
            if (capture_.state() == Capture::State::Ready) {
                format_chunk(output, capacity, nonce, offset, mac, firmware);
                return true;
            }
        }
        const char *state = capture_.state() == Capture::State::Capturing ? "CAPTURING" :
                            capture_.state() == Capture::State::Ready ? "READY" :
                            capture_.state() == Capture::State::Changed ? "CHANGED" : "INVALID";
        format_status(output, capacity, nonce, state);
        return true;
    }

private:
    static bool valid_nonce(const char *nonce) {
        for (size_t i = 0; i < nonce_size; ++i) {
            const char c = nonce[i];
            if (!c || !((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
        }
        return nonce[nonce_size] == '\0' || nonce[nonce_size] == ',';
    }

    static void reply(char *output, size_t capacity, const char *message) {
        const int count = snprintf(output, capacity, "%s", message);
        if (count < 0 || static_cast<size_t>(count) >= capacity) {
            if (capacity) output[0] = '\0';
            return;
        }
        const int suffix = snprintf(output + count, capacity - count, ",%08lx",
                                    static_cast<unsigned long>(crc32(output, count)));
        if (suffix != 9 || static_cast<size_t>(suffix) >= capacity - count) output[0] = '\0';
    }

    void format_error(char *output, size_t capacity) const {
        char message[64];
        snprintf(message, sizeof(message), "%sERROR", prefix_);
        reply(output, capacity, message);
    }

    void format_status(char *output, size_t capacity, const char *nonce, const char *status) const {
        char message[80];
        snprintf(message, sizeof(message), "%s%.*s,%s",
                 prefix_, static_cast<int>(nonce_size), nonce, status);
        reply(output, capacity, message);
    }

    void format_chunk(char *output, size_t capacity, const char *nonce, size_t offset,
                      const uint8_t mac[6], const char *firmware) const {
        char message[256];
        const int count = snprintf(message, sizeof(message),
            "%s%.*s,DATA,%s,%s,%02x%02x%02x%02x%02x%02x,%lu,%lu,",
            prefix_, static_cast<int>(nonce_size), nonce, Layout<Capture>::name(), firmware,
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            static_cast<unsigned long>(capture_.size()), static_cast<unsigned long>(offset));
        if (count < 0 || static_cast<size_t>(count) >= sizeof(message)) {
            if (capacity) output[0] = '\0';
            return;
        }
        const size_t length = capture_.size() - offset < chunk_size ?
                              capture_.size() - offset : chunk_size;
        if (static_cast<size_t>(count) + length * 2 >= sizeof(message)) {
            if (capacity) output[0] = '\0';
            return;
        }
        const char hex[] = "0123456789abcdef";
        const uint8_t *image = capture_.data();
        for (size_t i = 0; i < length; ++i) {
            message[count + i * 2] = hex[image[offset + i] >> 4];
            message[count + i * 2 + 1] = hex[image[offset + i] & 15];
        }
        message[count + length * 2] = '\0';
        reply(output, capacity, message);
    }

    Capture &capture_;
    const char *prefix_;
    size_t prefix_size_;
    bool active_;
    Address address_;
    uint16_t port_;
    uint32_t last_ms_;
    char nonce_[nonce_size + 1];
};
}
