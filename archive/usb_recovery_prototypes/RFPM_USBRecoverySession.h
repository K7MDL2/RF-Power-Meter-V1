#pragma once

#include <stdint.h>

// Prototype only: the caller must exclusively own and serialize the port.
// The backend must provide nonblocking generation(), try_read(epoch, byte),
// and try_write(epoch, byte), and atomically reject an obsolete epoch during
// each operation. Generations detect only events reported by that backend.
// After failure, clear transport buffers and create a new session and endpoint.
template <typename Backend>
class RFPM_USBRecoverySession {
public:
    explicit RFPM_USBRecoverySession(Backend &backend)
        : backend_(backend), generation_(backend.generation()),
          failed_(generation_ == 0), active_(false) {}
    RFPM_USBRecoverySession(const RFPM_USBRecoverySession &) = delete;
    RFPM_USBRecoverySession &operator=(const RFPM_USBRecoverySession &) = delete;

    int try_read(uint8_t &byte) {
        if (failed_ || active_) return fail();
        active_ = true;
        uint8_t received = 0;
        int result = -1;
        if (current()) {
            const int count = backend_.try_read(generation_, received);
            if (!failed_ && (count == 0 || count == 1) && current()) {
                if (count == 1) byte = received;
                result = count;
            }
        }
        active_ = false;
        return result < 0 ? fail() : result;
    }

    int try_write(uint8_t byte) {
        if (failed_ || active_) return fail();
        active_ = true;
        int result = -1;
        if (current()) {
            const int count = backend_.try_write(generation_, byte);
            if (!failed_ && (count == 0 || count == 1) && current()) result = count;
        }
        active_ = false;
        return result < 0 ? fail() : result;
    }

private:
    bool current() {
        const uint32_t observed = backend_.generation();
        return !failed_ && observed == generation_;
    }
    int fail() {
        failed_ = true;
        return -1;
    }
    Backend &backend_;
    uint32_t generation_;
    bool failed_;
    bool active_;
};
