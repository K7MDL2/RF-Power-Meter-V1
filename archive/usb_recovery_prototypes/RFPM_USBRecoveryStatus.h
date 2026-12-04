#pragma once

#include "RFPM_RecoveryStatus.h"
#include "RFPM_USBRecoveryLine.h"
#include <string.h>

// Read-only prototype for an exclusive USB recovery channel. The caller must
// clear transport buffers before reset, serialize access, and not mix output
// from other producers with this endpoint. The transport must implement
// nonblocking try_read(byte) and try_write(byte), returning 1 for progress,
// 0 for no progress, or -1 on failure. Status is unauthenticated.
template <size_t ReadsPerPoll, size_t WritesPerPoll>
class RFPM_USBRecoveryStatus {
    static_assert(ReadsPerPoll > 0 && WritesPerPoll > 0, "Poll budgets must be nonzero");

public:
    enum class Device { Meter, Rotator };
    enum class Result { Idle, Progress, Queued, Rejected, TransportError };

    RFPM_USBRecoveryStatus(Device device, const uint8_t (&mac)[6])
        : device_(device), mac_{}, line_(), output_{}, output_size_(0), output_position_(0),
          failed_(false) {
        memcpy(mac_, mac, sizeof mac_);
    }

    RFPM_USBRecoveryStatus(const RFPM_USBRecoveryStatus &) = delete;
    RFPM_USBRecoveryStatus &operator=(const RFPM_USBRecoveryStatus &) = delete;

    template <typename Transport>
    Result poll(Transport &transport, RFPM_RecoveryStatus::State boot_status) {
        if (failed_) return Result::TransportError;
        if (output_position_ < output_size_) {
            size_t count = 0;
            while (count < WritesPerPoll && output_position_ < output_size_) {
                const int result = transport.try_write(static_cast<uint8_t>(output_[output_position_]));
                if (result == 0) break;
                if (result != 1) return fail();
                ++count;
                ++output_position_;
            }
            if (output_position_ == output_size_) output_position_ = output_size_ = 0;
            return count ? Result::Progress : Result::Idle;
        }

        size_t count = 0;
        while (count < ReadsPerPoll) {
            uint8_t byte;
            const int received = transport.try_read(byte);
            if (received == 0) break;
            if (received != 1) return fail();
            ++count;
            const auto result = line_.push(byte);
            if (result == RFPM_USBRecoveryLine<64>::Result::Invalid) return Result::Rejected;
            if (result == RFPM_USBRecoveryLine<64>::Result::Complete) {
                const char *layout = device_ == Device::Meter ? "meter-v1" :
                                     device_ == Device::Rotator ? "rotator-v1" : nullptr;
                if (!layout) return fail();
                if (!RFPM_RecoveryStatus::response(line_.line(), line_.size(), layout, mac_,
                                                   boot_status, output_, sizeof output_))
                    return Result::Rejected;
                output_size_ = strlen(output_);
                if (!output_size_ || output_size_ + 1 >= sizeof output_) return fail();
                output_[output_size_++] = '\n';
                return Result::Queued;
            }
        }
        return count ? Result::Progress : Result::Idle;
    }

    void reset() {
        line_.reset();
        output_size_ = output_position_ = 0;
        failed_ = false;
    }

private:
    Result fail() {
        failed_ = true;
        return Result::TransportError;
    }
    Device device_;
    uint8_t mac_[6];
    RFPM_USBRecoveryLine<64> line_;
    char output_[128];
    size_t output_size_;
    size_t output_position_;
    bool failed_;
};
