#pragma once

#include <stddef.h>
#include <stdint.h>

// Prototype framing for an exclusive USB recovery channel. The caller must
// bound reads per loop, serialize access, and reset after clearing transport
// buffers on disconnect. A completed line is valid until the next push/reset.
template <size_t MaxLength>
class RFPM_USBRecoveryLine {
    static_assert(MaxLength > 0, "A recovery line must not be empty");

public:
    enum class Result { Incomplete, Complete, Invalid };

    RFPM_USBRecoveryLine() : length_(0), discarding_(false), complete_(false), line_{} {}

    Result push(uint8_t byte) {
        if (complete_) {
            length_ = 0;
            complete_ = false;
        }
        if (byte == '\n') {
            if (discarding_ || length_ == 0) {
                reset();
                return Result::Invalid;
            }
            line_[length_] = '\0';
            complete_ = true;
            return Result::Complete;
        }
        if (discarding_) return Result::Incomplete;
        if (byte < 0x20 || byte > 0x7e || length_ == MaxLength) {
            discarding_ = true;
            length_ = 0;
            return Result::Incomplete;
        }
        line_[length_++] = static_cast<char>(byte);
        return Result::Incomplete;
    }

    const char *line() const { return complete_ ? line_ : nullptr; }
    size_t size() const { return complete_ ? length_ : 0; }

    void reset() {
        length_ = 0;
        discarding_ = false;
        complete_ = false;
    }

private:
    size_t length_;
    bool discarding_;
    bool complete_;
    char line_[MaxLength + 1];
};
