#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Prototype only: callers must verify device identity and image integrity, save a
// pre-restore backup, require explicit consent and physical isolation, inhibit all
// outputs, exclude other EEPROM writes, and check the journal before enabling
// outputs at boot. Pending recovery must require a separate manual action.
template <size_t ImageSize>
class RFPM_EEPROMRestore {
    static_assert(ImageSize > 0, "The restore image must not be empty");

public:
    enum class State { Empty, Receiving, Staged, Writing, Verifying, Verified, Complete, Failed };

    RFPM_EEPROMRestore() : state_(State::Empty), position_(0), image_{} {}

    bool begin_staging(size_t size, size_t eeprom_size) {
        if (state_ != State::Empty || size != ImageSize || eeprom_size < ImageSize)
            return false;
        position_ = 0;
        state_ = State::Receiving;
        return true;
    }

    // Chunks arrive in order; an identical previously received chunk may be retried.
    bool stage_chunk(size_t offset, const uint8_t *data, size_t size) {
        if (state_ != State::Receiving || data == nullptr || size == 0 ||
            offset > ImageSize || size > ImageSize - offset) return false;
        if (offset < position_) {
            if (size > position_ - offset) return false;
            if (memcmp(image_ + offset, data, size) != 0) {
                fail();
                return false;
            }
            return true;
        }
        if (offset != position_) return false;
        memcpy(image_ + offset, data, size);
        position_ += size;
        return true;
    }

    template <typename Validate>
    bool finish_staging(uint32_t expected_crc, Validate validate) {
        if (state_ != State::Receiving || position_ != ImageSize) return false;
        if (crc32(image_, ImageSize) != expected_crc ||
            !validate(static_cast<const uint8_t *>(image_), ImageSize)) {
            fail();
            return false;
        }
        state_ = State::Staged;
        return true;
    }

    template <typename Validate>
    bool stage(const uint8_t *image, size_t size, size_t eeprom_size, Validate validate) {
        if (state_ != State::Empty || image == nullptr || size != ImageSize ||
            eeprom_size < ImageSize) return false;
        memcpy(image_, image, ImageSize);
        if (!validate(static_cast<const uint8_t *>(image_), ImageSize)) return false;
        state_ = State::Staged;
        return true;
    }

    template <typename Journal, typename Inhibit>
    bool begin(Journal &journal, Inhibit inhibit) {
        if (state_ != State::Staged) return false;
        state_ = State::Failed;
        if (!inhibit() || journal.state() != Journal::State::Ready ||
            !journal.begin_restore() ||
            journal.state() != Journal::State::Pending) return false;
        position_ = 0;
        state_ = State::Writing;
        return true;
    }

    // The caller must obtain a separate, explicit user authorization for recovery.
    template <typename Journal, typename Inhibit, typename Authorize>
    bool begin_recovery(Journal &journal, Inhibit inhibit, Authorize authorize) {
        if (state_ != State::Staged) return false;
        state_ = State::Failed;
        if (!inhibit() || !journal.begin_recovery(authorize) ||
            journal.state() != Journal::State::Pending) return false;
        position_ = 0;
        state_ = State::Writing;
        return true;
    }

    template <typename Journal, typename Read, typename Write>
    State step(Journal &journal, Read read, Write write) {
        if (state_ != State::Writing && state_ != State::Verifying) return state_;
        if (journal.state() != Journal::State::Pending) return fail();
        if (state_ == State::Writing) {
            if (read(position_) != image_[position_] && !write(position_, image_[position_]))
                return fail();
            if (read(position_) != image_[position_]) return fail();
            if (++position_ == ImageSize) {
                position_ = 0;
                state_ = State::Verifying;
            }
        } else {
            if (read(position_) != image_[position_]) return fail();
            if (++position_ == ImageSize) state_ = State::Verified;
        }
        return state_;
    }

    // Reload and validate device state while outputs are still inhibited. Verify the
    // complete EEPROM again inside the journal's pending-to-ready transition.
    template <typename Journal, typename Read, typename Reload>
    bool complete(Journal &journal, Read read, Reload reload) {
        if (state_ != State::Verified) return false;
        const bool ok = journal.complete_verified([&]() {
            if (!reload(static_cast<const uint8_t *>(image_), ImageSize)) return false;
            for (size_t i = 0; i < ImageSize; ++i)
                if (read(i) != image_[i]) return false;
            return true;
        });
        if (!ok) {
            fail();
            return false;
        }
        state_ = State::Complete;
        return true;
    }

    State state() const { return state_; }

private:
    static uint32_t crc32(const uint8_t *data, size_t size) {
        uint32_t crc = 0xffffffffu;
        for (size_t i = 0; i < size; ++i) {
            crc ^= data[i];
            for (int bit = 0; bit < 8; ++bit)
                crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
        return ~crc;
    }

    State fail() {
        state_ = State::Failed;
        return state_;
    }

    State state_;
    size_t position_;
    uint8_t image_[ImageSize];
};
