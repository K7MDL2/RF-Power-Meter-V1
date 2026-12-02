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
    enum class State { Empty, Staged, Writing, Verifying, Verified, Complete, Failed };

    RFPM_EEPROMRestore() : state_(State::Empty), position_(0), image_{} {}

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
    State fail() {
        state_ = State::Failed;
        return state_;
    }

    State state_;
    size_t position_;
    uint8_t image_[ImageSize];
};
