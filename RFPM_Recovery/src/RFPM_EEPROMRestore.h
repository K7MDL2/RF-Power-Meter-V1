#pragma once

#include "RFPM_CRC32.h"
#include "RFPM_EEPROMCapture.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Prototype only: callers must verify device identity and image integrity, save a
// pre-restore backup, require explicit consent and physical isolation, inhibit all
// outputs, exclude other EEPROM writes, and check the journal before enabling
// outputs at boot. Pending recovery must require a separate manual action. The
// bound journal must outlive the transaction and callers must serialize access.
template <size_t ImageSize>
class RFPM_EEPROMRestore {
    static_assert(ImageSize > 0, "The restore image must not be empty");

public:
    enum class State { Empty, Receiving, Validating, Staged, Starting, Writing, Verifying,
                       Verified, Complete, Failed };

    RFPM_EEPROMRestore()
        : state_(State::Empty), position_(0), image_{}, stepping_(false), full_eeprom_(false),
          journal_(nullptr), journal_token_(0), release_(nullptr) {}
    RFPM_EEPROMRestore(const RFPM_EEPROMRestore &) = delete;
    RFPM_EEPROMRestore &operator=(const RFPM_EEPROMRestore &) = delete;

    bool begin_staging(size_t size, size_t eeprom_size) {
        if (state_ != State::Empty || size != ImageSize || eeprom_size < ImageSize)
            return false;
        position_ = 0;
        full_eeprom_ = eeprom_size == ImageSize;
        state_ = State::Receiving;
        return true;
    }

    bool begin_full_staging(size_t eeprom_size) {
        return eeprom_size == ImageSize && begin_staging(ImageSize, eeprom_size);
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
        if (RFPM_CRC32::compute(image_, ImageSize) != expected_crc) {
            fail();
            return false;
        }
        state_ = State::Validating;
        const bool valid = validate(static_cast<const uint8_t *>(image_), ImageSize);
        if (state_ != State::Validating) return false;
        if (!valid) {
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
        full_eeprom_ = eeprom_size == ImageSize;
        state_ = State::Validating;
        const bool valid = validate(static_cast<const uint8_t *>(image_), ImageSize);
        if (state_ != State::Validating) return false;
        if (!valid) {
            state_ = State::Empty;
            return false;
        }
        state_ = State::Staged;
        return true;
    }

    template <typename Journal, typename Inhibit>
    bool begin(Journal &journal, Inhibit inhibit) {
        if (state_ != State::Staged) return false;
        state_ = State::Starting;
        if (!inhibit() || state_ != State::Starting ||
            journal.state() != Journal::State::Ready || !journal.begin_restore()) {
            fail();
            return false;
        }
        bind(journal);
        if (state_ != State::Starting || !owns(journal) ||
            journal.state() != Journal::State::Pending) {
            fail_active();
            return false;
        }
        position_ = 0;
        state_ = State::Writing;
        return true;
    }

    // The caller must obtain a separate, explicit user authorization for recovery.
    template <typename Journal, typename Inhibit, typename Authorize>
    bool begin_recovery(Journal &journal, Inhibit inhibit, Authorize authorize) {
        if (state_ != State::Staged) return false;
        state_ = State::Starting;
        if (!inhibit() || state_ != State::Starting || !journal.begin_recovery(authorize)) {
            fail();
            return false;
        }
        bind(journal);
        if (state_ != State::Starting || !owns(journal) ||
            journal.state() != Journal::State::Pending) {
            fail_active();
            return false;
        }
        position_ = 0;
        state_ = State::Writing;
        return true;
    }

    // Only for a caller that already owns the specific pending transaction.
    template <typename Journal>
    bool begin_owned(Journal &journal, uint64_t token) {
        if (state_ != State::Staged) return false;
        state_ = State::Starting;
        if (!journal.owns_token(token) || journal.state() != Journal::State::Pending) {
            fail();
            return false;
        }
        bind(journal, token);
        position_ = 0;
        state_ = State::Writing;
        return true;
    }

    template <typename Journal, typename Read, typename Write>
    State step(Journal &journal, Read read, Write write) {
        if (state_ != State::Writing && state_ != State::Verifying) return state_;
        if (stepping_) return fail_active();
        stepping_ = true;
        const State result = [&]() -> State {
            if (!owns(journal) || journal.state() != Journal::State::Pending) return fail_active();
            if (state_ == State::Writing) {
                const uint8_t current = read(position_);
                if (!owns(journal)) return fail_active();
                if (current != image_[position_] && !write(position_, image_[position_]))
                    return fail_active();
                if (!owns(journal) || read(position_) != image_[position_] || !owns(journal))
                    return fail_active();
                if (++position_ == ImageSize) {
                    position_ = 0;
                    state_ = State::Verifying;
                }
            } else {
                if (read(position_) != image_[position_] || !owns(journal)) return fail_active();
                if (++position_ == ImageSize) state_ = State::Verified;
            }
            return state_;
        }();
        stepping_ = false;
        return result;
    }

    // Reload and validate device state while outputs are still inhibited. Verify the
    // complete EEPROM again inside the journal's pending-to-ready transition.
    // Every EEPROM writer must notify this same revision before writing.
    template <typename Journal, typename Read, typename Reload>
    bool complete(Journal &journal, const RFPM_EEPROMWriteRevision &writes, Read read, Reload reload) {
        if (state_ != State::Verified) return false;
        if (!owns(journal) || journal.state() != Journal::State::Pending || !writes.valid()) {
            fail_active();
            return false;
        }
        const uint64_t revision = writes.revision();
        const bool ok = journal.complete_verified([&]() {
            if (!writes.unchanged(revision) ||
                !reload(static_cast<const uint8_t *>(image_), ImageSize) ||
                !writes.unchanged(revision) || !owns(journal)) return false;
            for (size_t i = 0; i < ImageSize; ++i) {
                const uint8_t value = read(i);
                if (!writes.unchanged(revision) || value != image_[i] || !owns(journal))
                    return false;
            }
            return writes.unchanged(revision) && owns(journal);
        });
        if (!ok) {
            fail_active();
            return false;
        }
        clear_binding();
        state_ = State::Complete;
        return true;
    }

    // Keep outputs inhibited after success and reboot immediately; startup must
    // read the verified image from EEPROM before normal operation resumes.
    template <typename Journal, typename Read>
    bool complete_for_reboot(Journal &journal, const RFPM_EEPROMWriteRevision &writes, Read read) {
        if (!full_eeprom_) return false;
        return complete(journal, writes, read, [](const uint8_t *, size_t) { return true; });
    }

    State state() const { return state_; }
    const uint8_t *staged_data() const { return state_ == State::Staged ? image_ : nullptr; }

    // Call before discarding an active transaction, including on timeout.
    template <typename Journal>
    void cancel(Journal &journal) {
        (void)journal;
        if (state_ == State::Writing || state_ == State::Verifying || state_ == State::Verified)
            fail_active();
        else if (state_ == State::Receiving || state_ == State::Validating ||
                 state_ == State::Staged || state_ == State::Starting)
            fail();
    }

private:
    State fail() {
        state_ = State::Failed;
        return state_;
    }

    template <typename Journal>
    static void release_journal(void *journal, uint64_t token) {
        static_cast<Journal *>(journal)->abandon_token(token);
    }

    template <typename Journal>
    void bind(Journal &journal) {
        bind(journal, journal.ownership_token());
    }

    template <typename Journal>
    void bind(Journal &journal, uint64_t token) {
        journal_ = &journal;
        journal_token_ = token;
        release_ = &release_journal<Journal>;
    }

    template <typename Journal>
    bool owns(Journal &journal) const {
        return journal_ == &journal && release_ == &release_journal<Journal> &&
               journal.owns_token(journal_token_);
    }

    void clear_binding() {
        journal_ = nullptr;
        journal_token_ = 0;
        release_ = nullptr;
    }

    State fail_active() {
        if (release_ != nullptr) release_(journal_, journal_token_);
        clear_binding();
        return fail();
    }

    State state_;
    size_t position_;
    uint8_t image_[ImageSize];
    bool stepping_;
    bool full_eeprom_;
    void *journal_;
    uint64_t journal_token_;
    void (*release_)(void *, uint64_t);
};
