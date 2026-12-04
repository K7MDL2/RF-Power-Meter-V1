#pragma once

#include <stddef.h>
#include <stdint.h>

// All EEPROM writes must call invalidate_on_write() before modifying storage.
// The caller must serialize begin(), step(), and writes with the main loop.
template <size_t ImageSize, size_t ReadsPerStep, bool FullEEPROM = false>
class RFPM_EEPROMCapture {
    static_assert(ImageSize > 0, "The snapshot must contain an initialization marker");
    static_assert(ReadsPerStep > 0, "Each snapshot step must make progress");

public:
    enum class State { Idle, Capturing, Ready, Changed, Invalid };

    RFPM_EEPROMCapture() : state_(State::Idle), position_(0), image_{}, stepping_(false) {}

    bool begin(size_t eeprom_size) {
        if (stepping_ || state_ == State::Capturing) return false;
        if (eeprom_size < ImageSize || (FullEEPROM && eeprom_size != ImageSize)) {
            state_ = State::Invalid;
            return false;
        }
        position_ = 0;
        state_ = State::Capturing;
        return true;
    }

    void invalidate_on_write() {
        if (state_ == State::Capturing || (FullEEPROM && state_ == State::Ready))
            state_ = State::Changed;
    }

    void cancel() { state_ = State::Idle; }

    template <typename Read>
    State step(Read read) {
        if (state_ != State::Capturing) return state_;
        if (stepping_) {
            state_ = State::Invalid;
            return state_;
        }
        stepping_ = true;
        for (size_t i = 0; i < ReadsPerStep && position_ < ImageSize; ++i) {
            const uint8_t value = read(position_);
            if (state_ != State::Capturing) break;
            image_[position_++] = value;
        }
        stepping_ = false;
        if (state_ == State::Capturing && position_ == ImageSize)
            state_ = image_[0] == 'G' ? State::Ready : State::Invalid;
        return state_;
    }

    State state() const { return state_; }
    // The returned image remains stable only until the next successful begin().
    const uint8_t *data() const { return state_ == State::Ready ? image_ : nullptr; }
    size_t size() const { return ImageSize; }

private:
    State state_;
    size_t position_;
    uint8_t image_[ImageSize];
    bool stepping_;
};

template <size_t ImageSize, size_t ReadsPerStep>
using RFPM_FullEEPROMCapture = RFPM_EEPROMCapture<ImageSize, ReadsPerStep, true>;

// Prototype only: all writers must use this same gate and handle rejection.
// Access must be serialized; this is not an interrupt or thread synchronization primitive.
class RFPM_EEPROMWriteGate {
public:
    RFPM_EEPROMWriteGate() : active_(false), conflicted_(false) {}
    RFPM_EEPROMWriteGate(const RFPM_EEPROMWriteGate &) = delete;
    RFPM_EEPROMWriteGate &operator=(const RFPM_EEPROMWriteGate &) = delete;

    template <typename Write>
    bool write(Write write) {
        if (active_) {
            conflicted_ = true;
            return false;
        }
        active_ = true;
        conflicted_ = false;
        const bool result = write();
        active_ = false;
        return result;
    }

    template <typename Action>
    bool exclusive(Action action) {
        if (active_) {
            conflicted_ = true;
            return false;
        }
        active_ = true;
        conflicted_ = false;
        const bool result = action();
        active_ = false;
        return result;
    }

    // Applies to the current or most recently completed outer gate operation.
    bool conflicted() const { return conflicted_; }

private:
    bool active_;
    bool conflicted_;
};

// Access must be serialized with the observed EEPROM writes.
class RFPM_EEPROMWriteRevision {
public:
    RFPM_EEPROMWriteRevision() : revision_(0) {}
    RFPM_EEPROMWriteRevision(const RFPM_EEPROMWriteRevision &) = delete;
    RFPM_EEPROMWriteRevision &operator=(const RFPM_EEPROMWriteRevision &) = delete;

    void invalidate_on_write() {
        if (revision_ != UINT64_MAX) ++revision_;
    }

    bool valid() const { return revision_ != UINT64_MAX; }
    uint64_t revision() const { return revision_; }
    bool unchanged(uint64_t revision) const { return valid() && revision_ == revision; }

private:
    uint64_t revision_;
};

template <typename First, typename Second>
class RFPM_EEPROMWriteObservers {
public:
    RFPM_EEPROMWriteObservers(First &first, Second &second) : first_(first), second_(second) {}
    void invalidate_on_write() {
        first_.invalidate_on_write();
        second_.invalidate_on_write();
    }

private:
    First &first_;
    Second &second_;
};

template <typename Storage, typename Capture>
class RFPM_TrackedEEPROM {
public:
    RFPM_TrackedEEPROM(Storage &storage, Capture &capture)
        : storage_(storage), capture_(capture) {}

    void update(int address, uint8_t value) {
        capture_.invalidate_on_write();
        storage_.update(address, value);
    }

    void write(int address, uint8_t value) {
        capture_.invalidate_on_write();
        storage_.write(address, value);
    }

    template <typename T>
    const T &put(int address, const T &value) {
        capture_.invalidate_on_write();
        return storage_.put(address, value);
    }

private:
    Storage &storage_;
    Capture &capture_;
};
