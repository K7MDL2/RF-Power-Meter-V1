#pragma once

#include <stddef.h>
#include <stdint.h>

// All EEPROM writes must call invalidate_on_write() before modifying storage.
// The caller must serialize begin(), step(), and writes with the main loop.
template <size_t ImageSize, size_t ReadsPerStep>
class RFPM_EEPROMCapture {
    static_assert(ImageSize > 0, "The snapshot must contain an initialization marker");
    static_assert(ReadsPerStep > 0, "Each snapshot step must make progress");

public:
    enum class State { Idle, Capturing, Ready, Changed, Invalid };

    RFPM_EEPROMCapture() : state_(State::Idle), position_(0), image_{} {}

    bool begin(size_t eeprom_size) {
        if (state_ == State::Capturing) return false;
        if (eeprom_size < ImageSize) {
            state_ = State::Invalid;
            return false;
        }
        position_ = 0;
        state_ = State::Capturing;
        return true;
    }

    void invalidate_on_write() {
        if (state_ == State::Capturing) state_ = State::Changed;
    }

    void cancel() { state_ = State::Idle; }

    template <typename Read>
    State step(Read read) {
        if (state_ != State::Capturing) return state_;
        for (size_t i = 0; i < ReadsPerStep && position_ < ImageSize; ++i) {
            const uint8_t value = read(position_);
            if (state_ != State::Capturing) return state_;
            image_[position_++] = value;
        }
        if (position_ == ImageSize)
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
