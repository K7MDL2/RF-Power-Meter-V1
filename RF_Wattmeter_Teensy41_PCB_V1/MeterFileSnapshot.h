#pragma once

#include <RFPM_MeterFileConfig.h>

// Prototype: serialize access with all file operations and retain inhibition
// after a source failure, as required by RFPM_MeterFileConfig.
template <typename Inhibit>
class MeterFileSnapshot {
public:
    enum class State { Idle, Capturing, Ready, Changed, Invalid };
    enum class Result { NotStarted, Ready, UnsupportedSize, SourceError };

    MeterFileSnapshot(RFPM_MeterFileConfig &config, Inhibit inhibit)
        : config_(config), inhibit_(inhibit), state_(State::Idle),
          result_(Result::NotStarted),
          source_result_(RFPM_MeterFileConfig::ActiveImageResult::NotReady), image_{} {}
    MeterFileSnapshot(const MeterFileSnapshot &) = delete;
    MeterFileSnapshot &operator=(const MeterFileSnapshot &) = delete;

    bool begin(size_t available_size) {
        state_ = State::Invalid;
        if (available_size != size()) {
            result_ = Result::UnsupportedSize;
            return false;
        }
        source_result_ = config_.copy_active_image(image_, sizeof image_, inhibit_);
        if (source_result_ != RFPM_MeterFileConfig::ActiveImageResult::Ready) {
            result_ = Result::SourceError;
            return false;
        }
        result_ = Result::Ready;
        state_ = State::Ready;
        return true;
    }

    void cancel() { state_ = State::Idle; }

    template <typename Read>
    State step(Read) { return state_; }

    State state() const { return state_; }
    Result result() const { return result_; }
    // Meaningful when result() is SourceError.
    RFPM_MeterFileConfig::ActiveImageResult source_result() const { return source_result_; }
    const uint8_t *data() const { return state_ == State::Ready ? image_ : nullptr; }
    size_t size() const { return RFPM_MeterFileConfig::image_size; }

private:
    RFPM_MeterFileConfig &config_;
    Inhibit inhibit_;
    State state_;
    Result result_;
    RFPM_MeterFileConfig::ActiveImageResult source_result_;
    uint8_t image_[RFPM_MeterFileConfig::image_size];
};
