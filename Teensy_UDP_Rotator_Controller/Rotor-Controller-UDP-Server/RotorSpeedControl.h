#pragma once

#include <math.h>
#include <stdint.h>

// Soft-start (slow -> fast after 3 s) and adaptive slowdown (fast -> slow
// 3 s before target/limit) using measured fast and slow speeds stored in RAM.
class RotorSpeedControl {
public:
    enum class Phase : uint8_t { Idle, StartSlow, Fast, DecelSlow };
    enum class Speed : uint8_t { Slow, Fast };

    static constexpr uint32_t ramp_up_ms = 3000;
    static constexpr float ramp_down_sec = 3.0f;
    static constexpr float fast_min_destination_deg = 10.0f;
    static constexpr uint32_t speed_sample_min_ms = 1000;
    static constexpr float speed_sample_min_deg = 0.5f;
    static constexpr float min_valid_speed_dps = 0.5f;
    static constexpr float max_valid_speed_dps = 30.0f;
    static constexpr float max_slowdown_deg = 45.0f;

    RotorSpeedControl()
        : phase_(Phase::Idle),
          move_start_ms_(0),
          sample_phase_(Phase::Idle),
          sample_start_ms_(0),
          sample_start_az_(0.0f),
          fast_speed_dps_(6.0f),
          slow_speed_dps_(3.0f),
          fast_speed_valid_(false),
          slow_speed_valid_(false) {}

    // Reset active move state on stop/allOff while preserving learned RAM speeds.
    void reset() {
        phase_ = Phase::Idle;
        sample_phase_ = Phase::Idle;
        move_start_ms_ = 0;
        sample_start_ms_ = 0;
    }

    float fast_speed_dps() const { return fast_speed_dps_; }
    float slow_speed_dps() const { return slow_speed_dps_; }
    bool fast_speed_valid() const { return fast_speed_valid_; }
    bool slow_speed_valid() const { return slow_speed_valid_; }
    Phase phase() const { return phase_; }

    float slowdown_degrees(float min_slowdown_deg) const {
        const float slow_dps =
            slow_speed_valid_ ? slow_speed_dps_
                              : (fast_speed_valid_ ? (fast_speed_dps_ * 0.5f) : slow_speed_dps_);
        float deg = slow_dps * ramp_down_sec;
        if (deg < min_slowdown_deg) deg = min_slowdown_deg;
        if (deg > max_slowdown_deg) deg = max_slowdown_deg;
        return deg;
    }

    Speed update(float current_az, uint32_t now_ms, float remaining_target_deg,
                 float remaining_limit_deg, bool has_destination, float min_slowdown_deg) {
        update_speed_estimate(current_az, now_ms);

        const float slowdown_deg = slowdown_degrees(min_slowdown_deg);
        const bool in_slowdown_zone =
            (remaining_limit_deg <= slowdown_deg) ||
            (has_destination && remaining_target_deg <= slowdown_deg);

        if (phase_ == Phase::DecelSlow || in_slowdown_zone) {
            enter_phase(Phase::DecelSlow, current_az, now_ms);
            return Speed::Slow;
        }

        if (phase_ == Phase::Idle) {
            move_start_ms_ = now_ms;
            enter_phase(Phase::StartSlow, current_az, now_ms);
            return Speed::Slow;
        }

        if (phase_ == Phase::StartSlow) {
            const bool allow_fast =
                !has_destination || (remaining_target_deg > fast_min_destination_deg);
            if (allow_fast && static_cast<uint32_t>(now_ms - move_start_ms_) >= ramp_up_ms) {
                enter_phase(Phase::Fast, current_az, now_ms);
                return Speed::Fast;
            }
            return Speed::Slow;
        }

        return Speed::Fast;
    }

private:
    void enter_phase(Phase next, float current_az, uint32_t now_ms) {
        if (phase_ == next) return;
        phase_ = next;
        sample_phase_ = next;
        sample_start_az_ = current_az;
        sample_start_ms_ = now_ms;
    }

    void update_speed_estimate(float current_az, uint32_t now_ms) {
        if (phase_ == Phase::Idle || sample_phase_ != phase_) return;
        const uint32_t dt_ms = static_cast<uint32_t>(now_ms - sample_start_ms_);
        if (dt_ms < speed_sample_min_ms) return;
        const float delta_deg = fabsf(current_az - sample_start_az_);
        if (delta_deg < speed_sample_min_deg) return;

        float measured_dps = (delta_deg * 1000.0f) / static_cast<float>(dt_ms);
        if (measured_dps < min_valid_speed_dps) measured_dps = min_valid_speed_dps;
        if (measured_dps > max_valid_speed_dps) measured_dps = max_valid_speed_dps;

        if (phase_ == Phase::Fast) {
            fast_speed_dps_ = fast_speed_valid_
                                  ? (0.3f * measured_dps + 0.7f * fast_speed_dps_)
                                  : measured_dps;
            fast_speed_valid_ = true;
        } else {
            slow_speed_dps_ = slow_speed_valid_
                                  ? (0.3f * measured_dps + 0.7f * slow_speed_dps_)
                                  : measured_dps;
            slow_speed_valid_ = true;
        }
        sample_start_az_ = current_az;
        sample_start_ms_ = now_ms;
    }

    Phase phase_;
    uint32_t move_start_ms_;
    Phase sample_phase_;
    uint32_t sample_start_ms_;
    float sample_start_az_;
    float fast_speed_dps_;
    float slow_speed_dps_;
    bool fast_speed_valid_;
    bool slow_speed_valid_;
};
