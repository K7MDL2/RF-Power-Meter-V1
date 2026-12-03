#include "RotorSpeedControl.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static bool near(float a, float b, float tol = 0.05f) {
    return std::fabs(a - b) <= tol;
}

int main() {
    RotorSpeedControl ctrl;
    assert(!ctrl.fast_speed_valid() && !ctrl.slow_speed_valid());
    // Default slow speed = 3.0 deg/s -> 3.0s slowdown = 9.0 deg
    assert(near(ctrl.slowdown_degrees(6.0f), 9.0f));

    // 1. Destination <= 10 deg stays SLOW for the entire move (> 3s)
    uint32_t t = 1000;
    float az = 100.0f;
    for (int step = 0; step < 80; ++step) {
        const float rem = 110.0f - az;
        const auto spd = ctrl.update(az, t, rem, 359.0f - az, true, 6.0f);
        assert(spd == RotorSpeedControl::Speed::Slow);
        t += 50;
        az += 0.125f;  // 2.5 deg/s slow speed
    }
    assert(ctrl.slow_speed_valid());
    assert(near(ctrl.slow_speed_dps(), 2.5f));
    ctrl.reset();
    // Learned RAM slow speed persists across reset()
    assert(ctrl.slow_speed_valid() && near(ctrl.slow_speed_dps(), 2.5f));
    assert(near(ctrl.slowdown_degrees(6.0f), 7.5f));  // 2.5 deg/s * 3.0 s

    // 2. Destination > 10 deg: SLOW for 3.0s, then FAST, then SLOW 3.0s before stop
    t = 10000;
    az = 50.0f;
    const float target = 150.0f;
    // First 2950 ms -> must stay SLOW
    for (uint32_t dt = 0; dt < 3000; dt += 50) {
        const auto spd = ctrl.update(az, t + dt, target - az, 359.0f - az, true, 6.0f);
        assert(spd == RotorSpeedControl::Speed::Slow);
        assert(ctrl.phase() == RotorSpeedControl::Phase::StartSlow);
        az += 0.2f;  // 4.0 deg/s slow speed
    }
    // At t + 3000 ms, remaining > 10 deg -> switches to FAST
    assert(ctrl.update(az, t + 3000, target - az, 359.0f - az, true, 6.0f) ==
           RotorSpeedControl::Speed::Fast);
    assert(ctrl.phase() == RotorSpeedControl::Phase::Fast);

    // Move FAST at 8.0 deg/s until slowdown zone is entered
    uint32_t now = t + 3050;
    bool slowed = false;
    float slowdown_entry_rem = 0.0f;
    for (int step = 0; step < 300; ++step) {
        az += 0.4f;  // 8.0 deg/s fast speed
        const float rem = target - az;
        const auto spd = ctrl.update(az, now, rem, 359.0f - az, true, 6.0f);
        if (spd == RotorSpeedControl::Speed::Slow) {
            slowed = true;
            slowdown_entry_rem = rem;
            break;
        }
        now += 50;
    }
    assert(slowed);
    assert(ctrl.phase() == RotorSpeedControl::Phase::DecelSlow);
    assert(ctrl.fast_speed_valid() && near(ctrl.fast_speed_dps(), 8.0f, 0.2f));
    const float expected_slowdown = ctrl.slowdown_degrees(6.0f);
    assert(slowdown_entry_rem <= expected_slowdown + 0.5f &&
           slowdown_entry_rem >= expected_slowdown - 0.5f);

    // Sticky deceleration: even if dither bumps remaining slightly above threshold, stays SLOW
    assert(ctrl.update(az - 2.0f, now + 50, expected_slowdown + 2.0f, 359.0f - az, true, 6.0f) ==
           RotorSpeedControl::Speed::Slow);
    assert(ctrl.phase() == RotorSpeedControl::Phase::DecelSlow);
    ctrl.reset();

    // 3. Simple left/right move (has_destination == false): SLOW for 3.0s, then FAST,
    //    then slows down 3.0s before manual limit
    t = 50000;
    az = 100.0f;
    const float limit = 300.0f;
    for (uint32_t dt = 0; dt < 3000; dt += 50) {
        const auto spd = ctrl.update(az, t + dt, limit - az, limit - az, false, 6.0f);
        assert(spd == RotorSpeedControl::Speed::Slow);
        az += 0.15f;
    }
    assert(ctrl.update(az, t + 3000, limit - az, limit - az, false, 6.0f) ==
           RotorSpeedControl::Speed::Fast);
    // Near manual limit -> slows down
    const float near_limit_az = limit - ctrl.slowdown_degrees(6.0f) + 0.1f;
    assert(ctrl.update(near_limit_az, t + 5000, limit - near_limit_az,
                       limit - near_limit_az, false, 6.0f) ==
           RotorSpeedControl::Speed::Slow);
    assert(ctrl.phase() == RotorSpeedControl::Phase::DecelSlow);

    std::printf("rotator speed control tests passed (fast=%.2f dps, slow=%.2f dps, slowdown=%.2f deg)\n",
                ctrl.fast_speed_dps(), ctrl.slow_speed_dps(), ctrl.slowdown_degrees(6.0f));
    return 0;
}
