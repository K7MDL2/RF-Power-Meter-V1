#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#define STOP 0
#define OFF 0
#define CW 1
#define CCW 2

uint8_t MoveRotor = STOP, MovetoPreset = OFF, Rotor_StopBand = 2, DBG = 0;
uint8_t last_motion_state = 0, STALL_DETECT_DISTANCE = 4;
uint16_t RotorTargetAZ = 0, RotorAZ_StartPos = 0;
uint16_t manual_limit_CW = 350, manual_limit_CCW = 10, STALL_TIMEOUT = 4000;
float RotorAZ_raw = 0, RotorAZ_raw_last = 0;
bool rotor_stalled = false, relays_ready = true;
unsigned long now_ms = 10000, stall_detect_timer = 0;
unsigned char tx_buffer[512];
int fast_cw = 0, fast_ccw = 0, off_calls = 0, status_calls = 0;

struct FakeSerial {
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
} Serial;

unsigned long millis() { return now_ms; }
float rotor_unclamped_az() { return RotorAZ_raw; }
bool rotor_relays_ready() { return relays_ready; }
void rightFast() { ++fast_cw; }
void leftFast() { ++fast_ccw; }
void allOff() { ++off_calls; last_motion_state = 0; }
void send_status() { ++status_calls; }

#include "rotator_motion.inc"

int main() {
    for (int direction : {CW, CCW}) {
        MoveRotor = direction;
        last_motion_state = 0;
        RotorTargetAZ = direction == CW ? 101 : 99;
        RotorAZ_raw = 100;
        stall_detect_timer = 0;
        const int before_cw = fast_cw, before_ccw = fast_ccw;
        auto move = direction == CW ? move_CW : move_CCW;

        relays_ready = false;
        move();
        assert(fast_cw == before_cw && fast_ccw == before_ccw);
        relays_ready = true;
        move();
        assert(fast_cw == before_cw + (direction == CW));
        assert(fast_ccw == before_ccw + (direction == CCW));
        assert(stall_detect_timer == now_ms);
        now_ms += 1000;
        move();
        assert(stall_detect_timer == now_ms - 1000);

        RotorAZ_raw = RotorTargetAZ;
        const int before_off = off_calls;
        move();
        assert(MoveRotor == STOP && off_calls == before_off + 1);
        assert(std::strstr(reinterpret_cast<char *>(tx_buffer), "Destination Reached"));

        MoveRotor = direction;
        last_motion_state = 0;
        RotorTargetAZ = direction == CW ? 300 : 50;
        RotorAZ_raw = 100;
        const int long_cw = fast_cw, long_ccw = fast_ccw;
        move();
        RotorAZ_raw = direction == CW ? 299 : 51;
        now_ms += 5000;
        move();
        assert(fast_cw == long_cw + 2 * (direction == CW));
        assert(fast_ccw == long_ccw + 2 * (direction == CCW));

        MoveRotor = direction;
        RotorTargetAZ = direction == CW ? 359 : 0;
        RotorAZ_raw = direction == CW ? 351 : 9;
        move();
        assert(MoveRotor == STOP);
        assert(std::strstr(reinterpret_cast<char *>(tx_buffer), "Manual limit reached"));

        MoveRotor = direction;
        manual_limit_CW = 359;
        manual_limit_CCW = 0;
        RotorAZ_raw = direction == CW ? 358 : 2;
        move();
        assert(MoveRotor == STOP);
        assert(std::strstr(reinterpret_cast<char *>(tx_buffer), "AZ Motion Stopped"));
        manual_limit_CW = 350;
        manual_limit_CCW = 10;
    }

    MoveRotor = CW;
    rotor_stalled = false;
    RotorAZ_raw = RotorAZ_raw_last = 100;
    stall_detect_timer = now_ms;
    now_ms += STALL_TIMEOUT + 1;
    stall_detect();
    assert(rotor_stalled && MoveRotor == STOP);
    assert(std::strstr(reinterpret_cast<char *>(tx_buffer), "Stall Detect Timer Expired"));
    return 0;
}
