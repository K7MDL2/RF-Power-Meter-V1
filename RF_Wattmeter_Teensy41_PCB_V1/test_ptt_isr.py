import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_power_sampling import SKETCH, firmware_function


class PttIsrTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is required for the firmware PTT test")
    def test_ptt_sequencing_blocking_and_glitches(self):
        source = SKETCH.read_text(encoding="utf-8")
        harness = r"""
#include <cassert>
#include <cstdint>
const int TX = 1, RX = 0, BAND_DEC_PTT_IN = 32, PTT_OUT = 13, PTT_OUT2 = 41;
const int BAND_DEC_IN_0 = 0, BAND_DEC_IN_1 = 1, BAND_DEC_IN_2 = 2;
const int BAND_DEC_IN_3 = 3, BAND_DEC_IN_4 = 4, BAND_DEC_IN_5 = 5;
#define PTT_DEBOUNCE_US 3000
#define bitWrite(value, bit, bitvalue) ((bitvalue) ? ((value) |= (1UL << (bit))) : ((value) &= ~(1UL << (bit))))
uint8_t pins[64];
uint8_t digitalReadFast(int pin) { return pins[pin]; }
void digitalWriteFast(int pin, uint8_t value) { pins[pin] = value ? 1 : 0; }
struct FakeTimer {
    bool armed = false;
    uint32_t period = 0;
    void (*handler)() = nullptr;
    void begin(void (*h)(), uint32_t us) { armed = true; period = us; handler = h; }
    void end() { armed = false; }
    void fire() { assert(armed); armed = false; handler(); }
} ptt_seq_timer;
uint8_t PTT_IN_state = RX, PTT_OUT_state = 0, block_PTT = 0;
uint8_t ptt_in_polarity_cached = 0, ptt_out_polarity_cached = 0;
uint8_t ptt_out_applied_state = 200, ptt_seq_phase = 0, ptt_followup_pending = 0;
uint8_t Band_Dec_In_Byte = 0x02, SEQ_Delay = 2;
uint32_t PTT_State_Change_ms = 0, now_ms = 0;
uint32_t millis() { return now_ms; }
void PTT_seq_timer_handler(void);
""" + "\n".join(firmware_function(source, name) for name in (
            "PTT_pin_isr", "PTT_band_input_invalid", "PTT_seq_timer_handler")) + r"""
void set_band(uint8_t pattern) {
    for (int bit = 0; bit < 6; ++bit) pins[bit] = (pattern >> bit) & 1;
    Band_Dec_In_Byte = pattern;
}
void edge(uint8_t level) { pins[BAND_DEC_PTT_IN] = level; PTT_pin_isr(); }
int main() {
    // startup: pins idle at RX levels for active-low outputs (both HIGH)
    pins[PTT_OUT] = pins[PTT_OUT2] = 1;
    set_band(0x02);   // valid band

    // key TX (active-low input polarity: pin LOW = TX): amp sequencer keys first
    edge(0);
    ptt_seq_timer.fire();                       // debounce expires
    assert(PTT_IN_state == TX && !block_PTT);
    assert(pins[PTT_OUT2] == 0 && pins[PTT_OUT] == 1);   // amp keyed, xvtr not yet
    assert(ptt_seq_timer.period == 2000);
    ptt_seq_timer.fire();                       // sequencing delay expires
    assert(pins[PTT_OUT] == 0 && ptt_out_applied_state == TX && ptt_followup_pending);

    // release to RX: transverter releases first
    ptt_followup_pending = 0;
    edge(1);
    ptt_seq_timer.fire();
    assert(PTT_IN_state == RX);
    assert(pins[PTT_OUT] == 1 && pins[PTT_OUT2] == 0);   // xvtr released, amp still keyed
    ptt_seq_timer.fire();
    assert(pins[PTT_OUT2] == 1 && ptt_out_applied_state == RX);

    // invalid band input refuses to key TX
    set_band(0x00);
    ptt_followup_pending = 0;
    edge(0);
    ptt_seq_timer.fire();
    assert(PTT_IN_state == TX && block_PTT && ptt_followup_pending);
    assert(pins[PTT_OUT] == 1 && pins[PTT_OUT2] == 1);   // still unkeyed

    // back to RX with a valid band clears the block without touching outputs
    set_band(0x02);
    ptt_followup_pending = 0;
    edge(1);
    ptt_seq_timer.fire();
    assert(PTT_IN_state == RX && !block_PTT && ptt_followup_pending);
    assert(!ptt_seq_timer.armed);

    // RX always unkeys even when the band input is invalid
    edge(0);
    ptt_seq_timer.fire();
    ptt_seq_timer.fire();                       // fully keyed
    assert(pins[PTT_OUT] == 0 && pins[PTT_OUT2] == 0);
    set_band(0x3F);
    edge(1);
    ptt_seq_timer.fire();
    ptt_seq_timer.fire();
    assert(pins[PTT_OUT] == 1 && pins[PTT_OUT2] == 1 && block_PTT);

    // glitch during sequencing: edge mid-sequence restarts debounce, then full sequence reruns
    set_band(0x02);
    edge(0);
    ptt_seq_timer.fire();                       // phase 1: amp keyed
    assert(pins[PTT_OUT2] == 0 && pins[PTT_OUT] == 1);
    edge(1);                                    // glitch before the second pin
    assert(ptt_seq_timer.period == PTT_DEBOUNCE_US);
    edge(0);                                    // settles back at TX
    ptt_seq_timer.fire();
    ptt_seq_timer.fire();
    assert(pins[PTT_OUT] == 0 && pins[PTT_OUT2] == 0 && ptt_out_applied_state == TX);

    // debounce: an edge that reverts before the window expires changes nothing
    edge(1);
    edge(0);
    ptt_seq_timer.fire();
    assert(PTT_IN_state == TX && !ptt_seq_timer.armed);
    assert(pins[PTT_OUT] == 0 && pins[PTT_OUT2] == 0);
}
"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "ptt.cpp").write_text(harness, encoding="utf-8")
            executable = path / "ptt.exe"
            subprocess.run(["g++", "-std=c++11", str(path / "ptt.cpp"), "-o", str(executable)], check=True)
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
