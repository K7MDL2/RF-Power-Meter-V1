#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include "RFPM_RestoreValidation.h"
#include "RFPM_RecoveryStatus.h"

#define RFPM_METER_RECOVERY_INTERLOCK
#define HIGH 1
#define TX 1
#define RX 0
#define PTT_DEBOUNCE_US 3000
#define BIN 2
#define DEC 10
#define HEX 16
#define bitRead(value, bit) (((value) >> (bit)) & 1)
#define bitWrite(value, bit, bitvalue) ((bitvalue) ? ((value) |= (1UL << (bit))) : ((value) &= ~(1UL << (bit))))
#define bit(value) (1UL << (value))

const int BAND_DEC_IN_0 = 2, BAND_DEC_IN_1 = 3, BAND_DEC_IN_2 = 4;
const int BAND_DEC_IN_3 = 5, BAND_DEC_IN_4 = 6, BAND_DEC_IN_5 = 7;
const int BAND_DEC_PTT_IN = 32, PTT_OUT = 13, PTT_OUT2 = 41;
const int BAND_DEC_A_0 = 33, BAND_DEC_A_1 = 34, BAND_DEC_A_2 = 35, BAND_DEC_A_3 = 36;
const int BAND_DEC_A_4 = 37, BAND_DEC_A_5 = 38, BAND_DEC_A_6 = 39, BAND_DEC_A_7 = 40;
const int BAND_DEC_B_0 = 24, BAND_DEC_B_1 = 25, BAND_DEC_B_2 = 26, BAND_DEC_B_3 = 27;
const int BAND_DEC_B_4 = 28, BAND_DEC_B_5 = 29, BAND_DEC_B_6 = 30, BAND_DEC_B_7 = 31;
const int BAND_DEC_C_0 = 10, BAND_DEC_C_1 = 11, BAND_DEC_C_2 = 12;
const int TRANS_A = 49, TRANS_B = 50, TRANS_C = 51;
const int PTT_IN_POLARITY = 53, PTT_OUT_POLARITY = 54;
const int PORTA_IS_PTT = 56, PORTB_IS_PTT = 57, PORTC_IS_PTT = 58;

struct FakeSerial {
    std::string log;
    template <typename T> void print(T) {}
    template <typename T> void print(T, int) {}
    template <typename T> void println(T) {}
    template <typename T> void println(T, int) {}
    void println(const char *text) { log += text; log += '\n'; }
} DBG_Serial;
struct FakeEEPROM {
    uint8_t bytes[904] = {};
    size_t capacity = sizeof bytes;
    int reads = 0;
    uint8_t read(int offset) { ++reads; return bytes[offset]; }
    size_t length() const { return capacity; }
} EEPROM;
FakeEEPROM meter_config;
bool meter_snapshot_layout_supported = true;
struct lfs_t {};
struct RFPM_RecoveryStorage {
    enum class MountResult { Mounted, Blank, Unavailable };
    MountResult result = MountResult::Mounted;
    lfs_t fs;
    MountResult mount() { return result; }
    lfs_t *filesystem() { return &fs; }
} meter_recovery_storage;
struct RFPM_Recovery {
    enum class State { Unprovisioned, Ready, Pending, Error };
    enum class ReadyBinding { Absent, Present, Error };
    enum class Device { MeterV1 };
    static State simulated;
    static ReadyBinding binding;
    RFPM_Recovery(lfs_t &, Device) {}
    State state() { return simulated; }
    ReadyBinding ready_binding() { return binding; }
};
RFPM_Recovery::State RFPM_Recovery::simulated = RFPM_Recovery::State::Ready;
RFPM_Recovery::ReadyBinding RFPM_Recovery::binding = RFPM_Recovery::ReadyBinding::Absent;
volatile bool meter_recovery_ready = false;
RFPM_RecoveryStatus::State meter_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
uint8_t pins[64] = {};
bool interrupts_enabled = true, require_atomic = false;
struct FakeAtomicBlock {
    bool previous = interrupts_enabled;
    bool active = true;
    FakeAtomicBlock() { interrupts_enabled = false; }
    ~FakeAtomicBlock() { interrupts_enabled = previous; }
};
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(mode) for (FakeAtomicBlock atomic; atomic.active; atomic.active = false)
uint8_t digitalReadFast(int pin) { return pins[pin]; }
void digitalWriteFast(int pin, uint8_t value) {
    if (require_atomic) assert(!interrupts_enabled);
    pins[pin] = value;
}
void digitalWrite(int pin, uint8_t value) { pins[pin] = value; }
void noInterrupts() { interrupts_enabled = false; }
void interrupts() { interrupts_enabled = true; }
uint32_t millis() { return 100; }
struct FakeTimer {
    bool armed = false;
    void (*handler)() = nullptr;
    void begin(void (*callback)(), uint32_t) { armed = true; handler = callback; }
    void end() {
        if (require_atomic) assert(!interrupts_enabled);
        armed = false;
    }
} ptt_seq_timer;
uint8_t PTT_IN_state = RX, PTT_OUT_state = 0, block_PTT = 0;
uint8_t ptt_in_polarity_cached = 0, ptt_out_polarity_cached = 0;
uint8_t ptt_out_applied_state = 200, ptt_seq_phase = 0, ptt_followup_pending = 0;
uint8_t Band_Dec_In_Byte = 2, SEQ_Delay = 2;
uint32_t PTT_State_Change_ms = 0;
uint8_t CouplerSetNum = 0, AuxNum1 = 0, AuxNum2 = 0;
uint8_t PortA_state = 0, PortB_state = 0, PortC_state = 0;
struct BandCal {
    uint8_t band_A_output_pattern, band_B_output_pattern, band_C_output_pattern;
} Band_Cal_Table[21] = {};
void PTT_seq_timer_handler();

#include "meter_functions.inc"

void assert_off() {
    const int output_pins[] = {PTT_OUT, PTT_OUT2, BAND_DEC_A_0, BAND_DEC_A_1,
        BAND_DEC_A_2, BAND_DEC_A_3, BAND_DEC_A_4, BAND_DEC_A_5, BAND_DEC_A_6,
        BAND_DEC_A_7, BAND_DEC_B_0, BAND_DEC_B_1, BAND_DEC_B_2, BAND_DEC_B_3,
        BAND_DEC_B_4, BAND_DEC_B_5, BAND_DEC_B_6, BAND_DEC_B_7,
        BAND_DEC_C_0, BAND_DEC_C_1, BAND_DEC_C_2};
    for (int pin : output_pins) assert(pins[pin] == HIGH);
}

int main() {
    using Storage = RFPM_RecoveryStorage;
    using State = RFPM_Recovery::State;
    for (size_t offset : {5u, 9u, 23u, 27u, 32u, 36u, 40u, 44u})
        std::memcpy(EEPROM.bytes + offset, "1.00", 4);
    for (size_t band = 0; band < 21; ++band) {
        const size_t base = 64 + band * 40;
        EEPROM.bytes[base] = 'A';
        for (size_t offset : {16u, 28u}) {
            EEPROM.bytes[base + offset + 2] = 0x80;
            EEPROM.bytes[base + offset + 3] = 0x3f;
        }
    }
    const State states[] = {State::Unprovisioned, State::Pending, State::Error, State::Ready};
    for (State state : states) {
        for (int valid = 0; valid <= 1; ++valid) {
            std::memset(pins, 0, sizeof pins);
            meter_force_outputs_off();
            assert_off();
            meter_recovery_storage.result = Storage::MountResult::Mounted;
            RFPM_Recovery::simulated = state;
            EEPROM.bytes[0] = valid ? 'G' : 0xff;
            DBG_Serial.log.clear();
            meter_initialize_recovery();
            const bool ready = state == State::Ready && valid;
            assert(meter_output_allowed() == ready);
            const auto expected = state == State::Unprovisioned ? RFPM_RecoveryStatus::State::Unprovisioned :
                                  state == State::Pending ? RFPM_RecoveryStatus::State::Pending :
                                  state == State::Error ? RFPM_RecoveryStatus::State::Error :
                                  valid ? RFPM_RecoveryStatus::State::Ready :
                                          RFPM_RecoveryStatus::State::InvalidImage;
            assert(meter_recovery_status == expected);
            if (!ready) assert(DBG_Serial.log.find("Recovery interlock active") != std::string::npos);
        }
    }
    RFPM_Recovery::simulated = State::Ready;
    EEPROM.bytes[0] = 'G';
    for (auto binding : {RFPM_Recovery::ReadyBinding::Present, RFPM_Recovery::ReadyBinding::Error}) {
        RFPM_Recovery::binding = binding;
        EEPROM.reads = 0;
        meter_initialize_recovery();
        assert(!meter_output_allowed() && EEPROM.reads == 0);
        assert(meter_recovery_status == (binding == RFPM_Recovery::ReadyBinding::Present ?
               RFPM_RecoveryStatus::State::RecoveryRequired : RFPM_RecoveryStatus::State::Error));
    }
    RFPM_Recovery::binding = RFPM_Recovery::ReadyBinding::Absent;
    EEPROM.bytes[3] = 21;
    meter_initialize_recovery();
    assert(!meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::InvalidImage);
    EEPROM.bytes[3] = 0;
    EEPROM.bytes[64 + 16 + 2] = 0;
    EEPROM.bytes[64 + 16 + 3] = 0;
    meter_initialize_recovery();
    assert(!meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::InvalidImage);
    EEPROM.bytes[64 + 16 + 2] = 0x80;
    EEPROM.bytes[64 + 16 + 3] = 0x3f;
    EEPROM.capacity = 903;
    EEPROM.reads = 0;
    meter_initialize_recovery();
    assert(!meter_output_allowed() && EEPROM.reads == 0);
    EEPROM.capacity = sizeof EEPROM.bytes;
    meter_snapshot_layout_supported = false;
    meter_initialize_recovery();
    assert(!meter_output_allowed() && EEPROM.reads == 0);
    meter_snapshot_layout_supported = true;
    meter_initialize_recovery();
    assert(meter_output_allowed());
    std::memset(pins, 0, sizeof pins);
    ptt_seq_timer.armed = true;
    ptt_seq_phase = 2;
    ptt_followup_pending = 1;
    require_atomic = true;
    DBG_Serial.log.clear();
    meter_eeprom_write_rejected();
    require_atomic = false;
    assert(interrupts_enabled && !ptt_seq_timer.armed);
    assert(ptt_seq_phase == 0 && ptt_followup_pending == 0);
    assert(!meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::Error);
    assert(DBG_Serial.log.find("EEPROM write blocked") != std::string::npos);
    assert_off();
    meter_recovery_ready = true;
    interrupts_enabled = false;
    ptt_seq_timer.armed = true;
    require_atomic = true;
    meter_inhibit_outputs();
    require_atomic = false;
    assert(!interrupts_enabled && !ptt_seq_timer.armed && !meter_output_allowed());
    interrupts_enabled = true;
    assert_off();
    for (Storage::MountResult result : {Storage::MountResult::Blank, Storage::MountResult::Unavailable}) {
        meter_recovery_storage.result = result;
        meter_recovery_ready = true;
        meter_initialize_recovery();
        assert(!meter_output_allowed());
        assert(meter_recovery_status == (result == Storage::MountResult::Blank ?
               RFPM_RecoveryStatus::State::Blank : RFPM_RecoveryStatus::State::Unavailable));
    }

    EEPROM.reads = 0;
    meter_config.reads = 0;
    for (int phase = 1; phase <= 2; ++phase) {
        std::memset(pins, 0, sizeof pins);
        ptt_seq_phase = phase;
        ptt_seq_timer.armed = true;
        PTT_seq_timer_handler();
        assert_off();
        assert(ptt_seq_phase == 0 && !ptt_seq_timer.armed);
    }
    ptt_seq_timer.armed = false;
    PTT_pin_isr();
    assert(!ptt_seq_timer.armed);
    PTT_reevaluate();
    assert(!ptt_seq_timer.armed);
    Band_Decode_A_Output(0);
    Band_Decode_B_Output(0);
    Band_Decode_C_Output(0);
    assert_off();
    assert(EEPROM.reads == 0 && meter_config.reads == 0);

    meter_recovery_ready = true;
    EEPROM.bytes[TRANS_A] = EEPROM.bytes[TRANS_B] = EEPROM.bytes[TRANS_C] = 0;
    EEPROM.bytes[PORTA_IS_PTT] = EEPROM.bytes[PORTB_IS_PTT] = EEPROM.bytes[PORTC_IS_PTT] = 0;
    block_PTT = 0;
    Band_Decode_A_Output(0);
    Band_Decode_B_Output(0);
    Band_Decode_C_Output(0);
    assert(pins[BAND_DEC_A_0] == 0 && pins[BAND_DEC_B_0] == 0 && pins[BAND_DEC_C_0] == 0);
    PTT_pin_isr();
    assert(ptt_seq_timer.armed);
    EEPROM.bytes[PTT_IN_POLARITY] = EEPROM.bytes[PTT_OUT_POLARITY] = 0;
    meter_config.bytes[PTT_IN_POLARITY] = meter_config.bytes[PTT_OUT_POLARITY] = 1;
    EEPROM.reads = 0;
    PTT_reevaluate();
    assert(ptt_in_polarity_cached == 1 && ptt_out_polarity_cached == 1);
    assert(EEPROM.reads == 0);
}
