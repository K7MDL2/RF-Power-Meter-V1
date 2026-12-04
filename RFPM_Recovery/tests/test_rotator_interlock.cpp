#include <cassert>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "RFPM_RestoreValidation.h"
#include "RFPM_RecoveryStatus.h"
#include "RFPM_EEPROMCapture.h"

#define RFPM_ROTATOR_RECOVERY_INTERLOCK
#define LED 13
#define ROTOR_AC_POWER_PIN 28
#define LEFT_FAST_PIN 29
#define LEFT_SLOW_PIN 30
#define RIGHT_FAST_PIN 31
#define RIGHT_SLOW_PIN 32
#define ROTOR_ANALOG_AZ_PIN 33
#define OUTPUT 1
#define INPUT 0
#define ON 1
#define OFF 0
#define STOP 0
#define CW 1
#define CCW 2
#define RELAY_SETTLE_MS 250
#define BUF_LEN 512

struct FakeSerial {
    std::string log;
    void begin(int) {}
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
    void println(const char *text) { log += text; log += '\n'; }
} Serial;
struct FakeEEPROM {
    uint8_t bytes[18] = {};
    size_t capacity = sizeof bytes;
    int writes = 0;
    int reads = 0;
    uint8_t read(int address) { ++reads; return bytes[address]; }
    size_t length() const { return capacity; }
    void write(int address, uint8_t value) { bytes[address] = value; ++writes; }
    void update(int address, uint8_t value) { bytes[address] = value; ++writes; }
} EEPROM;
using RotorFullEEPROMCapture = RFPM_FullEEPROMCapture<4284, 128>;
RotorFullEEPROMCapture rotor_full_capture;
RFPM_EEPROMWriteRevision rotor_eeprom_revision;
RFPM_EEPROMWriteGate rotor_eeprom_gate;
RFPM_EEPROMWriteObservers<RotorFullEEPROMCapture, RFPM_EEPROMWriteRevision>
    rotor_eeprom_observers(rotor_full_capture, rotor_eeprom_revision);
RFPM_TrackedEEPROM<FakeEEPROM, decltype(rotor_eeprom_observers)>
    rotor_eeprom(EEPROM, rotor_eeprom_observers);
struct lfs_t {};
struct RFPM_RecoveryStorage {
    enum class MountResult { Mounted, Blank, Unavailable };
    MountResult result = MountResult::Mounted;
    lfs_t fs;
    MountResult mount() { return result; }
    lfs_t *filesystem() { return &fs; }
} rotor_recovery_storage;
struct RFPM_Recovery {
    enum class State { Unprovisioned, Ready, Pending, Error };
    enum class ReadyBinding { Absent, Present, Error };
    enum class Device { RotatorV1 };
    static State simulated;
    static ReadyBinding binding;
    RFPM_Recovery(lfs_t &, Device) {}
    State state() { return simulated; }
    ReadyBinding ready_binding() { return binding; }
};
RFPM_Recovery::State RFPM_Recovery::simulated = RFPM_Recovery::State::Ready;
RFPM_Recovery::ReadyBinding RFPM_Recovery::binding = RFPM_Recovery::ReadyBinding::Absent;
bool rotor_recovery_ready = false;
RFPM_RecoveryStatus::State rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
uint8_t DBG = 0, MoveRotor = STOP, MovetoPreset = OFF, last_motion_state = 0;
bool RotorHasDestination = false;
struct FakeSpeed { void reset() {} } rotor_speed;
unsigned long relay_settle_time = 0, stall_detect_timer = 0, RotorAZ_raw_last = 0;
uint8_t METERID = 100, rx_count = 0, sdata[512], tx_buffer[512];
uint8_t *pSdata = sdata, *pSdata1 = sdata, *pSdata2 = sdata;
uint16_t RotorTargetAZ = 0, RotorAZ_StartPos = 1, manual_limit_CW = 359, manual_limit_CCW = 1;
uint16_t map_pos_low_Counts = 245, map_pos_high_Counts = 775, STALL_TIMEOUT = 4000;
int16_t RotorAZ_Offset = 0;
uint8_t STALL_DETECT_DISTANCE = 4, Rotor_StopBand = 2;
float RotorAZ = 10, RotorAZ_raw = 10, Preset[10] = {};
int loaded = 0, saved = 0, motion_calls = 0, reboots = 0;
int rotor_state_calls = 0, stall_calls = 0;
std::string status;
bool output[64] = {}, latch[64] = {}, unsafe_output = false;
unsigned long now_ms = 1000;
unsigned long timer = 0, enet_poll_time = 0;
uint8_t enet_ready = 1, enet_stack_started = 1;
struct FakeAddress {
    operator uint32_t() const { return 0; }
    unsigned operator[](int) const { return 0; }
};
using IPAddress = FakeAddress;
struct FakeEthernet { FakeAddress localIP() { return {}; } } Ethernet;
struct FakeUDP { bool begin(int) { return true; } } Udp;
unsigned localPort = 7946;

unsigned long millis() { return now_ms; }
void delay(unsigned long ms) { now_ms += ms; }
void analogReadResolution(int) {}
void analogReadAveraging(int) {}
void digitalWriteFast(int pin, int value) { latch[pin] = value; }
void digitalWrite(int pin, int value) { if (output[pin]) latch[pin] = value; }
int digitalRead(int pin) { return latch[pin]; }
void pinMode(int pin, int mode) {
    if (mode == OUTPUT && pin >= ROTOR_AC_POWER_PIN && pin <= RIGHT_SLOW_PIN) {
        const bool safe = pin == ROTOR_AC_POWER_PIN ? !latch[pin] : latch[pin];
        if (!safe) unsafe_output = true;
    }
    output[pin] = mode == OUTPUT;
}
template <typename T> T constrain(T value, int low, int high) {
    return value < low ? static_cast<T>(low) : value > high ? static_cast<T>(high) : value;
}
void send_status() { status = reinterpret_cast<char *>(tx_buffer); }
void enet_write(uint8_t *, int) {}
void enet_start() {}
void enet_read() {}
void get_EE_Vars() { ++loaded; }
void set_EE_Vars() { ++saved; }
void compute_rotor_move() { ++motion_calls; }
void Rotor_state() { ++rotor_state_calls; }
void stall_detect() { ++stall_calls; }
void reboot() { ++reboots; }
bool rotor_motion_allowed();
void set_pins();
void send_pin_Status();
void init_relay_state();
void allOff();

#include "rotator_functions.inc"

void assert_off() {
    assert(!latch[ROTOR_AC_POWER_PIN]);
    assert(latch[LEFT_FAST_PIN] && latch[LEFT_SLOW_PIN]);
    assert(latch[RIGHT_FAST_PIN] && latch[RIGHT_SLOW_PIN]);
}

void command(const char *message) {
    std::strcpy(reinterpret_cast<char *>(sdata), message);
    rx_count = static_cast<uint8_t>(std::strlen(message));
    pSdata1 = sdata;
    pSdata2 = sdata + rx_count;
    status.clear();
    get_remote_cmd();
}

int main() {
    using Storage = RFPM_RecoveryStorage;
    using State = RFPM_Recovery::State;
    EEPROM.bytes[2] = 245;
    EEPROM.bytes[4] = 7;
    EEPROM.bytes[5] = 3;
    const State states[] = {State::Unprovisioned, State::Pending, State::Error, State::Ready};
    for (State state : states) {
        for (int valid = 0; valid <= 1; ++valid) {
            std::memset(latch, 0, sizeof latch);
            std::memset(output, 0, sizeof output);
            unsafe_output = false;
            loaded = saved = EEPROM.writes = 0;
            Serial.log.clear();
            rotor_recovery_storage.result = Storage::MountResult::Mounted;
            RFPM_Recovery::simulated = state;
            EEPROM.bytes[0] = valid ? 'G' : 0xff;
            setup();
            const bool ready = state == State::Ready && valid;
            assert(rotor_motion_allowed() == ready);
            const auto expected = state == State::Unprovisioned ? RFPM_RecoveryStatus::State::Unprovisioned :
                                  state == State::Pending ? RFPM_RecoveryStatus::State::Pending :
                                  state == State::Error ? RFPM_RecoveryStatus::State::Error :
                                  valid ? RFPM_RecoveryStatus::State::Ready :
                                          RFPM_RecoveryStatus::State::InvalidImage;
            assert(rotor_recovery_status == expected);
            assert(!unsafe_output);
            assert_off();
            assert(loaded == (ready ? 1 : 0));
            assert(saved == 0 && EEPROM.writes == 0);
            if (!ready) assert(Serial.log.find("Recovery interlock active") != std::string::npos);
        }
    }
    RFPM_Recovery::simulated = State::Ready;
    EEPROM.bytes[0] = 'G';
    for (auto binding : {RFPM_Recovery::ReadyBinding::Present, RFPM_Recovery::ReadyBinding::Error}) {
        RFPM_Recovery::binding = binding;
        loaded = saved = EEPROM.writes = EEPROM.reads = 0;
        setup();
        assert(!rotor_motion_allowed() && EEPROM.reads == 0);
        assert(loaded == 0 && saved == 0 && EEPROM.writes == 0);
        assert(rotor_recovery_status == (binding == RFPM_Recovery::ReadyBinding::Present ?
               RFPM_RecoveryStatus::State::RecoveryRequired : RFPM_RecoveryStatus::State::Error));
        assert_off();
    }
    RFPM_Recovery::binding = RFPM_Recovery::ReadyBinding::Absent;
    EEPROM.bytes[4] = EEPROM.bytes[2];
    EEPROM.bytes[5] = EEPROM.bytes[3];
    loaded = saved = EEPROM.writes = 0;
    setup();
    assert(!rotor_motion_allowed() && loaded == 0 && saved == 0 && EEPROM.writes == 0);
    assert(rotor_recovery_status == RFPM_RecoveryStatus::State::InvalidImage);
    assert_off();
    EEPROM.bytes[4] = 7;
    EEPROM.bytes[5] = 3;
    EEPROM.capacity = 17;
    EEPROM.reads = 0;
    setup();
    assert(!rotor_motion_allowed() && EEPROM.reads == 0 && loaded == 0 && EEPROM.writes == 0);
    assert_off();
    EEPROM.capacity = sizeof EEPROM.bytes;
    setup();
    assert(rotor_motion_allowed() && loaded == 1 && EEPROM.writes == 0);
    for (Storage::MountResult result : {Storage::MountResult::Blank, Storage::MountResult::Unavailable}) {
        rotor_recovery_storage.result = result;
        rotor_recovery_ready = true;
        loaded = saved = EEPROM.writes = 0;
        setup();
        assert(!rotor_motion_allowed() && loaded == 0 && saved == 0 && EEPROM.writes == 0);
        assert(rotor_recovery_status == (result == Storage::MountResult::Blank ?
               RFPM_RecoveryStatus::State::Blank : RFPM_RecoveryStatus::State::Unavailable));
        assert_off();
    }

    rotor_recovery_ready = false;
    now_ms = 1000;
    relay_settle_time = 0;
    rotor_ac_power_on();
    leftFast(); leftSlow(); rightFast(); rightSlow();
    assert_off();
    const char *blocked[] = {"100,120,230,,\n", "100,120,239,30,\n",
                             "100,120,252,,\n", "100,120,254,1,\n",
                             "100,120,139,82,\n"};
    for (const char *message : blocked) {
        command(message);
        assert(status == "RTR1-ERROR - Recovery interlock active");
        assert(MoveRotor == STOP && MovetoPreset == OFF);
        assert(saved == 0 && motion_calls == 0 && reboots == 0 && EEPROM.writes == 0);
        assert_off();
    }
    MoveRotor = CW;
    MovetoPreset = ON;
    command("100,120,242,,\n");
    assert(MoveRotor == STOP && MovetoPreset == OFF);
    assert_off();

    latch[ROTOR_AC_POWER_PIN] = true;
    latch[LEFT_FAST_PIN] = false;
    MoveRotor = CW;
    MovetoPreset = ON;
    RotorTargetAZ = 123;
    rx_count = 0;
    now_ms += 1000;
    loop();
    assert_off();
    assert(MoveRotor == STOP && MovetoPreset == OFF && RotorTargetAZ == 0);
    assert(rotor_state_calls == 0 && stall_calls == 0 && motion_calls == 0);

    rotor_recovery_ready = true;
    now_ms += 300;
    loop();
    assert(rotor_state_calls == 1 && stall_calls == 1 && motion_calls == 1);
    now_ms += 300;
    leftFast();
    assert(latch[ROTOR_AC_POWER_PIN] && !latch[LEFT_FAST_PIN]);
    allOff();
    now_ms += 300;
    rightSlow();
    assert(latch[ROTOR_AC_POWER_PIN] && !latch[RIGHT_SLOW_PIN]);
    allOff();
    assert_off();

    assert(rotor_full_capture.begin(4284));
    const uint64_t before_reset = rotor_eeprom_revision.revision();
    assert(rotor_eeprom_gate.exclusive([&] {
        command("100,120,139,82,\n");
        return true;
    }));
    assert(status == "RTR1-ERROR - EEPROM write blocked by recovery");
    assert(!rotor_motion_allowed() && reboots == 0 && EEPROM.bytes[0] == 'G');
    assert(rotor_recovery_status == RFPM_RecoveryStatus::State::Error);
    assert(rotor_eeprom_revision.unchanged(before_reset));
    assert_off();
    rotor_recovery_ready = true;
    command("100,120,139,82,\n");
    assert(rotor_full_capture.state() == RotorFullEEPROMCapture::State::Changed);
    assert(!rotor_eeprom_revision.unchanged(before_reset));
    assert(EEPROM.bytes[0] == 'R' && reboots == 1);
}
