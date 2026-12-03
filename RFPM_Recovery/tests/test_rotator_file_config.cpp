#include "RFPM_CRC32.h"
#include "RFPM_RestoreValidation.h"
#include "RFPM_RecoveryStatus.h"
#include <cassert>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define RFPM_ROTATOR_FILE_CONFIG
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
#define BUF_LEN 512

struct FakeSerial {
    std::string log;
    void begin(int) {}
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
    void println(const char *text) { log += text; log += '\n'; }
} Serial;
struct lfs_t {};
struct RFPM_ConfigStorage {
    enum class MountResult { Mounted, Blank, Unavailable };
    MountResult result = MountResult::Mounted;
    lfs_t fs;
    MountResult mount() { return result; }
    lfs_t *filesystem() { return result == MountResult::Mounted ? &fs : nullptr; }
} rotor_config_storage;

uint8_t DBG = 0, MoveRotor = STOP, MovetoPreset = OFF;
uint16_t RotorTargetAZ = 0, RotorAZ_StartPos = 1, manual_limit_CW = 359, manual_limit_CCW = 1;
uint16_t map_pos_low_Counts = 245, map_pos_high_Counts = 775, STALL_TIMEOUT = 4000;
int16_t RotorAZ_Offset = 0;
uint8_t STALL_DETECT_DISTANCE = 4, Rotor_StopBand = 2, tx_buffer[512];
uint8_t METERID = 100, rx_count = 0, sdata[512];
bool RotorHasDestination = false;
uint8_t *pSdata = sdata, *pSdata1 = sdata, *pSdata2 = sdata;
float RotorAZ = 0, RotorAZ_raw = 0, Preset[10] = {};
unsigned long stall_detect_timer = 0, RotorAZ_raw_last = 0;
bool rotor_config_ready = false;
RFPM_RecoveryStatus::State rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
uint8_t rotor_config_image[18] = {};
uint8_t rotor_factory_image[18] = {'G'};
bool pins[64] = {}, outputs[64] = {}, unsafe_output = false;
unsigned saves = 0, stops = 0, reboots = 0;
std::string status;

void digitalWriteFast(int pin, int value) { pins[pin] = value; }
void digitalWrite(int pin, int value) { if (outputs[pin]) pins[pin] = value; }
void pinMode(int pin, int mode) {
    if (mode == OUTPUT && pin >= ROTOR_AC_POWER_PIN && pin <= RIGHT_SLOW_PIN) {
        const bool safe = pin == ROTOR_AC_POWER_PIN ? !pins[pin] : pins[pin];
        if (!safe) unsafe_output = true;
    }
    outputs[pin] = mode == OUTPUT;
}
void delay(unsigned long) {}
void analogReadResolution(int) {}
void analogReadAveraging(int) {}
unsigned long millis() { return 1000; }
template <typename T> T constrain(T value, int low, int high) {
    return value < low ? static_cast<T>(low) : value > high ? static_cast<T>(high) : value;
}
void send_pin_Status() {}
void enet_start() {}
void enet_write(uint8_t *, int) {}
void compute_rotor_move() {}
void reboot() { ++reboots; }
void send_status() { status = reinterpret_cast<char *>(tx_buffer); }
void allOff() {
    ++stops;
    pins[ROTOR_AC_POWER_PIN] = false;
    pins[LEFT_FAST_PIN] = pins[LEFT_SLOW_PIN] = true;
    pins[RIGHT_FAST_PIN] = pins[RIGHT_SLOW_PIN] = true;
}
bool rotor_motion_allowed();

struct RotorConfigStore {
    enum class Status { Ready, Missing, Interrupted, Invalid, StorageError };
    static Status load_status;
    static uint8_t active[18], staged[18];
    static bool fail_stage, fail_commit;
    RotorConfigStore(lfs_t &, uint8_t device) { assert(device == 2); }
    template <typename Validate>
    Status load_active(uint8_t *image, Validate validate) {
        if (load_status != Status::Ready) return load_status;
        std::memcpy(image, active, sizeof active);
        return validate(image, sizeof active) ? Status::Ready : Status::Invalid;
    }
    template <typename Validate>
    bool stage(const uint8_t *image, uint32_t crc, Validate validate) {
        assert(!rotor_motion_allowed() && MoveRotor == STOP && MovetoPreset == OFF);
        assert(!pins[ROTOR_AC_POWER_PIN] && pins[LEFT_FAST_PIN] && pins[RIGHT_FAST_PIN]);
        if (fail_stage || crc != RFPM_CRC32::compute(image, sizeof active) ||
            !validate(image, sizeof active)) return false;
        std::memcpy(staged, image, sizeof staged);
        return true;
    }
    template <typename Validate>
    bool commit(Validate validate) {
        assert(!rotor_motion_allowed());
        if (fail_commit || !validate(staged, sizeof staged)) return false;
        std::memcpy(active, staged, sizeof active);
        ++saves;
        return true;
    }
};
RotorConfigStore::Status RotorConfigStore::load_status = RotorConfigStore::Status::Ready;
uint8_t RotorConfigStore::active[18] = {'G', 0x5a, 100, 0, 0x20, 3};
uint8_t RotorConfigStore::staged[18] = {};
bool RotorConfigStore::fail_stage = false, RotorConfigStore::fail_commit = false;

void set_pins();
void init_relay_state();
#include "rotator_file_functions.inc"

void command(const char *text) {
    std::strcpy(reinterpret_cast<char *>(sdata), text);
    rx_count = static_cast<uint8_t>(std::strlen(text));
    pSdata1 = sdata;
    pSdata2 = sdata + rx_count;
    get_remote_cmd();
}

int main() {
    using Storage = RFPM_ConfigStorage;
    using Status = RotorConfigStore::Status;
    for (auto mount : {Storage::MountResult::Blank, Storage::MountResult::Unavailable}) {
        rotor_config_storage.result = mount;
        unsafe_output = false;
        setup();
        assert(!unsafe_output && !rotor_motion_allowed());
        assert(rotor_recovery_status == (mount == Storage::MountResult::Blank ?
               RFPM_RecoveryStatus::State::Blank : RFPM_RecoveryStatus::State::Unavailable));
    }
    rotor_config_storage.result = Storage::MountResult::Mounted;
    for (auto file_status : {Status::Missing, Status::Interrupted, Status::Invalid, Status::StorageError}) {
        RotorConfigStore::load_status = file_status;
        unsafe_output = false;
        setup();
        assert(!unsafe_output && !rotor_motion_allowed());
        const auto expected = file_status == Status::Missing ? RFPM_RecoveryStatus::State::Unprovisioned :
                              file_status == Status::Interrupted ? RFPM_RecoveryStatus::State::RecoveryRequired :
                              file_status == Status::Invalid ? RFPM_RecoveryStatus::State::InvalidImage :
                                                               RFPM_RecoveryStatus::State::Error;
        assert(rotor_recovery_status == expected);
    }
    RotorConfigStore::load_status = Status::Ready;
    RotorConfigStore::active[0] = 0;
    setup();
    assert(!rotor_motion_allowed() && rotor_recovery_status == RFPM_RecoveryStatus::State::InvalidImage);
    RotorConfigStore::active[0] = 'G';
    map_pos_low_Counts = 245;
    map_pos_high_Counts = 775;
    setup();
    assert(rotor_motion_allowed() && map_pos_low_Counts == 100 && map_pos_high_Counts == 800);
    assert(rotor_config_image[1] == 0x5a);
    assert(rotor_recovery_status == RFPM_RecoveryStatus::State::Ready);

    pins[ROTOR_AC_POWER_PIN] = true;
    pins[LEFT_FAST_PIN] = false;
    MoveRotor = CW;
    MovetoPreset = ON;
    RotorTargetAZ = 200;
    command("100,120,246,170\n");
    assert(rotor_motion_allowed() && MoveRotor == STOP && MovetoPreset == OFF);
    assert(RotorTargetAZ == 0 && !pins[ROTOR_AC_POWER_PIN]);
    assert(RotorConfigStore::active[1] == 0x5a && RotorConfigStore::active[6] == 170);
    assert(saves == 1 && stops == 1);
    command("100,120,139,R\n");
    assert(reboots == 1);
    assert(rotor_motion_allowed() && map_pos_low_Counts == 245 && map_pos_high_Counts == 775);

    RotorConfigStore::fail_commit = true;
    manual_limit_CW = 180;
    set_EE_Vars();
    assert(!rotor_motion_allowed() && rotor_recovery_status == RFPM_RecoveryStatus::State::Error);
    assert(status.find("Configuration save failed") != std::string::npos);
    assert(!pins[ROTOR_AC_POWER_PIN] && pins[LEFT_FAST_PIN] && pins[RIGHT_FAST_PIN]);
    assert(saves == 2);

    RotorConfigStore::fail_commit = false;
    setup();
    assert(rotor_motion_allowed());
    map_pos_high_Counts = map_pos_low_Counts;
    set_EE_Vars();
    assert(!rotor_motion_allowed() && saves == 2);

    setup();
    assert(rotor_motion_allowed());
    rotor_config_storage.result = Storage::MountResult::Unavailable;
    set_EE_Vars();
    assert(!rotor_motion_allowed() && rotor_recovery_status == RFPM_RecoveryStatus::State::Error);
    assert(status.find("Configuration save unavailable") != std::string::npos);
}
