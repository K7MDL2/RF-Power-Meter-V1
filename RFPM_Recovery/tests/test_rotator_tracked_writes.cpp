#include "RFPM_EEPROMCapture.h"
#include <cassert>
#include <cstdint>
#include <cstring>

#define RFPM_ROTATOR_RECOVERY_INTERLOCK
using Capture = RFPM_FullEEPROMCapture<4284, 128>;

struct FakeEEPROM {
    Capture &capture;
    RFPM_EEPROMWriteRevision &revision;
    uint64_t previous_revision;
    uint8_t bytes[4284] = {};
    FakeEEPROM(Capture &observer, RFPM_EEPROMWriteRevision &writes)
        : capture(observer), revision(writes), previous_revision(writes.revision()) {}
    void update(int address, uint8_t value) {
        assert(capture.state() != Capture::State::Capturing &&
               capture.state() != Capture::State::Ready);
        assert(revision.revision() > previous_revision);
        previous_revision = revision.revision();
        bytes[address] = value;
    }
    void write(int address, uint8_t value) { update(address, value); }
    template <typename T>
    const T &put(int address, const T &value) {
        assert(capture.state() != Capture::State::Capturing &&
               capture.state() != Capture::State::Ready);
        assert(revision.revision() > previous_revision);
        previous_revision = revision.revision();
        std::memcpy(bytes + address, &value, sizeof value);
        return value;
    }
};

Capture rotor_full_capture;
RFPM_EEPROMWriteRevision rotor_eeprom_revision;
FakeEEPROM EEPROM(rotor_full_capture, rotor_eeprom_revision);
RFPM_EEPROMWriteObservers<Capture, RFPM_EEPROMWriteRevision> observers(
    rotor_full_capture, rotor_eeprom_revision);
RFPM_TrackedEEPROM<FakeEEPROM, decltype(observers)> rotor_eeprom(EEPROM, observers);
RFPM_EEPROMWriteGate rotor_eeprom_gate;
unsigned rejected_writes = 0;
void rotor_eeprom_write_rejected() { ++rejected_writes; }
uint16_t map_pos_low_Counts = 245, map_pos_high_Counts = 775;
uint16_t manual_limit_CW = 359, manual_limit_CCW = 1, RotorAZ_StartPos = 5;
uint8_t STALL_DETECT_DISTANCE = 4;
uint16_t STALL_TIMEOUT = 4000;
uint8_t Rotor_StopBand = 2;
int16_t RotorAZ_Offset = -15;

#include "rotator_save.inc"

int main() {
    EEPROM.bytes[0] = 'G';
    EEPROM.bytes[1000] = 42;
    assert(rotor_full_capture.begin(sizeof EEPROM.bytes));
    rotor_full_capture.step([](size_t address) { return EEPROM.bytes[address]; });
    const uint64_t before_reset = rotor_eeprom_revision.revision();
    rotor_eeprom.write(0, 'R');
    assert(rotor_full_capture.state() == Capture::State::Changed);
    assert(!rotor_eeprom_revision.unchanged(before_reset));
    rotor_eeprom.update(0, 'G');
    assert(rotor_full_capture.begin(sizeof EEPROM.bytes));
    while (rotor_full_capture.state() == Capture::State::Capturing)
        rotor_full_capture.step([](size_t address) { return EEPROM.bytes[address]; });
    assert(rotor_full_capture.state() == Capture::State::Ready);
    const uint64_t before_save = rotor_eeprom_revision.revision();
    set_EE_Vars();
    assert(rotor_full_capture.state() == Capture::State::Changed);
    assert(!rotor_eeprom_revision.unchanged(before_save));
    assert(std::memcmp(EEPROM.bytes + 2, &map_pos_low_Counts, 2) == 0);
    assert(std::memcmp(EEPROM.bytes + 16, &RotorAZ_Offset, 2) == 0);
    assert(EEPROM.bytes[1000] == 42);
    uint8_t original[18];
    std::memcpy(original, EEPROM.bytes, sizeof original);
    const uint64_t before_rejected = rotor_eeprom_revision.revision();
    map_pos_low_Counts += 1;
    assert(rotor_eeprom_gate.exclusive([&] {
        set_EE_Vars();
        return true;
    }));
    assert(rejected_writes == 1 && std::memcmp(original, EEPROM.bytes, sizeof original) == 0);
    assert(rotor_eeprom_revision.unchanged(before_rejected));
}
