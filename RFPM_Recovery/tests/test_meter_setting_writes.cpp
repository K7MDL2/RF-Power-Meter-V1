#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include "RFPM_EEPROMCapture.h"

#define RFPM_METER_RECOVERY_INTERLOCK
#define ENET
enum {
    TRANS_INPUT = 48, TRANS_A = 49, TRANS_B = 50, TRANS_C = 51,
    DIS_OTRSP_BAND_CHANGE = 52, PTT_IN_POLARITY = 53, PTT_OUT_POLARITY = 54,
    CW_KEY_OUT_POLARITY = 55, PORTA_IS_PTT = 56, PORTB_IS_PTT = 57,
    PORTC_IS_PTT = 58, ENET_ENABLE = 59, ENET_DATA_OUT_OFFSET = 60,
    SER_DATA_OUT_OFFSET = 4
};
using Capture = RFPM_FullEEPROMCapture<4284, 128>;
Capture capture;
RFPM_EEPROMWriteRevision revision;
RFPM_EEPROMWriteGate meter_eeprom_gate;
bool meter_recovery_ready = true;
unsigned rejected_writes = 0;
bool meter_output_allowed() { return meter_recovery_ready; }
void meter_eeprom_write_rejected() { ++rejected_writes; meter_recovery_ready = false; }
struct Storage {
    uint8_t bytes[128] = {};
    unsigned writes = 0;
    bool reject_nested_write = false;
    void update(int address, uint8_t value) {
        assert(capture.state() == Capture::State::Changed);
        ++writes;
        bytes[address] = value;
        if (reject_nested_write) {
            reject_nested_write = false;
            if (!meter_eeprom_gate.write([]() { return true; }))
                meter_eeprom_write_rejected();
        }
    }
} storage;
RFPM_EEPROMWriteObservers<Capture, RFPM_EEPROMWriteRevision> observers(capture, revision);
RFPM_TrackedEEPROM<Storage, decltype(observers)> meter_eeprom(storage, observers);
struct Debug {
    std::string log;
    void println(const char *message) { log += message; log += '\n'; }
} DBG_Serial;
uint8_t ser_data_out = 1, enet_data_out = 1;
unsigned reevaluations = 0, enet_starts = 0;
void PTT_reevaluate() { ++reevaluations; }
void enet_start() { ++enet_starts; }

#include "meter_setting_writes.inc"

int main() {
    const uint8_t commands[] = {65, 64, 63, 62, 61, 59, 58, 57, 56, 55, 54, 53};
    const int addresses[] = {TRANS_INPUT, TRANS_A, TRANS_B, TRANS_C,
        DIS_OTRSP_BAND_CHANGE, PTT_IN_POLARITY, PTT_OUT_POLARITY, CW_KEY_OUT_POLARITY,
        PORTA_IS_PTT, PORTB_IS_PTT, PORTC_IS_PTT, ENET_ENABLE};
    for (size_t i = 0; i < sizeof commands; ++i) {
        assert(capture.begin(4284));
        const uint64_t before = revision.revision();
        handle_cmd(commands[i], 1);
        assert(storage.bytes[addresses[i]] == 1 && !revision.unchanged(before));
        const unsigned before_writes = storage.writes;
        const unsigned before_rejected = rejected_writes;
        const unsigned before_ptt = reevaluations, before_enet = enet_starts;
        const uint64_t blocked_revision = revision.revision();
        assert(meter_eeprom_gate.exclusive([&]() {
            handle_cmd(commands[i], 0);
            return true;
        }));
        assert(storage.writes == before_writes && revision.unchanged(blocked_revision));
        assert(storage.bytes[addresses[i]] == 1 && rejected_writes == before_rejected + 1);
        assert(!meter_output_allowed() && reevaluations == before_ptt && enet_starts == before_enet);
        meter_recovery_ready = true;
    }
    const unsigned before_writes = storage.writes, before_rejected = rejected_writes;
    assert(meter_eeprom_gate.exclusive([&]() {
        handle_cmd(61, 2);
        return true;
    }));
    assert(storage.writes == before_writes && rejected_writes == before_rejected);

    const unsigned before_ptt = reevaluations;
    storage.reject_nested_write = true;
    handle_cmd(59, 1);
    assert(!meter_output_allowed() && reevaluations == before_ptt);
    meter_recovery_ready = true;
    const unsigned before_enet = enet_starts;
    storage.reject_nested_write = true;
    handle_cmd(53, 1);
    assert(!meter_output_allowed() && enet_starts == before_enet);
    meter_recovery_ready = true;

    for (int network = 0; network < 2; ++network) {
        uint8_t &setting = network ? enet_data_out : ser_data_out;
        const int address = network ? ENET_DATA_OUT_OFFSET : SER_DATA_OUT_OFFSET;
        const auto toggle = [network](uint8_t mode) {
            if (network) toggle_enet_data_out(mode);
            else toggle_ser_data_output(mode);
        };
        toggle(0);
        assert(setting == 0 && storage.bytes[address] == 0);
        toggle(1);
        assert(setting == 1 && storage.bytes[address] == 1);
        toggle(2);
        assert(setting == 0 && storage.bytes[address] == 0);
        toggle(3);
        assert(setting == 0 && storage.bytes[address] == 0);
        const unsigned writes_before_block = storage.writes, errors_before_block = rejected_writes;
        const uint64_t revision_before_block = revision.revision();
        DBG_Serial.log.clear();
        assert(meter_eeprom_gate.exclusive([&]() {
            toggle(1);
            return true;
        }));
        assert(setting == 0 && storage.bytes[address] == 0 && storage.writes == writes_before_block);
        assert(revision.unchanged(revision_before_block) && rejected_writes == errors_before_block + 1);
        assert(!meter_output_allowed() && DBG_Serial.log.empty());
        meter_recovery_ready = true;
        DBG_Serial.log.clear();
        storage.reject_nested_write = true;
        toggle(1);
        assert(!meter_output_allowed() && DBG_Serial.log.empty());
        meter_recovery_ready = true;
    }
}
