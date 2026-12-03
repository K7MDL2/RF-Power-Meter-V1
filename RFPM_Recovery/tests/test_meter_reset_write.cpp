#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "RFPM_EEPROMCapture.h"

#define RFPM_METER_RECOVERY_INTERLOCK
#define ENET
#define RESET_EEPROM 0
enum {
    SER_DATA_OUT_OFFSET = 4, TRANS_INPUT = 48, TRANS_A = 49, TRANS_B = 50,
    TRANS_C = 51, DIS_OTRSP_BAND_CHANGE = 52, PTT_IN_POLARITY = 53,
    PTT_OUT_POLARITY = 54, CW_KEY_OUT_POLARITY = 55, PORTA_IS_PTT = 56,
    PORTB_IS_PTT = 57, PORTC_IS_PTT = 58, ENET_ENABLE = 59,
    ENET_DATA_OUT_OFFSET = 60, IP_ADR1 = 61, MY_IP_ADR0 = 62, DEST_IP_ADR0 = 63,
    DEF_SUBNET_IP_ADR1 = 2, DEF_MY_IP_ADR0 = 188, DEF_DEST_IP_ADR0 = 65,
    HV_MAX = 1, V14_MAX = 2, CURR_MAX = 3, TEMP_MAX = 4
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
uint8_t Reset_Flag = 0;
float set_hv_max = 0, set_v14_max = 0, set_curr_max = 0, set_temp_max = 0;
float hv_cal_factor = 0, v14_cal_factor = 0, curr_cal_factor = 0, temp_cal_factor = 0;
float curr_zero_offset = 0;
unsigned defaults = 0, reads = 0, calibrations = 0, reevaluations = 0;
unsigned delays = 0, config_updates = 0, display_updates = 0, progress_ends = 0;
int METERID = 101, CouplerSetNum = 0;
struct BandCal { char BandName[160]; } Band_Cal_Table[1] = {{"144MHz"}};
double FwdVal_hi = 0, FwdVal_lo = 0, RefVal_hi = 0, RefVal_lo = 0;
char tx_buffer[128] = {}, last_progress[128] = {};
size_t tx_count = 0;
struct Debug {
    unsigned errors = 0;
    void println(const char *) { ++errors; }
} DBG_Serial;
bool reject_during_read = false;
void write_Cal_Table_from_Default() { ++defaults; }
void EEPROM_Init_Read() {
    ++reads;
    if (reject_during_read) {
        reject_during_read = false;
        if (!meter_eeprom_gate.write([]() { return true; }))
            meter_eeprom_write_rejected();
    }
}
void Cal_Table() { ++calibrations; }
void PTT_reevaluate() { ++reevaluations; }
void delay(unsigned) { ++delays; }
void toConfig_pop_Callback(void *) { ++config_updates; }
void update_Nextion(int) { ++display_updates; }
void print_Cmd_Progress(uint8_t flag, bool failed = false);
void serial_usb_write() {
    if (std::strstr(tx_buffer, ",162,")) ++progress_ends;
    std::memcpy(last_progress, tx_buffer, sizeof last_progress);
}

#include "meter_reset_write.inc"

int main() {
    assert(capture.begin(4284));
    Reset_Flag = 1;
    FactoryRst2_pop_Callback(nullptr);
    assert(storage.bytes[0] == '0' && storage.bytes[ENET_ENABLE] == 1);
    assert(storage.bytes[IP_ADR1] == DEF_SUBNET_IP_ADR1);
    assert(defaults == 1 && reads == 1 && calibrations == 1 && reevaluations == 1);
    assert(delays == 1 && config_updates == 1 && display_updates == 1 && Reset_Flag == 0);
    assert(meter_eeprom_gate.exclusive([&]() {
        assert(reset_EEPROM() == 1);
        return true;
    }));
    assert(rejected_writes == 0 && meter_output_allowed());

    uint8_t original[sizeof storage.bytes];
    std::memcpy(original, storage.bytes, sizeof original);
    const unsigned original_writes = storage.writes;
    const uint64_t before = revision.revision();
    set_hv_max = 99;
    Reset_Flag = 1;
    assert(meter_eeprom_gate.exclusive([&]() {
        FactoryRst2_pop_Callback(nullptr);
        return true;
    }));
    assert(rejected_writes == 1 && !meter_output_allowed() && Reset_Flag == 0);
    assert(storage.writes == original_writes && revision.unchanged(before));
    assert(std::memcmp(original, storage.bytes, sizeof original) == 0 && set_hv_max == 99);
    assert(defaults == 1 && reads == 1 && calibrations == 1 && reevaluations == 1);
    assert(delays == 1 && config_updates == 1 && display_updates == 1);

    meter_recovery_ready = true;
    Reset_Flag = 1;
    assert(meter_eeprom_gate.exclusive([&]() {
        handle_reset_cmd();
        return true;
    }));
    assert(rejected_writes == 2 && Reset_Flag == 0 && progress_ends == 1);
    assert(std::strcmp(last_progress,
        "101,162,144MHz,0.00000,0.00000,0.00000,0.00000,EEPROM_WRITE_BLOCKED\r\n") == 0);
    assert(storage.writes == original_writes && revision.unchanged(before));

    meter_recovery_ready = true;
    Reset_Flag = 1;
    storage.reject_nested_write = true;
    FactoryRst2_pop_Callback(nullptr);
    assert(rejected_writes == 3 && !meter_output_allowed() && Reset_Flag == 0);
    assert(reads == 1 && calibrations == 1 && reevaluations == 1);
    assert(delays == 1 && config_updates == 1 && display_updates == 1);

    meter_recovery_ready = true;
    Reset_Flag = 1;
    reject_during_read = true;
    FactoryRst2_pop_Callback(nullptr);
    assert(rejected_writes == 4 && !meter_output_allowed() && Reset_Flag == 0);
    assert(reads == 2 && calibrations == 1 && reevaluations == 1);
    assert(delays == 1 && config_updates == 1 && display_updates == 1);

    meter_recovery_ready = true;
    const unsigned final_writes = storage.writes;
    FactoryRst2_pop_Callback(nullptr);
    handle_reset_cmd();
    assert(storage.writes == final_writes && rejected_writes == 4);
    assert(delays == 2 && config_updates == 2 && display_updates == 2 && progress_ends == 2);
    assert(std::strcmp(last_progress, "101,162,144MHz,0.00000,0.00000,0.00000,0.00000\r\n") == 0);
    std::memset(Band_Cal_Table[0].BandName, 'A', sizeof Band_Cal_Table[0].BandName - 1);
    Band_Cal_Table[0].BandName[sizeof Band_Cal_Table[0].BandName - 1] = '\0';
    print_Cmd_Progress(0, true);
    assert(progress_ends == 2 && DBG_Serial.errors == 1);
}
