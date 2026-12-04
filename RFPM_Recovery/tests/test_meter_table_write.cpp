#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <math.h>
#include <stdlib.h>
#include <string>
#include "RFPM_EEPROMCapture.h"
#include "RFPM_MeterImageWriter.h"
#include "RFPM_RestoreValidation.h"

#ifndef TEST_DEFAULT_MODE
#define RFPM_METER_RECOVERY_INTERLOCK
#endif
#define ENET
enum {
    EE_RESERVED_BYTE1 = 1, OP_MODE_OFFSET = 2, COUPLERSETNUM_OFFSET = 3,
    SER_DATA_OUT_OFFSET = 4, HV_MAX_OFFSET = 5, V14_MAX_OFFSET = 9,
    TEMP_MAX_OFFSET = 13, METERID_OFFSET = 14, SPARE0_OFFSET = 15,
    CURR_MAX_OFFSET = 23, HV_CAL_OFFSET = 27, V14_CAL_OFFSET = 32,
    CURR_CAL_OFFSET = 36, TEMP_CAL_OFFSET = 40, CURR_0_OFFSET = 44,
    ENET_DATA_OUT_OFFSET = 60, IP_ADR1 = 61, MY_IP_ADR0 = 62,
    DEST_IP_ADR0 = 63, EEADDR = 64, SETPOINT_LEN = 4, CALLSIGN_LEN = 7,
    NUM_SETS = 21
};
using Capture = RFPM_EEPROMCapture<904, 16>;
using FullCapture = RFPM_FullEEPROMCapture<4284, 128>;
Capture capture;
FullCapture full_capture;
RFPM_EEPROMWriteRevision revision;
RFPM_EEPROMWriteGate meter_eeprom_gate;
unsigned rejected_writes = 0;
bool meter_recovery_ready = true;
bool meter_output_allowed() { return meter_recovery_ready; }
void meter_eeprom_write_rejected() { ++rejected_writes; meter_recovery_ready = false; }
struct Storage {
    uint8_t bytes[4284] = {};
    unsigned writes = 0;
    uint64_t previous_revision = 0;
    bool reject_nested_write = false;
    size_t length() const { return sizeof bytes; }
    void before_write() {
        assert(capture.state() == Capture::State::Changed);
        assert(full_capture.state() == FullCapture::State::Changed);
        assert(revision.revision() > previous_revision);
        previous_revision = revision.revision();
        ++writes;
        if (reject_nested_write) {
            reject_nested_write = false;
            if (!meter_eeprom_gate.write([]() { return true; }))
                meter_eeprom_write_rejected();
        }
    }
    void update(int address, uint8_t value) {
        before_write();
        bytes[address] = value;
    }
    template <typename T> const T &put(int address, const T &value) {
        before_write();
        std::memcpy(bytes + address, &value, sizeof value);
        return value;
    }
} EEPROM;
RFPM_EEPROMWriteObservers<FullCapture, RFPM_EEPROMWriteRevision> full_observers(full_capture, revision);
RFPM_EEPROMWriteObservers<Capture, decltype(full_observers)> observers(capture, full_observers);
RFPM_TrackedEEPROM<Storage, decltype(observers)> meter_eeprom(EEPROM, observers);
struct Debug {
    std::string log;
    void print(const char *text) { log += text; }
    void println(const char *text) { log += text; log += '\n'; }
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
} DBG_Serial;
struct BandCal {
    char BandName[12];
    float Cpl_Fwd, Slope_F, Offset_F, Cpl_Ref, Slope_R, Offset_R;
    uint8_t band_input_pattern, band_A_output_pattern, band_B_output_pattern, band_C_output_pattern;
} Band_Cal_Table[NUM_SETS] = {};
static_assert(EEADDR + NUM_SETS * sizeof(BandCal) == 904, "Unexpected meter image layout");
using Band_Cal = BandCal;
uint8_t op_mode = 1, CouplerSetNum = 1, ser_data_out = 1, enet_data_out = 1;
uint8_t set_temp_max = 70, METERID = 101, ip_adr1 = 2, my_ip_adr0 = 188, dest_ip_adr0 = 65;
float set_hv_max = 1, set_v14_max = 1, set_curr_max = 1;
float hv_cal_factor = 1, v14_cal_factor = 1, curr_cal_factor = 1, temp_cal_factor = 0.1f;
float curr_zero_offset = 1;
char Callsign[CALLSIGN_LEN] = "TEST";
void delay(int) {}

#include "meter_table_write.inc"

struct ImageWriter {
    uint8_t bytes[904];
    unsigned writes = 0;
    void update(int address, uint8_t value) {
        assert(address >= 0 && static_cast<size_t>(address) < sizeof bytes);
        bytes[address] = value;
        ++writes;
    }
    template <typename T> void put(int address, const T &value) {
        assert(address >= 0 && static_cast<size_t>(address) <= sizeof bytes - sizeof value);
        std::memcpy(bytes + address, &value, sizeof value);
        ++writes;
    }
};

int main() {
    for (unsigned i = 0; i < NUM_SETS; ++i) {
        std::snprintf(Band_Cal_Table[i].BandName, sizeof Band_Cal_Table[i].BandName, "B%u", i);
        Band_Cal_Table[i].Cpl_Fwd = 1.0f + i;
        Band_Cal_Table[i].Cpl_Ref = 2.0f + i;
        Band_Cal_Table[i].Slope_F = Band_Cal_Table[i].Slope_R = 1.0f;
        Band_Cal_Table[i].band_A_output_pattern = i;
    }
    std::memset(EEPROM.bytes, 0xa5, sizeof EEPROM.bytes);
    ImageWriter candidate;
    std::memcpy(candidate.bytes, EEPROM.bytes, sizeof candidate.bytes);
    assert(capture.begin(904));
    assert(full_capture.begin(4284));
    const uint64_t before = revision.revision();
    float *numeric[] = {&set_hv_max, &set_v14_max, &set_curr_max, &hv_cal_factor,
                        &v14_cal_factor, &curr_cal_factor, &temp_cal_factor, &curr_zero_offset};
    for (float *setting : numeric) {
        const float saved = *setting;
        for (float invalid : {std::numeric_limits<float>::quiet_NaN(),
                              std::numeric_limits<float>::infinity()}) {
            *setting = invalid;
            DBG_Serial.log.clear();
            assert(!meter_serialize_configuration(candidate));
            assert(candidate.writes == 0 &&
                   !std::memcmp(candidate.bytes, EEPROM.bytes, sizeof candidate.bytes));
            assert(EEPROM_Init_Write() == 0 && EEPROM.writes == 0);
            assert(revision.unchanged(before) && meter_output_allowed() && rejected_writes == 0);
            assert(DBG_Serial.log.find("ERROR - Invalid numeric setting") != std::string::npos);
        }
        *setting = saved;
    }
    hv_cal_factor = std::numeric_limits<float>::max();
    assert(!meter_serialize_configuration(candidate) && candidate.writes == 0);
    hv_cal_factor = 8.18f;
    v14_cal_factor = 2.12f;
    temp_cal_factor = 1.0f;
    curr_zero_offset = 2.5f;
    set_hv_max = 28.5f;
    set_v14_max = 14.8f;
    set_curr_max = 10.0f;
    DBG_Serial.log.clear();
    assert(meter_serialize_configuration(candidate));
    assert(!std::memcmp(candidate.bytes + HV_MAX_OFFSET, "28.5", 4));
    assert(!std::memcmp(candidate.bytes + V14_MAX_OFFSET, "14.8", 4));
    assert(!std::memcmp(candidate.bytes + CURR_MAX_OFFSET, "10.0", 4));
    assert(!std::memcmp(candidate.bytes + HV_CAL_OFFSET, "818.", 4));
    assert(!std::memcmp(candidate.bytes + V14_CAL_OFFSET, "212.", 4));
    assert(!std::memcmp(candidate.bytes + CURR_CAL_OFFSET, "100.", 4));
    assert(!std::memcmp(candidate.bytes + TEMP_CAL_OFFSET, "1000", 4));
    assert(!std::memcmp(candidate.bytes + CURR_0_OFFSET, "2.50", 4));
    assert(RFPM_RestoreValidation::meter_v1(candidate.bytes, sizeof candidate.bytes).issue ==
           RFPM_RestoreValidation::Issue::None);
    assert(DBG_Serial.log.find("WARNING") == std::string::npos);
    uint8_t file_candidate[904];
    std::memcpy(file_candidate, EEPROM.bytes, sizeof file_candidate);
    RFPM_MeterImageWriter file_writer(file_candidate, sizeof file_candidate);
    assert(meter_serialize_configuration(file_writer) && file_writer.valid());
    assert(!std::memcmp(file_candidate, candidate.bytes, sizeof file_candidate));
    assert(candidate.writes > 0 && EEPROM.writes == 0 && revision.unchanged(before));
    assert(capture.state() == Capture::State::Capturing);
    assert(full_capture.state() == FullCapture::State::Capturing);
    assert(EEPROM_Init_Write() == 1);
    assert(!revision.unchanged(before));
    assert(std::memcmp(candidate.bytes, EEPROM.bytes, sizeof candidate.bytes) == 0);
    assert(EEPROM.bytes[0] == 'G' && EEPROM.bytes[IP_ADR1] == ip_adr1);
    assert(std::memcmp(EEPROM.bytes + EEADDR, &Band_Cal_Table[0], sizeof(BandCal)) == 0);
    assert(std::memcmp(EEPROM.bytes + EEADDR + sizeof(BandCal), &Band_Cal_Table[1], sizeof(BandCal)) == 0);
    assert(std::memcmp(EEPROM.bytes + EEADDR + (NUM_SETS - 1) * sizeof(BandCal),
                       &Band_Cal_Table[NUM_SETS - 1], sizeof(BandCal)) == 0);
    assert(EEPROM.bytes[904] == 0xa5);

    ImageWriter truncated;
    std::memcpy(truncated.bytes, EEPROM.bytes, sizeof truncated.bytes);
    set_hv_max = 12345.6f;
    DBG_Serial.log.clear();
    assert(meter_serialize_configuration(truncated));
    assert(!std::memcmp(truncated.bytes + HV_MAX_OFFSET, "1234", 4));
    assert(DBG_Serial.log.find("WARNING - Numeric setting truncated") != std::string::npos);
    set_hv_max = 28.5f;

    ImageWriter short_fields;
    std::memcpy(short_fields.bytes, EEPROM.bytes, sizeof short_fields.bytes);
    set_curr_max = 0.1f;
    hv_cal_factor = 0;
    curr_zero_offset = -0.5f;
    assert(meter_serialize_configuration(short_fields));
    assert(!std::memcmp(short_fields.bytes + CURR_MAX_OFFSET, "0.1\0", 4));
    assert(!std::memcmp(short_fields.bytes + HV_CAL_OFFSET, "100.", 4));
    assert(!std::memcmp(short_fields.bytes + CURR_0_OFFSET, "-0.5", 4));
    assert(hv_cal_factor == 1.0f);
    set_curr_max = 10.0f;
    curr_zero_offset = 2.5f;
#ifdef RFPM_METER_RECOVERY_INTERLOCK
    uint8_t original[sizeof EEPROM.bytes];
    std::memcpy(original, EEPROM.bytes, sizeof original);
    const unsigned original_writes = EEPROM.writes;
    const uint64_t before_rejected = revision.revision();
    Band_Cal_Table[0].Cpl_Fwd = 9;
    hv_cal_factor = 0;
    assert(meter_eeprom_gate.exclusive([&]() {
        assert(EEPROM_Init_Write() == 0);
        return true;
    }));
    assert(rejected_writes == 1 && EEPROM.writes == original_writes);
    assert(revision.unchanged(before_rejected));
    assert(std::memcmp(original, EEPROM.bytes, sizeof original) == 0);
    assert(hv_cal_factor == 0);
    meter_recovery_ready = true;
    hv_cal_factor = 1;
    EEPROM.reject_nested_write = true;
    assert(EEPROM_Init_Write() == 0);
    assert(rejected_writes == 2 && !meter_output_allowed());
#endif
}
