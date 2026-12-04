#define RFPM_METER_FILE_CONFIG
#define ENET
#define TEENSY4_CW_PTT

#include "RFPM_ConfigStore.h"
#include "RFPM_MeterFileConfig.h"
#include "RFPM_MeterRuntimeConfig.h"
#include "RFPM_RecoveryStatus.h"
#include "RFPM_RestoreValidation.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <math.h>
#include <new>
#include <stdlib.h>

// Minimal Teensy / sketch environment to compile actual RF_Wattmeter_Teensy41_PCB_V1.ino
// file-config functions against real LittleFS.
namespace {
constexpr unsigned block_size = 4096;
constexpr unsigned block_count = 64;
uint8_t flash[block_size * block_count];

int read_block(const lfs_config *c, lfs_block_t block, lfs_off_t off, void *buf, lfs_size_t sz) {
    std::memcpy(buf, flash + block * c->block_size + off, sz);
    return 0;
}
int prog_block(const lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buf, lfs_size_t sz) {
    const uint8_t *src = static_cast<const uint8_t *>(buf);
    uint8_t *dst = flash + block * c->block_size + off;
    for (lfs_size_t i = 0; i < sz; ++i) {
        if ((dst[i] & src[i]) != src[i]) return LFS_ERR_CORRUPT;
        dst[i] &= src[i];
    }
    return 0;
}
int erase_block(const lfs_config *c, lfs_block_t block) {
    std::memset(flash + block * c->block_size, 0xFF, c->block_size);
    return 0;
}
int sync_block(const lfs_config *) { return 0; }

lfs_config make_lfs_config() {
    lfs_config c = {};
    c.read = read_block;
    c.prog = prog_block;
    c.erase = erase_block;
    c.sync = sync_block;
    c.read_size = 128;
    c.prog_size = 128;
    c.block_size = block_size;
    c.block_count = block_count;
    c.block_cycles = 800;
    c.cache_size = 128;
    c.lookahead_size = 128;
    return c;
}
}  // namespace

struct RFPM_ConfigStorage {
    enum class MountResult { Mounted, Blank, Unavailable };
    lfs_t fs = {};
    lfs_config cfg = make_lfs_config();
    bool mounted = false;
    bool force_unavailable = false;

    void reset_blank() {
        if (mounted) { lfs_unmount(&fs); mounted = false; }
        std::memset(flash, 0xFF, sizeof flash);
        force_unavailable = false;
    }
    void format_and_mount() {
        reset_blank();
        assert(lfs_format(&fs, &cfg) == 0);
        assert(lfs_mount(&fs, &cfg) == 0);
        mounted = true;
    }
    MountResult mount() {
        if (force_unavailable) return MountResult::Unavailable;
        if (mounted) return MountResult::Mounted;
        if (lfs_mount(&fs, &cfg) == 0) {
            mounted = true;
            return MountResult::Mounted;
        }
        return MountResult::Blank;
    }
    lfs_t *filesystem() { return mounted ? &fs : nullptr; }
};

enum {
    HIGH = 1, LOW = 0, PWR = 1, RESET_EEPROM = 0,
    PTT_OUT = 1, PTT_OUT2 = 2, CW_KEY_OUT = 3,
    BAND_DEC_A_0 = 10, BAND_DEC_A_1 = 11, BAND_DEC_A_2 = 12, BAND_DEC_A_3 = 13,
    BAND_DEC_A_4 = 14, BAND_DEC_A_5 = 15, BAND_DEC_A_6 = 16, BAND_DEC_A_7 = 17,
    BAND_DEC_B_0 = 20, BAND_DEC_B_1 = 21, BAND_DEC_B_2 = 22, BAND_DEC_B_3 = 23,
    BAND_DEC_B_4 = 24, BAND_DEC_B_5 = 25, BAND_DEC_B_6 = 26, BAND_DEC_B_7 = 27,
    BAND_DEC_C_0 = 30, BAND_DEC_C_1 = 31, BAND_DEC_C_2 = 32,
    EE_RESERVED_BYTE1 = 1, OP_MODE_OFFSET = 2, COUPLERSETNUM_OFFSET = 3,
    SER_DATA_OUT_OFFSET = 4, HV_MAX_OFFSET = 5, V14_MAX_OFFSET = 9,
    TEMP_MAX_OFFSET = 13, METERID_OFFSET = 14, SPARE0_OFFSET = 15,
    CALLSIGN_OFFSET = 16, CURR_MAX_OFFSET = 23, HV_CAL_OFFSET = 27,
    V14_CAL_OFFSET = 32, CURR_CAL_OFFSET = 36, TEMP_CAL_OFFSET = 40,
    CURR_0_OFFSET = 44, TRANS_INPUT = 48, TRANS_A = 49, TRANS_B = 50,
    TRANS_C = 51, DIS_OTRSP_BAND_CHANGE = 52, PTT_IN_POLARITY = 53,
    PTT_OUT_POLARITY = 54, CW_KEY_OUT_POLARITY = 55, PORTA_IS_PTT = 56,
    PORTB_IS_PTT = 57, PORTC_IS_PTT = 58, ENET_ENABLE = 59,
    ENET_DATA_OUT_OFFSET = 60, IP_ADR1 = 61, MY_IP_ADR0 = 62,
    DEST_IP_ADR0 = 63, EEADDR = 64, SETPOINT_LEN = 4, CALLSIGN_LEN = 7,
    NUM_SETS = 21, DEF_SUBNET_IP_ADR1 = 2, DEF_MY_IP_ADR0 = 190,
    DEF_DEST_IP_ADR0 = 65, default_METERID = 101
};
static constexpr float HV_MAX = 28.5f, V14_MAX = 14.8f, CURR_MAX = 15.0f;
static constexpr uint8_t TEMP_MAX = 70;

struct FakeEEPROM {
    uint8_t bytes[4284] = {};
    size_t length() const { return sizeof bytes; }
    uint8_t read(int addr) const { return bytes[addr]; }
    void update(int addr, uint8_t value) { bytes[addr] = value; }
} EEPROM;
FakeEEPROM &meter_eeprom = EEPROM;

struct Debug {
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
} DBG_Serial;

struct FakeTimer {
    unsigned ends = 0;
    void end() { ++ends; }
} ptt_seq_timer;

#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(x) for (int _atomic_once = 1; _atomic_once; _atomic_once = 0)

static bool pin_state[64] = {};
void digitalWriteFast(int pin, int value) { pin_state[pin] = value != 0; }
void delay(int) {}
template <typename T> T constrain(T v, int lo, int hi) {
    return v < static_cast<T>(lo) ? static_cast<T>(lo)
                                  : (v > static_cast<T>(hi) ? static_cast<T>(hi) : v);
}

struct Band_Cal {
    char BandName[12];
    float Cpl_Fwd, Slope_F, Offset_F, Cpl_Ref, Slope_R, Offset_R;
    uint8_t band_input_pattern, band_A_output_pattern, band_B_output_pattern, band_C_output_pattern;
};
static_assert(EEADDR + NUM_SETS * sizeof(Band_Cal) == 904, "Unexpected meter layout");
Band_Cal Band_Cal_Table[NUM_SETS] = {};
Band_Cal Band_Cal_Table_Def[NUM_SETS] = {};

static constexpr bool meter_snapshot_layout_supported = true;
static volatile bool meter_config_ready = false;
static RFPM_RecoveryStatus::State meter_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
static RFPM_ConfigStorage meter_config_storage;
alignas(RFPM_MeterFileConfig) static uint8_t meter_file_config_storage[sizeof(RFPM_MeterFileConfig)];
static RFPM_MeterFileConfig *meter_file_config = nullptr;
static RFPM_MeterRuntimeConfig meter_config;

uint8_t op_mode = 1, CouplerSetNum = 0, ser_data_out = 1, enet_data_out = 1;
uint8_t set_temp_max = 70, METERID = 101, ip_adr1 = 2, my_ip_adr0 = 190, dest_ip_adr0 = 65;
uint8_t Reset_Flag = 0;
volatile uint8_t ptt_seq_phase = 0, ptt_followup_pending = 0;
float set_hv_max = 28.5f, set_v14_max = 14.8f, set_curr_max = 15.0f;
float hv_cal_factor = 1.0f, v14_cal_factor = 1.0f, curr_cal_factor = 1.0f;
float temp_cal_factor = 1.0f, curr_zero_offset = 2.5f;
char Callsign[CALLSIGN_LEN] = "K7MDL";

unsigned reboot_count = 0, read_count = 0, cal_table_count = 0, ptt_reeval_count = 0;
void meter_inhibit_outputs();
void meter_reboot() { meter_inhibit_outputs(); ++reboot_count; }
uint8_t EEPROM_Init_Read() { ++read_count; return 1; }
void Cal_Table() { ++cal_table_count; }
void PTT_reevaluate() { ++ptt_reeval_count; }

#include "meter_file_functions.inc"

static bool valid_meter(const uint8_t *img, size_t sz) {
    return RFPM_RestoreValidation::meter_v1(img, sz).issue ==
           RFPM_RestoreValidation::Issue::None;
}

static void init_defaults() {
    for (unsigned i = 0; i < NUM_SETS; ++i) {
        std::snprintf(Band_Cal_Table_Def[i].BandName, sizeof Band_Cal_Table_Def[i].BandName, "B%u", i);
        Band_Cal_Table_Def[i].Cpl_Fwd = 70.0f;
        Band_Cal_Table_Def[i].Slope_F = -0.025f;
        Band_Cal_Table_Def[i].Offset_F = 0.5f;
        Band_Cal_Table_Def[i].Cpl_Ref = 70.0f;
        Band_Cal_Table_Def[i].Slope_R = -0.025f;
        Band_Cal_Table_Def[i].Offset_R = 0.5f;
    }
}

static void make_image(uint8_t (&img)[904], uint8_t enet_en, uint8_t meter_id) {
    write_Cal_Table_from_Default();
    METERID = meter_id;
    std::memset(img, 0, sizeof img);
    RFPM_MeterImageWriter w(img, sizeof img);
    assert(meter_serialize_configuration(w) && w.valid());
    img[ENET_ENABLE] = enet_en;
    img[IP_ADR1] = DEF_SUBNET_IP_ADR1;
    img[MY_IP_ADR0] = DEF_MY_IP_ADR0;
    img[DEST_IP_ADR0] = DEF_DEST_IP_ADR0;
    assert(valid_meter(img, sizeof img));
}

static void reset_file_config_object() {
    if (meter_file_config) {
        meter_file_config->~RFPM_MeterFileConfig();
        meter_file_config = nullptr;
    }
}

int main() {
    init_defaults();

    // 1. BLANK storage -> outputs inhibited, recovery Ethernet enabled
    meter_config_storage.reset_blank();
    reset_file_config_object();
    meter_initialize_file_config();
    assert(!meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::Blank);
    assert(meter_enet_enabled());
    assert(pin_state[PTT_OUT] && pin_state[PTT_OUT2] && pin_state[CW_KEY_OUT]);

    // 2. Provision file 0 with ENET_ENABLE=0; verify normal boot respects ENET_ENABLE=0
    //    and overlays EEPROM operating state separately.
    meter_config_storage.format_and_mount();
    uint8_t img[904];
    make_image(img, 0, 101);
    {
        RFPM_ConfigStore<904> store(*meter_config_storage.filesystem(), 1);
        assert(store.stage(img, RFPM_CRC32::compute(img, sizeof img), valid_meter));
        assert(store.commit(valid_meter));
    }
    EEPROM.bytes[OP_MODE_OFFSET] = 2;
    EEPROM.bytes[COUPLERSETNUM_OFFSET] = 5;
    EEPROM.bytes[SER_DATA_OUT_OFFSET] = 0;
    EEPROM.bytes[ENET_DATA_OUT_OFFSET] = 0;

    reset_file_config_object();
    meter_initialize_file_config();
    assert(meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::Ready);
    assert(!meter_enet_enabled());  // ENET_ENABLE=0 respected when READY
    assert(meter_config.read(COUPLERSETNUM_OFFSET) == 5);
    assert(meter_config.read(OP_MODE_OFFSET) == 2);
    assert(meter_config.read(METERID_OFFSET) == 101);

    // 3. Operating-state updates (EE_Save_State / toggles) stay in EEPROM, refresh runtime view,
    //    do NOT reboot, and do NOT rotate LittleFS history!
    CouplerSetNum = 12;
    op_mode = 1;
    ser_data_out = 1;
    enet_data_out = 1;
    assert(EE_Save_State() == 1);
    assert(reboot_count == 0 && meter_output_allowed());
    assert(EEPROM.read(COUPLERSETNUM_OFFSET) == 12);
    assert(meter_config.read(COUPLERSETNUM_OFFSET) == 12);
    toggle_enet_data_out(0);
    toggle_ser_data_output(0);
    assert(meter_config.read(ENET_DATA_OUT_OFFSET) == 0);
    assert(meter_config.read(SER_DATA_OUT_OFFSET) == 0);
    {
        lfs_info info;
        assert(lfs_stat(meter_config_storage.filesystem(), "/config/1", &info) == LFS_ERR_NOENT);
    }

    // 4. meter_update_setting: unchanged is a no-op; changed saves, rotates history, and reboots
    assert(meter_update_setting(ENET_ENABLE, 0));
    assert(reboot_count == 0 && meter_output_allowed());
    assert(meter_update_setting(ENET_ENABLE, 1));
    assert(reboot_count == 1 && !meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::Pending);

    // Reboot reload: ENET_ENABLE is now 1, history v1 has previous ENET_ENABLE=0
    reset_file_config_object();
    meter_initialize_file_config();
    assert(meter_output_allowed() && meter_enet_enabled());
    {
        RFPM_ConfigStore<904> store(*meter_config_storage.filesystem(), 1);
        uint8_t hist[904];
        assert(store.load_version(1, hist, valid_meter) == RFPM_ConfigStore<904>::Status::Ready);
        assert(hist[ENET_ENABLE] == 0);
    }

    // 5. write_Arduino_EEPROM rejects non-finite values without inhibiting outputs
    const float saved_hv = set_hv_max;
    set_hv_max = std::numeric_limits<float>::quiet_NaN();
    assert(write_Arduino_EEPROM() == 0);
    assert(meter_output_allowed() && reboot_count == 1);
    set_hv_max = saved_hv;

    // Changed calibration write saves to file 0 and reboots
    METERID = 109;
    assert(write_Arduino_EEPROM() == 1);
    assert(reboot_count == 2 && !meter_output_allowed());

    // Reboot reload and test Factory Reset (resets BOTH file 0 AND EEPROM operating state!)
    reset_file_config_object();
    meter_initialize_file_config();
    assert(meter_output_allowed() && meter_config.read(METERID_OFFSET) == 109);
    EEPROM.bytes[COUPLERSETNUM_OFFSET] = 9;
    EEPROM.bytes[SER_DATA_OUT_OFFSET] = 0;
    EEPROM.bytes[ENET_DATA_OUT_OFFSET] = 0;
    Reset_Flag = 1;
    assert(reset_EEPROM() == 1);
    assert(reboot_count == 3 && !meter_output_allowed());
    assert(EEPROM.read(OP_MODE_OFFSET) == PWR);
    assert(EEPROM.read(COUPLERSETNUM_OFFSET) == 0);
    assert(EEPROM.read(SER_DATA_OUT_OFFSET) == 1);
    assert(EEPROM.read(ENET_DATA_OUT_OFFSET) == 1);

    // After reboot from factory reset, file 0 has default METERID=101 and history v1 has 109
    reset_file_config_object();
    meter_initialize_file_config();
    assert(meter_output_allowed());
    assert(meter_config.read(METERID_OFFSET) == default_METERID);
    assert(meter_config.read(COUPLERSETNUM_OFFSET) == 0);
    {
        RFPM_ConfigStore<904> store(*meter_config_storage.filesystem(), 1);
        uint8_t hist[904];
        assert(store.load_version(1, hist, valid_meter) == RFPM_ConfigStore<904>::Status::Ready);
        assert(hist[METERID_OFFSET] == 109);
    }

    // Second factory reset when file 0 is already factory defaults: resets EEPROM state without rebooting!
    EEPROM.bytes[COUPLERSETNUM_OFFSET] = 14;
    Reset_Flag = 1;
    assert(reset_EEPROM() == 1);
    assert(reboot_count == 3 && meter_output_allowed());
    assert(EEPROM.read(COUPLERSETNUM_OFFSET) == 0);
    assert(meter_config.read(COUPLERSETNUM_OFFSET) == 0);
    assert(read_count == 1 && ptt_reeval_count == 1);

    // 6. Corrupt file 0 -> outputs inhibited, INVALID_IMAGE, recovery Ethernet forced ON
    lfs_file_t f;
    assert(lfs_file_open(meter_config_storage.filesystem(), &f, "/config/0", LFS_O_WRONLY | LFS_O_TRUNC) == 0);
    const uint8_t bad[4] = {0, 0, 0, 0};
    assert(lfs_file_write(meter_config_storage.filesystem(), &f, bad, sizeof bad) == 4);
    assert(lfs_file_close(meter_config_storage.filesystem(), &f) == 0);
    reset_file_config_object();
    meter_initialize_file_config();
    assert(!meter_output_allowed());
    assert(meter_recovery_status == RFPM_RecoveryStatus::State::InvalidImage);
    assert(meter_enet_enabled());

    assert(lfs_unmount(meter_config_storage.filesystem()) == 0);
    std::printf("actual firmware meter file-config tests passed\n");
    return 0;
}
