#include "RFPM_Recovery.h"
#include "RFPM_EEPROMRestore.h"
#include "RFPM_ConfigStore.h"
#include "RFPM_ConfigMigration.h"
#include "RFPM_MeterFileConfig.h"
#include "RFPM_RestoreValidation.h"
#include "MeterFileSnapshot.h"
#include "MeterSnapshot.h"
#include "RotorMigration.h"
#include "RotorFileRestore.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <math.h>
#include <stdlib.h>
#include <string>

namespace MeterEncoderFixture {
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
struct FakeEEPROM { size_t length() const { return 4284; } } EEPROM;
struct Debug {
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
} DBG_Serial;
struct Band_Cal {
    char BandName[12];
    float Cpl_Fwd, Slope_F, Offset_F, Cpl_Ref, Slope_R, Offset_R;
    uint8_t band_input_pattern, band_A_output_pattern, band_B_output_pattern, band_C_output_pattern;
} Band_Cal_Table[NUM_SETS] = {};
static_assert(EEADDR + NUM_SETS * sizeof(Band_Cal) == 904, "Unexpected meter image layout");
uint8_t op_mode = 1, CouplerSetNum = 1, ser_data_out = 1, enet_data_out = 1;
uint8_t set_temp_max = 70, METERID = 101, ip_adr1 = 2, my_ip_adr0 = 188, dest_ip_adr0 = 65;
float set_hv_max = 28.5f, set_v14_max = 14.8f, set_curr_max = 10.0f;
float hv_cal_factor = 8.18f, v14_cal_factor = 2.12f, curr_cal_factor = 1.0f;
float temp_cal_factor = 1.0f, curr_zero_offset = 2.5f;
char Callsign[CALLSIGN_LEN] = "TEST";
void delay(int) {}
#define ENET
#include "meter_serializer.inc"
#undef ENET

void initialize() {
    for (unsigned i = 0; i < NUM_SETS; ++i) {
        std::snprintf(Band_Cal_Table[i].BandName, sizeof Band_Cal_Table[i].BandName, "B%u", i);
        Band_Cal_Table[i].Cpl_Fwd = 1.0f + i;
        Band_Cal_Table[i].Cpl_Ref = 2.0f + i;
        Band_Cal_Table[i].Slope_F = Band_Cal_Table[i].Slope_R = 1.0f;
        Band_Cal_Table[i].band_A_output_pattern = i;
    }
}
}

namespace {
const unsigned block_size = 65536;
const unsigned block_count = 4;
uint8_t flash[block_size * block_count];
uint8_t initial[sizeof flash];
int cut_at, operations, failed, erases, cut_fraction;

int read_block(const lfs_config *config, lfs_block_t block, lfs_off_t offset,
               void *buffer, lfs_size_t size) {
    if (failed) return LFS_ERR_IO;
    std::memcpy(buffer, flash + block * config->block_size + offset, size);
    return 0;
}

int program_block(const lfs_config *config, lfs_block_t block, lfs_off_t offset,
                  const void *buffer, lfs_size_t size) {
    if (failed) return LFS_ERR_IO;
    const uint8_t *source = static_cast<const uint8_t *>(buffer);
    uint8_t *dest = flash + block * config->block_size + offset;
    const bool interrupted = ++operations == cut_at;
    const lfs_size_t limit = interrupted ? size * cut_fraction / 2 : size;
    for (lfs_size_t i = 0; i < limit; i++) {
        if ((dest[i] & source[i]) != source[i]) return LFS_ERR_CORRUPT;
        dest[i] &= source[i];
    }
    if (interrupted) {
        failed = 1;
        return LFS_ERR_IO;
    }
    return 0;
}

int erase_block(const lfs_config *config, lfs_block_t block) {
    if (failed) return LFS_ERR_IO;
    ++erases;
    const bool interrupted = ++operations == cut_at;
    std::memset(flash + block * config->block_size, 0xFF,
                interrupted ? config->block_size * cut_fraction / 2 : config->block_size);
    if (interrupted) {
        failed = 1;
        return LFS_ERR_IO;
    }
    return 0;
}

int sync_block(const lfs_config *) {
    if (failed) return LFS_ERR_IO;
    if (++operations == cut_at) {
        failed = 1;
        return LFS_ERR_IO;
    }
    return 0;
}

lfs_config configuration() {
    lfs_config config = {};
    config.read = read_block;
    config.prog = program_block;
    config.erase = erase_block;
    config.sync = sync_block;
    config.read_size = 128;
    config.prog_size = 128;
    config.block_size = block_size;
    config.block_count = block_count;
    config.block_cycles = 800;
    config.cache_size = 128;
    config.lookahead_size = 128;
    return config;
}

int find_erase_cycle(const lfs_config &config) {
    lfs_t lfs;
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    if (lfs_format(&lfs, &config) || lfs_mount(&lfs, &config)) return -1;
    RFPM_Recovery journal(lfs, RFPM_Recovery::Device::MeterV1);
    if (!journal.begin_provisioning() ||
        !journal.complete_verified([] { return true; })) return -1;
    for (int i = 0; i < 20000; i++) {
        erases = 0;
        if (!journal.begin_restore() ||
            !journal.complete_verified([] { return true; })) return -1;
        if (erases) {
            if (lfs_unmount(&lfs)) return -1;
            return i;
        }
    }
    return -1;
}

int exercise_provisioning(const lfs_config &config, int fraction) {
    lfs_t lfs;
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    if (lfs_format(&lfs, &config) || lfs_mount(&lfs, &config)) return 13;
    if (lfs_unmount(&lfs)) return 14;
    std::memcpy(initial, flash, sizeof flash);

    int cuts = 0;
    for (int cut = 1; cut < 100; ++cut) {
        std::memcpy(flash, initial, sizeof flash);
        failed = operations = cut_at = 0;
        if (lfs_mount(&lfs, &config)) return 15;
        operations = 0;
        cut_at = cut;
        cut_fraction = fraction;
        RFPM_Recovery journal(lfs, RFPM_Recovery::Device::MeterV1);
        const bool result = journal.begin_provisioning();
        const bool did_cut = failed;
        failed = cut_at = operations = 0;
        if (lfs_unmount(&lfs)) return 16;
        lfs_t reboot;
        const int mounted = lfs_mount(&reboot, &config);
        if (mounted == 0) {
            RFPM_Recovery after_restart(reboot, RFPM_Recovery::Device::MeterV1);
            const RFPM_Recovery::State state = after_restart.state();
            if (state == RFPM_Recovery::State::Ready) return 17;
            if (result && state != RFPM_Recovery::State::Pending) return 18;
            if (lfs_unmount(&reboot)) return 19;
        } else if (result) {
            return 20;
        }
        if (!did_cut) {
            if (!result) return 21;
            break;
        }
        if (result) return 22;
        ++cuts;
    }
    if (cuts < 2) return 23;
    std::printf("provision fraction %d/2: %d interrupted operations\n", fraction, cuts);
    return 0;
}

int exercise(const lfs_config &config, bool finishing, int cycles, int fraction) {
    lfs_t lfs;
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    if (lfs_format(&lfs, &config) || lfs_mount(&lfs, &config)) return 1;
    RFPM_Recovery setup(lfs, RFPM_Recovery::Device::MeterV1);
    if (!setup.begin_provisioning() ||
        !setup.complete_verified([] { return true; })) return 2;
    RFPM_Recovery other_device(lfs, RFPM_Recovery::Device::RotatorV1);
    if (other_device.state() != RFPM_Recovery::State::Unprovisioned) return 12;
    for (int i = 0; i < cycles; i++) {
        if (!setup.begin_restore() ||
            !setup.complete_verified([] { return true; })) return 3;
    }
    if (finishing && !setup.begin_restore()) return 4;
    if (lfs_unmount(&lfs)) return 5;
    std::memcpy(initial, flash, sizeof flash);

    int cuts = 0;
    for (int cut = 1; cut < 100; cut++) {
        std::memcpy(flash, initial, sizeof flash);
        failed = operations = cut_at = 0;
        if (lfs_mount(&lfs, &config)) return 6;
        operations = 0;
        cut_at = cut;
        cut_fraction = fraction;
        RFPM_Recovery journal(lfs, RFPM_Recovery::Device::MeterV1);
        if (finishing && !journal.begin_recovery([] { return true; })) return 28;
        const bool result = finishing
            ? journal.complete_verified([] { return true; })
            : journal.begin_restore();
        const bool did_cut = failed;
        failed = cut_at = operations = 0;
        if (lfs_unmount(&lfs)) return 24;
        lfs_t reboot;
        if (lfs_mount(&reboot, &config) == 0) {
            RFPM_Recovery after_restart(reboot, RFPM_Recovery::Device::MeterV1);
            const RFPM_Recovery::State state = after_restart.state();
            if (state != RFPM_Recovery::State::Ready &&
                state != RFPM_Recovery::State::Pending) return 7;
            if (result && state != (finishing ? RFPM_Recovery::State::Ready
                                             : RFPM_Recovery::State::Pending)) return 25;
            if (lfs_unmount(&reboot)) return 8;
        } else if (result) {
            return 26;
        }
        if (!did_cut) {
            if (!result) return 9;
            break;
        }
        if (result) return 27;
        ++cuts;
    }
    if (cuts < 2) return 10;
    std::printf("%s after %d cycles, fraction %d/2: %d interrupted operations\n",
                finishing ? "finish" : "begin", cycles, fraction, cuts);
    return 0;
}

int exercise_interrupted_restore(const lfs_config &config) {
    using Restore = RFPM_EEPROMRestore<6>;
    const uint8_t target[6] = {'G', 11, 12, 13, 14, 15};
    for (unsigned cut = 0; cut <= 12; ++cut) {
        std::memset(flash, 0xFF, sizeof flash);
        failed = operations = cut_at = 0;
        lfs_t lfs;
        if (lfs_format(&lfs, &config) || lfs_mount(&lfs, &config)) return 30;
        RFPM_Recovery journal(lfs, RFPM_Recovery::Device::MeterV1);
        if (!journal.begin_provisioning() ||
            !journal.complete_verified([] { return true; })) return 31;
        uint8_t eeprom[6] = {'G', 1, 2, 3, 4, 5};
        auto validate = [](const uint8_t *image, size_t size) {
            return size == 6 && image[0] == 'G';
        };
        auto read = [&](size_t i) { return eeprom[i]; };
        auto write = [&](size_t i, uint8_t value) {
            if (journal.state() != RFPM_Recovery::State::Pending) return false;
            eeprom[i] = value;
            return true;
        };
        Restore restore;
        if (!restore.stage(target, sizeof target, sizeof eeprom, validate) ||
            !restore.begin(journal, [] { return true; })) return 32;
        for (unsigned i = 0; i < cut; ++i) restore.step(journal, read, write);
        if (cut < 6) {
            eeprom[0] = 0xff;
            eeprom[5] = 0xff;
        }
        if (lfs_unmount(&lfs)) return 33;

        lfs_t reboot;
        if (lfs_mount(&reboot, &config)) return 34;
        RFPM_Recovery pending(reboot, RFPM_Recovery::Device::MeterV1);
        if (pending.state() != RFPM_Recovery::State::Pending) return 35;
        bool verification_called = false;
        if (pending.begin_restore() ||
            pending.complete_verified([&] { verification_called = true; return true; }) ||
            verification_called || pending.begin_recovery([] { return false; }) ||
            pending.state() != RFPM_Recovery::State::Pending) return 41;
        Restore recovery;
        if (!recovery.stage(target, sizeof target, sizeof eeprom, validate) ||
            !recovery.begin_recovery(pending, [] { return true; },
                                     [] { return true; })) return 36;
        auto recover_write = [&](size_t i, uint8_t value) {
            if (pending.state() != RFPM_Recovery::State::Pending) return false;
            eeprom[i] = value;
            return true;
        };
        while (recovery.state() == Restore::State::Writing ||
               recovery.state() == Restore::State::Verifying)
            recovery.step(pending, read, recover_write);
        RFPM_EEPROMWriteRevision writes;
        if (recovery.state() != Restore::State::Verified ||
            !recovery.complete(pending, writes, read, validate) ||
            std::memcmp(eeprom, target, sizeof target)) return 37;
        if (lfs_unmount(&reboot)) return 38;
        lfs_t after_recovery;
        if (lfs_mount(&after_recovery, &config)) return 39;
        RFPM_Recovery ready(after_recovery, RFPM_Recovery::Device::MeterV1);
        if (ready.state() != RFPM_Recovery::State::Ready) return 40;
        if (lfs_unmount(&after_recovery)) return 41;
    }
    std::printf("restore interruption at all 13 step boundaries: pending until recovery\n");
    return 0;
}

const size_t config_size = 904;
using ConfigStore = RFPM_ConfigStore<config_size>;

bool valid_config(const uint8_t *image, size_t size) {
    return size == config_size && image[0] == 'G';
}

bool write_config(ConfigStore &store, uint8_t version) {
    uint8_t image[config_size] = {'G', version, 2, 3, 4, 5};
    return store.stage(image, RFPM_CRC32::compute(image, sizeof image), valid_config) &&
           store.commit(valid_config);
}

int file_version(lfs_t &fs, const char *path) {
    lfs_file_t file;
    if (lfs_file_open(&fs, &file, path, LFS_O_RDONLY) < 0) return -1;
    uint8_t data[16 + config_size];
    const bool ok = lfs_file_read(&fs, &file, data, sizeof data) ==
                    static_cast<lfs_ssize_t>(sizeof data);
    const int closed = lfs_file_close(&fs, &file);
    if (!ok || closed || std::memcmp(data, "RFPC", 4) || data[16] != 'G' ||
        RFPM_CRC32::compute(data + 16, config_size) !=
            (static_cast<uint32_t>(data[12]) | (static_cast<uint32_t>(data[13]) << 8) |
             (static_cast<uint32_t>(data[14]) << 16) | (static_cast<uint32_t>(data[15]) << 24)))
        return -1;
    return data[17];
}

void exercise_config_store(const lfs_config &config) {
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    lfs_t fs;
    assert(!lfs_format(&fs, &config) && !lfs_mount(&fs, &config));
    ConfigStore store(fs, 1);
    uint8_t loaded[config_size];
    assert(store.load_active(loaded, valid_config) == ConfigStore::Status::Missing);
    uint8_t invalid[config_size] = {'G', 9, 2, 3, 4, 5};
    assert(!store.stage(invalid, 0, valid_config));
    for (uint8_t i = 1; i <= 7; ++i) {
        if (!write_config(store, i)) {
            std::fprintf(stderr, "config version %u failed\n", i);
            assert(false);
        }
    }
    assert(store.load_active(loaded, valid_config) == ConfigStore::Status::Ready);
    assert(loaded[1] == 7);
    const char *paths[] = {"/config/0", "/config/1", "/config/2",
                           "/config/3", "/config/4", "/config/5"};
    for (size_t i = 0; i < 6; ++i) assert(file_version(fs, paths[i]) == 7 - static_cast<int>(i));
    ConfigStore wrong_device(fs, 2);
    assert(wrong_device.load_active(loaded, valid_config) == ConfigStore::Status::Invalid);
    uint8_t staged[config_size] = {'G', 8, 2, 3, 4, 5};
    assert(store.begin_stage(RFPM_CRC32::compute(staged, sizeof staged)));
    assert(!store.stage_chunk(100, staged + 100, 100));
    assert(store.stage_chunk(0, staged, 100));
    assert(store.stage_chunk(0, staged, 100));
    assert(!store.finish_stage(valid_config));
    assert(store.stage_chunk(100, staged + 100, sizeof staged - 100));
    assert(store.finish_stage(valid_config));
    store.abort_stage();
    assert(!store.commit(valid_config));
    assert(store.begin_stage(RFPM_CRC32::compute(staged, sizeof staged)));
    assert(store.stage_chunk(0, staged, 100));
    staged[1] ^= 1;
    assert(!store.stage_chunk(0, staged, 100));
    assert(!store.finish_stage(valid_config));
    assert(!store.commit(valid_config));
    assert(store.load_active(loaded, valid_config) == ConfigStore::Status::Ready && loaded[1] == 7);
    staged[1] ^= 1;
    assert(store.stage(staged, RFPM_CRC32::compute(staged, sizeof staged), valid_config));
    lfs_file_t damaged;
    assert(!lfs_file_open(&fs, &damaged, "/config-candidate", LFS_O_WRONLY));
    assert(lfs_file_seek(&fs, &damaged, 17, LFS_SEEK_SET) == 17);
    const uint8_t corrupted = 9;
    assert(lfs_file_write(&fs, &damaged, &corrupted, 1) == 1);
    assert(!lfs_file_close(&fs, &damaged));
    assert(!store.commit(valid_config));
    assert(store.load_active(loaded, valid_config) == ConfigStore::Status::Ready && loaded[1] == 7);
    assert(!lfs_unmount(&fs));
    std::memcpy(initial, flash, sizeof flash);

    for (int fraction = 0; fraction <= 2; ++fraction) {
        int stage_cuts = 0;
        for (int cut = 1; cut < 100; ++cut) {
            std::memcpy(flash, initial, sizeof flash);
            failed = operations = cut_at = 0;
            assert(!lfs_mount(&fs, &config));
            ConfigStore writer(fs, 1);
            uint8_t candidate[config_size] = {'G', 8, 2, 3, 4, 5};
            operations = 0;
            cut_at = cut;
            cut_fraction = fraction;
            const bool staged_ok = writer.stage(
                candidate, RFPM_CRC32::compute(candidate, sizeof candidate), valid_config);
            const bool did_cut = failed;
            failed = operations = cut_at = 0;
            assert(!lfs_unmount(&fs));
            lfs_t reboot;
            assert(!lfs_mount(&reboot, &config));
            ConfigStore after(reboot, 1);
            assert(after.load_active(loaded, valid_config) == ConfigStore::Status::Ready);
            assert(loaded[1] == 7 && !after.commit(valid_config));
            assert(!lfs_unmount(&reboot));
            if (!did_cut) {
                assert(staged_ok);
                break;
            }
            assert(!staged_ok);
            ++stage_cuts;
        }
        assert(stage_cuts > 2);
        std::printf("config staging fraction %d/2: %d interrupted operations\n", fraction, stage_cuts);
        int cuts = 0;
        for (int cut = 1; cut < 400; ++cut) {
            std::memcpy(flash, initial, sizeof flash);
            failed = operations = cut_at = 0;
            assert(!lfs_mount(&fs, &config));
            ConfigStore writer(fs, 1);
            uint8_t candidate[config_size] = {'G', 8, 2, 3, 4, 5};
            assert(writer.stage(candidate, RFPM_CRC32::compute(candidate, sizeof candidate),
                                valid_config));
            operations = 0;
            cut_at = cut;
            cut_fraction = fraction;
            const bool committed = writer.commit(valid_config);
            const bool did_cut = failed;
            failed = operations = cut_at = 0;
            assert(!lfs_unmount(&fs));
            lfs_t reboot;
            assert(!lfs_mount(&reboot, &config));
            ConfigStore after(reboot, 1);
            const ConfigStore::Status status = after.load_active(loaded, valid_config);
            assert(status == ConfigStore::Status::Ready || status == ConfigStore::Status::Interrupted);
            if (status == ConfigStore::Status::Ready) {
                assert(loaded[1] == 7 || loaded[1] == 8);
            } else {
                const int current = file_version(reboot, "/config/0");
                const int previous = file_version(reboot, "/config-old/0");
                assert(current == 7 || current == 8 || previous == 7);
                if (!after.resolve_interrupted(false, valid_config))
                    assert(after.resolve_interrupted(true, valid_config));
                assert(after.load_active(loaded, valid_config) == ConfigStore::Status::Ready);
                assert(loaded[1] == 7 || loaded[1] == 8);
            }
            assert(!lfs_unmount(&reboot));
            if (!did_cut) {
                assert(committed);
                break;
            }
            assert(!committed);
            ++cuts;
        }
        assert(cuts > 2);
        std::printf("config exchange fraction %d/2: %d interrupted operations\n", fraction, cuts);
    }

    std::memcpy(flash, initial, sizeof flash);
    failed = operations = cut_at = 0;
    assert(!lfs_mount(&fs, &config));
    ConfigStore rollback(fs, 1);
    assert(rollback.load_version(3, loaded, valid_config) == ConfigStore::Status::Ready);
    assert(loaded[1] == 4);
    assert(rollback.stage(loaded, RFPM_CRC32::compute(loaded, sizeof loaded), valid_config));
    assert(rollback.commit(valid_config));
    assert(rollback.load_active(loaded, valid_config) == ConfigStore::Status::Ready);
    assert(loaded[1] == 4);
    assert(rollback.load_version(1, loaded, valid_config) == ConfigStore::Status::Ready);
    assert(loaded[1] == 7);
    assert(rollback.load_version(6, loaded, valid_config) == ConfigStore::Status::Invalid);
    assert(!lfs_unmount(&fs));

    std::memcpy(flash, initial, sizeof flash);
    assert(!lfs_mount(&fs, &config));
    assert(!lfs_file_open(&fs, &damaged, "/config/0", LFS_O_WRONLY));
    assert(lfs_file_seek(&fs, &damaged, 16, LFS_SEEK_SET) == 16);
    const uint8_t invalid_marker = 0;
    assert(lfs_file_write(&fs, &damaged, &invalid_marker, 1) == 1);
    assert(!lfs_file_close(&fs, &damaged));
    assert(!lfs_unmount(&fs));
    static uint8_t damaged_initial[sizeof flash];
    std::memcpy(damaged_initial, flash, sizeof flash);
    for (int fraction = 0; fraction <= 2; ++fraction) {
        int cuts = 0;
        for (int cut = 1; cut < 100; ++cut) {
            std::memcpy(flash, damaged_initial, sizeof flash);
            failed = operations = cut_at = 0;
            assert(!lfs_mount(&fs, &config));
            ConfigStore writer(fs, 1);
            assert(writer.load_active(loaded, valid_config) == ConfigStore::Status::Invalid);
            assert(writer.load_version(3, loaded, valid_config) == ConfigStore::Status::Ready);
            assert(loaded[1] == 4);
            operations = 0;
            cut_at = cut;
            cut_fraction = fraction;
            const bool recovered = writer.recover_invalid_active(3, valid_config);
            const bool did_cut = failed;
            failed = operations = cut_at = 0;
            assert(!lfs_unmount(&fs));
            lfs_t reboot;
            assert(!lfs_mount(&reboot, &config));
            ConfigStore after(reboot, 1);
            ConfigStore::Status status = after.load_active(loaded, valid_config);
            if (status == ConfigStore::Status::Interrupted) {
                if (!after.resolve_interrupted(true, valid_config))
                    assert(after.resolve_interrupted(false, valid_config));
                status = after.load_active(loaded, valid_config);
            }
            if (status == ConfigStore::Status::Invalid) {
                assert(after.recover_invalid_active(3, valid_config));
                status = after.load_active(loaded, valid_config);
            }
            assert(status == ConfigStore::Status::Ready && loaded[1] == 4);
            for (size_t i = 1; i < 6; ++i)
                assert(file_version(reboot, paths[i]) == 7 - static_cast<int>(i));
            assert(!lfs_unmount(&reboot));
            if (!did_cut) {
                assert(recovered);
                break;
            }
            assert(!recovered);
            ++cuts;
        }
        assert(cuts > 2);
        std::printf("config repair fraction %d/2: %d interrupted operations\n", fraction, cuts);
    }
}

struct MigrationStorage {
    enum class MountResult { Mounted, Blank, Unavailable };
    const lfs_config &config;
    lfs_t filesystem_data = {};
    bool mounted = false;
    bool unavailable = false;
    unsigned formats = 0;

    explicit MigrationStorage(const lfs_config &value) : config(value) {}
    MountResult mount() {
        return unavailable ? MountResult::Unavailable :
               (mounted ? MountResult::Mounted : MountResult::Blank);
    }
    bool initialize_blank() {
        ++formats;
        if (lfs_format(&filesystem_data, &config) || lfs_mount(&filesystem_data, &config))
            return false;
        mounted = true;
        return true;
    }
    lfs_t *filesystem() { return mounted ? &filesystem_data : nullptr; }
};

struct LegacyEEPROM {
    uint8_t bytes[4284];
    size_t size = sizeof bytes;
    size_t reads = 0;
    size_t length() const { return size; }
    uint8_t read(size_t offset) { ++reads; return bytes[offset]; }
};

void exercise_rotator_migration_protocol(const lfs_config &config) {
    using State = RFPM_RecoveryStatus::State;
    using Result = RFPM_ConfigMigration::Result;
    using Outcome = RotorMigration::Outcome;
    const uint8_t mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
    const char request[] =
        "RFPM_MIGRATE_V1,0123456789abcdef,04e9e5010203,470001000000000000000000000000000000";
    LegacyEEPROM legacy = {};
    legacy.bytes[0] = 'G';
    legacy.bytes[2] = 1;
    auto valid = [](const uint8_t *image, size_t size) {
        return RFPM_RestoreValidation::rotator_v1(image, size).issue ==
               RFPM_RestoreValidation::Issue::None;
    };
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    MigrationStorage storage(config);
    State state = State::Blank;
    bool reboot = false;
    unsigned stops = 0;
    char output[128];
    auto stop = [&]() { assert(state == State::Pending); ++stops; };
    auto import = [&](const uint8_t *expected, size_t size) {
        const Result result = RFPM_ConfigMigration::import_legacy<18>(
            storage, legacy, 2, true, valid,
            [&](const uint8_t *image, size_t length) {
                return length == size && std::memcmp(image, expected, size) == 0;
            });
        if (result == Result::ImportedNeedsReboot) return Outcome::Imported;
        if (result == Result::BackupFailed) return Outcome::Mismatch;
        return Outcome::Unknown;
    };
    legacy.bytes[1] = 1;
    assert(RotorMigration::response(request, sizeof(request) - 1, mac, false, state,
                                    stop, import, output, sizeof output, reboot));
    assert(std::strstr(output, ",MISMATCH,") && !reboot && state == State::Blank);
    assert(storage.formats == 0);
    legacy.bytes[1] = 0;
    assert(RotorMigration::response(request, sizeof(request) - 1, mac, false, state,
                                    stop, import, output, sizeof output, reboot));
    assert(std::strstr(output, ",IMPORTED_ACK,") && reboot && state == State::Pending && stops == 2);
    uint8_t actual[18];
    RFPM_ConfigStore<18> store(*storage.filesystem(), 2);
    assert(store.load_active(actual, valid) == RFPM_ConfigStore<18>::Status::Ready);
    assert(!std::memcmp(actual, legacy.bytes, sizeof actual));
    assert(!lfs_unmount(storage.filesystem()));
}

void exercise_rotator_file_restore_protocol(const lfs_config &config) {
    using State = RFPM_RecoveryStatus::State;
    using Outcome = RotorFileRestore::Outcome;
    using Store = RFPM_ConfigStore<18>;
    const uint8_t mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
    const char request[] =
        "RFPM_FILE_RESTORE_V1,0123456789abcdef,04e9e5010203,"
        "470001000000000000000000000000000000,470002000000000000000000000000000000";
    uint8_t original[18] = {'G', 0, 1};
    uint8_t candidate[18] = {'G', 0, 2};
    auto valid = [](const uint8_t *image, size_t size) {
        return RFPM_RestoreValidation::rotator_v1(image, size).issue ==
               RFPM_RestoreValidation::Issue::None;
    };
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    MigrationStorage storage(config);
    assert(storage.initialize_blank());
    Store store(*storage.filesystem(), 2);
    assert(store.stage(original, RFPM_CRC32::compute(original, sizeof original), valid));
    assert(store.commit(valid));
    bool ready = true, reboot = false;
    State state = State::Ready;
    unsigned stops = 0;
    char output[128];
    auto stop = [&]() { assert(!ready && state == State::Pending); ++stops; };
    auto restore = [&](const uint8_t *expected, const uint8_t *image, size_t size) {
        uint8_t verified[18];
        if (store.load_active(verified, valid) != Store::Status::Ready ||
            std::memcmp(verified, expected, size))
            return Outcome::Unknown;
        if (!std::memcmp(verified, image, size)) return Outcome::Unchanged;
        if (!store.stage(image, RFPM_CRC32::compute(image, size), valid) ||
            !store.commit(valid) || store.load_active(verified, valid) != Store::Status::Ready ||
            std::memcmp(verified, image, size))
            return Outcome::Unknown;
        return Outcome::Restored;
    };
    assert(RotorFileRestore::response(request, sizeof(request) - 1, mac, ready, state, original,
                                      valid, stop, restore, output, sizeof output, reboot));
    assert(std::strstr(output, ",RESTORED_ACK,") && !ready && reboot && stops == 1);
    assert(state == State::Pending);
    uint8_t actual[18];
    assert(store.load_active(actual, valid) == Store::Status::Ready &&
           !std::memcmp(actual, candidate, sizeof actual));
    assert(store.load_version(1, actual, valid) == Store::Status::Ready &&
           !std::memcmp(actual, original, sizeof actual));
    assert(!lfs_unmount(storage.filesystem()));
}

template <size_t Size, typename Validate>
void exercise_config_migration(const lfs_config &config, const uint8_t (&candidate)[Size],
                               uint8_t device, Validate validate) {
    using RFPM_ConfigMigration::Result;
    using Store = RFPM_ConfigStore<Size>;
    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    MigrationStorage storage(config);
    LegacyEEPROM legacy = {};
    for (size_t i = 0; i < sizeof legacy.bytes; ++i)
        legacy.bytes[i] = static_cast<uint8_t>(i * 13);
    std::memcpy(legacy.bytes, candidate, Size);
    uint8_t original[sizeof legacy.bytes];
    std::memcpy(original, legacy.bytes, sizeof original);
    unsigned backups = 0;
    bool backup_ok = true;
    auto backup = [&](const uint8_t *image, size_t size) {
        ++backups;
        assert(size == Size && !std::memcmp(image, candidate, size));
        return backup_ok;
    };
    auto run = [&](bool confirmed) {
        return RFPM_ConfigMigration::import_legacy<Size>(storage, legacy, device,
                                                          confirmed, validate, backup);
    };
    storage.unavailable = true;
    assert(run(true) == Result::StorageUnavailable);
    storage.unavailable = false;
    assert(run(false) == Result::ConfirmationRequired);
    assert(legacy.reads == 0 && backups == 0 && storage.formats == 0);
    legacy.size = Size - 1;
    assert(run(true) == Result::UnsupportedLegacy);
    legacy.size = sizeof legacy.bytes;
    legacy.bytes[0] = 0;
    assert(run(true) == Result::InvalidLegacy);
    legacy.bytes[0] = candidate[0];
    backup_ok = false;
    assert(run(true) == Result::BackupFailed);
    assert(storage.formats == 0 && backups == 1);
    backup_ok = true;
    assert(run(true) == Result::ImportedNeedsReboot);
    assert(storage.formats == 1 && backups == 2);
    assert(!std::memcmp(legacy.bytes, original, sizeof original));
    Store store(*storage.filesystem(), device);
    uint8_t loaded[Size];
    assert(store.load_active(loaded, validate) == Store::Status::Ready);
    assert(!std::memcmp(loaded, candidate, Size));
    const size_t reads_before = legacy.reads;
    assert(run(false) == Result::AlreadyConfigured);
    assert(legacy.reads == reads_before && backups == 2);
    assert(!lfs_mkdir(storage.filesystem(), "/config-next"));
    assert(run(true) == Result::RecoveryRequired);
    assert(legacy.reads == reads_before && backups == 2);
    assert(!lfs_remove(storage.filesystem(), "/config-next"));
    lfs_file_t file;
    assert(!lfs_file_open(storage.filesystem(), &file, "/config/0", LFS_O_WRONLY));
    assert(lfs_file_seek(storage.filesystem(), &file, 16, LFS_SEEK_SET) == 16);
    const uint8_t bad = 0;
    assert(lfs_file_write(storage.filesystem(), &file, &bad, 1) == 1);
    assert(!lfs_file_close(storage.filesystem(), &file));
    assert(run(true) == Result::RecoveryRequired);
    assert(legacy.reads == reads_before && backups == 2);
    assert(!lfs_unmount(storage.filesystem()));

    std::memset(flash, 0xFF, sizeof flash);
    failed = operations = cut_at = 0;
    MigrationStorage interrupted(config);
    backups = 0;
    operations = 0;
    cut_at = 1;
    cut_fraction = 1;
    assert(RFPM_ConfigMigration::import_legacy<Size>(
               interrupted, legacy, device, true, validate, backup) == Result::WriteOutcomeUnknown);
    assert(failed && backups == 1 && !std::memcmp(legacy.bytes, original, sizeof original));
    failed = operations = cut_at = 0;
    if (interrupted.mounted) assert(!lfs_unmount(interrupted.filesystem()));

    std::memset(flash, 0xFF, sizeof flash);
    MigrationStorage formatted(config);
    assert(formatted.initialize_blank());
    assert(!lfs_unmount(formatted.filesystem()));
    static uint8_t migration_initial[sizeof flash];
    std::memcpy(migration_initial, flash, sizeof flash);
    int cuts = 0;
    for (int cut = 1; cut < 100; ++cut) {
        std::memcpy(flash, migration_initial, sizeof flash);
        failed = operations = cut_at = 0;
        MigrationStorage retry(config);
        assert(!lfs_mount(&retry.filesystem_data, &config));
        retry.mounted = true;
        operations = 0;
        cut_at = cut;
        cut_fraction = 1;
        const Result result = RFPM_ConfigMigration::import_legacy<Size>(
            retry, legacy, device, true, validate, backup);
        const bool did_cut = failed;
        failed = operations = cut_at = 0;
        assert(!lfs_unmount(retry.filesystem()));
        assert(!std::memcmp(legacy.bytes, original, sizeof original));
        lfs_t reboot;
        assert(!lfs_mount(&reboot, &config));
        Store after(reboot, device);
        const typename Store::Status status = after.load_active(loaded, validate);
        assert(status == Store::Status::Missing || status == Store::Status::Interrupted ||
               status == Store::Status::Ready);
        if (status == Store::Status::Ready) assert(!std::memcmp(loaded, candidate, Size));
        assert(!lfs_unmount(&reboot));
        if (!did_cut) {
            assert(result == Result::ImportedNeedsReboot && status == Store::Status::Ready);
            break;
        }
        assert(result == Result::WriteOutcomeUnknown);
        ++cuts;
    }
    assert(cuts > 2);
    std::printf("device %u migration: %d interrupted operations\n", device, cuts);
}

void make_meter_image(uint8_t (&meter)[904]) {
    std::memset(meter, 0, sizeof meter);
    meter[0] = 'G';
    meter[2] = 1;
    meter[4] = 1;
    meter[60] = 1;
    const size_t numeric_offsets[] = {5, 9, 23, 27, 32, 36, 40, 44};
    for (size_t offset : numeric_offsets) std::memcpy(meter + offset, "1.00", 4);
    for (size_t band = 0; band < 21; ++band) {
        const size_t base = 64 + band * 40;
        meter[base] = 'A';
        for (size_t field = 12; field <= 32; field += 4) {
            meter[base + field + 2] = 0x80;
            meter[base + field + 3] = 0x3f;
        }
    }
}

bool valid_meter(const uint8_t *image, size_t size) {
    return RFPM_RestoreValidation::meter_v1(image, size).issue ==
           RFPM_RestoreValidation::Issue::None;
}

void exercise_meter_file_config(const lfs_config &config) {
    using Meter = RFPM_MeterFileConfig;
    using Result = Meter::SaveResult;
    std::memset(flash, 0xff, sizeof flash);
    failed = operations = cut_at = 0;
    lfs_t fs;
    assert(!lfs_format(&fs, &config) && !lfs_mount(&fs, &config));
    Meter missing(fs);
    assert(missing.load() == Meter::LoadStatus::Missing && !missing.image());
    uint8_t original[904], candidate[904], actual[904];
    auto no_state = [](size_t, uint8_t &) { return false; };
    assert(missing.copy_runtime_image(actual, sizeof actual, 61, no_state) ==
           Meter::RuntimeImageResult::NotReady);
    make_meter_image(original);
    assert(valid_meter(original, sizeof original));
    ConfigStore store(fs, 1);
    assert(store.stage(original, RFPM_CRC32::compute(original, sizeof original), valid_meter));
    assert(store.commit(valid_meter));

    Meter meter(fs);
    assert(meter.load() == Meter::LoadStatus::Ready);
    assert(!std::memcmp(meter.image(), original, sizeof original));
    uint8_t state[61] = {};
    state[2] = 2;
    state[3] = 20;
    state[4] = 0;
    state[60] = 0;
    auto read_state = [&](size_t offset, uint8_t &value) {
        assert(offset < sizeof state);
        value = state[offset];
        return true;
    };
    std::memset(actual, 0xa5, sizeof actual);
    assert(meter.copy_runtime_image(nullptr, sizeof actual, sizeof state, read_state) ==
           Meter::RuntimeImageResult::InvalidDestination);
    assert(meter.copy_runtime_image(actual, sizeof actual - 1, sizeof state, read_state) ==
           Meter::RuntimeImageResult::InvalidDestination);
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state - 1, read_state) ==
           Meter::RuntimeImageResult::UnsupportedStateStorage);
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state, no_state) ==
           Meter::RuntimeImageResult::StateReadError);
    auto partial_state = [&](size_t offset, uint8_t &value) {
        if (offset == 4) return false;
        value = state[offset];
        return true;
    };
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state, partial_state) ==
           Meter::RuntimeImageResult::StateReadError);
    state[3] = 21;
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state, read_state) ==
           Meter::RuntimeImageResult::InvalidState);
    for (uint8_t byte : actual) assert(byte == 0xa5);
    state[3] = 20;
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state, read_state) ==
           Meter::RuntimeImageResult::Ready);
    assert(actual[2] == 2 && actual[3] == 20 && actual[4] == 0 && actual[60] == 0);
    for (size_t i = 0; i < sizeof actual; ++i)
        if (i != 2 && i != 3 && i != 4 && i != 60) assert(actual[i] == original[i]);
    assert(!std::memcmp(meter.image(), original, sizeof original));
    state[3] = 8;
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state, read_state) ==
           Meter::RuntimeImageResult::Ready && actual[3] == 8);

    std::memcpy(candidate, original, sizeof candidate);
    candidate[2] = 2;
    candidate[3] = 20;
    candidate[4] = 0;
    candidate[60] = 0;
    unsigned inhibits = 0;
    auto inhibit = [&]() { ++inhibits; return true; };
    const int before = operations;
    assert(meter.save(candidate, sizeof candidate, inhibit) == Result::Unchanged);
    assert(inhibits == 0 && operations == before);
    assert(meter.save_encoded([](RFPM_MeterImageWriter &writer) {
        writer.update(2, 2);
        writer.update(3, 20);
        writer.update(4, 0);
        writer.update(60, 0);
        return true;
    }, inhibit) == Result::Unchanged);
    assert(inhibits == 0 && operations == before);
    assert(meter.save_encoded([](RFPM_MeterImageWriter &writer) {
        writer.update(14, 101);
        return false;
    }, inhibit) == Result::SerializationFailed);
    assert(meter.save_encoded([](RFPM_MeterImageWriter &writer) {
        writer.put(903, static_cast<uint16_t>(1));
        return true;
    }, inhibit) == Result::SerializationFailed);
    assert(meter.save_encoded([](RFPM_MeterImageWriter &writer) {
        writer.update(-1, 0);
        return true;
    }, inhibit) == Result::SerializationFailed);
    assert(inhibits == 0 && operations == before && meter.image());
    lfs_info history;
    assert(lfs_stat(&fs, "/config/1", &history) == LFS_ERR_NOENT);
    assert(meter.save(nullptr, sizeof candidate, inhibit) == Result::InvalidCandidate);
    assert(meter.save(candidate, sizeof candidate - 1, inhibit) == Result::InvalidCandidate);
    candidate[0] = 0;
    assert(meter.save(candidate, sizeof candidate, inhibit) == Result::InvalidCandidate);
    candidate[0] = 'G';
    std::memset(candidate + 80, 0, 4);
    assert(meter.save(candidate, sizeof candidate, inhibit) == Result::InvalidCandidate);
    assert(inhibits == 0 && meter.image());
    std::memcpy(candidate + 80, original + 80, 4);
    candidate[14] = 101;
    assert(meter.save_encoded([](RFPM_MeterImageWriter &writer) {
        writer.update(14, 101);
        writer.update(2, 2);
        writer.update(3, 20);
        writer.update(4, 0);
        writer.update(60, 0);
        return true;
    }, inhibit) == Result::SavedNeedsReboot);
    assert(inhibits == 1 && !meter.image());
    assert(meter.copy_runtime_image(actual, sizeof actual, sizeof state, read_state) ==
           Meter::RuntimeImageResult::NotReady);
    assert(meter.save(candidate, sizeof candidate, inhibit) == Result::NotReady);
    assert(meter.load() == Meter::LoadStatus::StorageError);
    assert(store.load_active(actual, valid_meter) == ConfigStore::Status::Ready);
    assert(actual[14] == 101);
    const size_t state_offsets[] = {2, 3, 4, 60};
    for (size_t offset : state_offsets)
        assert(actual[offset] == original[offset]);
    assert(store.load_version(1, actual, valid_meter) == ConfigStore::Status::Ready);
    assert(!std::memcmp(actual, original, sizeof original));

    Meter changed(fs);
    assert(changed.load() == Meter::LoadStatus::Ready);
    Meter stale_noop(fs);
    assert(stale_noop.load() == Meter::LoadStatus::Ready);
    uint8_t stale_candidate[904];
    std::memcpy(stale_candidate, stale_noop.image(), sizeof stale_candidate);
    candidate[14] = 102;
    uint8_t other[904];
    std::memcpy(other, original, sizeof other);
    other[14] = 103;
    assert(store.stage(other, RFPM_CRC32::compute(other, sizeof other), valid_meter));
    assert(store.commit(valid_meter));
    assert(changed.save(candidate, sizeof candidate, inhibit) == Result::ActiveChanged);
    assert(!changed.image());
    assert(stale_noop.save(stale_candidate, sizeof stale_candidate, inhibit) == Result::ActiveChanged);
    assert(!stale_noop.image());
    assert(store.load_active(actual, valid_meter) == ConfigStore::Status::Ready && actual[14] == 103);

    Meter inhibit_failure(fs);
    assert(inhibit_failure.load() == Meter::LoadStatus::Ready);
    assert(inhibit_failure.save(candidate, sizeof candidate, [] { return false; }) ==
           Result::InhibitFailed);
    assert(!inhibit_failure.image() &&
           inhibit_failure.load() == Meter::LoadStatus::StorageError);

    Meter read_failure(fs);
    assert(read_failure.load() == Meter::LoadStatus::Ready);
    assert(read_failure.save(candidate, sizeof candidate, [] {
        failed = 1;
        return true;
    }) == Result::ActiveUnavailable);
    assert(!read_failure.image());
    failed = 0;

    Meter unavailable_noop(fs);
    assert(unavailable_noop.load() == Meter::LoadStatus::Ready);
    std::memcpy(other, unavailable_noop.image(), sizeof other);
    const unsigned before_inhibit = inhibits;
    failed = 1;
    assert(unavailable_noop.save(other, sizeof other, inhibit) == Result::ActiveUnavailable);
    assert(inhibits == before_inhibit + 1 && !unavailable_noop.image());
    failed = 0;

    Meter write_failure(fs);
    assert(write_failure.load() == Meter::LoadStatus::Ready);
    cut_fraction = 1;
    cut_at = operations + 1;
    assert(write_failure.save(candidate, sizeof candidate, inhibit) == Result::WriteOutcomeUnknown);
    assert(!write_failure.image() && write_failure.save(candidate, sizeof candidate, inhibit) ==
           Result::NotReady);
    failed = cut_at = 0;
    assert(!lfs_unmount(&fs));
}

void exercise_meter_file_snapshot_source(const lfs_config &config) {
    using Meter = RFPM_MeterFileConfig;
    using Result = Meter::ActiveImageResult;
    std::memset(flash, 0xff, sizeof flash);
    failed = operations = cut_at = 0;
    lfs_t fs;
    assert(!lfs_format(&fs, &config) && !lfs_mount(&fs, &config));
    uint8_t original[904], changed[904], snapshot[904], output[904];
    make_meter_image(original);
    ConfigStore store(fs, 1);
    assert(store.stage(original, RFPM_CRC32::compute(original, sizeof original), valid_meter));
    assert(store.commit(valid_meter));

    Meter unloaded(fs);
    unsigned inhibits = 0;
    auto inhibit = [&]() { ++inhibits; return true; };
    assert(unloaded.copy_active_image(output, sizeof output, inhibit) == Result::NotReady);
    Meter meter(fs);
    assert(meter.load() == Meter::LoadStatus::Ready);
    std::memset(output, 0xa5, sizeof output);
    assert(meter.copy_active_image(nullptr, sizeof output, inhibit) == Result::InvalidDestination);
    assert(meter.copy_active_image(output, sizeof output - 1, inhibit) ==
           Result::InvalidDestination);
    for (uint8_t byte : output) assert(byte == 0xa5);
    auto read_state = [](size_t offset, uint8_t &value) {
        value = offset == 3 ? 20 : 0;
        return true;
    };
    assert(meter.copy_runtime_image(output, sizeof output, 61, read_state) ==
           Meter::RuntimeImageResult::Ready);
    assert(output[3] == 20 && original[3] == 0);
    std::memset(output, 0xa5, sizeof output);
    assert(meter.copy_active_image(snapshot, sizeof snapshot, inhibit) == Result::Ready);
    assert(!std::memcmp(snapshot, original, sizeof original) && inhibits == 0);

    Meter unavailable(fs);
    assert(unavailable.load() == Meter::LoadStatus::Ready);
    failed = 1;
    assert(unavailable.copy_active_image(output, sizeof output, inhibit) ==
           Result::ActiveUnavailable);
    failed = 0;
    assert(inhibits == 1 && !unavailable.image());
    assert(unavailable.load() == Meter::LoadStatus::StorageError);
    for (uint8_t byte : output) assert(byte == 0xa5);

    Meter inhibit_failure(fs);
    assert(inhibit_failure.load() == Meter::LoadStatus::Ready);
    std::memcpy(changed, original, sizeof changed);
    changed[14] = 101;
    assert(store.stage(changed, RFPM_CRC32::compute(changed, sizeof changed), valid_meter));
    assert(store.commit(valid_meter));
    assert(meter.copy_active_image(output, sizeof output, inhibit) == Result::ActiveChanged);
    assert(inhibits == 2 && !meter.image());
    assert(meter.copy_active_image(output, sizeof output, inhibit) == Result::NotReady);
    assert(inhibit_failure.copy_active_image(output, sizeof output, [] { return false; }) ==
           Result::InhibitFailed);
    assert(!inhibit_failure.image() &&
           inhibit_failure.load() == Meter::LoadStatus::StorageError);
    for (uint8_t byte : output) assert(byte == 0xa5);
    assert(!std::memcmp(snapshot, original, sizeof original));
    assert(!lfs_unmount(&fs));
}

void exercise_meter_file_snapshot_protocol(const lfs_config &config) {
    using Meter = RFPM_MeterFileConfig;
    std::memset(flash, 0xff, sizeof flash);
    failed = operations = cut_at = 0;
    lfs_t fs;
    assert(!lfs_format(&fs, &config) && !lfs_mount(&fs, &config));
    uint8_t original[904], changed[904], runtime[904];
    make_meter_image(original);
    ConfigStore store(fs, 1);
    assert(store.stage(original, RFPM_CRC32::compute(original, sizeof original), valid_meter));
    assert(store.commit(valid_meter));
    Meter meter(fs);
    assert(meter.load() == Meter::LoadStatus::Ready);
    assert(meter.copy_runtime_image(runtime, sizeof runtime, 61,
        [](size_t offset, uint8_t &value) { value = offset == 3 ? 20 : 0; return true; }) ==
        Meter::RuntimeImageResult::Ready && runtime[3] == 20);
    unsigned inhibits = 0;
    auto inhibit = [&]() { ++inhibits; return true; };
    using Capture = MeterFileSnapshot<decltype(inhibit)>;
    Capture capture(meter, inhibit);
    assert(!capture.begin(4284) && capture.state() == Capture::State::Invalid &&
           capture.result() == Capture::Result::UnsupportedSize && !capture.data());
    MeterSnapshot::Session<Capture, unsigned> session(capture);
    const uint8_t mac[] = {0, 1, 2, 3, 4, 5};
    char response[256];
    auto request = [&](const char *text, unsigned address, uint32_t now) {
        assert(session.handle(text, std::strlen(text), address, 100, now, sizeof original,
                              mac, "test", response, sizeof response));
        std::string result(response);
        const auto comma = result.rfind(',');
        assert(comma != std::string::npos && result.size() - comma == 9);
        char expected[9];
        std::snprintf(expected, sizeof expected, "%08lx",
                      static_cast<unsigned long>(MeterSnapshot::crc32(result.data(), comma)));
        assert(result.substr(comma + 1) == expected);
        return result;
    };
    const char *start = "RFPM_METER_V1,START,0123456789abcdef";
    const char *close = "RFPM_METER_V1,CLOSE,0123456789abcdef";
    assert(request(start, 1, 0).find(",READY,") != std::string::npos);
    assert(capture.result() == Capture::Result::Ready && inhibits == 0);
    bool read_called = false;
    session.step([&](size_t) { read_called = true; return uint8_t(0); });
    assert(!read_called);
    assert(request(start, 2, 1).find(",BUSY,") != std::string::npos);

    std::memcpy(changed, original, sizeof changed);
    changed[14] = 101;
    assert(store.stage(changed, RFPM_CRC32::compute(changed, sizeof changed), valid_meter));
    assert(store.commit(valid_meter));
    std::string image_hex;
    for (size_t offset = 0; offset < sizeof original; offset += MeterSnapshot::chunk_size) {
        char command[80];
        std::snprintf(command, sizeof command, "RFPM_METER_V1,GET,0123456789abcdef,%lu",
                      static_cast<unsigned long>(offset));
        const std::string result = request(command, 1, 2);
        const std::string header = ",DATA,meter-file-v1,test,000102030405,904," +
                                   std::to_string(offset) + ",";
        const auto begin = result.find(header);
        assert(begin != std::string::npos);
        image_hex += result.substr(begin + header.size(),
                                   result.rfind(',') - (begin + header.size()));
    }
    assert(image_hex.size() == sizeof original * 2);
    for (size_t i = 0; i < sizeof original; ++i) {
        char expected[3];
        std::snprintf(expected, sizeof expected, "%02x", original[i]);
        assert(image_hex.substr(i * 2, 2) == expected);
    }
    assert(request(close, 1, 3).find(",CLOSED,") != std::string::npos);
    assert(request(start, 1, 4).find(",INVALID,") != std::string::npos);
    assert(capture.result() == Capture::Result::SourceError &&
           capture.source_result() == Meter::ActiveImageResult::ActiveChanged &&
           !capture.data() && inhibits == 1 && !meter.image());

    Meter unavailable(fs);
    assert(unavailable.load() == Meter::LoadStatus::Ready);
    Capture failed_capture(unavailable, inhibit);
    MeterSnapshot::Session<Capture, unsigned> failed_session(failed_capture);
    failed = 1;
    assert(failed_session.handle(start, std::strlen(start), 1, 100, 0, sizeof original,
                                 mac, "test", response, sizeof response));
    failed = 0;
    assert(std::strstr(response, ",INVALID,") &&
           failed_capture.result() == Capture::Result::SourceError &&
           failed_capture.source_result() == Meter::ActiveImageResult::ActiveUnavailable &&
           !failed_capture.data() && inhibits == 2 && !unavailable.image());
    assert(!lfs_unmount(&fs));
}

void exercise_meter_file_save_interruptions(const lfs_config &config) {
    using Meter = RFPM_MeterFileConfig;
    std::memset(flash, 0xff, sizeof flash);
    failed = operations = cut_at = 0;
    lfs_t fs;
    assert(!lfs_format(&fs, &config) && !lfs_mount(&fs, &config));
    uint8_t original[904], candidate[904], actual[904];
    make_meter_image(original);
    std::memcpy(candidate, original, sizeof candidate);
    candidate[14] = 101;
    ConfigStore store(fs, 1);
    assert(store.stage(original, RFPM_CRC32::compute(original, sizeof original), valid_meter));
    assert(store.commit(valid_meter));
    assert(!lfs_unmount(&fs));
    std::memcpy(initial, flash, sizeof flash);

    for (int fraction = 0; fraction <= 2; ++fraction) {
        int cuts = 0;
        bool completed = false;
        for (int point = 1; point < 500; ++point) {
            std::memcpy(flash, initial, sizeof flash);
            failed = operations = cut_at = 0;
            lfs_t writing;
            assert(!lfs_mount(&writing, &config));
            Meter meter(writing);
            assert(meter.load() == Meter::LoadStatus::Ready);
            cut_fraction = fraction;
            cut_at = operations + point;
            const auto result = meter.save_encoded([](RFPM_MeterImageWriter &writer) {
                writer.update(14, 101);
                return true;
            }, [] { return true; });
            const bool did_cut = failed != 0;
            assert(!meter.image());
            assert(meter.save(candidate, sizeof candidate, [] { return true; }) ==
                   Meter::SaveResult::NotReady);
            failed = cut_at = 0;
            assert(!lfs_unmount(&writing));
            lfs_t reboot;
            assert(!lfs_mount(&reboot, &config));
            ConfigStore after(reboot, 1);
            const auto status = after.load_active(actual, valid_meter);
            assert(status == ConfigStore::Status::Ready || status == ConfigStore::Status::Interrupted);
            if (status == ConfigStore::Status::Ready)
                assert(!std::memcmp(actual, original, sizeof actual) ||
                       !std::memcmp(actual, candidate, sizeof actual));
            assert(!lfs_unmount(&reboot));
            if (!did_cut) {
                assert(result == Meter::SaveResult::SavedNeedsReboot &&
                       status == ConfigStore::Status::Ready &&
                       !std::memcmp(actual, candidate, sizeof actual));
                completed = true;
                break;
            }
            assert(result == Meter::SaveResult::WriteOutcomeUnknown);
            ++cuts;
        }
        assert(completed && cuts > 2);
        std::printf("meter file save fraction %d/2: %d interrupted operations\n", fraction, cuts);
    }
}

void exercise_meter_serializer_file_save(const lfs_config &config) {
    using Meter = RFPM_MeterFileConfig;
    std::memset(flash, 0xff, sizeof flash);
    failed = operations = cut_at = 0;
    lfs_t fs;
    assert(!lfs_format(&fs, &config) && !lfs_mount(&fs, &config));
    uint8_t original[904], expected[904], actual[904];
    make_meter_image(original);
    ConfigStore store(fs, 1);
    assert(store.stage(original, RFPM_CRC32::compute(original, sizeof original), valid_meter));
    assert(store.commit(valid_meter));
    Meter meter(fs);
    assert(meter.load() == Meter::LoadStatus::Ready);
    MeterEncoderFixture::initialize();
    unsigned inhibits = 0;
    auto inhibit = [&]() { ++inhibits; assert(!meter.image()); return true; };
    auto encode = [](RFPM_MeterImageWriter &writer) {
        return MeterEncoderFixture::meter_serialize_configuration(writer);
    };

    MeterEncoderFixture::set_hv_max = std::numeric_limits<float>::quiet_NaN();
    const int before = operations;
    assert(meter.save_encoded(encode, inhibit) == Meter::SaveResult::SerializationFailed);
    assert(inhibits == 0 && operations == before && meter.image());
    assert(store.load_active(actual, valid_meter) == ConfigStore::Status::Ready);
    assert(!std::memcmp(actual, original, sizeof original));
    MeterEncoderFixture::set_hv_max = 28.5f;

    std::memcpy(expected, original, sizeof expected);
    RFPM_MeterImageWriter writer(expected, sizeof expected);
    assert(encode(writer) && writer.valid());
    const size_t state_offsets[] = {2, 3, 4, 60};
    for (size_t offset : state_offsets) expected[offset] = original[offset];
    assert(valid_meter(expected, sizeof expected));
    assert(meter.save_encoded(encode, inhibit) == Meter::SaveResult::SavedNeedsReboot);
    assert(inhibits == 1 && !meter.image());
    assert(store.load_active(actual, valid_meter) == ConfigStore::Status::Ready);
    assert(!std::memcmp(actual, expected, sizeof actual));
    assert(store.load_version(1, actual, valid_meter) == ConfigStore::Status::Ready);
    assert(!std::memcmp(actual, original, sizeof actual));

    Meter rebooted(fs);
    assert(rebooted.load() == Meter::LoadStatus::Ready);
    assert(rebooted.save_encoded(encode, [&]() { ++inhibits; return true; }) ==
           Meter::SaveResult::Unchanged);
    assert(inhibits == 1);
    lfs_info history;
    assert(lfs_stat(&fs, "/config/2", &history) == LFS_ERR_NOENT);
    assert(!lfs_unmount(&fs));
}

void exercise_device_migrations(const lfs_config &config) {
    uint8_t meter[904];
    make_meter_image(meter);
    auto meter_valid = [](const uint8_t *image, size_t size) {
        return valid_meter(image, size);
    };
    assert(meter_valid(meter, sizeof meter));
    exercise_config_migration(config, meter, 1, meter_valid);

    uint8_t rotator[18] = {};
    rotator[0] = 'G';
    rotator[2] = 1;
    auto rotor_valid = [](const uint8_t *image, size_t size) {
        return RFPM_RestoreValidation::rotator_v1(image, size).issue ==
               RFPM_RestoreValidation::Issue::None;
    };
    assert(rotor_valid(rotator, sizeof rotator));
    exercise_config_migration(config, rotator, 2, rotor_valid);
}
}

int main() {
    const lfs_config config = configuration();
    lfs_config config_files = config;
    config_files.block_size = 4096;
    config_files.block_count = sizeof flash / config_files.block_size;
    exercise_config_store(config_files);
    exercise_meter_file_config(config_files);
    exercise_meter_file_snapshot_source(config_files);
    exercise_meter_file_snapshot_protocol(config_files);
    exercise_meter_file_save_interruptions(config_files);
    exercise_meter_serializer_file_save(config_files);
    exercise_device_migrations(config_files);
    exercise_rotator_migration_protocol(config_files);
    exercise_rotator_file_restore_protocol(config_files);
    const int restore_result = exercise_interrupted_restore(config);
    if (restore_result) return restore_result;
    const int erase_cycle = find_erase_cycle(config);
    if (erase_cycle < 0) return 11;
    const int cycles[] = {0, 100, 1000, erase_cycle};
    for (int fraction = 0; fraction <= 2; ++fraction) {
        int result = exercise_provisioning(config, fraction);
        if (result) return result;
        for (unsigned i = 0; i < sizeof cycles / sizeof cycles[0]; i++) {
            result = exercise(config, false, cycles[i], fraction);
            if (result) return result;
            result = exercise(config, true, cycles[i], fraction);
            if (result) return result;
        }
    }
    return 0;
}
