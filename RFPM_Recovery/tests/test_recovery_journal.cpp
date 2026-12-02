#include "RFPM_Recovery.h"
#include "RFPM_EEPROMRestore.h"
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {
const unsigned block_size = 65536;
const unsigned block_count = 4;
uint8_t flash[block_size * block_count];
uint8_t initial[sizeof flash];
int cut_at, operations, failed, erases, cut_fraction;

int read_block(const lfs_config *, lfs_block_t block, lfs_off_t offset,
               void *buffer, lfs_size_t size) {
    if (failed) return LFS_ERR_IO;
    std::memcpy(buffer, flash + block * block_size + offset, size);
    return 0;
}

int program_block(const lfs_config *, lfs_block_t block, lfs_off_t offset,
                  const void *buffer, lfs_size_t size) {
    if (failed) return LFS_ERR_IO;
    const uint8_t *source = static_cast<const uint8_t *>(buffer);
    uint8_t *dest = flash + block * block_size + offset;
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

int erase_block(const lfs_config *, lfs_block_t block) {
    if (failed) return LFS_ERR_IO;
    ++erases;
    const bool interrupted = ++operations == cut_at;
    std::memset(flash + block * block_size, 0xFF,
                interrupted ? block_size * cut_fraction / 2 : block_size);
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
        if (recovery.state() != Restore::State::Verified ||
            !recovery.complete(pending, read, validate) ||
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
}

int main() {
    const lfs_config config = configuration();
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
