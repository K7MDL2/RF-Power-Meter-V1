#include "RFPM_ConfigStore.h"
#include "RFPM_ConfigMigration.h"
#include "RFPM_MeterFileConfig.h"
#include "RFPM_MeterRuntimeConfig.h"
#include "RFPM_MaintenanceReboot.h"
#include "RFPM_RestoreValidation.h"
#include "MeterMaintenance.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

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

struct FakeStorage {
    enum class MountResult { Mounted, Blank, Unavailable };
    lfs_t fs = {};
    lfs_config cfg;
    bool mounted = false;
    explicit FakeStorage(lfs_config c) : cfg(c) {}
    MountResult mount() {
        if (mounted) return MountResult::Mounted;
        if (lfs_mount(&fs, &cfg) == 0) {
            mounted = true;
            return MountResult::Mounted;
        }
        return MountResult::Blank;
    }
    bool initialize_blank() {
        if (lfs_format(&fs, &cfg) < 0) return false;
        return mount() == MountResult::Mounted;
    }
    lfs_t *filesystem() { return mounted ? &fs : nullptr; }
};

struct FakeEEPROM {
    uint8_t bytes[4284] = {};
    size_t length() const { return sizeof bytes; }
    uint8_t read(int addr) const { return bytes[addr]; }
};

void make_valid_meter(uint8_t (&meter)[904], uint8_t meter_id = 101) {
    std::memset(meter, 0, sizeof meter);
    meter[0] = 'G';
    meter[2] = 1;
    meter[3] = 2;
    meter[4] = 1;
    meter[14] = meter_id;
    meter[60] = 1;
    const size_t numeric_offsets[] = {5, 9, 23, 27, 32, 36, 40, 44};
    for (size_t offset : numeric_offsets) std::memcpy(meter + offset, "1.00", 4);
    for (size_t band = 0; band < 21; ++band) {
        const size_t base = 64 + band * 40;
        meter[base] = 'B';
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

std::string hex_encode(const uint8_t *data, size_t size) {
    static const char digits[] = "0123456789abcdef";
    std::string out;
    out.reserve(size * 2);
    for (size_t i = 0; i < size; ++i) {
        out.push_back(digits[data[i] >> 4]);
        out.push_back(digits[data[i] & 15]);
    }
    return out;
}

void verify_crc(const char *packet) {
    std::string s(packet);
    const auto comma = s.rfind(',');
    assert(comma != std::string::npos && s.size() - comma == 9);
    char expected[9];
    std::snprintf(expected, sizeof expected, "%08lx",
                  static_cast<unsigned long>(RFPM_RecoveryStatus::crc32(s.data(), comma)));
    assert(s.substr(comma + 1) == expected);
}
}  // namespace

int main() {
    // 1. Maintenance reboot timer
    {
        RFPM_MaintenanceReboot timer;
        assert(!timer.pending() && !timer.due(0));
        const char *req = "RFPM_METER_RESTORE_V1,0123456789abcdef,010203040506,COMMIT,11111111,22222222";
        assert(timer.begin(req, std::strlen(req), 1000));
        assert(timer.pending() && !timer.due(5999) && timer.due(6000));
        assert(!timer.acknowledge("RFPM_MAINT_ACK_V1,ffffffffffffffff", 34, 1100));
        assert(timer.acknowledge("RFPM_MAINT_ACK_V1,0123456789abcdef", 34, 1100));
        assert(!timer.due(1349) && timer.due(1350));
    }

    // 2. Migration + RuntimeConfig + Chunked Restore + History + Recovery on real LittleFS
    std::memset(flash, 0xFF, sizeof flash);
    lfs_config cfg = make_lfs_config();
    FakeStorage storage(cfg);
    FakeEEPROM eeprom;
    uint8_t legacy[904];
    make_valid_meter(legacy, 101);
    std::memcpy(eeprom.bytes, legacy, sizeof legacy);

    const uint8_t mac[6] = {0x04, 0xe9, 0xe5, 0x01, 0x02, 0x03};
    char out[256];
    bool reboot_req = false;
    RFPM_RecoveryStatus::State state = RFPM_RecoveryStatus::State::Blank;
    unsigned stops = 0;

    // Migration with wrong CRC -> MISMATCH
    char mig_req[96];
    const uint32_t legacy_crc = RFPM_CRC32::compute(legacy, sizeof legacy);
    std::snprintf(mig_req, sizeof mig_req,
                  "RFPM_METER_MIGRATE_V1,0123456789abcdef,04e9e5010203,%08lx",
                  static_cast<unsigned long>(legacy_crc ^ 1u));
    auto run_import = [&](uint32_t expected_crc) {
        const auto res = RFPM_ConfigMigration::import_legacy<904>(
            storage, eeprom, 1, true, valid_meter,
            [expected_crc](const uint8_t *img, size_t len) {
                return len == 904 && RFPM_CRC32::compute(img, len) == expected_crc;
            });
        using R = RFPM_ConfigMigration::Result;
        if (res == R::ImportedNeedsReboot) return MeterMigration::Outcome::Imported;
        if (res == R::BackupFailed) return MeterMigration::Outcome::Mismatch;
        return MeterMigration::Outcome::Unknown;
    };
    assert(MeterMigration::response(mig_req, std::strlen(mig_req), mac, false, state,
                                    [&] { ++stops; }, run_import, out, sizeof out, reboot_req));
    verify_crc(out);
    assert(std::strstr(out, ",MISMATCH,") && !reboot_req && stops == 1 &&
           state == RFPM_RecoveryStatus::State::Blank);

    // Migration with matching CRC -> IMPORTED_ACK
    std::snprintf(mig_req, sizeof mig_req,
                  "RFPM_METER_MIGRATE_V1,0123456789abcdef,04e9e5010203,%08lx",
                  static_cast<unsigned long>(legacy_crc));
    assert(MeterMigration::response(mig_req, std::strlen(mig_req), mac, false, state,
                                    [&] { ++stops; }, run_import, out, sizeof out, reboot_req));
    verify_crc(out);
    assert(std::strstr(out, ",IMPORTED_ACK,") && reboot_req && stops == 2);

    // Load into RFPM_MeterFileConfig + RFPM_MeterRuntimeConfig with अलग EEPROM state
    RFPM_MeterFileConfig file_cfg(*storage.filesystem());
    assert(file_cfg.load() == RFPM_MeterFileConfig::LoadStatus::Ready);
    eeprom.bytes[3] = 7;  // Band changed in EEPROM separately from file 0
    RFPM_MeterRuntimeConfig runtime;
    assert(runtime.load_from(file_cfg, eeprom) == RFPM_MeterFileConfig::RuntimeImageResult::Ready);
    assert(runtime.valid() && runtime.length() == 904);
    assert(runtime.read(3) == 7 && file_cfg.image()[3] == 2);
    assert(runtime.read(14) == 101 && runtime.read(-1) == 0 && runtime.read(904) == 0);
    uint8_t got = 0xAA;
    runtime.get(904, got);
    assert(got == 0);

    // Chunked RAM-staged restore to a modified image (meter_id = 105)
    uint8_t updated[904];
    make_valid_meter(updated, 105);
    const uint32_t updated_crc = RFPM_CRC32::compute(updated, sizeof updated);
    MeterFileRestore::Session<unsigned> restore_session;
    state = RFPM_RecoveryStatus::State::Ready;
    auto active_crc = [&](uint32_t &crc_out) {
        crc_out = RFPM_CRC32::compute(file_cfg.image(), 904);
        return true;
    };
    auto do_restore = [&](uint32_t expected_before, const uint8_t *cand, size_t sz) {
        RFPM_ConfigStore<904> store(*storage.filesystem(), 1);
        uint8_t verified[904];
        if (store.load_active(verified, valid_meter) != RFPM_ConfigStore<904>::Status::Ready ||
            RFPM_CRC32::compute(verified, 904) != expected_before)
            return MeterFileRestore::Outcome::Unknown;
        if (std::memcmp(verified, cand, 904) == 0) return MeterFileRestore::Outcome::Unchanged;
        if (!store.stage(cand, RFPM_CRC32::compute(cand, sz), valid_meter) ||
            !store.commit(valid_meter) ||
            store.load_active(verified, valid_meter) != RFPM_ConfigStore<904>::Status::Ready ||
            std::memcmp(verified, cand, 904) != 0)
            return MeterFileRestore::Outcome::Unknown;
        return MeterFileRestore::Outcome::Restored;
    };

    const char *cap = "RFPM_METER_RESTORE_V1,fedcba9876543210,CAP";
    assert(restore_session.handle(cap, std::strlen(cap), 1, 100, 0, mac, true, state,
                                  valid_meter, active_crc, do_restore, out, sizeof out, reboot_req));
    verify_crc(out);
    assert(std::strstr(out, ",CAPABLE,"));

    char begin_req[128];
    std::snprintf(begin_req, sizeof begin_req,
                  "RFPM_METER_RESTORE_V1,fedcba9876543210,04e9e5010203,BEGIN,%08lx,%08lx",
                  static_cast<unsigned long>(legacy_crc), static_cast<unsigned long>(updated_crc));
    assert(restore_session.handle(begin_req, std::strlen(begin_req), 1, 100, 10, mac, true, state,
                                  valid_meter, active_crc, do_restore, out, sizeof out, reboot_req));
    verify_crc(out);
    assert(std::strstr(out, ",READY,"));

    for (size_t offset = 0; offset < 904; offset += MeterFileRestore::chunk_size) {
        const size_t len = (904 - offset < MeterFileRestore::chunk_size) ? (904 - offset) : MeterFileRestore::chunk_size;
        std::string chunk_req = "RFPM_METER_RESTORE_V1,fedcba9876543210,CHUNK," +
                                std::to_string(offset) + "," + hex_encode(updated + offset, len);
        assert(chunk_req.size() < 128);
        assert(restore_session.handle(chunk_req.c_str(), chunk_req.size(), 1, 100, 20, mac, true, state,
                                      valid_meter, active_crc, do_restore, out, sizeof out, reboot_req));
        verify_crc(out);
        assert(std::strstr(out, ",ACK,"));
    }

    char commit_req[128];
    std::snprintf(commit_req, sizeof commit_req,
                  "RFPM_METER_RESTORE_V1,fedcba9876543210,04e9e5010203,COMMIT,%08lx,%08lx",
                  static_cast<unsigned long>(legacy_crc), static_cast<unsigned long>(updated_crc));
    assert(restore_session.handle(commit_req, std::strlen(commit_req), 1, 100, 30, mac, true, state,
                                  valid_meter, active_crc, do_restore, out, sizeof out, reboot_req));
    verify_crc(out);
    assert(std::strstr(out, ",RESTORED_ACK,") && reboot_req);

    // History version 1 should now contain the original legacy image (meter_id = 101)
    MeterHistory::Session<unsigned> hist_session;
    auto load_hist = [&](size_t ver, uint8_t *img, size_t sz) {
        RFPM_ConfigStore<904> store(*storage.filesystem(), 1);
        return sz == 904 && store.load_version(ver, img, valid_meter) == RFPM_ConfigStore<904>::Status::Ready;
    };
    const char *hstart = "RFPM_METER_HISTORY_V1,1,START,1111222233334444";
    assert(hist_session.handle(hstart, std::strlen(hstart), 1, 100, 40, true, mac, "test",
                               load_hist, out, sizeof out));
    verify_crc(out);
    assert(std::strstr(out, ",READY,"));
    const char *hget = "RFPM_METER_HISTORY_V1,1,GET,1111222233334444,0";
    assert(hist_session.handle(hget, std::strlen(hget), 1, 100, 50, true, mac, "test",
                               load_hist, out, sizeof out));
    verify_crc(out);
    assert(std::strstr(out, ",DATA,meter-file-v1,test,04e9e5010203,904,0,"));
    const char *hclose = "RFPM_METER_HISTORY_V1,1,CLOSE,1111222233334444";
    assert(hist_session.handle(hclose, std::strlen(hclose), 1, 100, 60, true, mac, "test",
                               load_hist, out, sizeof out));
    verify_crc(out);
    assert(std::strstr(out, ",CLOSED,"));

    // Corrupt active file 0 and recover from history version 1 via MeterConfigRecovery
    lfs_file_t corrupt_file;
    assert(lfs_file_open(storage.filesystem(), &corrupt_file, "/config/0", LFS_O_WRONLY | LFS_O_TRUNC) == 0);
    const uint8_t junk[4] = {0, 0, 0, 0};
    assert(lfs_file_write(storage.filesystem(), &corrupt_file, junk, sizeof junk) == 4);
    assert(lfs_file_close(storage.filesystem(), &corrupt_file) == 0);

    state = RFPM_RecoveryStatus::State::InvalidImage;
    const char *rec_req = "RFPM_CONFIG_RECOVERY_V1,aaaa1111bbbb2222,04e9e5010203,REPAIR_V1";
    assert(MeterConfigRecovery::response(
        rec_req, std::strlen(rec_req), mac, state, [&] { ++stops; },
        [&](bool keep_new) {
            RFPM_ConfigStore<904> store(*storage.filesystem(), 1);
            return store.resolve_interrupted(keep_new, valid_meter)
                       ? MeterConfigRecovery::Outcome::Resolved
                       : MeterConfigRecovery::Outcome::Unknown;
        },
        [&](size_t ver) {
            RFPM_ConfigStore<904> store(*storage.filesystem(), 1);
            return store.recover_invalid_active(ver, valid_meter)
                       ? MeterConfigRecovery::Outcome::Recovered
                       : MeterConfigRecovery::Outcome::RecoveryRequired;
        },
        out, sizeof out, reboot_req));
    verify_crc(out);
    assert(std::strstr(out, ",RECOVERED_ACK,") && reboot_req && stops == 3);

    RFPM_MeterFileConfig repaired(*storage.filesystem());
    assert(repaired.load() == RFPM_MeterFileConfig::LoadStatus::Ready);
    assert(repaired.image()[14] == 101);
    assert(!lfs_unmount(storage.filesystem()));
    std::printf("meter maintenance protocol + LittleFS tests passed\n");
    return 0;
}
