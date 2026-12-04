#pragma once

#include <Arduino.h>
#include <littlefs/lfs.h>
#include <stdint.h>
#include <string.h>

#if !defined(ARDUINO_TEENSY41)
#error "RFPM recovery storage requires a Teensy 4.1"
#endif

extern unsigned long _flashimagelen;
extern unsigned long _rfpm_recovery_flash_limit;
extern "C" void eepromemu_flash_write(void *addr, const void *data, uint32_t len);
extern "C" void eepromemu_flash_erase_sector(void *addr);
extern "C" void eepromemu_flash_erase_64K_block(void *addr);

template <uintptr_t RegionOffset, uint32_t BlockSize = 65536, uint32_t BlockCount = 4>
class RFPM_RecoveryStorageArea {
public:
    enum class MountResult { Mounted, Blank, Unavailable };

    RFPM_RecoveryStorageArea() : filesystem_(), config_(), mounted_(false) {
        config_.context = this;
        config_.read = read_block;
        config_.prog = program_block;
        config_.erase = erase_block;
        config_.sync = sync_block;
        config_.read_size = 128;
        config_.prog_size = 128;
        config_.block_size = block_size;
        config_.block_count = block_count;
        config_.block_cycles = 800;
        config_.cache_size = 128;
        config_.lookahead_size = 128;
        config_.name_max = LFS_NAME_MAX;
    }

    RFPM_RecoveryStorageArea(const RFPM_RecoveryStorageArea &) = delete;
    RFPM_RecoveryStorageArea &operator=(const RFPM_RecoveryStorageArea &) = delete;

    MountResult mount() {
        if (mounted_) return MountResult::Mounted;
        if (!region_available()) return MountResult::Unavailable;
        const int result = lfs_mount(&filesystem_, &config_);
        if (result == 0) {
            mounted_ = true;
            return MountResult::Mounted;
        }
        if (result == LFS_ERR_CORRUPT && region_is_blank())
            return MountResult::Blank;
        return MountResult::Unavailable;
    }

    // Teensy flash primitives unconditionally re-enable interrupts on return.
    // Call writes only from serialized main-loop code with interrupts enabled,
    // outputs inhibited, and connected equipment isolated.
    bool initialize_blank() {
        if (mount() != MountResult::Blank || !region_is_blank()) return false;
        if (lfs_format(&filesystem_, &config_) < 0) return false;
        return mount() == MountResult::Mounted;
    }

    lfs_t *filesystem() {
        return mounted_ ? &filesystem_ : nullptr;
    }

private:
    static constexpr uintptr_t flash_start = 0x60000000u;
    static constexpr uintptr_t reserved_start = 0x740000u;
    static constexpr uintptr_t program_flash_size = 0x7C0000u;
    static constexpr uint32_t block_size = BlockSize;
    static constexpr uint32_t block_count = BlockCount;
    static constexpr uintptr_t region_offset = RegionOffset;
    static_assert(block_size == 4096 || block_size == 65536, "Unsupported flash erase size");
    static_assert(block_count > 0 && block_count <= program_flash_size / block_size,
                  "Invalid recovery storage size");
    static_assert(region_offset >= reserved_start,
                  "Recovery storage must not overlap program flash");
    static_assert(region_offset % block_size == 0 &&
                  region_offset <= program_flash_size - block_size * block_count,
                  "Recovery storage must fit in program flash");

    static bool region_available() {
        return reinterpret_cast<uintptr_t>(&_rfpm_recovery_flash_limit) == reserved_start &&
               reinterpret_cast<uintptr_t>(&_flashimagelen) <= reserved_start;
    }

    static bool region_is_blank() {
        const volatile uint8_t *bytes =
            reinterpret_cast<const volatile uint8_t *>(flash_start + region_offset);
        for (uint32_t i = 0; i < block_size * block_count; ++i) {
            if (bytes[i] != 0xFF) return false;
        }
        return true;
    }

    static bool valid_range(lfs_block_t block, lfs_off_t offset, lfs_size_t size) {
        return block < block_count && offset <= block_size && size <= block_size - offset;
    }

    static uintptr_t address(lfs_block_t block, lfs_off_t offset) {
        return flash_start + region_offset + block * block_size + offset;
    }

    static int read_block(const lfs_config *, lfs_block_t block, lfs_off_t offset,
                          void *buffer, lfs_size_t size) {
        if (!valid_range(block, offset, size)) return LFS_ERR_IO;
        memcpy(buffer, reinterpret_cast<const void *>(address(block, offset)), size);
        return 0;
    }

    static int program_block(const lfs_config *, lfs_block_t block, lfs_off_t offset,
                             const void *buffer, lfs_size_t size) {
        if (!valid_range(block, offset, size)) return LFS_ERR_IO;
        void *destination = reinterpret_cast<void *>(address(block, offset));
        eepromemu_flash_write(destination, buffer, size);
        return memcmp(destination, buffer, size) == 0 ? 0 : LFS_ERR_IO;
    }

    static int erase_block(const lfs_config *, lfs_block_t block) {
        if (!valid_range(block, 0, block_size)) return LFS_ERR_IO;
        void *destination = reinterpret_cast<void *>(address(block, 0));
        if (block_size == 4096)
            eepromemu_flash_erase_sector(destination);
        else
            eepromemu_flash_erase_64K_block(destination);
        const volatile uint8_t *bytes = static_cast<const volatile uint8_t *>(destination);
        for (uint32_t i = 0; i < block_size; ++i) {
            if (bytes[i] != 0xFF) return LFS_ERR_IO;
        }
        return 0;
    }

    static int sync_block(const lfs_config *) { return 0; }

    lfs_t filesystem_;
    lfs_config config_;
    bool mounted_;
};

using RFPM_RecoveryStorage = RFPM_RecoveryStorageArea<0x780000u>;
using RFPM_RecoveryImageStorage = RFPM_RecoveryStorageArea<0x740000u>;
// This uses the same flash region as RFPM_RecoveryImageStorage, with a different
// filesystem geometry. Never mount or format both on the same device.
using RFPM_ConfigStorage = RFPM_RecoveryStorageArea<0x740000u, 4096, 64>;
