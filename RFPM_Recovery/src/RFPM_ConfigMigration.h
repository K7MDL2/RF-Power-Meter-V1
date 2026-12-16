#pragma once

#include "RFPM_ConfigStore.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace RFPM_ConfigMigration {
enum class Result {
    ImportedNeedsReboot,
    AlreadyConfigured,
    ConfirmationRequired,
    UnsupportedLegacy,
    InvalidLegacy,
    BackupFailed,
    RecoveryRequired,
    StorageUnavailable,
    WriteOutcomeUnknown
};

// Caller must inhibit outputs and exclude EEPROM writers throughout. Confirmation
// must be explicit, and save_backup must ensure these exact bytes were persisted
// and verified on the PC. For remote callers this is an unauthenticated assertion
// unless the transport provides authentication. Never resume after importing:
// reboot and load file 0.
template <size_t ImageSize, typename Storage, typename Legacy, typename Validate, typename Backup,
          typename Sanitize>
Result import_legacy(Storage &storage, Legacy &legacy, uint8_t device, bool confirmed,
                     Validate validate, Backup save_backup, Sanitize sanitize) {
    using MountResult = typename Storage::MountResult;
    using Store = RFPM_ConfigStore<ImageSize>;
    const MountResult mount = storage.mount();
    if (mount == MountResult::Unavailable) return Result::StorageUnavailable;

    uint8_t raw[ImageSize];
    if (mount == MountResult::Mounted) {
        lfs_t *filesystem = storage.filesystem();
        if (!filesystem) return Result::StorageUnavailable;
        Store store(*filesystem, device);
        const typename Store::Status status = store.load_active(raw, validate);
        if (status == Store::Status::Ready) return Result::AlreadyConfigured;
        if (status == Store::Status::Interrupted || status == Store::Status::Invalid)
            return Result::RecoveryRequired;
        if (status == Store::Status::StorageError) return Result::StorageUnavailable;
    } else if (mount != MountResult::Blank) {
        return Result::StorageUnavailable;
    }

    if (!confirmed) return Result::ConfirmationRequired;
    if (legacy.length() < ImageSize) return Result::UnsupportedLegacy;
    for (size_t i = 0; i < ImageSize; ++i) raw[i] = legacy.read(i);

    uint8_t image[ImageSize];
    memcpy(image, raw, ImageSize);
    sanitize(image, ImageSize);
    if (!validate(image, ImageSize)) return Result::InvalidLegacy;
    if (!save_backup(static_cast<const uint8_t *>(raw), ImageSize)) return Result::BackupFailed;

    if (mount == MountResult::Blank && !storage.initialize_blank())
        return Result::WriteOutcomeUnknown;
    lfs_t *filesystem = storage.filesystem();
    if (!filesystem) return Result::StorageUnavailable;
    Store store(*filesystem, device);
    if (!store.stage(image, RFPM_CRC32::compute(image, ImageSize), validate) ||
        !store.commit(validate)) return Result::WriteOutcomeUnknown;
    uint8_t verified[ImageSize];
    if (store.load_active(verified, validate) != Store::Status::Ready ||
        memcmp(image, verified, ImageSize) != 0) return Result::WriteOutcomeUnknown;
    return Result::ImportedNeedsReboot;
}

template <size_t ImageSize, typename Storage, typename Legacy, typename Validate, typename Backup>
Result import_legacy(Storage &storage, Legacy &legacy, uint8_t device, bool confirmed,
                     Validate validate, Backup save_backup) {
    return import_legacy<ImageSize>(storage, legacy, device, confirmed, validate, save_backup,
                                    [](uint8_t *, size_t) {});
}
}
