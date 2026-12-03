#pragma once

#include "RFPM_ConfigStore.h"
#include "RFPM_MeterImageWriter.h"
#include "RFPM_RestoreValidation.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Prototype for the meter-v1 904-byte layout. The caller must serialize all
// store access and inhibit every output, including interrupt-driven outputs,
// before writes. After a save attempt the caller must keep outputs inhibited
// until reboot, even if inhibition or the write fails.
class RFPM_MeterFileConfig {
public:
    static constexpr size_t image_size = 904;
    using Store = RFPM_ConfigStore<image_size>;
    using LoadStatus = Store::Status;
    enum class SaveResult {
        SavedNeedsReboot, Unchanged, InvalidCandidate, SerializationFailed, NotReady,
        InhibitFailed, ActiveUnavailable, ActiveChanged, WriteOutcomeUnknown
    };
    enum class RuntimeImageResult {
        Ready, NotReady, InvalidDestination, UnsupportedStateStorage,
        StateReadError, InvalidState
    };
    enum class ActiveImageResult {
        Ready, NotReady, InvalidDestination, InhibitFailed, ActiveUnavailable, ActiveChanged
    };

    explicit RFPM_MeterFileConfig(lfs_t &filesystem)
        : store_(filesystem, 1), ready_(false), locked_(false), image_{} {}
    RFPM_MeterFileConfig(const RFPM_MeterFileConfig &) = delete;
    RFPM_MeterFileConfig &operator=(const RFPM_MeterFileConfig &) = delete;

    LoadStatus load() {
        if (locked_) return LoadStatus::StorageError;
        ready_ = false;
        const LoadStatus status = store_.load_active(image_, valid);
        ready_ = status == LoadStatus::Ready;
        return status;
    }

    const uint8_t *image() const { return ready_ ? image_ : nullptr; }

    // Snapshot the verified file image, not the EEPROM-overlaid runtime image.
    // Store access and the inhibit callback must be serialized with this call.
    // On a storage failure or mismatch, the caller must keep outputs inhibited
    // until reboot, even if inhibition itself reports failure.
    template <typename Inhibit>
    ActiveImageResult copy_active_image(uint8_t *destination, size_t size, Inhibit inhibit) {
        if (!ready_ || locked_) return ActiveImageResult::NotReady;
        if (!destination || size != image_size) return ActiveImageResult::InvalidDestination;
        uint8_t verified[image_size];
        const LoadStatus status = store_.load_active(verified, valid);
        if (status != LoadStatus::Ready || memcmp(verified, image_, image_size) != 0) {
            ready_ = false;
            locked_ = true;
            if (!inhibit()) return ActiveImageResult::InhibitFailed;
            return status == LoadStatus::Ready ? ActiveImageResult::ActiveChanged :
                                                 ActiveImageResult::ActiveUnavailable;
        }
        memcpy(destination, verified, image_size);
        return ActiveImageResult::Ready;
    }

    // Rebuild this view after each successful operating-state change. Failure
    // leaves destination untouched; callers must inhibit outputs on failure.
    // File snapshots must use image(), not this EEPROM-overlaid runtime image.
    template <typename ReadState>
    RuntimeImageResult copy_runtime_image(uint8_t *destination, size_t size,
                                          size_t state_storage_size, ReadState read_state) const {
        if (!ready_ || locked_) return RuntimeImageResult::NotReady;
        if (!destination || size != image_size) return RuntimeImageResult::InvalidDestination;
        if (state_storage_size <= state_offset(state_count - 1))
            return RuntimeImageResult::UnsupportedStateStorage;

        uint8_t runtime[image_size];
        memcpy(runtime, image_, image_size);
        for (size_t i = 0; i < state_count; ++i) {
            const size_t offset = state_offset(i);
            if (!read_state(offset, runtime[offset])) return RuntimeImageResult::StateReadError;
        }
        if (!valid(runtime, image_size)) return RuntimeImageResult::InvalidState;
        memcpy(destination, runtime, image_size);
        return RuntimeImageResult::Ready;
    }

    template <typename Encode, typename Inhibit>
    SaveResult save_encoded(Encode encode, Inhibit inhibit) {
        if (!ready_ || locked_) return SaveResult::NotReady;
        uint8_t candidate[image_size];
        memcpy(candidate, image_, image_size);
        RFPM_MeterImageWriter writer(candidate, image_size);
        if (!encode(writer) || !writer.valid()) return SaveResult::SerializationFailed;
        return save(candidate, image_size, inhibit);
    }

    template <typename Inhibit>
    SaveResult save(const uint8_t *candidate, size_t size, Inhibit inhibit) {
        if (!ready_ || locked_) return SaveResult::NotReady;
        if (!candidate || size != image_size) return SaveResult::InvalidCandidate;
        uint8_t next[image_size];
        memcpy(next, candidate, image_size);
        // These bytes are persisted separately in EEPROM, not as history changes.
        for (size_t i = 0; i < state_count; ++i) {
            const size_t offset = state_offset(i);
            next[offset] = image_[offset];
        }
        if (!valid(next, image_size)) return SaveResult::InvalidCandidate;
        uint8_t verified[image_size];
        if (memcmp(next, image_, image_size) == 0) {
            const LoadStatus status = store_.load_active(verified, valid);
            if (status == LoadStatus::Ready && memcmp(verified, image_, image_size) == 0)
                return SaveResult::Unchanged;
            ready_ = false;
            locked_ = true;
            if (!inhibit()) return SaveResult::InhibitFailed;
            return status == LoadStatus::Ready ? SaveResult::ActiveChanged :
                                                 SaveResult::ActiveUnavailable;
        }

        ready_ = false;
        locked_ = true;
        if (!inhibit()) return SaveResult::InhibitFailed;
        if (store_.load_active(verified, valid) != LoadStatus::Ready)
            return SaveResult::ActiveUnavailable;
        if (memcmp(verified, image_, image_size) != 0) return SaveResult::ActiveChanged;
        if (!store_.stage(next, RFPM_CRC32::compute(next, image_size), valid) ||
            !store_.commit(valid) ||
            store_.load_active(verified, valid) != LoadStatus::Ready ||
            memcmp(verified, next, image_size) != 0)
            return SaveResult::WriteOutcomeUnknown;
        return SaveResult::SavedNeedsReboot;
    }

private:
    static constexpr size_t state_count = 4;

    static size_t state_offset(size_t index) {
        const size_t offsets[state_count] = {2, 3, 4, 60};
        return offsets[index];
    }

    static bool valid(const uint8_t *image, size_t size) {
        return RFPM_RestoreValidation::meter_v1(image, size).issue ==
               RFPM_RestoreValidation::Issue::None;
    }

    Store store_;
    bool ready_;
    bool locked_;
    uint8_t image_[image_size];
};
