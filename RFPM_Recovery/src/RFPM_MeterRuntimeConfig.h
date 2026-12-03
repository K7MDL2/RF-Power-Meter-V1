#pragma once

#include "RFPM_MeterFileConfig.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <type_traits>

// In-memory runtime view of the 904-byte meter configuration with the four
// EEPROM operating-state bytes overlaid. Callers must keep outputs inhibited
// whenever valid() is false.
class RFPM_MeterRuntimeConfig {
public:
    static constexpr size_t image_size = RFPM_MeterFileConfig::image_size;

    RFPM_MeterRuntimeConfig() : valid_(false), bytes_{} {}

    void clear() {
        valid_ = false;
        memset(bytes_, 0, sizeof bytes_);
    }

    template <typename StateStorage>
    RFPM_MeterFileConfig::RuntimeImageResult load_from(
        const RFPM_MeterFileConfig &file_config, StateStorage &state_storage) {
        uint8_t next[image_size];
        const auto result = file_config.copy_runtime_image(
            next, sizeof next, state_storage.length(),
            [&state_storage](size_t offset, uint8_t &value) {
                value = state_storage.read(static_cast<int>(offset));
                return true;
            });
        if (result != RFPM_MeterFileConfig::RuntimeImageResult::Ready) {
            clear();
            return result;
        }
        memcpy(bytes_, next, sizeof bytes_);
        valid_ = true;
        return result;
    }

    bool valid() const { return valid_; }
    uint16_t length() const { return static_cast<uint16_t>(image_size); }
    const uint8_t *bytes() const { return valid_ ? bytes_ : nullptr; }

    uint8_t read(int address) const {
        if (!valid_ || address < 0 || static_cast<size_t>(address) >= image_size) return 0;
        return bytes_[address];
    }

    template <typename T>
    T &get(int address, T &value) const {
        static_assert(std::is_trivially_copyable<T>::value,
                      "Configuration values must be trivially copyable");
        if (!valid_ || address < 0 || static_cast<size_t>(address) > image_size ||
            sizeof(T) > image_size - static_cast<size_t>(address)) {
            memset(&value, 0, sizeof value);
            return value;
        }
        memcpy(&value, bytes_ + address, sizeof value);
        return value;
    }

private:
    bool valid_;
    uint8_t bytes_[image_size];
};
