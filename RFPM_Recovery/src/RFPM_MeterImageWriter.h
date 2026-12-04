#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <type_traits>

class RFPM_MeterImageWriter {
public:
    RFPM_MeterImageWriter(uint8_t *image, size_t size)
        : image_(image), size_(size), valid_(image != nullptr) {}

    void update(int address, uint8_t value) {
        if (!range(address, 1)) return;
        image_[address] = value;
    }

    template <typename T>
    void put(int address, const T &value) {
        static_assert(std::is_trivially_copyable<T>::value, "Image values must be trivially copyable");
        if (!range(address, sizeof value)) return;
        memcpy(image_ + address, &value, sizeof value);
    }

    bool valid() const { return valid_; }

private:
    bool range(int address, size_t length) {
        if (!valid_ || address < 0 || static_cast<size_t>(address) > size_ ||
            length > size_ - static_cast<size_t>(address)) {
            valid_ = false;
            return false;
        }
        return true;
    }

    uint8_t *image_;
    size_t size_;
    bool valid_;
};
