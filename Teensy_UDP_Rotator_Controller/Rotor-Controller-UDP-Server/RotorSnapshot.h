#pragma once

#include <EEPROM.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace RotorSnapshot {
// This range covers the initialization marker and every field in set_EE_Vars().
// A change to that EEPROM layout requires a new snapshot layout identifier.
constexpr size_t image_size = 18;
constexpr size_t nonce_size = 16;
constexpr char request_prefix[] = "RFPM_SNAPSHOT_V1,";
constexpr char legacy_prefix[] = "RFPM_LEGACY_V1,";
constexpr char firmware_version[] = "3.1.0-recovery-dev1";

inline bool valid_request_for(const char *request, size_t length, const char *prefix) {
    const size_t prefix_size = strlen(prefix);
    if (length != prefix_size + nonce_size ||
        memcmp(request, prefix, prefix_size) != 0) return false;
    for (size_t i = prefix_size; i < length; ++i) {
        const char c = request[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}

inline bool valid_request(const char *request, size_t length) {
    return valid_request_for(request, length, request_prefix);
}

inline uint32_t crc32(const char *data, size_t length) {
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint8_t>(data[i]);
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

inline bool response_image_for(const char *request, size_t length, const uint8_t mac[6],
                               const uint8_t *image, size_t size, char *output, size_t capacity,
                               const char *prefix) {
    if (!valid_request_for(request, length, prefix) || !image || size != image_size || image[0] != 'G')
        return false;
    char image_hex[image_size * 2 + 1];
    const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < image_size; ++i) {
        image_hex[i * 2] = digits[image[i] >> 4];
        image_hex[i * 2 + 1] = digits[image[i] & 15];
    }
    image_hex[image_size * 2] = '\0';

    const size_t prefix_size = strlen(prefix);
    const char *nonce = request + prefix_size;
    const int count = snprintf(output, capacity,
        "%.*s%.*s,rotator-v1,%s,%02x%02x%02x%02x%02x%02x,%s",
        static_cast<int>(prefix_size), prefix, static_cast<int>(nonce_size), nonce, firmware_version,
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], image_hex);
    if (count < 0 || static_cast<size_t>(count) >= capacity) return false;
    const int suffix = snprintf(output + count, capacity - count, ",%08lx",
                                static_cast<unsigned long>(crc32(output, count)));
    return suffix == 9 && static_cast<size_t>(suffix) < capacity - count;
}

inline bool response_image(const char *request, size_t length, const uint8_t mac[6],
                           const uint8_t *image, size_t size, char *output, size_t capacity) {
    return response_image_for(request, length, mac, image, size, output, capacity, request_prefix);
}

inline bool legacy_response(const char *request, size_t length, const uint8_t mac[6],
                            char *output, size_t capacity) {
    if (!valid_request_for(request, length, legacy_prefix) || EEPROM.length() < image_size) return false;
    uint8_t image[image_size];
    for (size_t i = 0; i < image_size; ++i) image[i] = EEPROM.read(i);
    return response_image_for(request, length, mac, image, sizeof image, output, capacity, legacy_prefix);
}

inline bool response(const char *request, size_t length, const uint8_t mac[6],
                     char *output, size_t capacity) {
    if (!valid_request(request, length) || EEPROM.length() < image_size) return false;
    uint8_t image[image_size];
    for (size_t i = 0; i < image_size; ++i)
        image[i] = EEPROM.read(i);
    return response_image(request, length, mac, image, sizeof image, output, capacity);
}
}
