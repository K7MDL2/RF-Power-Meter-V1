#pragma once

#include "RotorSnapshot.h"

namespace RotorHistory {
constexpr char prefix[] = "RFPM_HISTORY_V1,";

template <typename Load>
bool response(const char *request, size_t length, const uint8_t mac[6],
              bool ready, Load load, char *output, size_t capacity) {
    const size_t prefix_size = sizeof(prefix) - 1;
    if (length < prefix_size - 1 || memcmp(request, prefix, prefix_size - 1) != 0)
        return false;
    if (!capacity) return true;
    output[0] = '\0';
    const bool valid = length == prefix_size + 2 + RotorSnapshot::nonce_size &&
                       request[prefix_size - 1] == ',' &&
                       request[prefix_size] >= '1' && request[prefix_size] <= '5' &&
                       request[prefix_size + 1] == ',';
    if (valid) {
        char version_prefix[sizeof(prefix) + 2];
        const int count = snprintf(version_prefix, sizeof version_prefix, "%s%c,",
                                   prefix, request[prefix_size]);
        uint8_t image[RotorSnapshot::image_size];
        if (count > 0 && static_cast<size_t>(count) < sizeof version_prefix &&
            RotorSnapshot::valid_request_for(request, length, version_prefix)) {
            if (!ready)
                snprintf(output, capacity, "RFPM_HISTORY_V1,INTERLOCK");
            else if (load(static_cast<size_t>(request[prefix_size] - '0'), image, sizeof image) &&
                     RotorSnapshot::response_image_for(request, length, mac, image, sizeof image,
                                                       output, capacity, version_prefix))
                return true;
            else
                snprintf(output, capacity, "RFPM_HISTORY_V1,UNAVAILABLE");
            return true;
        }
    }
    snprintf(output, capacity, "RFPM_HISTORY_V1,ERROR");
    return true;
}
}
