#include "RFPM_RestoreValidation.h"
#include <cstdio>
#include <cstring>

int main() {
    char device[16], hex[1809];
    uint8_t image[904];
    const char digits[] = "0123456789abcdef";
    while (std::scanf("%15s %1808s", device, hex) == 2) {
        const size_t length = std::strlen(hex);
        if (length % 2 != 0) return 1;
        for (size_t i = 0; i < length; i += 2) {
            const char *high = std::strchr(digits, hex[i]);
            const char *low = std::strchr(digits, hex[i + 1]);
            if (!high || !low) return 1;
            image[i / 2] = static_cast<uint8_t>((high - digits) * 16 + (low - digits));
        }
        RFPM_RestoreValidation::Result result;
        if (std::strcmp(device, "meter") == 0)
            result = RFPM_RestoreValidation::meter_v1(image, length / 2);
        else if (std::strcmp(device, "rotator") == 0)
            result = RFPM_RestoreValidation::rotator_v1(image, length / 2);
        else
            return 1;
        std::printf("%d %zu\n", static_cast<int>(result.issue), result.offset);
    }
}
