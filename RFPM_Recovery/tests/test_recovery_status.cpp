#include "RFPM_RecoveryStatus.h"
#include <cassert>
#include <cstdio>
#include <cstring>

int main() {
    using namespace RFPM_RecoveryStatus;
    assert(crc32("123456789", 9) == 0xcbf43926u);
    const uint8_t mac[] = {4, 0xe9, 0xe5, 0x0d, 0x63, 0x2c};
    const char request[] = "RFPM_RECOVERY_V1,0123456789abcdef";
    char output[128];
    const State states[] = {State::Unavailable, State::Blank, State::Unprovisioned, State::Pending,
                            State::Error, State::InvalidImage, State::Ready, State::RecoveryRequired};
    const char *names[] = {"UNAVAILABLE", "BLANK", "UNPROVISIONED", "PENDING",
                           "ERROR", "INVALID_IMAGE", "READY", "RECOVERY_REQUIRED"};
    for (size_t i = 0; i < sizeof(states) / sizeof(states[0]); ++i) {
        assert(response(request, sizeof(request) - 1, "meter-v1", mac, states[i],
                        output, sizeof output));
        char prefix[100];
        std::snprintf(prefix, sizeof prefix, "RFPM_RECOVERY_V1,0123456789abcdef,"
                      "meter-v1,04e9e50d632c,%s", names[i]);
        char expected[128];
        std::snprintf(expected, sizeof expected, "%s,%08lx", prefix,
                      static_cast<unsigned long>(crc32(prefix, std::strlen(prefix))));
        assert(std::strcmp(output, expected) == 0);
    }
    const char newline[] = "RFPM_RECOVERY_V1,0123456789abcdef\n";
    assert(response(newline, sizeof(newline) - 1, "rotator-v1", mac, State::Pending,
                    output, sizeof output));
    assert(std::strstr(output, ",rotator-v1,04e9e50d632c,PENDING,"));
    const char *invalid[] = {"RFPM_RECOVERY_V1,", "RFPM_RECOVERY_V1,0123456789abcdeg",
                             "RFPM_RECOVERY_V1,0123456789abcdef,extra",
                             "RFPM_RECOVERY_V1,0123456789ABCDEF"};
    for (const char *request_bad : invalid) {
        assert(response(request_bad, std::strlen(request_bad), "meter-v1", mac, State::Ready,
                        output, sizeof output));
        assert(std::strncmp(output, "RFPM_RECOVERY_V1,ERROR,", 23) == 0);
    }
    char embedded[] = "RFPM_RECOVERY_V1,0123456789abcdef";
    embedded[20] = '\0';
    assert(response(embedded, sizeof(embedded) - 1, "meter-v1", mac, State::Ready,
                    output, sizeof output));
    assert(std::strncmp(output, "RFPM_RECOVERY_V1,ERROR,", 23) == 0);
    assert(!response("other", 5, "meter-v1", mac, State::Ready, output, sizeof output));
    char small[8] = {};
    assert(response(request, sizeof(request) - 1, "meter-v1", mac, State::Ready,
                    small, sizeof small));
    assert(small[0] == '\0');
    small[0] = 'x';
    assert(response(request, sizeof(request) - 1, "meter-v1", mac, State::Ready, small, 0));
    assert(small[0] == 'x');
}
