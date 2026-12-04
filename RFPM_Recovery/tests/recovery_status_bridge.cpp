#include "RFPM_RecoveryStatus.h"
#include <cstdio>
#include <cstring>

int main(int argc, char **argv) {
    (void)argv;
    char request[128], output[128];
    if (argc != 1 || !std::fgets(request, sizeof request, stdin)) return 1;
    const uint8_t mac[] = {0, 0x11, 0x22, 0x33, 0x44, 0x55};
    if (!RFPM_RecoveryStatus::response(request, std::strlen(request), "rotator-v1",
                                       mac, RFPM_RecoveryStatus::State::Pending,
                                       output, sizeof output) || !output[0]) return 1;
    std::puts(output);
}
