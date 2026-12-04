#include "RFPM_EEPROMCapture.h"
#include "MeterSnapshot.h"

#include <cstdio>
#include <cstring>

int main() {
    uint8_t bytes[904];
    for (size_t i = 0; i < sizeof bytes; ++i) bytes[i] = static_cast<uint8_t>(i);
    bytes[0] = 'G';
    RFPM_EEPROMCapture<904, 1> capture;
    MeterSnapshot::Session<decltype(capture), unsigned> session(capture);
    const uint8_t mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
    uint32_t now = 0;
    char input[128];
    while (std::fgets(input, sizeof input, stdin)) {
        input[std::strcspn(input, "\r\n")] = '\0';
        char output[256];
        if (!session.handle(input, std::strlen(input), 1, 1000, now, sizeof bytes,
                            mac, "3.0.0-recovery-dev1", output, sizeof output)) return 1;
        std::puts(output);
        std::fflush(stdout);
        for (int i = 0; i < 128; ++i)
            session.step([&](size_t address) { return bytes[address]; });
        now += 100;
    }
}
