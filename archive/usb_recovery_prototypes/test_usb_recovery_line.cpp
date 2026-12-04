#include "RFPM_USBRecoveryLine.h"
#include "RFPM_RecoveryStatus.h"
#include <cassert>
#include <cstring>

int main() {
    using Line = RFPM_USBRecoveryLine<64>;
    Line line;
    const char request[] = "RFPM_RECOVERY_V1,0123456789abcdef\n";
    for (size_t i = 0; i < sizeof request - 2; ++i) {
        assert(line.push(request[i]) == Line::Result::Incomplete);
        assert(line.line() == nullptr);
    }
    assert(line.push('\n') == Line::Result::Complete);
    assert(line.size() == sizeof request - 2);
    uint8_t mac[6] = {4, 0xe9, 0xe5, 1, 2, 3};
    char output[128];
    assert(RFPM_RecoveryStatus::response(line.line(), line.size(), "meter-v1", mac,
                                         RFPM_RecoveryStatus::State::Pending,
                                         output, sizeof output));
    assert(std::strstr(output, "0123456789abcdef,meter-v1,04e9e5010203,PENDING,"));

    assert(line.push('\n') == Line::Result::Invalid);
    for (size_t i = 0; i < 64; ++i) assert(line.push('x') == Line::Result::Incomplete);
    assert(line.push('\n') == Line::Result::Complete);
    assert(line.size() == 64 && line.line()[64] == '\0');
    for (size_t i = 0; i < 65; ++i) assert(line.push('x') == Line::Result::Incomplete);
    for (char c : request) if (c) assert(line.push(c) == (c == '\n' ? Line::Result::Invalid :
                                                                      Line::Result::Incomplete));
    assert(line.line() == nullptr);

    assert(line.push('a') == Line::Result::Incomplete);
    assert(line.push(0) == Line::Result::Incomplete);
    assert(line.push('b') == Line::Result::Incomplete);
    assert(line.push('\n') == Line::Result::Invalid);
    assert(line.push('a') == Line::Result::Incomplete);
    assert(line.push('\r') == Line::Result::Incomplete);
    assert(line.push('\n') == Line::Result::Invalid);
    assert(line.push('a') == Line::Result::Incomplete);
    line.reset();
    assert(line.line() == nullptr);
    for (char c : request) {
        if (!c) break;
        const auto result = line.push(c);
        if (c == '\n') assert(result == Line::Result::Complete);
        else assert(result == Line::Result::Incomplete);
    }
    assert(line.size() == sizeof request - 2);
}
