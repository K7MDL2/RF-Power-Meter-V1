#include "RotorFileRestore.h"
#include "RFPM_RestoreValidation.h"
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <string>

int main() {
    using State = RFPM_RecoveryStatus::State;
    using Outcome = RotorFileRestore::Outcome;
    const uint8_t mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
    const std::string original = "47fff500070367010100010004a00f02f1ff";
    const std::string candidate = "47fff500070367010100010004a00f02f2ff";
    const std::string base = "RFPM_FILE_RESTORE_V1,0123456789abcdef,04e9e5010203,";
    const std::string request = base + original + "," + candidate;
    uint8_t current[18];
    assert(RotorFileRestore::decode(original.data(), current, sizeof current));
    bool ready = true, reboot = false;
    State state = State::Ready;
    int stops = 0, writes = 0;
    Outcome outcome = Outcome::Restored;
    char output[128];
    auto validate = [](const uint8_t *image, size_t size) {
        return RFPM_RestoreValidation::rotator_v1(image, size).issue ==
               RFPM_RestoreValidation::Issue::None;
    };
    auto stop = [&]() { assert(!ready && state == State::Pending); ++stops; };
    auto restore = [&](const uint8_t *expected, const uint8_t *image, size_t size) {
        assert(!ready && state == State::Pending && size == sizeof current);
        assert(!std::memcmp(expected, current, size));
        if (!std::memcmp(expected, image, size)) return Outcome::Unchanged;
        assert(image[16] == 0xf2 && image[17] == 0xff);
        ++writes;
        return outcome;
    };
    auto run = [&](const std::string &packet) {
        return RotorFileRestore::response(packet.data(), packet.size(), mac, ready, state, current,
                                          validate, stop, restore, output, sizeof output, reboot);
    };
    assert(!run("OTHER"));
    assert(run(base.substr(0, base.find(",04e9")) + ",CAP"));
    assert(std::strstr(output, ",CAPABLE,") && !reboot && ready && !stops && !writes);
    for (const auto &bad : {request.substr(0, request.size() - 1), request + "x",
                            std::string("RFPM_FILE_RESTORE_V1,broken"),
                            base + original + "," + candidate.substr(0, 35) + "z"}) {
        assert(run(bad) && std::strstr(output, "RFPM_FILE_RESTORE_V1,ERROR,") == output);
        assert(!reboot && ready && state == State::Ready && !stops && !writes);
    }
    assert(run("RFPM_FILE_RESTORE_V1,0123456789abcdef,04e9e5010204," + original + "," + candidate));
    assert(std::strstr(output, ",WRONG_DEVICE,") && !stops);
    for (auto blocked : {State::Unavailable, State::Blank, State::Unprovisioned, State::Pending,
                         State::Error, State::InvalidImage, State::RecoveryRequired}) {
        state = blocked;
        assert(run(request) && std::strstr(output, ",BLOCKED,") && !stops && !writes);
    }
    state = State::Ready;
    ready = false;
    assert(run(request) && std::strstr(output, ",BLOCKED,") && !stops);
    ready = true;
    assert(run(base + candidate + "," + original) && std::strstr(output, ",MISMATCH,") && !stops);
    std::string invalid = candidate;
    invalid.replace(8, 4, invalid.substr(4, 4));
    assert(run(base + original + "," + invalid) && std::strstr(output, ",INVALID,") && !stops);
    assert(run(base + original + "," + original) && std::strstr(output, ",UNCHANGED,"));
    assert(!reboot && ready && stops == 1 && !writes);
    outcome = Outcome::Unknown;
    assert(run(request) && std::strstr(output, ",UNKNOWN,"));
    assert(!ready && !reboot && state == State::Error && stops == 2 && writes == 1);
    assert(run(request) && std::strstr(output, ",BLOCKED,") && writes == 1);
    ready = true;
    state = State::Ready;
    outcome = Outcome::Restored;
    assert(run(request) && std::strstr(output, ",RESTORED_ACK,"));
    assert(!ready && reboot && state == State::Pending && stops == 3 && writes == 2);
    const char *suffix = std::strrchr(output, ',');
    assert(suffix && std::strtoul(suffix + 1, nullptr, 16) ==
           RFPM_RecoveryStatus::crc32(output, suffix - output));
    puts(output);
    assert(RotorFileRestore::decode(candidate.data(), current, sizeof current));
    ready = true;
    state = State::Ready;
    assert(run(request) && std::strstr(output, ",MISMATCH,") && !reboot && writes == 2);
}
