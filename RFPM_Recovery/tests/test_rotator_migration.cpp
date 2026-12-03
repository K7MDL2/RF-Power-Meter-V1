#include "RotorMigration.h"
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <string>

int main() {
    using State = RFPM_RecoveryStatus::State;
    using Outcome = RotorMigration::Outcome;
    const uint8_t mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
    const std::string image = "47fff500070367010100010004a00f02f1ff";
    const std::string request = "RFPM_MIGRATE_V1,0123456789abcdef,04e9e5010203," + image;
    char output[128];
    bool reboot = false, ready = false;
    State state = State::Blank;
    int stops = 0, imports = 0;
    Outcome outcome = Outcome::Imported;
    auto stop = [&]() { assert(state == State::Pending && !ready); ++stops; };
    auto import = [&](const uint8_t *bytes, size_t size) {
        assert(state == State::Pending && size == 18 && bytes[0] == 'G' && bytes[1] == 0xff);
        ++imports;
        return outcome;
    };
    auto run = [&](const std::string &packet) {
        return RotorMigration::response(packet.data(), packet.size(), mac, ready, state,
                                        stop, import, output, sizeof output, reboot);
    };
    assert(!run("OTHER") && stops == 0);
    for (const auto &bad : {request.substr(0, request.size() - 1),
                            request + "x",
                            std::string("RFPM_MIGRATE_V1,broken"),
                            std::string("RFPM_MIGRATE_V1,0123456789abcdeF,04e9e5010203,") + image,
                            std::string("RFPM_MIGRATE_V1,0123456789abcdef,04e9e5010203,") +
                                image.substr(0, 35) + "z"}) {
        assert(run(bad) && std::strstr(output, "RFPM_MIGRATE_V1,ERROR,") == output);
        assert(!reboot && stops == 0 && imports == 0 && state == State::Blank);
    }
    assert(run("RFPM_MIGRATE_V1,0123456789abcdef,04e9e5010204," + image));
    assert(std::strstr(output, ",WRONG_DEVICE,") && stops == 0);
    for (auto blocked : {State::Unavailable, State::Pending, State::Error, State::InvalidImage,
                         State::RecoveryRequired, State::Ready}) {
        state = blocked;
        assert(run(request) && std::strstr(output, ",BLOCKED,") && state == blocked);
        assert(!reboot && stops == 0 && imports == 0);
    }
    ready = true;
    state = State::Ready;
    assert(run(request) && std::strstr(output, ",ALREADY,") && stops == 0);
    state = State::Blank;
    assert(run(request) && std::strstr(output, ",BLOCKED,") && stops == 0);
    ready = false;
    for (auto rejected : {Outcome::Invalid, Outcome::Mismatch}) {
        outcome = rejected;
        state = State::Unprovisioned;
        assert(run(request) && !reboot && state == State::Unprovisioned);
    }
    for (auto failed : {Outcome::AlreadyConfigured, Outcome::Unavailable, Outcome::Unknown}) {
        outcome = failed;
        state = State::Blank;
        assert(run(request) && !reboot && state == State::Error);
    }
    outcome = Outcome::Imported;
    state = State::Blank;
    assert(run(request) && std::strstr(output, ",IMPORTED_ACK,"));
    assert(reboot && state == State::Pending && stops == 6 && imports == 6);
    const char *suffix = std::strrchr(output, ',');
    assert(suffix && std::strtoul(suffix + 1, nullptr, 16) ==
           RFPM_RecoveryStatus::crc32(output, suffix - output));
    puts(output);
}
