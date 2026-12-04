#include "RFPM_EEPROMCapture.h"

#include <cassert>
#include <cstdint>
#include <cstring>

using Capture = RFPM_EEPROMCapture<904, 16>;

struct FakeStorage {
    Capture &capture;
    uint8_t bytes[904] = {};
    explicit FakeStorage(Capture &snapshot) : capture(snapshot) {}
    void update(int address, uint8_t value) {
        assert(capture.state() != Capture::State::Capturing);
        bytes[address] = value;
    }
    void write(int address, uint8_t value) { update(address, value); }
    template <typename T>
    const T &put(int address, const T &value) {
        assert(capture.state() != Capture::State::Capturing);
        std::memcpy(bytes + address, &value, sizeof value);
        return value;
    }
};

int main() {
    RFPM_EEPROMWriteGate gate;
    bool called = false;
    assert(gate.write([&] { called = true; return true; }) && called);
    called = false;
    assert(gate.exclusive([&] {
        assert(!gate.write([&] { called = true; return true; }));
        assert(!gate.exclusive([] { return true; }));
        assert(gate.conflicted());
        return true;
    }));
    assert(!called && gate.conflicted());
    assert(gate.write([&] {
        assert(!gate.conflicted());
        assert(!gate.exclusive([] { return true; }));
        assert(!gate.write([] { return true; }));
        return true;
    }));
    assert(gate.conflicted());
    assert(!gate.exclusive([] { return false; }));
    assert(!gate.conflicted());
    assert(gate.write([] { return true; }));

    uint8_t eeprom[904];
    for (size_t i = 0; i < sizeof eeprom; ++i)
        eeprom[i] = static_cast<uint8_t>(i);
    eeprom[0] = 'G';

    Capture capture;
    assert(capture.state() == Capture::State::Idle && capture.data() == nullptr);
    assert(!capture.begin(903) && capture.state() == Capture::State::Invalid);
    assert(capture.begin(sizeof eeprom) && !capture.begin(sizeof eeprom));

    unsigned reads = 0;
    auto read = [&](size_t offset) { ++reads; return eeprom[offset]; };
    while (capture.state() == Capture::State::Capturing) {
        const unsigned before = reads;
        capture.step(read);
        assert(reads - before <= 16);
    }
    assert(reads == sizeof eeprom);
    assert(capture.state() == Capture::State::Ready && capture.size() == sizeof eeprom);
    assert(std::memcmp(capture.data(), eeprom, sizeof eeprom) == 0);

    capture.invalidate_on_write();
    eeprom[20] ^= 0xff;
    assert(capture.state() == Capture::State::Ready);
    assert(capture.data()[20] != eeprom[20]);

    assert(capture.begin(sizeof eeprom));
    capture.step(read);
    capture.invalidate_on_write();
    eeprom[20] ^= 0xff;
    assert(capture.step(read) == Capture::State::Changed);
    assert(capture.data() == nullptr);

    assert(capture.begin(sizeof eeprom));
    capture.step([&](size_t offset) {
        if (offset == 4) capture.invalidate_on_write();
        return eeprom[offset];
    });
    assert(capture.state() == Capture::State::Changed && capture.data() == nullptr);

    assert(capture.begin(sizeof eeprom));
    capture.step([&](size_t offset) {
        assert(capture.step(read) == Capture::State::Invalid);
        return eeprom[offset];
    });
    assert(capture.state() == Capture::State::Invalid && capture.data() == nullptr);

    assert(capture.begin(sizeof eeprom));
    capture.step([&](size_t offset) {
        capture.cancel();
        assert(!capture.begin(sizeof eeprom));
        return eeprom[offset];
    });
    assert(capture.state() == Capture::State::Idle && capture.data() == nullptr);

    assert(capture.begin(sizeof eeprom));
    for (unsigned i = 0; i < 56; ++i) capture.step(read);
    capture.step([&](size_t offset) {
        if (offset == sizeof eeprom - 1) capture.invalidate_on_write();
        return eeprom[offset];
    });
    assert(capture.state() == Capture::State::Changed && capture.data() == nullptr);

    eeprom[0] = 'R';
    assert(capture.begin(sizeof eeprom));
    while (capture.state() == Capture::State::Capturing) capture.step(read);
    assert(capture.state() == Capture::State::Invalid && capture.data() == nullptr);

    FakeStorage storage(capture);
    RFPM_TrackedEEPROM<FakeStorage, Capture> writes(storage, capture);
    assert(capture.begin(sizeof eeprom));
    writes.update(5, 42);
    assert(capture.state() == Capture::State::Changed && storage.bytes[5] == 42);
    assert(capture.begin(sizeof eeprom));
    writes.write(6, 43);
    assert(capture.state() == Capture::State::Changed && storage.bytes[6] == 43);
    assert(capture.begin(sizeof eeprom));
    const uint16_t value = 0x1234;
    assert(&writes.put(7, value) == &value);
    uint16_t stored;
    std::memcpy(&stored, storage.bytes + 7, sizeof stored);
    assert(capture.state() == Capture::State::Changed && stored == value);

    using FullCapture = RFPM_FullEEPROMCapture<4284, 37>;
    uint8_t full_image[4284] = {};
    full_image[0] = 'G';
    FullCapture full;
    assert(!full.begin(sizeof full_image - 1) && full.state() == FullCapture::State::Invalid);
    assert(!full.begin(sizeof full_image + 1) && full.state() == FullCapture::State::Invalid);
    assert(full.begin(sizeof full_image));
    unsigned full_reads = 0;
    while (full.state() == FullCapture::State::Capturing) {
        const unsigned prior_reads = full_reads;
        full.step([&](size_t offset) { ++full_reads; return full_image[offset]; });
        assert(full_reads - prior_reads <= 37);
    }
    assert(full_reads == sizeof full_image && full.state() == FullCapture::State::Ready);
    assert(capture.begin(sizeof eeprom));
    RFPM_EEPROMWriteObservers<FullCapture, Capture> observers(full, capture);
    RFPM_TrackedEEPROM<FakeStorage, decltype(observers)> shared_writes(storage, observers);
    shared_writes.update(5, 24);
    assert(full.state() == FullCapture::State::Changed && full.data() == nullptr);
    assert(capture.state() == Capture::State::Changed && storage.bytes[5] == 24);
}
