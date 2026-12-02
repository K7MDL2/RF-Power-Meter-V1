#include "RFPM_EEPROMRestore.h"
#include <cassert>
#include <cstring>

using Restore = RFPM_EEPROMRestore<6>;

struct Journal {
    enum class State { Ready, Pending, Error };
    State current = State::Ready;
    bool begin_ok = true;
    bool finish_ok = true;

    State state() const { return current; }
    bool begin_restore() {
        if (!begin_ok || current == State::Error) return false;
        current = State::Pending;
        return true;
    }
    template <typename Authorize>
    bool begin_recovery(Authorize authorize) {
        return current == State::Pending && authorize() && current == State::Pending;
    }
    template <typename Verify>
    bool complete_verified(Verify verify) {
        if (current != State::Pending || !verify() || !finish_ok) return false;
        current = State::Ready;
        return true;
    }
};

struct EEPROM {
    uint8_t bytes[6] = {'G', 1, 2, 3, 4, 5};
    Journal &journal;
    size_t writes = 0;
    bool write_ok = true;
    bool corrupt_write = false;

    explicit EEPROM(Journal &j) : journal(j) {}
    uint8_t read(size_t address) const {
        assert(address < sizeof(bytes));
        return bytes[address];
    }
    bool write(size_t address, uint8_t value) {
        assert(journal.state() == Journal::State::Pending);
        assert(address < sizeof(bytes));
        ++writes;
        if (!write_ok) return false;
        bytes[address] = corrupt_write ? static_cast<uint8_t>(value ^ 1) : value;
        return true;
    }
};

int main() {
    const uint8_t target[6] = {'G', 11, 12, 13, 14, 15};
    auto validate = [](const uint8_t *bytes, size_t size) {
        return size == 6 && bytes[0] == 'G';
    };

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(!restore.begin_staging(5, 6));
        assert(!restore.begin_staging(6, 5));
        assert(restore.begin_staging(6, 6));
        assert(!restore.begin_staging(6, 6));
        assert(!restore.stage_chunk(0, nullptr, 1));
        assert(!restore.stage_chunk(0, target, 0));
        assert(!restore.stage_chunk(5, target, 2));
        assert(!restore.stage_chunk(static_cast<size_t>(-1), target, 1));
        assert(!restore.stage_chunk(2, target + 2, 2));
        assert(restore.stage_chunk(0, target, 3));
        assert(restore.stage_chunk(0, target, 3));
        assert(!restore.stage_chunk(2, target + 2, 2));
        assert(!restore.finish_staging(0x987db692u, validate));
        assert(!restore.begin(journal, [] { return true; }));
        assert(journal.state() == Journal::State::Ready && eeprom.writes == 0);
        assert(restore.stage_chunk(3, target + 3, 3));
        assert(restore.stage_chunk(3, target + 3, 3));
        assert(restore.finish_staging(0x987db692u, validate));
        assert(restore.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        assert(restore.complete(journal, read, validate));
        assert(std::memcmp(eeprom.bytes, target, sizeof target) == 0);
    }

    {
        Restore restore;
        assert(restore.begin_staging(6, 6));
        assert(restore.stage_chunk(0, target, 3));
        const uint8_t conflicting[] = {'G', 11, 99};
        assert(!restore.stage_chunk(0, conflicting, sizeof conflicting));
        assert(restore.state() == Restore::State::Failed);
        assert(!restore.stage_chunk(3, target + 3, 3));
    }

    for (int failure = 0; failure < 2; ++failure) {
        Restore restore;
        assert(restore.begin_staging(6, 6));
        assert(restore.stage_chunk(0, target, 6));
        bool validated = false;
        assert(!restore.finish_staging(failure == 0 ? 0u : 0x987db692u,
                                       [&](const uint8_t *, size_t) {
                                           validated = true;
                                           return false;
                                       }));
        assert(validated == (failure == 1));
        assert(restore.state() == Restore::State::Failed);
        Journal journal;
        assert(!restore.begin(journal, [] { return true; }));
        assert(journal.state() == Journal::State::Ready);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        uint8_t input[6];
        std::memcpy(input, target, sizeof(input));
        assert(!restore.stage(nullptr, 6, 6, validate));
        assert(!restore.stage(input, 5, 6, validate));
        assert(!restore.stage(input, 6, 5, validate));
        assert(!restore.stage(input, 6, 6, [](const uint8_t *, size_t) { return false; }));
        assert(restore.stage(input, 6, 6, validate));
        input[1] = 99;
        assert(!restore.stage(input, 6, 6, validate));
        assert(!restore.complete(journal, [&](size_t i) { return eeprom.read(i); },
                                 [](const uint8_t *, size_t) { return true; }));
        bool inhibited = false;
        assert(restore.begin(journal, [&]() { inhibited = true; return true; }));
        assert(inhibited && journal.state() == Journal::State::Pending);
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        for (size_t i = 0; i < 6; ++i) {
            const size_t previous = eeprom.writes;
            restore.step(journal, read, write);
            assert(eeprom.writes <= previous + 1);
        }
        assert(restore.state() == Restore::State::Verifying);
        assert(journal.state() == Journal::State::Pending);
        for (size_t i = 0; i < 6; ++i) restore.step(journal, read, write);
        assert(restore.state() == Restore::State::Verified);
        assert(journal.state() == Journal::State::Pending);
        assert(restore.complete(journal, read, [&](const uint8_t *image, size_t size) {
            assert(journal.state() == Journal::State::Pending);
            return size == 6 && std::memcmp(image, target, size) == 0;
        }));
        assert(restore.state() == Restore::State::Complete);
        assert(journal.state() == Journal::State::Ready);
        assert(std::memcmp(eeprom.bytes, target, 6) == 0);
    }

    for (size_t cut = 0; cut <= 12; ++cut) {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, []() { return true; }));
        for (size_t i = 0; i < cut; ++i)
            restore.step(journal, [&](size_t n) { return eeprom.read(n); },
                         [&](size_t n, uint8_t v) { return eeprom.write(n, v); });
        assert(journal.state() == Journal::State::Pending);
        Restore after_restart;
        assert(after_restart.state() == Restore::State::Empty);
    }

    for (int failure = 0; failure < 6; ++failure) {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        if (failure == 0) {
            assert(!restore.begin(journal, []() { return false; }));
            assert(journal.state() == Journal::State::Ready);
            assert(eeprom.writes == 0);
            continue;
        }
        assert(restore.begin(journal, []() { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        if (failure == 1) eeprom.write_ok = false;
        if (failure == 2) eeprom.corrupt_write = true;
        while (restore.state() == Restore::State::Writing)
            restore.step(journal, read, write);
        if (failure == 1 || failure == 2) {
            assert(restore.state() == Restore::State::Failed);
        } else {
            if (failure == 3) eeprom.bytes[1] ^= 1;
            while (restore.state() == Restore::State::Verifying)
                restore.step(journal, read, write);
            if (failure == 3) {
                assert(restore.state() == Restore::State::Failed);
            } else {
                assert(restore.state() == Restore::State::Verified);
                assert(!restore.complete(journal, read, [&](const uint8_t *, size_t) {
                    if (failure == 5) eeprom.bytes[2] ^= 1;
                    return failure != 4;
                }));
                assert(restore.state() == Restore::State::Failed);
            }
        }
        assert(journal.state() == Journal::State::Pending);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, []() { return true; }));
        journal.current = Journal::State::Error;
        assert(restore.step(journal, [&](size_t i) { return eeprom.read(i); },
                            [&](size_t i, uint8_t v) { return eeprom.write(i, v); }) ==
               Restore::State::Failed);
        assert(eeprom.writes == 0);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        journal.begin_ok = false;
        bool inhibited = false;
        assert(!restore.begin(journal, [&]() { inhibited = true; return true; }));
        assert(inhibited && restore.state() == Restore::State::Failed);
        assert(eeprom.writes == 0);
    }

    {
        Journal journal;
        journal.current = Journal::State::Pending;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(!restore.begin(journal, []() { return true; }));
        assert(journal.state() == Journal::State::Pending);
        assert(eeprom.writes == 0);
    }

    for (int failure = 0; failure < 4; ++failure) {
        Journal journal;
        journal.current = failure == 0 ? Journal::State::Ready : Journal::State::Pending;
        EEPROM eeprom(journal);
        Restore recovery;
        assert(recovery.stage(target, 6, 6, validate));
        bool authorized = false;
        assert(!recovery.begin_recovery(journal, [&]() { return failure != 1; }, [&]() {
            authorized = true;
            if (failure == 3) journal.current = Journal::State::Error;
            return failure != 2;
        }));
        assert(authorized == (failure >= 2));
        assert(recovery.state() == Restore::State::Failed);
        assert(eeprom.writes == 0);
    }

    {
        Journal journal;
        journal.current = Journal::State::Pending;
        EEPROM eeprom(journal);
        Restore recovery;
        assert(recovery.stage(target, 6, 6, validate));
        bool inhibited = false;
        assert(recovery.begin_recovery(journal, [&]() { inhibited = true; return true; }, [&]() {
            assert(inhibited);
            return true;
        }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (recovery.state() == Restore::State::Writing ||
               recovery.state() == Restore::State::Verifying)
            recovery.step(journal, read, write);
        assert(recovery.state() == Restore::State::Verified);
        assert(journal.state() == Journal::State::Pending);
        assert(recovery.complete(journal, read, validate));
        assert(journal.state() == Journal::State::Ready);
        assert(std::memcmp(eeprom.bytes, target, sizeof target) == 0);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, []() { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        journal.finish_ok = false;
        assert(!restore.complete(journal, read, validate));
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending);
    }
}
