#include "RFPM_EEPROMRestore.h"
#include "RFPM_EEPROMCapture.h"
#include <cassert>
#include <cstring>
#include <type_traits>

using Restore = RFPM_EEPROMRestore<6>;
static_assert(!std::is_copy_constructible<Restore>::value, "Restore must not be copied");
static_assert(!std::is_copy_assignable<Restore>::value, "Restore must not be copied");

struct Journal {
    enum class State { Ready, Pending, Error };
    State current = State::Ready;
    bool begin_ok = true;
    bool finish_ok = true;
    bool owned = false;
    uint64_t generation = 0;

    State state() const { return current; }
    bool begin_restore() {
        if (!begin_ok || current == State::Error) return false;
        current = State::Pending;
        owned = true;
        ++generation;
        return true;
    }
    template <typename Authorize>
    bool begin_recovery(Authorize authorize) {
        if (owned || current != State::Pending || !authorize() || current != State::Pending)
            return false;
        owned = true;
        ++generation;
        return true;
    }
    void abandon() { owned = false; }
    uint64_t ownership_token() const { return owned ? generation : 0; }
    bool owns_token(uint64_t token) const { return owned && token != 0 && token == generation; }
    void abandon_token(uint64_t token) { if (owns_token(token)) abandon(); }
    template <typename Verify>
    bool complete_verified(Verify verify) {
        if (!owned || current != State::Pending || !verify() || !finish_ok) return false;
        current = State::Ready;
        owned = false;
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
    RFPM_EEPROMWriteRevision write_revision;
    auto validate = [](const uint8_t *bytes, size_t size) {
        return size == 6 && bytes[0] == 'G';
    };

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(!restore.begin_full_staging(5));
        assert(!restore.begin_full_staging(7));
        assert(restore.begin_full_staging(6));
        assert(restore.stage_chunk(0, target, 6));
        assert(restore.finish_staging(0x987db692u, validate));
        bool inhibited = false;
        assert(restore.begin(journal, [&] { inhibited = true; return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        assert(inhibited && journal.state() == Journal::State::Pending);
        assert(restore.complete_for_reboot(journal, write_revision, read));
        assert(inhibited && journal.state() == Journal::State::Ready);
        uint8_t loaded_after_reboot[6];
        for (size_t i = 0; i < sizeof loaded_after_reboot; ++i)
            loaded_after_reboot[i] = eeprom.read(i);
        assert(std::memcmp(loaded_after_reboot, target, sizeof target) == 0);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.begin_full_staging(6));
        assert(restore.stage_chunk(0, target, 6));
        assert(restore.finish_staging(0x987db692u, validate));
        assert(restore.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        eeprom.bytes[1] ^= 1;
        assert(!restore.complete_for_reboot(journal, write_revision, read));
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending && !journal.owned);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.begin_staging(6, 7));
        assert(restore.stage_chunk(0, target, 6));
        assert(restore.finish_staging(0x987db692u, validate));
        assert(restore.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        assert(!restore.complete_for_reboot(journal, write_revision, read));
        assert(journal.state() == Journal::State::Pending);
        restore.cancel(journal);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore interrupted;
        assert(interrupted.begin_full_staging(6));
        assert(interrupted.stage_chunk(0, target, 6));
        assert(interrupted.finish_staging(0x987db692u, validate));
        assert(interrupted.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        interrupted.step(journal, read, write);
        interrupted.step(journal, read, write);
        journal.abandon();

        Restore recovery;
        assert(recovery.begin_full_staging(6));
        assert(recovery.stage_chunk(0, target, 6));
        assert(recovery.finish_staging(0x987db692u, validate));
        bool inhibited = false;
        assert(recovery.begin_recovery(journal, [&] { inhibited = true; return true; },
                                       [] { return true; }));
        while (recovery.state() == Restore::State::Writing ||
               recovery.state() == Restore::State::Verifying)
            recovery.step(journal, read, write);
        assert(recovery.complete_for_reboot(journal, write_revision, read));
        assert(inhibited && journal.state() == Journal::State::Ready);
        assert(std::memcmp(eeprom.bytes, target, sizeof target) == 0);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.staged_data() == nullptr);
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
        assert(restore.staged_data() == nullptr);
        assert(restore.stage_chunk(0, target, 3));
        assert(!restore.stage_chunk(2, target + 2, 2));
        assert(!restore.finish_staging(0x987db692u, validate));
        assert(!restore.begin(journal, [] { return true; }));
        assert(journal.state() == Journal::State::Ready && eeprom.writes == 0);
        assert(restore.stage_chunk(3, target + 3, 3));
        assert(restore.stage_chunk(3, target + 3, 3));
        assert(restore.finish_staging(0x987db692u, validate));
        assert(restore.staged_data() && std::memcmp(restore.staged_data(), target, sizeof target) == 0);
        assert(restore.begin(journal, [] { return true; }));
        assert(restore.staged_data() == nullptr);
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        assert(restore.complete(journal, write_revision, read, validate));
        assert(std::memcmp(eeprom.bytes, target, sizeof target) == 0);
    }

    {
        Restore restore;
        assert(restore.begin_staging(6, 6));
        assert(restore.stage_chunk(0, target, 3));
        const uint8_t conflicting[] = {'G', 11, 99};
        assert(!restore.stage_chunk(0, conflicting, sizeof conflicting));
        assert(restore.state() == Restore::State::Failed);
        assert(restore.staged_data() == nullptr);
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
        Restore restore;
        assert(!restore.stage(target, 6, 6, [&](const uint8_t *, size_t) {
            restore.cancel(journal);
            return true;
        }));
        assert(restore.state() == Restore::State::Failed);
        assert(!restore.begin(journal, [] { return true; }));
        assert(journal.state() == Journal::State::Ready);
    }

    {
        Restore restore;
        assert(restore.stage(target, 6, 6, [&](const uint8_t *, size_t) {
            assert(!restore.begin_staging(6, 6));
            assert(!restore.stage(target, 6, 6, validate));
            return true;
        }));
        assert(restore.state() == Restore::State::Staged);
    }

    {
        Restore restore;
        assert(restore.begin_staging(6, 6));
        assert(restore.stage_chunk(0, target, 6));
        assert(restore.finish_staging(0x987db692u, [&](const uint8_t *, size_t) {
            assert(!restore.stage_chunk(0, target, 6));
            assert(!restore.finish_staging(0x987db692u, validate));
            return true;
        }));
        assert(restore.state() == Restore::State::Staged);
    }

    {
        Journal journal;
        Restore restore;
        assert(restore.begin_staging(6, 6));
        assert(restore.stage_chunk(0, target, 6));
        assert(!restore.finish_staging(0x987db692u, [&](const uint8_t *, size_t) {
            restore.cancel(journal);
            return true;
        }));
        assert(restore.state() == Restore::State::Failed);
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
        assert(!restore.complete(journal, write_revision, [&](size_t i) { return eeprom.read(i); },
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
        assert(restore.complete(journal, write_revision, read, [&](const uint8_t *image, size_t size) {
            assert(journal.state() == Journal::State::Pending);
            return size == 6 && std::memcmp(image, target, size) == 0;
        }));
        assert(restore.state() == Restore::State::Complete);
        assert(journal.state() == Journal::State::Ready);
        assert(std::memcmp(eeprom.bytes, target, 6) == 0);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(!restore.begin(journal, [&] {
            restore.cancel(journal);
            return true;
        }));
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Ready && eeprom.writes == 0);
    }

    {
        Journal journal;
        journal.current = Journal::State::Pending;
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(!restore.begin_recovery(journal, [] { return true; }, [&] {
            restore.cancel(journal);
            return true;
        }));
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending && !journal.owned);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, [] { return true; }));
        bool write_called = false;
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t value) {
            write_called = true;
            return eeprom.write(i, value);
        };
        assert(restore.step(journal, [&](size_t i) {
            restore.step(journal, read, write);
            return eeprom.read(i);
        }, write) == Restore::State::Failed);
        assert(!write_called && !journal.owned && journal.state() == Journal::State::Pending);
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

    const size_t cancellation_steps[] = {0, 6, 12};
    for (size_t steps : cancellation_steps) {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t value) { return eeprom.write(i, value); };
        for (size_t i = 0; i < steps; ++i) restore.step(journal, read, write);
        restore.cancel(journal);
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending && !journal.owned);
        assert(!restore.complete(journal, write_revision, read, validate));
        assert(!journal.begin_recovery([] { return false; }));
        assert(journal.begin_recovery([] { return true; }));
    }

    {
        Journal first, other;
        EEPROM eeprom(first);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(first, [] { return true; }));
        assert(other.begin_restore());
        bool read_called = false, write_called = false;
        assert(restore.step(other, [&](size_t i) { read_called = true; return eeprom.read(i); },
                            [&](size_t i, uint8_t v) {
                                write_called = true;
                                return eeprom.write(i, v);
                            }) == Restore::State::Failed);
        assert(!read_called && !write_called);
        assert(first.state() == Journal::State::Pending && !first.owned);
        assert(other.owned);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, [] { return true; }));
        journal.abandon();
        assert(journal.begin_recovery([] { return true; }));
        bool read_called = false, write_called = false;
        assert(restore.step(journal, [&](size_t i) { read_called = true; return eeprom.read(i); },
                            [&](size_t i, uint8_t v) {
                                write_called = true;
                                return eeprom.write(i, v);
                            }) == Restore::State::Failed);
        assert(!read_called && !write_called && journal.owned);
    }

    {
        Journal journal;
        assert(journal.begin_restore());
        const uint64_t old_token = journal.ownership_token();
        journal.abandon();
        assert(journal.begin_recovery([] { return true; }));
        const uint64_t new_token = journal.ownership_token();
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(!restore.begin_owned(journal, old_token));
        assert(restore.state() == Restore::State::Failed && journal.owns_token(new_token));
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, [] { return true; }));
        bool write_called = false;
        assert(restore.step(journal, [&](size_t i) {
            journal.abandon();
            return eeprom.read(i);
        }, [&](size_t i, uint8_t v) {
            write_called = true;
            return eeprom.write(i, v);
        }) == Restore::State::Failed);
        assert(!write_called && journal.state() == Journal::State::Pending);
    }

    {
        Journal first, other;
        EEPROM eeprom(first);
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(first, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(first, read, write);
        assert(other.begin_restore());
        bool reload_called = false;
        assert(!restore.complete(other, write_revision, read, [&](const uint8_t *, size_t) {
            reload_called = true;
            return true;
        }));
        assert(!reload_called && !first.owned && other.owned);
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
                assert(!restore.complete(journal, write_revision, read, [&](const uint8_t *, size_t) {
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
        assert(recovery.complete(journal, write_revision, read, validate));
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
        assert(!restore.complete(journal, write_revision, read, validate));
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        RFPM_EEPROMWriteRevision writes;
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        assert(restore.state() == Restore::State::Verified);
        auto concurrent_read = [&](size_t i) {
            if (i == 1) {
                writes.invalidate_on_write();
                eeprom.bytes[0] ^= 1;
            }
            return eeprom.read(i);
        };
        assert(!restore.complete(journal, writes, concurrent_read, validate));
        assert(restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending);
    }

    {
        Journal journal;
        EEPROM eeprom(journal);
        RFPM_EEPROMWriteRevision writes;
        Restore restore;
        assert(restore.stage(target, 6, 6, validate));
        assert(restore.begin(journal, [] { return true; }));
        auto read = [&](size_t i) { return eeprom.read(i); };
        auto write = [&](size_t i, uint8_t v) { return eeprom.write(i, v); };
        while (restore.state() == Restore::State::Writing ||
               restore.state() == Restore::State::Verifying)
            restore.step(journal, read, write);
        size_t verification_reads = 0;
        assert(!restore.complete(journal, writes, [&](size_t i) {
            ++verification_reads;
            return eeprom.read(i);
        }, [&](const uint8_t *, size_t) {
            writes.invalidate_on_write();
            return true;
        }));
        assert(verification_reads == 0 && restore.state() == Restore::State::Failed);
        assert(journal.state() == Journal::State::Pending);
    }
}
