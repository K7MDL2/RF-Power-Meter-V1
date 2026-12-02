#pragma once

#include <littlefs/lfs.h>

class RFPM_Recovery {
public:
    enum class State { Unprovisioned, Ready, Pending, Error };
    enum class Device { MeterV1, RotatorV1 };

    RFPM_Recovery(lfs_t &filesystem, Device device)
        : fs_(filesystem),
          ready_(device == Device::MeterV1 ? "/meter-v1-ready" : "/rotor-v1-ready"),
          pending_(device == Device::MeterV1 ? "/meter-v1-pending" : "/rotor-v1-pending"),
          failed_(false), pending_owned_(false) {}

    State state() {
        if (failed_) return State::Error;
        const int ready = directory_state(ready_);
        const int pending = directory_state(pending_);
        if (ready < 0 || pending < 0 || (ready && pending)) return fail();
        if (ready) return State::Ready;
        if (pending) return State::Pending;
        return State::Unprovisioned;
    }

    bool begin_provisioning() {
        if (state() != State::Unprovisioned) return false;
        if (lfs_mkdir(&fs_, pending_) < 0) return fail_bool();
        pending_owned_ = require_pending();
        return pending_owned_;
    }

    bool begin_restore() {
        const State current = state();
        if (current != State::Ready) return false;
        if (lfs_rename(&fs_, ready_, pending_) < 0)
            return fail_bool();
        pending_owned_ = require_pending();
        return pending_owned_;
    }

    template <typename Authorize>
    bool begin_recovery(Authorize authorize) {
        if (state() != State::Pending || !authorize() || state() != State::Pending)
            return false;
        pending_owned_ = true;
        return true;
    }

    // The caller must inhibit outputs and prevent other EEPROM writes throughout
    // the transaction, and verify the full EEPROM image before clearing Pending.
    template <typename Verify>
    bool complete_verified(Verify verify) {
        if (!pending_owned_ || state() != State::Pending) return false;
        if (!verify() || state() != State::Pending) return false;
        if (lfs_rename(&fs_, pending_, ready_) < 0)
            return fail_bool();
        if (state() != State::Ready) return fail_bool();
        pending_owned_ = false;
        return true;
    }

private:
    int directory_state(const char *path) {
        lfs_info info;
        const int result = lfs_stat(&fs_, path, &info);
        if (result == LFS_ERR_NOENT) return 0;
        if (result < 0 || info.type != LFS_TYPE_DIR) return -1;
        return 1;
    }

    State fail() {
        failed_ = true;
        return State::Error;
    }

    bool fail_bool() {
        fail();
        return false;
    }

    bool require_pending() {
        if (state() != State::Pending) return fail_bool();
        return true;
    }

    lfs_t &fs_;
    const char *ready_;
    const char *pending_;
    bool failed_;
    bool pending_owned_;
};
