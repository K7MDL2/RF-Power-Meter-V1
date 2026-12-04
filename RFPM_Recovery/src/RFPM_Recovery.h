#pragma once

#include <littlefs/lfs.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

class RFPM_Recovery {
public:
    enum class State { Unprovisioned, Ready, Pending, Error };
    enum class ReadyBinding { Absent, Present, Error };
    enum class Device { MeterV1, RotatorV1 };
    static constexpr size_t image_binding_size = 24;

    RFPM_Recovery(lfs_t &filesystem, Device device)
        : fs_(filesystem), device_(device),
          ready_(device == Device::MeterV1 ? "/meter-v1-ready" : "/rotor-v1-ready"),
          pending_(device == Device::MeterV1 ? "/meter-v1-pending" : "/rotor-v1-pending"),
          image_(device == Device::MeterV1 ? "/meter-v1-image" : "/rotor-v1-image"),
          failed_(device != Device::MeterV1 && device != Device::RotatorV1),
          pending_owned_(false), completing_(false),
          authorizing_(false), generation_(0) {}

    RFPM_Recovery(const RFPM_Recovery &) = delete;
    RFPM_Recovery &operator=(const RFPM_Recovery &) = delete;

    lfs_t &filesystem() { return fs_; }
    Device device() const { return device_; }
    const char *image_path() const { return image_; }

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
        if (authorizing_ || completing_ || state() != State::Unprovisioned) return false;
        if (lfs_mkdir(&fs_, pending_) < 0) return fail_bool();
        return grant_pending();
    }

    bool begin_restore() {
        if (authorizing_ || completing_ || ready_binding() != ReadyBinding::Absent) return false;
        return transition_to_pending();
    }

    // Marks Pending only; callers must verify the image, identity and authorization
    // and inhibit outputs before any EEPROM write.
    bool begin_image_restore(const uint8_t (&binding)[image_binding_size]) {
        if (authorizing_ || completing_ || ready_binding() != ReadyBinding::Absent) return false;
        if (lfs_setattr(&fs_, ready_, image_binding_attribute, binding, sizeof binding) < 0)
            return fail_bool();
        uint8_t verified[image_binding_size];
        if (lfs_getattr(&fs_, ready_, image_binding_attribute, verified, sizeof verified) !=
                static_cast<lfs_ssize_t>(sizeof verified) ||
            memcmp(verified, binding, sizeof verified) != 0) return fail_bool();
        return transition_to_pending();
    }

    // Reopens only the exact retained binding. Outputs must remain inhibited;
    // recovery must separately validate the persisted images and authorize writes.
    template <typename Inhibit, typename Authorize>
    bool reopen_bound_recovery(const uint8_t (&binding)[image_binding_size],
                               Inhibit inhibit, Authorize authorize) {
        if (authorizing_ || completing_ || pending_owned_) return false;
        uint8_t expected[image_binding_size];
        memcpy(expected, binding, sizeof expected);
        if (!matches_ready_binding(expected)) return false;
        authorizing_ = true;
        const bool allowed = inhibit() && matches_ready_binding(expected) &&
                             authorize() && matches_ready_binding(expected);
        authorizing_ = false;
        if (!allowed || !transition_to_pending()) return false;
        abandon();
        return true;
    }

    lfs_ssize_t pending_image_binding(uint8_t (&binding)[image_binding_size]) {
        if (state() != State::Pending) return LFS_ERR_INVAL;
        return lfs_getattr(&fs_, pending_, image_binding_attribute, binding, sizeof binding);
    }

    lfs_ssize_t ready_image_binding(uint8_t (&binding)[image_binding_size]) {
        if (state() != State::Ready) return LFS_ERR_INVAL;
        const lfs_ssize_t result = lfs_getattr(&fs_, ready_, image_binding_attribute,
                                               binding, sizeof binding);
        if (result < 0 && result != LFS_ERR_NOATTR) fail();
        return result;
    }

    ReadyBinding ready_binding() {
        if (state() != State::Ready) return ReadyBinding::Error;
        uint8_t byte;
        const lfs_ssize_t result = lfs_getattr(&fs_, ready_, image_binding_attribute, &byte, 1);
        if (result == LFS_ERR_NOATTR) return ReadyBinding::Absent;
        if (result >= 0) return ReadyBinding::Present;
        fail();
        return ReadyBinding::Error;
    }

    template <typename Authorize>
    bool begin_recovery(Authorize authorize) {
        if (pending_owned_ || completing_ || authorizing_ || state() != State::Pending)
            return false;
        authorizing_ = true;
        const bool authorized = authorize();
        authorizing_ = false;
        if (!authorized || pending_owned_ || state() != State::Pending) return false;
        return grant_pending();
    }

    void abandon() { pending_owned_ = false; }

    // In-memory inhibition only; this does not change the persisted journal.
    void latch_error() {
        pending_owned_ = false;
        failed_ = true;
    }

    uint64_t ownership_token() const { return pending_owned_ ? generation_ : 0; }
    // This revision is local to this object and resets after a restart.
    uint64_t revision() const { return generation_; }
    bool owns_token(uint64_t token) const {
        return token != 0 && pending_owned_ && token == generation_;
    }
    void abandon_token(uint64_t token) {
        if (owns_token(token)) abandon();
    }

    // The caller must inhibit outputs and prevent other EEPROM writes throughout
    // the transaction, and verify the full EEPROM image before clearing Pending.
    template <typename Verify>
    bool complete_verified(Verify verify) {
        if (!pending_owned_ || completing_) return false;
        if (state() != State::Pending) {
            abandon();
            return false;
        }
        completing_ = true;
        const bool valid = verify();
        completing_ = false;
        if (!valid || !pending_owned_ || state() != State::Pending) {
            abandon();
            return false;
        }
        if (lfs_rename(&fs_, pending_, ready_) < 0)
            return fail_bool();
        if (state() != State::Ready) return fail_bool();
        pending_owned_ = false;
        return true;
    }

private:
    static constexpr uint8_t image_binding_attribute = 0x52;

    bool matches_ready_binding(const uint8_t (&expected)[image_binding_size]) {
        uint8_t actual[image_binding_size];
        const lfs_ssize_t result = ready_image_binding(actual);
        return result == static_cast<lfs_ssize_t>(sizeof actual) &&
               memcmp(actual, expected, sizeof actual) == 0;
    }

    bool transition_to_pending() {
        if (lfs_rename(&fs_, ready_, pending_) < 0)
            return fail_bool();
        return grant_pending();
    }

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

    bool grant_pending() {
        if (state() != State::Pending) return fail_bool();
        if (generation_ == UINT64_MAX) return fail_bool();
        ++generation_;
        pending_owned_ = true;
        return true;
    }

    lfs_t &fs_;
    Device device_;
    const char *ready_;
    const char *pending_;
    const char *image_;
    bool failed_;
    bool pending_owned_;
    bool completing_;
    bool authorizing_;
    uint64_t generation_;
};
