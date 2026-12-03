#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

class RFPM_MaintenanceReboot {
public:
    static constexpr uint32_t timeout_ms = 5000;

    bool begin(const char *request, size_t length, uint32_t now) {
        const char *separator = static_cast<const char *>(memchr(request, ',', length));
        if (!separator || static_cast<size_t>(separator - request) + 17 >= length ||
            separator[17] != ',') return false;
        for (size_t i = 1; i <= 16; ++i) {
            const char c = separator[i];
            if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
        }
        memcpy(nonce_, separator + 1, sizeof nonce_);
        started_ = now;
        acknowledged_ = false;
        pending_ = true;
        return true;
    }

    bool acknowledge(const char *request, size_t length, uint32_t now) {
        static constexpr char prefix[] = "RFPM_MAINT_ACK_V1,";
        if (!pending_ || static_cast<uint32_t>(now - started_) >= timeout_ms ||
            length != sizeof prefix - 1 + sizeof nonce_ ||
            memcmp(request, prefix, sizeof prefix - 1) != 0 ||
            memcmp(request + sizeof prefix - 1, nonce_, sizeof nonce_) != 0) return false;
        if (!acknowledged_) acknowledged_at_ = now;
        acknowledged_ = true;
        return true;
    }

    bool pending() const { return pending_; }
    bool due(uint32_t now) const {
        return pending_ && (static_cast<uint32_t>(now - started_) >= timeout_ms ||
                            (acknowledged_ && static_cast<uint32_t>(now - acknowledged_at_) >= 250));
    }

private:
    char nonce_[16] = {};
    uint32_t started_ = 0;
    uint32_t acknowledged_at_ = 0;
    bool pending_ = false;
    bool acknowledged_ = false;
};
