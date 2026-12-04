#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Runtime feature flags, network ports, and Web Basic Auth credentials stored
// in a dedicated high EEPROM region (offset 2048) completely separate from the
// 904-byte meter and 19-byte rotator configuration images so v3.1 backups stay
// 100% compatible.
namespace RFPM_FeatureConfig {

constexpr size_t EEPROM_OFFSET = 2048;
constexpr uint32_t MAGIC = 0x52465046UL;  // "RFPF"
constexpr uint16_t VERSION = 1;

constexpr uint16_t FEAT_WEB_ENABLE          = (1u << 0);
constexpr uint16_t FEAT_OTRSP_NET_ENABLE    = (1u << 1);
constexpr uint16_t FEAT_TCI_ENABLE          = (1u << 2);
constexpr uint16_t FEAT_SERIAL_PROTO_ENABLE = (1u << 3);
constexpr uint16_t FEAT_ROTCTLD_ENABLE      = (1u << 4);
constexpr uint16_t FEAT_BCD_PRIORITY        = (1u << 5);
constexpr uint16_t FEAT_PWD_CHANGED         = (1u << 6);

constexpr uint16_t DEFAULT_OTRSP_PORT   = 12060;
constexpr uint16_t DEFAULT_ROTCTLD_PORT = 4533;
constexpr uint16_t DEFAULT_TCI_PORT     = 50001;

struct Data {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint16_t otrsp_port;
    uint16_t rotctld_port;
    uint16_t tci_port;
    uint16_t reserved;
    char web_user[24];
    char web_pass[32];
    uint32_t crc32;
};

inline uint32_t compute_crc32(const uint8_t *bytes, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; ++i) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
}

inline uint32_t data_crc32(const Data &d) {
    return compute_crc32(reinterpret_cast<const uint8_t *>(&d), offsetof(Data, crc32));
}

inline void init_defaults(Data &d, bool is_rotator) {
    memset(&d, 0, sizeof(d));
    d.magic = MAGIC;
    d.version = VERSION;
    d.flags = FEAT_WEB_ENABLE |
              (is_rotator ? (FEAT_SERIAL_PROTO_ENABLE | FEAT_ROTCTLD_ENABLE)
                          : (FEAT_OTRSP_NET_ENABLE | FEAT_BCD_PRIORITY));
    d.otrsp_port = DEFAULT_OTRSP_PORT;
    d.rotctld_port = DEFAULT_ROTCTLD_PORT;
    d.tci_port = DEFAULT_TCI_PORT;
    snprintf(d.web_user, sizeof(d.web_user), "%s", "admin");
    snprintf(d.web_pass, sizeof(d.web_pass), "%s", "0000");
    d.crc32 = data_crc32(d);
}

inline bool is_valid(const Data &d) {
    if (d.magic != MAGIC || d.version != VERSION) return false;
    if (d.web_user[sizeof(d.web_user) - 1] != '\0' || d.web_pass[sizeof(d.web_pass) - 1] != '\0') {
        return false;
    }
    if (d.web_user[0] == '\0' || d.web_pass[0] == '\0') return false;
    if (d.otrsp_port == 0 || d.rotctld_port == 0 || d.tci_port == 0) return false;
    return d.crc32 == data_crc32(d);
}

inline bool valid_password(const char *pwd) {
    if (!pwd) return false;
    const size_t len = strlen(pwd);
    if (len < 4 || len > 24) return false;
    for (size_t i = 0; i < len; ++i) {
        const unsigned char c = static_cast<unsigned char>(pwd[i]);
        if (c < 0x21 || c > 0x7E || c == ':') return false;
    }
    return true;
}

inline void reset_password(Data &d) {
    snprintf(d.web_user, sizeof(d.web_user), "%s", "admin");
    snprintf(d.web_pass, sizeof(d.web_pass), "%s", "0000");
    d.flags &= static_cast<uint16_t>(~FEAT_PWD_CHANGED);
    d.crc32 = data_crc32(d);
}

inline bool update_password(Data &d, const char *current_pwd, const char *new_pwd) {
    if (!current_pwd || !new_pwd) return false;
    if (strcmp(d.web_pass, current_pwd) != 0) return false;
    if (!valid_password(new_pwd)) return false;
    if (strcmp(new_pwd, "0000") == 0) return false;
    snprintf(d.web_pass, sizeof(d.web_pass), "%s", new_pwd);
    d.flags |= FEAT_PWD_CHANGED;
    d.crc32 = data_crc32(d);
    return true;
}

template <typename ReadByteFn>
inline void load(Data &d, bool is_rotator, ReadByteFn read_byte) {
    Data tmp;
    uint8_t *raw = reinterpret_cast<uint8_t *>(&tmp);
    for (size_t i = 0; i < sizeof(Data); ++i) {
        raw[i] = read_byte(EEPROM_OFFSET + i);
    }
    if (is_valid(tmp)) {
        d = tmp;
    } else {
        init_defaults(d, is_rotator);
    }
}

template <typename WriteByteFn>
inline void save(Data &d, WriteByteFn write_byte) {
    d.magic = MAGIC;
    d.version = VERSION;
    d.crc32 = data_crc32(d);
    const uint8_t *raw = reinterpret_cast<const uint8_t *>(&d);
    for (size_t i = 0; i < sizeof(Data); ++i) {
        write_byte(EEPROM_OFFSET + i, raw[i]);
    }
}

inline size_t format_response(const Data &d, const char *device_kind,
                              const char *serial_report, char *out, size_t cap) {
    if (!out || cap == 0) return 0;
    const int n = snprintf(
        out, cap,
        "RFPM_FEATURES_V1,OK,%s,flags=%04x,otrsp=%u,rotctld=%u,tci=%u,pwd_changed=%u,serials=%s",
        device_kind,
        (unsigned)d.flags,
        (unsigned)d.otrsp_port,
        (unsigned)d.rotctld_port,
        (unsigned)d.tci_port,
        (d.flags & FEAT_PWD_CHANGED) ? 1u : 0u,
        serial_report ? serial_report : "");
    if (n <= 0) {
        out[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

// Parse "RFPM_FEATURES_V1,SET,flags=<hex>,otrsp=<u16>,rotctld=<u16>,tci=<u16>"
// Preserves FEAT_PWD_CHANGED from existing Data.
inline bool apply_set_command(const char *msg, Data &d) {
    if (!msg || strncmp(msg, "RFPM_FEATURES_V1,SET,", 21) != 0) return false;
    unsigned flags_val = 0;
    unsigned otrsp_val = 0;
    unsigned rotctld_val = 0;
    unsigned tci_val = 0;
    if (sscanf(msg + 21, "flags=%x,otrsp=%u,rotctld=%u,tci=%u",
               &flags_val, &otrsp_val, &rotctld_val, &tci_val) != 4) {
        return false;
    }
    if (otrsp_val < 1024 || otrsp_val > 65535 ||
        rotctld_val < 1024 || rotctld_val > 65535 ||
        tci_val < 1024 || tci_val > 65535) {
        return false;
    }
    const uint16_t preserved_pwd = d.flags & FEAT_PWD_CHANGED;
    d.flags = static_cast<uint16_t>((flags_val & ~FEAT_PWD_CHANGED) | preserved_pwd);
    d.otrsp_port = static_cast<uint16_t>(otrsp_val);
    d.rotctld_port = static_cast<uint16_t>(rotctld_val);
    d.tci_port = static_cast<uint16_t>(tci_val);
    d.crc32 = data_crc32(d);
    return true;
}

}  // namespace RFPM_FeatureConfig
