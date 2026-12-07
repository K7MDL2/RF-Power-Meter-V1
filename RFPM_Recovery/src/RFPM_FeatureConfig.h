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
constexpr uint16_t VERSION_V1 = 1;
constexpr uint16_t VERSION = 2;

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

constexpr size_t SALT_LEN = 16;
constexpr size_t HASH_LEN = 32;
constexpr int HASH_ROUNDS = 1000;

// Legacy v1 layout preserved only for one-way migration of flags/ports.
struct DataV1 {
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

struct Data {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint16_t otrsp_port;
    uint16_t rotctld_port;
    uint16_t tci_port;
    uint16_t reserved;
    char web_user[24];
    uint8_t web_salt[SALT_LEN];
    uint8_t web_hash[HASH_LEN];
    uint32_t crc32;
};

namespace detail {

inline uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32u - n));
}

struct Sha256 {
    uint32_t h[8];
    uint8_t buf[64];
    size_t buf_len;
    uint64_t total_bytes;

    void init() {
        h[0] = 0x6a09e667UL; h[1] = 0xbb67ae85UL; h[2] = 0x3c6ef372UL; h[3] = 0xa54ff53aUL;
        h[4] = 0x510e527fUL; h[5] = 0x9b05688cUL; h[6] = 0x1f83d9abUL; h[7] = 0x5be0cd19UL;
        buf_len = 0;
        total_bytes = 0;
    }

    void compress(const uint8_t block[64]) {
        static const uint32_t k[64] = {
            0x428a2f98UL,0x71374491UL,0xb5c0fbcfUL,0xe9b5dba5UL,0x3956c25bUL,0x59f111f1UL,0x923f82a4UL,0xab1c5ed5UL,
            0xd807aa98UL,0x12835b01UL,0x243185beUL,0x550c7dc3UL,0x72be5d74UL,0x80deb1feUL,0x9bdc06a7UL,0xc19bf174UL,
            0xe49b69c1UL,0xefbe4786UL,0x0fc19dc6UL,0x240ca1ccUL,0x2de92c6fUL,0x4a7484aaUL,0x5cb0a9dcUL,0x76f988daUL,
            0x983e5152UL,0xa831c66dUL,0xb00327c8UL,0xbf597fc7UL,0xc6e00bf3UL,0xd5a79147UL,0x06ca6351UL,0x14292967UL,
            0x27b70a85UL,0x2e1b2138UL,0x4d2c6dfcUL,0x53380d13UL,0x650a7354UL,0x766a0abbUL,0x81c2c92eUL,0x92722c85UL,
            0xa2bfe8a1UL,0xa81a664bUL,0xc24b8b70UL,0xc76c51a3UL,0xd192e819UL,0xd6990624UL,0xf40e3585UL,0x106aa070UL,
            0x19a4c116UL,0x1e376c08UL,0x2748774cUL,0x34b0bcb5UL,0x391c0cb3UL,0x4ed8aa4aUL,0x5b9cca4fUL,0x682e6ff3UL,
            0x748f82eeUL,0x78a5636fUL,0x84c87814UL,0x8cc70208UL,0x90befffaUL,0xa4506cebUL,0xbef9a3f7UL,0xc67178f2UL
        };
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[4 * i]) << 24) |
                   (static_cast<uint32_t>(block[4 * i + 1]) << 16) |
                   (static_cast<uint32_t>(block[4 * i + 2]) << 8) |
                   static_cast<uint32_t>(block[4 * i + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t t1 = hh + S1 + ch + k[i] + w[i];
            const uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }

    void update(const uint8_t *data, size_t len) {
        total_bytes += len;
        size_t i = 0;
        while (i < len) {
            buf[buf_len++] = data[i++];
            if (buf_len == 64) {
                compress(buf);
                buf_len = 0;
            }
        }
    }

    void finish(uint8_t out[32]) {
        const uint64_t bits = total_bytes * 8ULL;
        const uint8_t pad80 = 0x80;
        update(&pad80, 1);
        const uint8_t zero = 0;
        while (buf_len != 56) {
            update(&zero, 1);
        }
        uint8_t len_be[8];
        for (int i = 0; i < 8; ++i) {
            len_be[i] = static_cast<uint8_t>((bits >> (56 - 8 * i)) & 0xFFu);
        }
        update(len_be, 8);
        for (int i = 0; i < 8; ++i) {
            out[4 * i]     = static_cast<uint8_t>((h[i] >> 24) & 0xFFu);
            out[4 * i + 1] = static_cast<uint8_t>((h[i] >> 16) & 0xFFu);
            out[4 * i + 2] = static_cast<uint8_t>((h[i] >> 8) & 0xFFu);
            out[4 * i + 3] = static_cast<uint8_t>(h[i] & 0xFFu);
        }
    }
};

inline int b64_val(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

inline bool base64_decode(const char *in, size_t in_len, uint8_t *out, size_t out_cap, size_t &out_len) {
    out_len = 0;
    if (!in || !out || out_cap == 0 || (in_len % 4) != 0) return false;
    for (size_t i = 0; i < in_len; i += 4) {
        const int v0 = b64_val(in[i]);
        const int v1 = b64_val(in[i + 1]);
        const bool pad2 = (in[i + 2] == '=');
        const bool pad3 = (in[i + 3] == '=');
        const int v2 = pad2 ? 0 : b64_val(in[i + 2]);
        const int v3 = pad3 ? 0 : b64_val(in[i + 3]);
        if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0 || (pad2 && !pad3)) return false;
        const uint32_t triple = (static_cast<uint32_t>(v0) << 18) |
                                (static_cast<uint32_t>(v1) << 12) |
                                (static_cast<uint32_t>(v2) << 6) |
                                static_cast<uint32_t>(v3);
        if (out_len >= out_cap) return false;
        out[out_len++] = static_cast<uint8_t>((triple >> 16) & 0xFFu);
        if (!pad2) {
            if (out_len >= out_cap) return false;
            out[out_len++] = static_cast<uint8_t>((triple >> 8) & 0xFFu);
        }
        if (!pad3) {
            if (out_len >= out_cap) return false;
            out[out_len++] = static_cast<uint8_t>(triple & 0xFFu);
        }
    }
    return true;
}

}  // namespace detail

inline void compute_password_hash(const uint8_t salt[SALT_LEN], const char *pwd,
                                  uint8_t out_hash[HASH_LEN]) {
    uint8_t digest[HASH_LEN] = {};
    detail::Sha256 sha;
    sha.init();
    sha.update(salt, SALT_LEN);
    sha.update(reinterpret_cast<const uint8_t *>(pwd), strlen(pwd));
    sha.finish(digest);
    for (int r = 1; r < HASH_ROUNDS; ++r) {
        sha.init();
        sha.update(digest, HASH_LEN);
        sha.update(salt, SALT_LEN);
        sha.finish(digest);
    }
    memcpy(out_hash, digest, HASH_LEN);
    memset(digest, 0, sizeof(digest));
}

inline bool constant_time_eq(const uint8_t *a, const uint8_t *b, size_t len) {
    uint8_t diff = 0;
    for (size_t i = 0; i < len; ++i) diff |= static_cast<uint8_t>(a[i] ^ b[i]);
    return diff == 0;
}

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
    // Web auth starts unconfigured (fail-closed / locked until set via Desktop App or USB serial).
    d.crc32 = data_crc32(d);
}

inline bool is_auth_configured(const Data &d) {
    return ((d.flags & FEAT_PWD_CHANGED) != 0) && d.web_user[0] != '\0';
}

inline bool is_valid(const Data &d) {
    if (d.magic != MAGIC || d.version != VERSION) return false;
    if (d.web_user[sizeof(d.web_user) - 1] != '\0') return false;
    if (d.otrsp_port == 0 || d.rotctld_port == 0 || d.tci_port == 0) return false;
    return d.crc32 == data_crc32(d);
}

inline bool valid_username(const char *user) {
    if (!user) return false;
    const size_t len = strlen(user);
    if (len < 1 || len >= sizeof(Data::web_user)) return false;
    for (size_t i = 0; i < len; ++i) {
        const unsigned char c = static_cast<unsigned char>(user[i]);
        if (c < 0x21 || c > 0x7E || c == ':' || c == ',') return false;
    }
    return true;
}

inline bool valid_password(const char *pwd) {
    if (!pwd) return false;
    const size_t len = strlen(pwd);
    if (len < 6 || len > 32) return false;
    for (size_t i = 0; i < len; ++i) {
        const unsigned char c = static_cast<unsigned char>(pwd[i]);
        if (c < 0x21 || c > 0x7E || c == ',') return false;
    }
    return true;
}

inline void clear_credentials(Data &d) {
    memset(d.web_user, 0, sizeof(d.web_user));
    memset(d.web_salt, 0, sizeof(d.web_salt));
    memset(d.web_hash, 0, sizeof(d.web_hash));
    d.flags &= static_cast<uint16_t>(~FEAT_PWD_CHANGED);
    d.crc32 = data_crc32(d);
}

// Alias for callers that lock/reset web auth.
inline void reset_password(Data &d) {
    clear_credentials(d);
}

inline bool set_credentials(Data &d, const char *user, const char *pwd,
                            const uint8_t salt[SALT_LEN]) {
    if (!valid_username(user) || !valid_password(pwd) || !salt) return false;
    memset(d.web_user, 0, sizeof(d.web_user));
    snprintf(d.web_user, sizeof(d.web_user), "%s", user);
    memcpy(d.web_salt, salt, SALT_LEN);
    compute_password_hash(d.web_salt, pwd, d.web_hash);
    d.flags |= FEAT_PWD_CHANGED;
    d.crc32 = data_crc32(d);
    return true;
}

inline bool verify_basic_auth(const Data &d, const char *auth_header) {
    if (!is_auth_configured(d) || !auth_header) return false;
    while (*auth_header == ' ' || *auth_header == '\t') ++auth_header;
    if (strncmp(auth_header, "Basic ", 6) != 0 && strncmp(auth_header, "basic ", 6) != 0) {
        return false;
    }
    const char *provided = auth_header + 6;
    while (*provided == ' ' || *provided == '\t') ++provided;
    size_t prov_len = strlen(provided);
    while (prov_len > 0 && (provided[prov_len - 1] == ' ' || provided[prov_len - 1] == '\t')) {
        --prov_len;
    }
    uint8_t decoded[96] = {};
    size_t dec_len = 0;
    if (!detail::base64_decode(provided, prov_len, decoded, sizeof(decoded) - 1, dec_len)) {
        return false;
    }
    decoded[dec_len] = '\0';
    char *colon = strchr(reinterpret_cast<char *>(decoded), ':');
    if (!colon) {
        memset(decoded, 0, sizeof(decoded));
        return false;
    }
    *colon = '\0';
    const char *in_user = reinterpret_cast<const char *>(decoded);
    const char *in_pass = colon + 1;
    uint8_t candidate[HASH_LEN] = {};
    compute_password_hash(d.web_salt, in_pass, candidate);
    const bool ok = (strcmp(in_user, d.web_user) == 0) &&
                    constant_time_eq(candidate, d.web_hash, HASH_LEN);
    memset(candidate, 0, sizeof(candidate));
    memset(decoded, 0, sizeof(decoded));
    return ok;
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
        return;
    }
    // Check for legacy v1 record and migrate non-auth feature flags/ports cleanly.
    DataV1 v1;
    uint8_t *raw1 = reinterpret_cast<uint8_t *>(&v1);
    for (size_t i = 0; i < sizeof(DataV1); ++i) {
        raw1[i] = read_byte(EEPROM_OFFSET + i);
    }
    init_defaults(d, is_rotator);
    if (v1.magic == MAGIC && v1.version == VERSION_V1 &&
        v1.otrsp_port != 0 && v1.rotctld_port != 0 && v1.tci_port != 0 &&
        v1.crc32 == compute_crc32(raw1, offsetof(DataV1, crc32))) {
        d.flags = static_cast<uint16_t>(v1.flags & ~FEAT_PWD_CHANGED);
        d.otrsp_port = v1.otrsp_port;
        d.rotctld_port = v1.rotctld_port;
        d.tci_port = v1.tci_port;
        d.crc32 = data_crc32(d);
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
        "RFPM_FEATURES_V1,OK,%s,flags=%04x,otrsp=%u,rotctld=%u,tci=%u,pwd_changed=%u,web_user=%s,serials=%s",
        device_kind,
        (unsigned)d.flags,
        (unsigned)d.otrsp_port,
        (unsigned)d.rotctld_port,
        (unsigned)d.tci_port,
        is_auth_configured(d) ? 1u : 0u,
        is_auth_configured(d) ? d.web_user : "",
        serial_report ? serial_report : "");
    if (n <= 0) {
        out[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

// Parse "RFPM_FEATURES_V1,SET_AUTH,user=<user>,pass=<pass>"
inline bool apply_set_auth_command(const char *msg, Data &d, const uint8_t salt[SALT_LEN]) {
    if (!msg || strncmp(msg, "RFPM_FEATURES_V1,SET_AUTH,", 26) != 0) return false;
    const char *p = msg + 26;
    if (strncmp(p, "user=", 5) != 0) return false;
    p += 5;
    const char *pass_marker = strstr(p, ",pass=");
    if (!pass_marker) return false;
    const size_t ulen = static_cast<size_t>(pass_marker - p);
    if (ulen == 0 || ulen >= sizeof(Data::web_user)) return false;
    char user[sizeof(Data::web_user)] = {};
    memcpy(user, p, ulen);
    user[ulen] = '\0';
    const char *pass = pass_marker + 6;
    return set_credentials(d, user, pass, salt);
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
