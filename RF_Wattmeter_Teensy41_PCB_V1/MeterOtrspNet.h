#pragma once

#include <ctype.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Allocation-free N1MM+ compatible OTRSP command parser (serial or network).
// Supports:
//   AUX1<n> / AUX2<n>   (1-3 ASCII decimal digits, 0..255)
//   BAND1<f> / BAND2<f> (band frequency string, acknowledged)
//   ?NAME               -> "NAMEK7MDL-RFPM\r"
//   ?AUX1 / ?AUX2       -> "AUX1<n>\r" / "AUX2<n>\r"
//   ?RX1 / ?TX1         -> "RX1\r" / "TX1\r"
//   RX1 / TX1 / RX2 / TX2 -> acknowledged (no-op for single-radio decoder)
namespace MeterOtrspNet {

struct Callbacks {
    bool (*on_aux)(uint8_t channel, uint8_t value);
    uint8_t (*get_aux)(uint8_t channel);
};

inline size_t write_str(char *buf, size_t cap, const char *text) {
    if (!buf || cap == 0) return 0;
    const int n = snprintf(buf, cap, "%s", text);
    if (n <= 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

inline bool parse_u8_dec(const char *s, uint8_t &out) {
    if (!s || !isdigit((unsigned char)*s)) return false;
    char *end = nullptr;
    const long v = strtol(s, &end, 10);
    if (end == s || *end != '\0' || v < 0 || v > 255) return false;
    out = static_cast<uint8_t>(v);
    return true;
}

inline size_t handle_command(const char *line, const Callbacks &cb, char *out_buf, size_t out_cap) {
    if (!line || !out_buf || out_cap == 0) return 0;
    out_buf[0] = '\0';

    while (*line == ' ' || *line == '\t') ++line;
    if (*line == '\0') return 0;

    char upper[48];
    size_t len = 0;
    while (line[len] != '\0' && line[len] != '\r' && line[len] != '\n' && len + 1 < sizeof(upper)) {
        upper[len] = static_cast<char>(toupper(static_cast<unsigned char>(line[len])));
        ++len;
    }
    while (len > 0 && (upper[len - 1] == ' ' || upper[len - 1] == '\t')) --len;
    upper[len] = '\0';
    if (len == 0) return 0;

    if (strcmp(upper, "?NAME") == 0) {
        return write_str(out_buf, out_cap, "NAMEK7MDL-RFPM\r");
    }
    if (strcmp(upper, "?AUX1") == 0) {
        const uint8_t v = cb.get_aux ? cb.get_aux(1) : 0;
        const int n = snprintf(out_buf, out_cap, "AUX1%u\r", (unsigned)v);
        return (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
    }
    if (strcmp(upper, "?AUX2") == 0) {
        const uint8_t v = cb.get_aux ? cb.get_aux(2) : 0;
        const int n = snprintf(out_buf, out_cap, "AUX2%u\r", (unsigned)v);
        return (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
    }
    if (strcmp(upper, "?RX1") == 0 || strcmp(upper, "?RX") == 0) {
        return write_str(out_buf, out_cap, "RX1\r");
    }
    if (strcmp(upper, "?TX1") == 0 || strcmp(upper, "?TX") == 0) {
        return write_str(out_buf, out_cap, "TX1\r");
    }

    if (strncmp(upper, "AUX1", 4) == 0) {
        uint8_t val = 0;
        if (parse_u8_dec(upper + 4, val) && cb.on_aux) {
            (void)cb.on_aux(1, val);
        }
        return 0;
    }
    if (strncmp(upper, "AUX2", 4) == 0) {
        uint8_t val = 0;
        if (parse_u8_dec(upper + 4, val) && cb.on_aux) {
            (void)cb.on_aux(2, val);
        }
        return 0;
    }
    return 0;
}

}  // namespace MeterOtrspNet
