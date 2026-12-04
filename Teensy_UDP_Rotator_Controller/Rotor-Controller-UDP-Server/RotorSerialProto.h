#pragma once

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Allocation-free dual-protocol serial parser for Teensy 4.1 Azimuth Rotator:
//   - Yaesu GS232A/B (Hamlib -m 601/-m 603, N1MM+, AC Log, SatPC32):
//       C, C2, Mxxx, Wxxx yyy, S, A, L, R, X1..X4, H, ?
//   - EasyComm II (Hamlib -m 202, SatPC32, SkyRoof, PyroRotator):
//       AZ, AZ EL, AZxxx.x [ELyyy.y], EL, ELyyy.y, SA, SE, ML, MR, VE
// Auto-detects per command line because 2-letter EasyComm tokens and 1-letter
// GS232 commands do not collide.
namespace RotorSerialProto {

struct Callbacks {
    float (*get_az)(void);
    bool (*goto_az)(float az_deg);
    bool (*manual_ccw)(void);
    bool (*manual_cw)(void);
    void (*stop_all)(void);
};

inline bool normalize_az(float raw_az, float &out_az) {
    if (!isfinite(raw_az) || raw_az < -360.0f || raw_az > 720.0f) {
        return false;
    }
    float az = fmodf(raw_az, 360.0f);
    if (az < 0.0f) az += 360.0f;
    if (az >= 360.0f) az = 0.0f;
    out_az = az;
    return true;
}

inline size_t write_str(char *buf, size_t cap, const char *text) {
    if (!buf || cap == 0) return 0;
    const int n = snprintf(buf, cap, "%s", text);
    if (n <= 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

inline const char *skip_ws(const char *p) {
    while (*p == ' ' || *p == '\t') ++p;
    return p;
}

inline bool starts_ci(const char *s, const char *prefix) {
    while (*prefix) {
        if (toupper((unsigned char)*s) != toupper((unsigned char)*prefix)) {
            return false;
        }
        ++s;
        ++prefix;
    }
    return true;
}

inline bool parse_float_exact(const char *s, size_t len, float &out) {
    if (len == 0 || len >= 32) return false;
    char tmp[32];
    memcpy(tmp, s, len);
    tmp[len] = '\0';
    char *end = nullptr;
    const float val = strtof(tmp, &end);
    if (end != tmp + len || !isfinite(val)) return false;
    out = val;
    return true;
}

inline bool is_easycomm_line(const char *p) {
    const char c0 = (char)toupper((unsigned char)p[0]);
    const char c1 = (char)toupper((unsigned char)p[1]);
    if (c0 == '\0' || c1 == '\0') return false;
    if ((c0 == 'A' && c1 == 'Z') || (c0 == 'E' && c1 == 'L') ||
        (c0 == 'S' && (c1 == 'A' || c1 == 'E')) ||
        (c0 == 'M' && (c1 == 'L' || c1 == 'R')) ||
        (c0 == 'V' && c1 == 'E')) {
        // Ensure AZ/EL/SA/SE/ML/MR/VE are standalone or followed by number/space
        const char c2 = p[2];
        if (c0 == 'A' && c1 == 'Z') {
            return c2 == '\0' || c2 == ' ' || c2 == '\t' || isdigit((unsigned char)c2) || c2 == '-' || c2 == '+' || c2 == '.';
        }
        if (c0 == 'E' && c1 == 'L') {
            return c2 == '\0' || c2 == ' ' || c2 == '\t' || isdigit((unsigned char)c2) || c2 == '-' || c2 == '+' || c2 == '.';
        }
        return c2 == '\0' || c2 == ' ' || c2 == '\t';
    }
    return false;
}

inline size_t handle_easycomm(const char *p, const Callbacks &cb, char *out_buf, size_t out_cap) {
    bool query_az = false;
    bool query_el = false;
    bool query_ve = false;
    bool has_target_az = false;
    float target_az = 0.0f;

    while (*p != '\0') {
        p = skip_ws(p);
        if (*p == '\0') break;
        const char *tok = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') ++p;
        const size_t len = (size_t)(p - tok);

        if (len == 2 && starts_ci(tok, "AZ")) {
            query_az = true;
        } else if (len > 2 && starts_ci(tok, "AZ")) {
            float raw_az = 0.0f;
            float norm_az = 0.0f;
            if (parse_float_exact(tok + 2, len - 2, raw_az) && normalize_az(raw_az, norm_az)) {
                has_target_az = true;
                target_az = norm_az;
            }
        } else if (len == 2 && starts_ci(tok, "EL")) {
            query_el = true;
        } else if (len > 2 && starts_ci(tok, "EL")) {
            // Azimuth-only controller: accept and ignore EL target.
        } else if (len == 2 && starts_ci(tok, "SA")) {
            if (cb.stop_all) cb.stop_all();
        } else if (len == 2 && starts_ci(tok, "SE")) {
            // Elevation stop: no-op on Az-only rotator.
        } else if (len == 2 && starts_ci(tok, "ML")) {
            if (cb.manual_ccw) (void)cb.manual_ccw();
        } else if (len == 2 && starts_ci(tok, "MR")) {
            if (cb.manual_cw) (void)cb.manual_cw();
        } else if (len == 2 && starts_ci(tok, "VE")) {
            query_ve = true;
        }
    }

    if (has_target_az && cb.goto_az) {
        (void)cb.goto_az(target_az);
    }

    if (query_ve) {
        return write_str(out_buf, out_cap, "VE K7MDL-Teensy41-3.2\n");
    }
    if (query_az && query_el) {
        const float az = cb.get_az ? cb.get_az() : 0.0f;
        const int n = snprintf(out_buf, out_cap, "AZ%.1f EL0.0\n", (double)az);
        return (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
    }
    if (query_az) {
        const float az = cb.get_az ? cb.get_az() : 0.0f;
        const int n = snprintf(out_buf, out_cap, "AZ%.1f\n", (double)az);
        return (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
    }
    if (query_el) {
        return write_str(out_buf, out_cap, "EL0.0\n");
    }
    return 0;
}

inline int format_gs232_deg(float az) {
    int deg = (int)lroundf(az);
    deg %= 360;
    if (deg < 0) deg += 360;
    return deg;
}

inline size_t handle_gs232(const char *p, const Callbacks &cb, char *out_buf, size_t out_cap) {
    const char c0 = (char)toupper((unsigned char)p[0]);
    const char c1 = (char)toupper((unsigned char)p[1]);

    // C2: Azimuth + Elevation query -> +0xxx+0000\r\n
    if (c0 == 'C' && c1 == '2' && (p[2] == '\0' || p[2] == ' ' || p[2] == '\t')) {
        const int deg = format_gs232_deg(cb.get_az ? cb.get_az() : 0.0f);
        const int n = snprintf(out_buf, out_cap, "+0%03d+0000\r\n", deg);
        return (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
    }

    // C: Azimuth query -> +0xxx\r\n
    if (c0 == 'C' && (c1 == '\0' || c1 == ' ' || c1 == '\t')) {
        const int deg = format_gs232_deg(cb.get_az ? cb.get_az() : 0.0f);
        const int n = snprintf(out_buf, out_cap, "+0%03d\r\n", deg);
        return (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
    }

    // S or A: Stop rotation
    if ((c0 == 'S' || c0 == 'A') && (c1 == '\0' || c1 == ' ' || c1 == '\t')) {
        if (cb.stop_all) cb.stop_all();
        return write_str(out_buf, out_cap, "\r\n");
    }

    // L: Manual CCW (Left)
    if (c0 == 'L' && (c1 == '\0' || c1 == ' ' || c1 == '\t')) {
        const bool ok = cb.manual_ccw ? cb.manual_ccw() : false;
        return write_str(out_buf, out_cap, ok ? "\r\n" : "?>\r\n");
    }

    // R: Manual CW (Right)
    if (c0 == 'R' && (c1 == '\0' || c1 == ' ' || c1 == '\t')) {
        const bool ok = cb.manual_cw ? cb.manual_cw() : false;
        return write_str(out_buf, out_cap, ok ? "\r\n" : "?>\r\n");
    }

    // Mxxx or Wxxx [yyy]: Move to azimuth
    if (c0 == 'M' || c0 == 'W') {
        const char *arg = skip_ws(p + 1);
        if (*arg == '\0') {
            return write_str(out_buf, out_cap, "?>\r\n");
        }
        char *end = nullptr;
        const float raw_az = strtof(arg, &end);
        float norm_az = 0.0f;
        if (end == arg || !normalize_az(raw_az, norm_az)) {
            return write_str(out_buf, out_cap, "?>\r\n");
        }
        const bool ok = cb.goto_az ? cb.goto_az(norm_az) : false;
        return write_str(out_buf, out_cap, ok ? "\r\n" : "?>\r\n");
    }

    // X1..X4: Speed select (acknowledged; Teensy uses automatic RotorSpeedControl)
    if (c0 == 'X' && c1 >= '1' && c1 <= '4' && (p[2] == '\0' || p[2] == ' ' || p[2] == '\t')) {
        return write_str(out_buf, out_cap, "\r\n");
    }

    // H / ?: Help / identity
    if ((c0 == 'H' || c0 == '?') && (c1 == '\0' || c1 == ' ' || c1 == '\t')) {
        return write_str(out_buf, out_cap, "K7MDL GS232B/EasyComm Rotator\r\n");
    }

    return write_str(out_buf, out_cap, "?>\r\n");
}

inline size_t handle_line(const char *line, const Callbacks &cb, char *out_buf, size_t out_cap) {
    if (!line || !out_buf || out_cap == 0) return 0;
    out_buf[0] = '\0';
    const char *p = skip_ws(line);
    if (*p == '\0') return 0;
    if (is_easycomm_line(p)) {
        return handle_easycomm(p, cb, out_buf, out_cap);
    }
    return handle_gs232(p, cb, out_buf, out_cap);
}

}  // namespace RotorSerialProto
