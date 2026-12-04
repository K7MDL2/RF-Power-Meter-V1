#pragma once

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Lightweight, allocation-free Hamlib rotctld (TCP port 4533) command parser
// and formatter for the Teensy 4.1 Azimuth Rotator Controller.
//
// Supported commands (short and \long forms):
//   p / get_pos / \get_pos         -> "<az>\n0.00\n"
//   P <az> [el] / set_pos          -> "RPRT 0\n" or "RPRT -1\n"
//   S / stop / \stop               -> "RPRT 0\n"
//   K / park / \park / R / reset   -> "RPRT 0\n" or "RPRT -1\n"
//   _ / get_info / \get_info       -> "K7MDL Teensy 4.1 Rotator\n"
//   dump_state / \dump_state       -> protocol v0 Az-only capability block
//   q / Q / quit / \quit           -> closes client connection
namespace RotorRotctld {

struct Callbacks {
    float (*get_az)(void);
    bool (*set_az)(float az_deg);
    void (*stop_all)(void);
    bool (*park)(void);
};

struct Result {
    size_t response_len;
    bool close_connection;
};

inline bool normalize_az(float raw_az, float &out_az) {
    if (!isfinite(raw_az) || raw_az < -360.0f || raw_az > 720.0f) {
        return false;
    }
    float az = fmodf(raw_az, 360.0f);
    if (az < 0.0f) {
        az += 360.0f;
    }
    if (az >= 360.0f) {
        az = 0.0f;
    }
    out_az = az;
    return true;
}

inline const char *skip_ws(const char *p) {
    while (*p == ' ' || *p == '\t') {
        ++p;
    }
    return p;
}

inline bool token_eq(const char *tok, size_t tok_len, const char *lit) {
    return strlen(lit) == tok_len && strncmp(tok, lit, tok_len) == 0;
}

inline bool parse_float_arg(const char *&p, float &out) {
    p = skip_ws(p);
    if (*p == '\0') {
        return false;
    }
    char *end = nullptr;
    const float val = strtof(p, &end);
    if (end == p || (*end != '\0' && *end != ' ' && *end != '\t')) {
        return false;
    }
    if (!isfinite(val)) {
        return false;
    }
    p = end;
    out = val;
    return true;
}

inline size_t write_str(char *buf, size_t cap, const char *text) {
    if (cap == 0) {
        return 0;
    }
    const int n = snprintf(buf, cap, "%s", text);
    if (n <= 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

inline Result handle_line(const char *line, const Callbacks &cb, char *out_buf, size_t out_cap) {
    Result res = {0, false};
    if (!line || !out_buf || out_cap == 0) {
        return res;
    }
    out_buf[0] = '\0';

    const char *p = skip_ws(line);
    if (*p == '\0') {
        return res;
    }

    // Extract first token (optional leading '\' for Hamlib long commands)
    const char *tok_start = p;
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        ++p;
    }
    const size_t tok_len = (size_t)(p - tok_start);
    const char *cmd = tok_start;
    size_t cmd_len = tok_len;
    if (cmd_len > 1 && cmd[0] == '\\') {
        ++cmd;
        --cmd_len;
    }

    // Quit
    if (token_eq(cmd, cmd_len, "q") || token_eq(cmd, cmd_len, "Q") || token_eq(cmd, cmd_len, "quit")) {
        res.close_connection = true;
        return res;
    }

    // Get position: p / get_pos
    if (token_eq(cmd, cmd_len, "p") || token_eq(cmd, cmd_len, "get_pos")) {
        const float az = cb.get_az ? cb.get_az() : 0.0f;
        const int n = snprintf(out_buf, out_cap, "%.2f\n0.00\n", (double)az);
        res.response_len = (n > 0) ? ((size_t)n >= out_cap ? out_cap - 1 : (size_t)n) : 0;
        return res;
    }

    // Set position: P <az> [el] / set_pos <az> [el]
    if (token_eq(cmd, cmd_len, "P") || token_eq(cmd, cmd_len, "set_pos")) {
        float raw_az = 0.0f;
        float raw_el = 0.0f;
        if (!parse_float_arg(p, raw_az)) {
            res.response_len = write_str(out_buf, out_cap, "RPRT -1\n");
            return res;
        }
        // Elevation argument is optional (accepted and ignored on Az-only rotator),
        // but if extra text is present it must parse as a valid finite float.
        p = skip_ws(p);
        if (*p != '\0') {
            if (!parse_float_arg(p, raw_el)) {
                res.response_len = write_str(out_buf, out_cap, "RPRT -1\n");
                return res;
            }
            p = skip_ws(p);
            if (*p != '\0') {
                res.response_len = write_str(out_buf, out_cap, "RPRT -1\n");
                return res;
            }
        }
        (void)raw_el;
        float norm_az = 0.0f;
        if (!normalize_az(raw_az, norm_az) || !cb.set_az || !cb.set_az(norm_az)) {
            res.response_len = write_str(out_buf, out_cap, "RPRT -1\n");
            return res;
        }
        res.response_len = write_str(out_buf, out_cap, "RPRT 0\n");
        return res;
    }

    // Stop: S / stop
    if (token_eq(cmd, cmd_len, "S") || token_eq(cmd, cmd_len, "stop")) {
        if (cb.stop_all) {
            cb.stop_all();
        }
        res.response_len = write_str(out_buf, out_cap, "RPRT 0\n");
        return res;
    }

    // Park / Reset: K / park / R / reset
    if (token_eq(cmd, cmd_len, "K") || token_eq(cmd, cmd_len, "park") ||
        token_eq(cmd, cmd_len, "R") || token_eq(cmd, cmd_len, "reset")) {
        const bool ok = cb.park ? cb.park() : false;
        res.response_len = write_str(out_buf, out_cap, ok ? "RPRT 0\n" : "RPRT -1\n");
        return res;
    }

    // Get info: _ / get_info
    if (token_eq(cmd, cmd_len, "_") || token_eq(cmd, cmd_len, "get_info")) {
        res.response_len = write_str(out_buf, out_cap, "K7MDL Teensy 4.1 Rotator\n");
        return res;
    }

    // Dump state: dump_state / \dump_state (Hamlib rotctld protocol v0)
    if (token_eq(cmd, cmd_len, "dump_state")) {
        res.response_len = write_str(
            out_buf, out_cap,
            "0\n"        // protocol version
            "2\n"        // model: NET rotctl
            "0.0\n"      // min_az
            "360.0\n"    // max_az
            "0.0\n"      // min_el
            "0.0\n");    // max_el
        return res;
    }

    // Unsupported command (Hamlib RIG_ENIMPL = -4)
    res.response_len = write_str(out_buf, out_cap, "RPRT -4\n");
    return res;
}

}  // namespace RotorRotctld
