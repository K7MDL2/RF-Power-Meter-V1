#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Lightweight, allocation-free HTTP/1.0 route parser and response builder
// for the Teensy 4.1 Rotator Controller web monitor/control interface (port 80).
namespace RotorWebServer {

struct Callbacks {
    size_t (*format_status_json)(char *buf, size_t cap);
    bool (*goto_az)(float az_deg);
    bool (*jog_az)(float delta_deg);
    bool (*goto_preset)(uint8_t preset_num);
    void (*stop_all)(void);
};

struct Response {
    int status_code;
    const char *status_text;
    const char *content_type;
    bool use_index_html;  // true -> stream ROTOR_INDEX_HTML from Flash
    size_t body_len;      // length of out_body when use_index_html == false
};

inline bool query_param_float(const char *query, const char *key, float &out) {
    if (!query || !key) {
        return false;
    }
    const size_t key_len = strlen(key);
    const char *p = query;
    while (*p != '\0') {
        const char *amp = strchr(p, '&');
        const size_t seg_len = amp ? (size_t)(amp - p) : strlen(p);
        if (seg_len > key_len + 1 && strncmp(p, key, key_len) == 0 && p[key_len] == '=') {
            const char *val_str = p + key_len + 1;
            char *end = nullptr;
            const float val = strtof(val_str, &end);
            if (end == val_str || (size_t)(end - p) != seg_len || !isfinite(val)) {
                return false;
            }
            out = val;
            return true;
        }
        if (!amp) {
            break;
        }
        p = amp + 1;
    }
    return false;
}

inline bool query_param_u8(const char *query, const char *key, uint8_t &out) {
    float f = 0.0f;
    if (!query_param_float(query, key, f) || f < 0.0f || f > 255.0f) {
        return false;
    }
    const float rounded = roundf(f);
    if (fabsf(f - rounded) > 0.001f) {
        return false;
    }
    out = (uint8_t)rounded;
    return true;
}

inline size_t write_text(char *buf, size_t cap, const char *text) {
    if (!buf || cap == 0) {
        return 0;
    }
    const int n = snprintf(buf, cap, "%s", text);
    if (n <= 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

inline Response handle_request_line(const char *req_line, const Callbacks &cb,
                                    char *out_body, size_t out_cap) {
    Response res = {400, "Bad Request", "text/plain", false, 0};
    if (!req_line || !out_body || out_cap == 0) {
        return res;
    }
    out_body[0] = '\0';

    // Expect "GET <target> HTTP/1.x"
    if (strncmp(req_line, "GET ", 4) != 0) {
        res.status_code = 405;
        res.status_text = "Method Not Allowed";
        res.body_len = write_text(out_body, out_cap, "GET only");
        return res;
    }

    const char *target = req_line + 4;
    const char *sp = strchr(target, ' ');
    const size_t target_len = sp ? (size_t)(sp - target) : strlen(target);
    if (target_len == 0 || target_len >= 120) {
        res.body_len = write_text(out_body, out_cap, "Bad target");
        return res;
    }

    char path_buf[128];
    memcpy(path_buf, target, target_len);
    path_buf[target_len] = '\0';

    char *query = strchr(path_buf, '?');
    if (query) {
        *query = '\0';
        ++query;
    }

    if (strcmp(path_buf, "/") == 0 || strcmp(path_buf, "/index.html") == 0) {
        res.status_code = 200;
        res.status_text = "OK";
        res.content_type = "text/html; charset=utf-8";
        res.use_index_html = true;
        return res;
    }

    if (strcmp(path_buf, "/api/status") == 0) {
        res.status_code = 200;
        res.status_text = "OK";
        res.content_type = "application/json";
        res.body_len = cb.format_status_json ? cb.format_status_json(out_body, out_cap)
                                             : write_text(out_body, out_cap, "{}");
        return res;
    }

    if (strcmp(path_buf, "/api/stop") == 0) {
        if (cb.stop_all) {
            cb.stop_all();
        }
        res.status_code = 200;
        res.status_text = "OK";
        res.body_len = write_text(out_body, out_cap, "OK");
        return res;
    }

    if (strcmp(path_buf, "/api/goto") == 0) {
        float az = 0.0f;
        if (!query_param_float(query, "az", az) || az < -360.0f || az > 720.0f) {
            res.body_len = write_text(out_body, out_cap, "Invalid az");
            return res;
        }
        float norm = fmodf(az, 360.0f);
        if (norm < 0.0f) norm += 360.0f;
        if (norm >= 360.0f) norm = 0.0f;
        if (!cb.goto_az || !cb.goto_az(norm)) {
            res.status_code = 409;
            res.status_text = "Conflict";
            res.body_len = write_text(out_body, out_cap, "Busy or blocked");
            return res;
        }
        res.status_code = 200;
        res.status_text = "OK";
        res.body_len = write_text(out_body, out_cap, "OK");
        return res;
    }

    if (strcmp(path_buf, "/api/jog") == 0) {
        float delta = 0.0f;
        if (!query_param_float(query, "delta", delta) || delta < -180.0f || delta > 180.0f) {
            res.body_len = write_text(out_body, out_cap, "Invalid delta");
            return res;
        }
        if (!cb.jog_az || !cb.jog_az(delta)) {
            res.status_code = 409;
            res.status_text = "Conflict";
            res.body_len = write_text(out_body, out_cap, "Busy or blocked");
            return res;
        }
        res.status_code = 200;
        res.status_text = "OK";
        res.body_len = write_text(out_body, out_cap, "OK");
        return res;
    }

    if (strcmp(path_buf, "/api/preset") == 0) {
        uint8_t n = 0;
        if (!query_param_u8(query, "n", n) || n > 9) {
            res.body_len = write_text(out_body, out_cap, "Invalid preset");
            return res;
        }
        if (!cb.goto_preset || !cb.goto_preset(n)) {
            res.status_code = 409;
            res.status_text = "Conflict";
            res.body_len = write_text(out_body, out_cap, "Busy or blocked");
            return res;
        }
        res.status_code = 200;
        res.status_text = "OK";
        res.body_len = write_text(out_body, out_cap, "OK");
        return res;
    }

    res.status_code = 404;
    res.status_text = "Not Found";
    res.body_len = write_text(out_body, out_cap, "Not Found");
    return res;
}

}  // namespace RotorWebServer
