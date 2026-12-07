#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef RFPM_WEB_AUTH_USER
#define RFPM_WEB_AUTH_USER "admin"
#endif
#ifndef RFPM_WEB_AUTH_PASS
#define RFPM_WEB_AUTH_PASS "0000"
#endif

// Lightweight, allocation-free HTTP/1.0 route parser and response builder
// for the Teensy 4.1 Rotator Controller web monitor/control interface (port 80).
namespace RotorWebServer {

inline size_t base64_encode(const uint8_t *in, size_t in_len, char *out, size_t out_cap) {
    static const char kTbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < in_len; i += 3) {
        if (o + 4 >= out_cap) break;
        const uint32_t a = in[i];
        const uint32_t b = (i + 1 < in_len) ? in[i + 1] : 0;
        const uint32_t c = (i + 2 < in_len) ? in[i + 2] : 0;
        const uint32_t triple = (a << 16) | (b << 8) | c;
        out[o++] = kTbl[(triple >> 18) & 0x3F];
        out[o++] = kTbl[(triple >> 12) & 0x3F];
        out[o++] = (i + 1 < in_len) ? kTbl[(triple >> 6) & 0x3F] : '=';
        out[o++] = (i + 2 < in_len) ? kTbl[triple & 0x3F] : '=';
    }
    if (out_cap > 0) out[o] = '\0';
    return o;
}

inline bool check_basic_auth(const char *auth_header, const char *user, const char *pass) {
    if (!auth_header || !user || !pass) return false;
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

    char raw[96];
    const int raw_len = snprintf(raw, sizeof(raw), "%s:%s", user, pass);
    if (raw_len <= 0 || (size_t)raw_len >= sizeof(raw)) return false;
    char expected[140];
    const size_t exp_len = base64_encode((const uint8_t *)raw, (size_t)raw_len, expected, sizeof(expected));
    if (prov_len != exp_len) return false;
    uint8_t diff = 0;
    for (size_t i = 0; i < exp_len; ++i) {
        diff |= (uint8_t)(provided[i] ^ expected[i]);
    }
    return diff == 0;
}

struct Callbacks {
    size_t (*format_status_json)(char *buf, size_t cap);
    bool (*goto_az)(float az_deg);
    bool (*jog_az)(float delta_deg);
    bool (*goto_preset)(uint8_t preset_num);
    void (*stop_all)(void);
    bool (*change_password)(const char *cur_pwd, const char *new_pwd);
    bool (*is_auth_configured)() = nullptr;
    bool (*is_auth_rate_limited)() = nullptr;
    bool (*verify_auth)(const char *auth_header) = nullptr;
    void (*on_auth_failed)() = nullptr;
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

inline bool query_param_str(const char *query, const char *key, char *out, size_t out_cap) {
    if (!query || !key || !out || out_cap == 0) return false;
    const size_t key_len = strlen(key);
    const char *p = query;
    while (*p != '\0') {
        const char *amp = strchr(p, '&');
        const size_t seg_len = amp ? (size_t)(amp - p) : strlen(p);
        if (seg_len > key_len + 1 && strncmp(p, key, key_len) == 0 && p[key_len] == '=') {
            const char *val = p + key_len + 1;
            const size_t val_len = seg_len - (key_len + 1);
            size_t o = 0;
            for (size_t i = 0; i < val_len; ++i) {
                char decoded = val[i];
                if (val[i] == '%' && i + 2 < val_len) {
                    char hex[3] = {val[i + 1], val[i + 2], '\0'};
                    char *end = nullptr;
                    const long ch = strtol(hex, &end, 16);
                    if (end == hex + 2 && ch >= 0x20 && ch <= 0x7E) {
                        decoded = (char)ch;
                        i += 2;
                    }
                }
                if (o + 1 >= out_cap) {
                    out[0] = '\0';
                    return false;  // reject overlong values instead of truncating
                }
                out[o++] = decoded;
            }
            out[o] = '\0';
            return o > 0;
        }
        if (!amp) break;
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
                                    char *out_body, size_t out_cap,
                                    const char *auth_header = nullptr,
                                    const char *auth_user = RFPM_WEB_AUTH_USER,
                                    const char *auth_pass = RFPM_WEB_AUTH_PASS) {
    Response res = {400, "Bad Request", "text/plain", false, 0};
    if (!req_line || !out_body || out_cap == 0) {
        return res;
    }
    out_body[0] = '\0';

    if (cb.is_auth_configured) {
        if (!cb.is_auth_configured()) {
            res.status_code = 403;
            res.status_text = "Forbidden";
            res.content_type = "text/plain";
            res.body_len = write_text(out_body, out_cap, "Web UI locked: set login via Desktop App.");
            return res;
        }
        if (cb.is_auth_rate_limited && cb.is_auth_rate_limited()) {
            res.status_code = 429;
            res.status_text = "Too Many Requests";
            res.content_type = "text/plain";
            res.body_len = write_text(out_body, out_cap, "Too many failed logins; wait 1 second.");
            return res;
        }
        if (!cb.verify_auth || !cb.verify_auth(auth_header)) {
            if (cb.on_auth_failed) cb.on_auth_failed();
            res.status_code = 401;
            res.status_text = "Unauthorized";
            res.content_type = "text/plain";
            res.body_len = write_text(out_body, out_cap, "Unauthorized");
            return res;
        }
    } else if (auth_user && auth_user[0] != '\0') {
        if (!check_basic_auth(auth_header, auth_user, auth_pass ? auth_pass : "")) {
            res.status_code = 401;
            res.status_text = "Unauthorized";
            res.content_type = "text/plain";
            res.body_len = write_text(out_body, out_cap, "Unauthorized");
            return res;
        }
    }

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

    if (strcmp(path_buf, "/api/passwd") == 0) {
        char cur_pwd[36], new_pwd[36];
        if (!query_param_str(query, "cur", cur_pwd, sizeof(cur_pwd)) ||
            !query_param_str(query, "new", new_pwd, sizeof(new_pwd))) {
            res.body_len = write_text(out_body, out_cap, "Missing cur or new");
            return res;
        }
        if (!cb.change_password || !cb.change_password(cur_pwd, new_pwd)) {
            res.status_code = 400;
            res.status_text = "Bad Request";
            res.body_len = write_text(out_body, out_cap, "Password rejected (min 4 chars, not 0000)");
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
