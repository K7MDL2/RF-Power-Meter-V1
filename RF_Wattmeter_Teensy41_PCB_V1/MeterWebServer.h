#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Lightweight, allocation-free HTTP/1.0 read-only route parser for the
// Teensy 4.1 RF Wattmeter & Band Decoder web monitor interface (TCP port 80).
// Authentication is enforced via callbacks (salted SHA-256 Basic Auth in
// RFPM_FeatureConfig); there is no default password and no web password-change route.
namespace MeterWebServer {

struct Callbacks {
    size_t (*format_status_json)(char *buf, size_t cap);
    bool (*is_auth_configured)();
    bool (*is_auth_rate_limited)();
    bool (*verify_auth)(const char *auth_header);
    void (*on_auth_failed)();
};

struct Response {
    int status_code;
    const char *status_text;
    const char *content_type;
    bool use_index_html;  // true -> stream METER_INDEX_HTML from Flash
    size_t body_len;      // length of out_body when use_index_html == false
};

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
                                    const char *auth_header = nullptr) {
    Response res = {400, "Bad Request", "text/plain", false, 0};
    if (!req_line || !out_body || out_cap == 0) {
        return res;
    }
    out_body[0] = '\0';

    if (!cb.is_auth_configured || !cb.is_auth_configured()) {
        res.status_code = 403;
        res.status_text = "Forbidden";
        res.content_type = "text/plain";
        res.body_len = write_text(
            out_body, out_cap,
            "Web UI locked: set username and password via Desktop App (Features -> Set Web Login).");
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

    res.status_code = 404;
    res.status_text = "Not Found";
    res.body_len = write_text(out_body, out_cap, "Not Found");
    return res;
}

}  // namespace MeterWebServer
