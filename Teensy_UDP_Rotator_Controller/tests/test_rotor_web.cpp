#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "RotorWebServer.h"

namespace {
float g_last_goto = -1.0f;
float g_last_jog = 0.0f;
int g_last_preset = -1;
int g_stop_count = 0;
bool g_allow = true;

size_t cb_status(char *buf, size_t cap) {
    return (size_t)snprintf(buf, cap, "{\"az\":167.25,\"moving\":false}");
}
bool cb_goto(float az) {
    if (!g_allow) return false;
    g_last_goto = az;
    return true;
}
bool cb_jog(float d) {
    if (!g_allow) return false;
    g_last_jog = d;
    return true;
}
bool cb_preset(uint8_t n) {
    if (!g_allow) return false;
    g_last_preset = n;
    return true;
}
void cb_stop(void) { ++g_stop_count; }
bool cb_passwd(const char *cur, const char *nw) {
    return cur && nw && strcmp(cur, "0000") == 0 && strlen(nw) >= 4 && strcmp(nw, "0000") != 0;
}

const RotorWebServer::Callbacks kCb = {cb_status, cb_goto, cb_jog, cb_preset, cb_stop, cb_passwd};
}  // namespace

int main(void) {
    char body[256];
    const char *kAuth = "Basic YWRtaW46MDAwMA==";  // admin:0000

    // 0. Auth enforcement: missing or wrong credentials -> 401
    auto r = RotorWebServer::handle_request_line("GET / HTTP/1.1", kCb, body, sizeof(body));
    assert(r.status_code == 401 && !r.use_index_html);

    r = RotorWebServer::handle_request_line("GET /api/status HTTP/1.1", kCb, body, sizeof(body), "Basic d3Jvbmc6MTIzNA==");
    assert(r.status_code == 401);

    // 1. Root HTML (including ?kiosk=1 query)
    r = RotorWebServer::handle_request_line("GET / HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && r.use_index_html);

    r = RotorWebServer::handle_request_line("GET /?kiosk=1 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && r.use_index_html);

    // 2. /api/status
    r = RotorWebServer::handle_request_line("GET /api/status HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && !r.use_index_html);
    assert(strcmp(r.content_type, "application/json") == 0);
    assert(strstr(body, "\"az\":167.25") != nullptr);

    // 3. /api/goto
    r = RotorWebServer::handle_request_line("GET /api/goto?az=275.5 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && fabsf(g_last_goto - 275.5f) < 0.01f);

    r = RotorWebServer::handle_request_line("GET /api/goto?az=bad HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);

    // 4. /api/jog
    r = RotorWebServer::handle_request_line("GET /api/jog?delta=-15 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && fabsf(g_last_jog - (-15.0f)) < 0.01f);

    r = RotorWebServer::handle_request_line("GET /api/jog?delta=500 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);

    // 5. /api/preset
    r = RotorWebServer::handle_request_line("GET /api/preset?n=3 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && g_last_preset == 3);

    r = RotorWebServer::handle_request_line("GET /api/preset?n=99 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);

    // 6. Busy/interlock -> 409 on motion, 200 on /api/stop
    g_allow = false;
    r = RotorWebServer::handle_request_line("GET /api/goto?az=180 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 409);

    r = RotorWebServer::handle_request_line("GET /api/stop HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && g_stop_count == 1);

    // 7. 404 & 405
    r = RotorWebServer::handle_request_line("GET /nope HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 404);

    r = RotorWebServer::handle_request_line("POST /api/stop HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 405);

    // 8. /api/passwd (rejects 0000 and overlong >35-char params without truncating)
    r = RotorWebServer::handle_request_line("GET /api/passwd?cur=0000&new=0000 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);
    r = RotorWebServer::handle_request_line(
        "GET /api/passwd?cur=0000&new=12345678901234567890123456789012345678901234567890 HTTP/1.1",
        kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);
    r = RotorWebServer::handle_request_line("GET /api/passwd?cur=0000&new=k7mdl99 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200);

    printf("test_rotor_web: all assertions passed\n");
    return 0;
}
