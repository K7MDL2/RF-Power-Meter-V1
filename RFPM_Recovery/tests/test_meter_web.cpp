#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "MeterWebServer.h"

namespace {
size_t cb_status(char *buf, size_t cap) {
    return (size_t)snprintf(buf, cap, "{\"id\":101,\"band\":\"6M\",\"fwdW\":12.5,\"swr\":1.2}");
}
bool cb_passwd(const char *cur, const char *nw) {
    return cur && nw && strcmp(cur, "0000") == 0 && strlen(nw) >= 4 && strcmp(nw, "0000") != 0;
}
const MeterWebServer::Callbacks kCb = {cb_status, cb_passwd};
}  // namespace

int main(void) {
    char body[256];
    const char *kAuth = "Basic YWRtaW46MDAwMA==";  // admin:0000

    // Missing or wrong credentials -> 401
    auto r = MeterWebServer::handle_request_line("GET / HTTP/1.1", kCb, body, sizeof(body));
    assert(r.status_code == 401 && !r.use_index_html);

    r = MeterWebServer::handle_request_line("GET /api/status HTTP/1.1", kCb, body, sizeof(body), "Basic d3Jvbmc6MTIzNA==");
    assert(r.status_code == 401);

    r = MeterWebServer::handle_request_line("GET / HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && r.use_index_html);

    r = MeterWebServer::handle_request_line("GET /?compact=1 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && r.use_index_html);

    r = MeterWebServer::handle_request_line("GET /api/status HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200 && !r.use_index_html);
    assert(strcmp(r.content_type, "application/json") == 0);
    assert(strstr(body, "\"band\":\"6M\"") != nullptr);

    r = MeterWebServer::handle_request_line("GET /unknown HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 404);

    r = MeterWebServer::handle_request_line("POST /api/status HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 405);

    r = MeterWebServer::handle_request_line("GET /api/passwd?cur=0000&new=0000 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);
    r = MeterWebServer::handle_request_line(
        "GET /api/passwd?cur=0000&new=12345678901234567890123456789012345678901234567890 HTTP/1.1",
        kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 400);
    r = MeterWebServer::handle_request_line("GET /api/passwd?cur=0000&new=k7mdl99 HTTP/1.1", kCb, body, sizeof(body), kAuth);
    assert(r.status_code == 200);

    printf("test_meter_web: all assertions passed\n");
    return 0;
}
