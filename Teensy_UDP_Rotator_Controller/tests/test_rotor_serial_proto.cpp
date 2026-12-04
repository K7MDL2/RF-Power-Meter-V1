#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "RotorSerialProto.h"

namespace {
float g_az = 105.4f;
float g_last_az = -1.0f;
bool g_allow = true;
int g_ccw = 0;
int g_cw = 0;
int g_stop = 0;

float cb_get_az(void) { return g_az; }
bool cb_goto(float az) {
    if (!g_allow) return false;
    g_last_az = az;
    return true;
}
bool cb_ccw(void) {
    if (!g_allow) return false;
    ++g_ccw;
    return true;
}
bool cb_cw(void) {
    if (!g_allow) return false;
    ++g_cw;
    return true;
}
void cb_stop(void) { ++g_stop; }

const RotorSerialProto::Callbacks kCb = {cb_get_az, cb_goto, cb_ccw, cb_cw, cb_stop};
}  // namespace

int main(void) {
    char out[128];

    // --- GS232 tests ---
    size_t n = RotorSerialProto::handle_line("C", kCb, out, sizeof(out));
    assert(n > 0 && strcmp(out, "+0105\r\n") == 0);

    n = RotorSerialProto::handle_line("C2", kCb, out, sizeof(out));
    assert(n > 0 && strcmp(out, "+0105+0000\r\n") == 0);

    n = RotorSerialProto::handle_line("M275", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && fabsf(g_last_az - 275.0f) < 0.01f);

    n = RotorSerialProto::handle_line("W045 030", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && fabsf(g_last_az - 45.0f) < 0.01f);

    n = RotorSerialProto::handle_line("L", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && g_ccw == 1);

    n = RotorSerialProto::handle_line("R", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && g_cw == 1);

    n = RotorSerialProto::handle_line("S", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && g_stop == 1);

    n = RotorSerialProto::handle_line("A", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && g_stop == 2);

    n = RotorSerialProto::handle_line("X2", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0);

    n = RotorSerialProto::handle_line("M", kCb, out, sizeof(out));
    assert(strcmp(out, "?>\r\n") == 0);

    // --- EasyComm II tests ---
    n = RotorSerialProto::handle_line("AZ EL", kCb, out, sizeof(out));
    assert(strcmp(out, "AZ105.4 EL0.0\n") == 0);

    n = RotorSerialProto::handle_line("AZ", kCb, out, sizeof(out));
    assert(strcmp(out, "AZ105.4\n") == 0);

    n = RotorSerialProto::handle_line("AZ180.5 EL45.0", kCb, out, sizeof(out));
    assert(n == 0 && fabsf(g_last_az - 180.5f) < 0.01f);

    n = RotorSerialProto::handle_line("SA", kCb, out, sizeof(out));
    assert(n == 0 && g_stop == 3);

    n = RotorSerialProto::handle_line("ML", kCb, out, sizeof(out));
    assert(n == 0 && g_ccw == 2);

    n = RotorSerialProto::handle_line("MR", kCb, out, sizeof(out));
    assert(n == 0 && g_cw == 2);

    n = RotorSerialProto::handle_line("VE", kCb, out, sizeof(out));
    assert(strstr(out, "K7MDL") != nullptr);

    // --- Interlock / busy rejection ---
    g_allow = false;
    n = RotorSerialProto::handle_line("M120", kCb, out, sizeof(out));
    assert(strcmp(out, "?>\r\n") == 0);
    n = RotorSerialProto::handle_line("S", kCb, out, sizeof(out));
    assert(strcmp(out, "\r\n") == 0 && g_stop == 4);

    printf("test_rotor_serial_proto: all assertions passed\n");
    return 0;
}
