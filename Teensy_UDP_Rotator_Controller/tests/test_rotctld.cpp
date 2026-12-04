#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "RotorRotctld.h"

namespace {
float g_az = 166.59f;
float g_last_set_az = -1.0f;
bool g_allow_set = true;
int g_stop_count = 0;
int g_park_count = 0;

float cb_get_az(void) { return g_az; }
bool cb_set_az(float az) {
    if (!g_allow_set) return false;
    g_last_set_az = az;
    return true;
}
void cb_stop(void) { ++g_stop_count; }
bool cb_park(void) {
    if (!g_allow_set) return false;
    ++g_park_count;
    return true;
}

const RotorRotctld::Callbacks kCb = {cb_get_az, cb_set_az, cb_stop, cb_park};
}  // namespace

int main(void) {
    char out[128];

    // 1. p / get_pos / \get_pos
    auto r = RotorRotctld::handle_line("p", kCb, out, sizeof(out));
    assert(!r.close_connection);
    assert(strcmp(out, "166.59\n0.00\n") == 0);

    r = RotorRotctld::handle_line("\\get_pos", kCb, out, sizeof(out));
    assert(strcmp(out, "166.59\n0.00\n") == 0);

    // 2. P <az> <el> and \set_pos
    r = RotorRotctld::handle_line("P 275.5 12.0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(fabsf(g_last_set_az - 275.5f) < 0.01f);

    r = RotorRotctld::handle_line("\\set_pos 360.0 0.0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(fabsf(g_last_set_az - 0.0f) < 0.01f);

    r = RotorRotctld::handle_line("P -90.0 0.0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(fabsf(g_last_set_az - 270.0f) < 0.01f);

    r = RotorRotctld::handle_line("P 405.0 0.0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(fabsf(g_last_set_az - 45.0f) < 0.01f);

    // 3. Invalid P arguments
    g_last_set_az = -1.0f;
    r = RotorRotctld::handle_line("P", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -1\n") == 0);
    assert(g_last_set_az < 0.0f);

    r = RotorRotctld::handle_line("P abc 0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -1\n") == 0);

    r = RotorRotctld::handle_line("P 100 junk", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -1\n") == 0);

    r = RotorRotctld::handle_line("P 9999 0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -1\n") == 0);

    // 4. Interlock / busy rejection on P and R, while S still succeeds
    g_allow_set = false;
    r = RotorRotctld::handle_line("P 180.0 0.0", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -1\n") == 0);

    r = RotorRotctld::handle_line("R", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -1\n") == 0);

    r = RotorRotctld::handle_line("S", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(g_stop_count == 1);

    // 5. Park (K / R / \park)
    g_allow_set = true;
    r = RotorRotctld::handle_line("K", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(g_park_count == 1);

    r = RotorRotctld::handle_line("\\park", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT 0\n") == 0);
    assert(g_park_count == 2);

    // 6. Info & dump_state
    r = RotorRotctld::handle_line("_", kCb, out, sizeof(out));
    assert(strstr(out, "K7MDL") != nullptr);

    r = RotorRotctld::handle_line("\\dump_state", kCb, out, sizeof(out));
    assert(strcmp(out, "0\n2\n0.0\n360.0\n0.0\n0.0\n") == 0);

    // 7. Quit & unknown command
    r = RotorRotctld::handle_line("q", kCb, out, sizeof(out));
    assert(r.close_connection && r.response_len == 0);

    r = RotorRotctld::handle_line("UNKNOWN_CMD", kCb, out, sizeof(out));
    assert(strcmp(out, "RPRT -4\n") == 0);

    printf("test_rotctld: all assertions passed\n");
    return 0;
}
