#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

using std::isfinite;

#define NUM_SETS 21
struct Band_Cal {
    char BandName[12];
    float Cpl_Fwd, Slope_F, Offset_F, Cpl_Ref, Slope_R, Offset_R;
} Band_Cal_Table[NUM_SETS];
struct {
    uint8_t before[16], bytes[128], after[16];
} buffer;
auto &tx_buffer = buffer.bytes;
uint8_t tx_count = 0, METERID = 101;
std::vector<std::string> messages;
struct Debug {
    std::string log;
    void println(const char *text) { log += text; log += '\n'; }
} DBG_Serial;
void serial_usb_write() { messages.emplace_back(reinterpret_cast<char *>(tx_buffer)); }

#include "meter_calibration_output.inc"

void reset() {
    std::memset(&buffer, 0x5a, sizeof buffer);
    messages.clear();
    DBG_Serial.log.clear();
    for (auto &row : Band_Cal_Table) {
        std::strcpy(row.BandName, "HF");
        row.Cpl_Fwd = 72.0f;
        row.Slope_F = -0.02f;
        row.Offset_F = 0.5f;
        row.Cpl_Ref = 73.0f;
        row.Slope_R = -0.03f;
        row.Offset_R = 0.6f;
    }
}

void assert_error(size_t index) {
    assert(messages.size() == index + 1);
    assert(messages.back() == "101,150,ERROR," + std::to_string(index) + "\r\n");
    assert(DBG_Serial.log.find("ERROR") != std::string::npos);
    for (auto byte : buffer.before) assert(byte == 0x5a);
    for (auto byte : buffer.after) assert(byte == 0x5a);
}

int main() {
    reset();
    print_cal_table();
    assert(messages.size() == NUM_SETS);
    assert(messages[0] == "101,150,HF,72.0,-0.02000,0.50000,73.0,-0.03000,0.60000\r\n");

    reset();
    std::strcpy(Band_Cal_Table[0].BandName, "12345678901");
    print_cal_table();
    assert(messages.size() == NUM_SETS && messages[0].find("101,150,12345678901,") == 0);

    reset();
    std::memset(Band_Cal_Table[0].BandName, 'x', sizeof Band_Cal_Table[0].BandName);
    print_cal_table();
    assert_error(0);

    reset();
    std::strcpy(Band_Cal_Table[2].BandName, "bad,name");
    print_cal_table();
    assert_error(2);

    reset();
    std::strcpy(Band_Cal_Table[0].BandName, "bad\nname");
    print_cal_table();
    assert_error(0);

    reset();
    Band_Cal_Table[0].Slope_F = NAN;
    print_cal_table();
    assert_error(0);

    reset();
    Band_Cal_Table[0].Cpl_Fwd = FLT_MAX;
    Band_Cal_Table[0].Cpl_Ref = FLT_MAX;
    Band_Cal_Table[0].Slope_F = FLT_MAX;
    Band_Cal_Table[0].Slope_R = FLT_MAX;
    print_cal_table();
    assert_error(0);
}
