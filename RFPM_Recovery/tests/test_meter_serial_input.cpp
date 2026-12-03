#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>

#define Serial_USB_BUFFER_SIZE 128
#define _NULL 0
uint8_t rx_buffer[Serial_USB_BUFFER_SIZE], rx_count = 0;
uint8_t sdata[Serial_USB_BUFFER_SIZE], *pSdata1 = sdata, *pSdata2 = sdata;

struct FakeSerial {
    std::string input;
    size_t position = 0, reads = 0;
    bool fail_read = false;
    int available() { return static_cast<int>(input.size() - position); }
    int read() {
        ++reads;
        if (fail_read) {
            fail_read = false;
            return -1;
        }
        return position < input.size() ? static_cast<uint8_t>(input[position++]) : -1;
    }
} RFWM_Serial;
struct FakeDebug {
    std::string log;
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
    void println(const char *text) { log += text; log += '\n'; }
} DBG_Serial;

#include "meter_serial_input.inc"

void consume(const std::string &expected) {
    assert(rx_count == expected.size());
    assert(std::string(reinterpret_cast<char *>(sdata)) == expected);
    pSdata1 = pSdata2 = sdata;
    rx_count = 0;
}

int main() {
    RFWM_Serial.input = "101,120,51";
    assert(serial_usb_read() == 0);
    RFWM_Serial.input += ",,\n101,120,60,,\n";
    assert(serial_usb_read() != 0);
    consume("101,120,51,,\n");
    assert(serial_usb_read() != 0);
    consume("101,120,60,,\n");

    RFWM_Serial.input += std::string(500, 'x') + "\n101,120,51,,\n";
    unsigned delivered = 0;
    while (RFWM_Serial.available()) {
        const size_t before = RFWM_Serial.reads;
        serial_usb_read();
        assert(RFWM_Serial.reads - before <= Serial_USB_BUFFER_SIZE);
        if (rx_count) {
            consume("101,120,51,,\n");
            ++delivered;
        }
    }
    assert(delivered == 1);
    assert(DBG_Serial.log.find("USB command") != std::string::npos);

    RFWM_Serial.input += std::string("abc\0def\n", 8) + "101,120,60,,\n";
    delivered = 0;
    while (RFWM_Serial.available()) {
        serial_usb_read();
        if (rx_count) {
            consume("101,120,60,,\n");
            ++delivered;
        }
    }
    assert(delivered == 1);

    const std::string maximum = std::string(126, 'x') + '\n';
    RFWM_Serial.input += maximum + std::string(127, 'x') + "\n101,120,51,,\n";
    assert(serial_usb_read() == maximum.size());
    consume(maximum);
    delivered = 0;
    while (RFWM_Serial.available()) {
        serial_usb_read();
        if (rx_count) {
            consume("101,120,51,,\n");
            ++delivered;
        }
    }
    assert(delivered == 1);

    std::memcpy(sdata, "network", 8);
    pSdata1 = sdata;
    pSdata2 = sdata + 7;
    RFWM_Serial.input += "101,120,51,,\n";
    assert(serial_usb_read() == 0);
    assert(std::strcmp(reinterpret_cast<char *>(sdata), "network") == 0);
    pSdata1 = pSdata2 = sdata;
    assert(serial_usb_read() != 0);
    consume("101,120,51,,\n");

    RFWM_Serial.input += "101,120,60,,\n101,120,51,,\n";
    RFWM_Serial.fail_read = true;
    assert(serial_usb_read() == 0);
    delivered = 0;
    while (RFWM_Serial.available()) {
        serial_usb_read();
        if (rx_count) {
            consume("101,120,51,,\n");
            ++delivered;
        }
    }
    assert(delivered == 1);
    assert(DBG_Serial.log.find("read failed") != std::string::npos);
}
