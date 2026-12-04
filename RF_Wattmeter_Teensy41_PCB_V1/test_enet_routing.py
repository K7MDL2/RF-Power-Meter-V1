import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_power_sampling import SKETCH, firmware_function


ROOT = SKETCH.parent.parent
ROTOR = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"


class EthernetRoutingTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is required for the firmware routing test")
    def test_meter_and_rotator_routing(self):
        common = r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include "RFPM_RecoveryStatus.h"
struct IPAddress {
    uint8_t bytes[4];
    IPAddress() : bytes{} {}
    IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : bytes{a,b,c,d} {}
    bool operator==(const IPAddress &other) const {
        return std::memcmp(bytes, other.bytes, 4) == 0;
    }
};
struct FakeUDP {
    IPAddress incoming, current, destination;
    uint16_t incoming_port = 0, current_port = 0, destination_port = 0;
    std::string packet, output;
    int sends = 0;
    int parsePacket() {
        current = incoming;
        current_port = incoming_port;
        return packet.size();
    }
    IPAddress remoteIP() { return current; }
    uint16_t remotePort() { return current_port; }
    int read(uint8_t *buffer, int count) {
        std::memcpy(buffer, packet.data(), count);
        packet.clear();
        return count;
    }
    int beginPacket(IPAddress ip, uint16_t port) {
        destination = ip; destination_port = port; output.clear(); return 1;
    }
    void write(const char *text) { output += text; }
    size_t write(const uint8_t *data, size_t count) {
        output.append(reinterpret_cast<const char *>(data), count);
        return count;
    }
    int endPacket() { ++sends; return 1; }
} Udp;
struct FakeEEPROM {
    int enabled = 1;
    uint8_t bytes[904] = {};
    int read(int address) { return address == 1000 ? enabled : bytes[address]; }
    size_t length() { return sizeof bytes; }
} EEPROM;
struct FakeSerial {
    std::string input, log;
    size_t position = 0;
    int available() { return static_cast<int>(input.size() - position); }
    int read() { return position < input.size() ? static_cast<uint8_t>(input[position++]) : -1; }
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
    void println(const char *text) { log += text; log += '\n'; }
} DBG_Serial, Serial, RFWM_Serial;
const int ENET_ENABLE = 1000, Serial_USB_BUFFER_SIZE = 128, BUFFER_SIZE = 512, _NULL = 0;
uint8_t enet_ready = 1, DBG = 0;
uint8_t rx_buffer[BUFFER_SIZE], rx_count = 0, sdata[BUFFER_SIZE];
uint8_t *pSdata1 = sdata, *pSdata2 = sdata;
IPAddress enet_caller_ip;
uint16_t enet_caller_port = 0;
bool enet_caller_known = false;
unsigned long now_ms = 0;
unsigned long millis() { return now_ms; }
void packet(IPAddress ip, uint16_t port, const char *text) {
    Udp.incoming = ip; Udp.incoming_port = port; Udp.packet = text;
}
"""
        meter_main = r"""
int main() {
    IPAddress a(192,168,2,101), b(192,168,2,102);
    uint8_t message[] = "response";
    assert(!enet_write(message, 8));
    packet(a, 50001, "RFPM_SUBSCRIBE");
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == a && Udp.destination_port == 50001);
#ifdef RFPM_METER_RECOVERY_INTERLOCK
    meter_allowed = false;
    meter_recovery_status = RFPM_RecoveryStatus::State::Pending;
    packet(b, 50002, "RFPM_RECOVERY_V1,0123456789abcdef\n");
    assert(enet_read() == 0 && Udp.output.find(",meter-v1,000000000000,PENDING,") != std::string::npos);
    assert(Udp.destination == b && Udp.destination_port == 50002);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    packet(b, 50002, "RFPM_RECOVERY_V1,broken");
    assert(enet_read() == 0 && Udp.output.find("RFPM_RECOVERY_V1,ERROR,") == 0);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    const char blocked[] = "RFPM_METER_V1,INTERLOCK";
    char expected[64];
    std::snprintf(expected, sizeof(expected), "%s,%08lx", blocked,
                  static_cast<unsigned long>(MeterSnapshot::crc32(blocked, sizeof(blocked) - 1)));
    packet(b, 50002, "RFPM_METER_V1,START,0123456789abcdef\n");
    assert(enet_read() == 0 && Udp.output == expected);
    assert(Udp.destination == b && Udp.destination_port == 50002);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    meter_allowed = true;
#endif
    EEPROM.bytes[0] = 'G';
    pSdata2 = sdata + sizeof(sdata) - 1;
    packet(b, 50002, "RFPM_METER_V1,START,0123456789abcdef\n");
    assert(enet_read() == 0 && Udp.destination == b && Udp.destination_port == 50002);
    assert(Udp.output.find(",CAPTURING,") != std::string::npos);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    assert(pSdata2 == sdata + sizeof(sdata) - 1);
    pSdata1 = pSdata2 = sdata;
    for (unsigned i = 0; i < 904; ++i)
        meter_snapshot.step([](size_t address) { return EEPROM.read(address); });
    packet(b, 50002, "RFPM_METER_V1,GET,0123456789abcdef,0\n");
    assert(enet_read() == 0 && Udp.output.find(",DATA,meter-v1,") != std::string::npos);
    assert(enet_write(message, 8) && Udp.destination == a && Udp.destination_port == 50001);
    packet(b, 50002, "RFPM_METER_V1,START,broken");
    assert(enet_read() == 0 && Udp.output.find(",ERROR,") != std::string::npos);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    packet(b, 50002, "RFPM_METER_V1,CLOSE,0123456789abcdef");
    assert(enet_read() == 0 && Udp.output.find(",CLOSED,") != std::string::npos);
    meter_snapshot_layout_supported = false;
    packet(b, 50002, "RFPM_METER_V1,START,0123456789abcdef");
    assert(enet_read() == 0 && Udp.output.find(",INVALID,") != std::string::npos);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    packet(b, 50002, "RFPM_KEEPALIVE");
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == a && Udp.destination_port == 50001);
    RFWM_Serial.input = "101,120,";
    assert(serial_usb_read() == 0);
    packet(b, 50002, "101,120,");
    assert(enet_read() == 0 && pSdata1 == sdata && pSdata2 == sdata);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    packet(a, 50001, "51,,\n101,120,60,,\n");
    assert(enet_read() == 0 && pSdata1 == sdata && pSdata2 == sdata);
    packet(b, 50002, "ignored");
    Udp.packet = std::string("101,120,\0" "51,,\n", 14);
    assert(enet_read() == 0 && pSdata1 == sdata && pSdata2 == sdata);
    packet(b, 50002, "ignored");
    Udp.packet = std::string("RFPM_SUBSCRIBE\0x", 16);
    assert(enet_read() == 0 && pSdata1 == sdata && pSdata2 == sdata);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    assert(DBG_Serial.log.find("ENET") != std::string::npos);
    RFWM_Serial.input += "51,,\n";
    assert(serial_usb_read() > 0);
    assert(std::strcmp(reinterpret_cast<char *>(sdata), "101,120,51,,\n") == 0);
    packet(b, 50002, "100,120,1,\n");
    assert(enet_read() == 0 && pSdata1 == sdata && pSdata2 != sdata);
    assert(std::strcmp(reinterpret_cast<char *>(sdata), "101,120,51,,\n") == 0);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    pSdata1 = pSdata2 = sdata;
    packet(b, 50002, "100,120,1,\r\n");
    assert(enet_read() > 0);
    assert(std::strcmp(reinterpret_cast<char *>(sdata), "100,120,1,\r\n") == 0);
    pSdata1 = pSdata2 = sdata;
    packet(b, 50002, "100,120,1,\n");
    assert(enet_read() > 0 && enet_write(message, 8));
    assert(Udp.destination == b && Udp.destination_port == 50002);
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == b && Udp.destination_port == 50002);
    EEPROM.enabled = 0;
    assert(!enet_write(message, 8));
}
"""
        rotor_main = r"""
int main() {
    IPAddress a(192,168,2,101), b(192,168,2,102);
    uint8_t message[] = "position";
    assert(!enet_write(message, 8));
    packet(a, 50001, "RFPM_KEEPALIVE");
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == a && Udp.destination_port == 50001);
    packet(b, 50002, "RFPM_SNAPSHOT_V1,0123456789abcdef");
    assert(enet_read() == 0 && Udp.output == "RFPM_SNAPSHOT_V1,ERROR");
    assert(snapshot_calls == 1);
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
    rotor_allowed = false;
    rotor_recovery_status = RFPM_RecoveryStatus::State::Pending;
    packet(b, 50002, "RFPM_RECOVERY_V1,0123456789abcdef\n");
    assert(enet_read() == 0 && Udp.output.find(",rotator-v1,000000000000,PENDING,") != std::string::npos);
    assert(Udp.destination == b && Udp.destination_port == 50002);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    packet(b, 50002, "RFPM_RECOVERY_V1,broken");
    assert(enet_read() == 0 && Udp.output.find("RFPM_RECOVERY_V1,ERROR,") == 0);
    assert(enet_caller_ip == a && enet_caller_port == 50001);
    packet(b, 50002, "RFPM_SNAPSHOT_V1,0123456789abcdef");
    assert(enet_read() == 0 && Udp.output == "RFPM_SNAPSHOT_V1,INTERLOCK");
    assert(snapshot_calls == 1);
    rotor_allowed = true;
#endif
    assert(enet_caller_known && enet_caller_ip == a && enet_caller_port == 50001);
    packet(b, 50002, "100,120,230,\n");
    assert(enet_read() == 0);
    assert(Udp.destination == b && Udp.destination_port == 50002 && Udp.output == "RTR1-BUSY");
    assert(enet_write(message, 8) && Udp.destination == a && Udp.destination_port == 50001);
    packet(b, 50002, "RFPM_RELEASE");
    assert(enet_read() == 0 && enet_caller_known);
    now_ms = 9999;
    packet(b, 50002, "RFPM_KEEPALIVE");
    assert(enet_read() == 0 && Udp.output == "RTR1-BUSY");
    now_ms = 10000;
    packet(b, 50002, "RFPM_KEEPALIVE");
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == b && Udp.destination_port == 50002);
    packet(b, 50002, "100,120,231,\n");
    assert(enet_read() > 0);
    pSdata1 = pSdata2 = sdata;
    packet(b, 50002, "RFPM_RELEASE");
    assert(enet_read() == 0 && !enet_caller_known);
    packet(a, 50001, "RFPM_SUBSCRIBE");
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == a && Udp.destination_port == 50001);
}
"""
        rotor_header = (ROTOR / "Rotor-Controller-UDP-Server.h").read_text(encoding="utf-8")
        timeout = re.search(r"^const unsigned long ENET_CALLER_TIMEOUT_MS = .*;$",
                            rotor_header, re.MULTILINE).group()
        rotor_state = r"""
uint8_t enet_device_mac[6];
int snapshot_calls = 0;
bool rotor_allowed = true;
RFPM_RecoveryStatus::State rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
bool rotor_motion_allowed() { return rotor_allowed; }
namespace RotorSnapshot {
bool response(const char *, size_t, const uint8_t *, char *, size_t) { ++snapshot_calls; return false; }
}
unsigned long enet_caller_last_seen = 0;
""" + timeout + "\n"
        meter_state = r"""
#include "RFPM_EEPROMCapture.h"
#include "MeterSnapshot.h"
#define PROG_VERSION "3.0.0"
FakeEEPROM &meter_config = EEPROM;
using MeterEEPROMCapture = RFPM_EEPROMCapture<904, 1>;
MeterEEPROMCapture meter_eeprom_capture;
MeterSnapshot::Session<MeterEEPROMCapture, IPAddress> meter_snapshot(meter_eeprom_capture);
uint8_t meter_snapshot_mac[6] = {};
bool meter_snapshot_layout_supported = true;
bool meter_allowed = true;
RFPM_RecoveryStatus::State meter_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
bool meter_output_allowed() { return meter_allowed; }
"""
        for source_path, extra, main in (
            (SKETCH, meter_state, meter_main),
            (SKETCH, "#define RFPM_METER_RECOVERY_INTERLOCK\n" + meter_state, meter_main),
            (ROTOR / "Rotor-Controller-UDP-Server-Enet.ino", rotor_state, rotor_main),
            (ROTOR / "Rotor-Controller-UDP-Server-Enet.ino",
             "#define RFPM_ROTATOR_RECOVERY_INTERLOCK\n" + rotor_state, rotor_main),
        ):
            with self.subTest(source=source_path.name), tempfile.TemporaryDirectory() as directory:
                source = source_path.read_text(encoding="utf-8")
                functions = ("enet_read", "enet_write", "serial_usb_read") if source_path == SKETCH else (
                    "enet_read", "enet_write")
                harness = common + extra + "\n".join(
                    firmware_function(source, name) for name in functions) + main
                path = Path(directory)
                (path / "routing.cpp").write_text(harness, encoding="utf-8")
                executable = path / "routing.exe"
                subprocess.run(["g++", "-std=c++11", "-static-libstdc++", "-static-libgcc",
                                "-I", str(ROOT / "RFPM_Recovery" / "src"),
                                "-I", str(SKETCH.parent),
                                str(path / "routing.cpp"), "-o", str(executable)], check=True)
                subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
