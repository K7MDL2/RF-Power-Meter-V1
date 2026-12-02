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
    void beginPacket(IPAddress ip, uint16_t port) {
        destination = ip; destination_port = port; output.clear();
    }
    void write(const char *text) { output += text; }
    int endPacket() { ++sends; return 1; }
} Udp;
struct FakeEEPROM { int enabled = 1; int read(int) { return enabled; } } EEPROM;
struct FakeSerial {
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
} DBG_Serial, Serial;
const int ENET_ENABLE = 0, Serial_USB_BUFFER_SIZE = 128, BUFFER_SIZE = 512, _NULL = 0;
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
    packet(b, 50002, "RFPM_KEEPALIVE");
    assert(enet_read() == 0 && enet_write(message, 8));
    assert(Udp.destination == a && Udp.destination_port == 50001);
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
        rotor_state = "\nunsigned long enet_caller_last_seen = 0;\n" + timeout + "\n"
        for source_path, extra, main in (
            (SKETCH, "", meter_main),
            (ROTOR / "Rotor-Controller-UDP-Server-Enet.ino", rotor_state, rotor_main),
        ):
            with self.subTest(source=source_path.name), tempfile.TemporaryDirectory() as directory:
                source = source_path.read_text(encoding="utf-8")
                harness = common + extra + "\n".join(
                    firmware_function(source, name) for name in ("enet_read", "enet_write")) + main
                path = Path(directory)
                (path / "routing.cpp").write_text(harness, encoding="utf-8")
                executable = path / "routing.exe"
                subprocess.run(["g++", "-std=c++11", str(path / "routing.cpp"), "-o", str(executable)], check=True)
                subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
