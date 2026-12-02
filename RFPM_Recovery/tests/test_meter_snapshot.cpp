#include "RFPM_EEPROMCapture.h"
#include "MeterSnapshot.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>

using Capture = RFPM_EEPROMCapture<904, 1>;
struct Storage {
    uint8_t bytes[904] = {};
    uint8_t read(size_t address) { return bytes[address]; }
    void update(int address, uint8_t value) { bytes[address] = value; }
};

int main() {
    Capture capture;
    Storage storage;
    RFPM_TrackedEEPROM<Storage, Capture> writes(storage, capture);
    MeterSnapshot::Session<Capture, unsigned> session(capture);
    const uint8_t mac[] = {0, 1, 2, 3, 4, 5};
    char response[256];
    auto request = [&](const char *text, unsigned address, uint16_t port, uint32_t now) {
        assert(session.handle(text, std::strlen(text), address, port, now, sizeof storage.bytes,
                              mac, "3.0.0-recovery-dev1", response, sizeof response));
        std::string result(response);
        const auto comma = result.rfind(',');
        assert(comma != std::string::npos && result.size() - comma == 9);
        char expected[9];
        std::snprintf(expected, sizeof expected, "%08lx",
                      static_cast<unsigned long>(MeterSnapshot::crc32(result.data(), comma)));
        assert(result.substr(comma + 1) == expected);
        return result;
    };
    auto read = [&](size_t address) { return storage.read(address); };
    for (size_t i = 0; i < sizeof storage.bytes; ++i) storage.bytes[i] = static_cast<uint8_t>(i);
    storage.bytes[0] = 'G';

    assert(!session.handle("other", 5, 1, 100, 0, sizeof storage.bytes,
                           mac, "3.0.0-recovery-dev1", response, sizeof response));
    const char *start = "RFPM_METER_V1,START,0123456789abcdef";
    const char *get = "RFPM_METER_V1,GET,0123456789abcdef,0";
    const char *close = "RFPM_METER_V1,CLOSE,0123456789abcdef";
    assert(request(start, 1, 100, 0).find(",CAPTURING,") != std::string::npos);
    for (int i = 0; i < 10; ++i) session.step(read);
    assert(request(start, 1, 100, 1).find(",CAPTURING,") != std::string::npos);
    assert(request(start, 2, 100, 2).find(",BUSY,") != std::string::npos);
    assert(request(get, 1, 101, 2).find(",BUSY,") != std::string::npos);
    writes.update(20, 42);
    assert(request(get, 1, 100, 3).find(",CHANGED,") != std::string::npos);
    assert(request(close, 1, 100, 4).find(",CLOSED,") != std::string::npos);

    assert(request(start, 1, 100, 5).find(",CAPTURING,") != std::string::npos);
    unsigned reads = 0;
    for (size_t i = 0; i < sizeof storage.bytes; ++i) {
        session.step([&](size_t address) { ++reads; return read(address); });
        assert(reads == i + 1);
    }
    assert(request(start, 1, 100, 6).find(",READY,") != std::string::npos);
    assert(request("RFPM_METER_V1,GET,0123456789abcdef,1", 1, 100, 7)
               .find(",BAD_OFFSET,") != std::string::npos);
    assert(request("RFPM_METER_V1,GET,0123456789abcdef,999999999999999999999", 1, 100, 7)
               .find(",BAD_OFFSET,") != std::string::npos);
    std::string image_hex;
    for (size_t offset = 0; offset < sizeof storage.bytes; offset += MeterSnapshot::chunk_size) {
        char command[80];
        std::snprintf(command, sizeof command, "RFPM_METER_V1,GET,0123456789abcdef,%lu",
                      static_cast<unsigned long>(offset));
        std::string result = request(command, 1, 100, 8);
        const std::string header = ",DATA,meter-v1,3.0.0-recovery-dev1,000102030405,904," +
                                   std::to_string(offset) + ",";
        const auto begin = result.find(header);
        assert(begin != std::string::npos);
        image_hex += result.substr(begin + header.size(),
                                   result.rfind(',') - (begin + header.size()));
    }
    assert(image_hex.size() == sizeof storage.bytes * 2);
    for (size_t i = 0; i < sizeof storage.bytes; ++i) {
        char expected[3];
        std::snprintf(expected, sizeof expected, "%02x", storage.bytes[i]);
        assert(image_hex.substr(i * 2, 2) == expected);
    }
    const std::string first_chunk = request(get, 1, 100, 9);
    writes.update(20, 99);
    assert(request(get, 1, 100, 9) == first_chunk);
    assert(request(get, 1, 100, 15009).find(",EXPIRED,") != std::string::npos);
    storage.bytes[0] = 'R';
    assert(request(start, 1, 100, UINT32_MAX - 100).find(",CAPTURING,") != std::string::npos);
    for (size_t i = 0; i < sizeof storage.bytes; ++i) session.step(read);
    assert(request(start, 1, 100, 1).find(",INVALID,") != std::string::npos);
    assert(request(start, 2, 100, 15001).find(",CAPTURING,") != std::string::npos);
    assert(request("RFPM_METER_V1,START,short", 2, 100, 15002)
               .find(",ERROR,") != std::string::npos);
}
