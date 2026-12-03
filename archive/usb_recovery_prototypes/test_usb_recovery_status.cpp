#include "RFPM_USBRecoveryStatus.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <string>

struct FakeTransport {
    std::string input, output;
    size_t position = 0, reads = 0, writes = 0;
    bool blocked = false, fail_read = false, fail_write = false;

    int try_read(uint8_t &byte) {
        ++reads;
        if (fail_read) return -1;
        if (position == input.size()) return 0;
        byte = static_cast<uint8_t>(input[position++]);
        return 1;
    }
    int try_write(uint8_t byte) {
        ++writes;
        if (fail_write) return -1;
        if (blocked) return 0;
        output.push_back(static_cast<char>(byte));
        return 1;
    }
};

int main() {
    using Endpoint = RFPM_USBRecoveryStatus<5, 3>;
    using Status = RFPM_RecoveryStatus::State;
    const uint8_t mac[6] = {4, 0xe9, 0xe5, 1, 2, 3};
    const std::string request = "RFPM_RECOVERY_V1,0123456789abcdef\n";
    for (const auto device : {Endpoint::Device::Meter, Endpoint::Device::Rotator}) {
        Endpoint endpoint(device, mac);
        FakeTransport transport;
        transport.input = request + request;
        Endpoint::Result result;
        do {
            const size_t reads = transport.reads;
            result = endpoint.poll(transport, Status::Pending);
            assert(transport.reads - reads <= 5);
        } while (result == Endpoint::Result::Progress);
        assert(result == Endpoint::Result::Queued && transport.position == request.size());
        transport.blocked = true;
        assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::Idle);
        assert(transport.position == request.size() && transport.output.empty());
        transport.blocked = false;
        char expected[128];
        const char *layout = device == Endpoint::Device::Meter ? "meter-v1" : "rotator-v1";
        assert(RFPM_RecoveryStatus::response(request.data(), request.size(), layout, mac,
                                             Status::Pending, expected, sizeof expected));
        const std::string full_response = std::string(expected) + "\n";
        while (transport.output.size() < full_response.size()) {
            const size_t writes = transport.writes;
            assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::Progress);
            assert(transport.writes - writes <= 3);
            assert(transport.position == request.size());
        }
        assert(transport.output == full_response);
        do {
            result = endpoint.poll(transport, Status::Ready);
        } while (result == Endpoint::Result::Progress);
        assert(result == Endpoint::Result::Queued && transport.position == request.size() * 2);
    }
    {
        Endpoint endpoint(Endpoint::Device::Meter, mac);
        FakeTransport transport;
        transport.input = std::string(65, 'x') + request + "RESTORE\n" + request;
        size_t rejections = 0, queued = 0;
        while (transport.position < transport.input.size()) {
            const auto result = endpoint.poll(transport, Status::Ready);
            if (result == Endpoint::Result::Rejected) ++rejections;
            else if (result == Endpoint::Result::Queued) ++queued;
            else assert(result == Endpoint::Result::Progress);
        }
        assert(rejections == 2 && queued == 1);
    }
    {
        Endpoint endpoint(Endpoint::Device::Meter, mac);
        FakeTransport transport;
        transport.input = "RFPM_RECOVERY_V1,invalid\n";
        Endpoint::Result result;
        do {
            result = endpoint.poll(transport, Status::Ready);
        } while (result == Endpoint::Result::Progress);
        assert(result == Endpoint::Result::Queued);
        while (endpoint.poll(transport, Status::Ready) == Endpoint::Result::Progress) {}
        const char body[] = "RFPM_RECOVERY_V1,ERROR";
        char expected[64];
        std::snprintf(expected, sizeof expected, "%s,%08lx\n", body,
                      static_cast<unsigned long>(RFPM_RecoveryStatus::crc32(body, sizeof body - 1)));
        assert(transport.output == expected);
    }
    {
        Endpoint endpoint(Endpoint::Device::Meter, mac);
        FakeTransport transport;
        transport.input = request;
        transport.fail_read = true;
        assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::TransportError);
        transport.fail_read = false;
        assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::TransportError);
        endpoint.reset();
        Endpoint::Result result;
        do {
            result = endpoint.poll(transport, Status::Ready);
        } while (result == Endpoint::Result::Progress);
        assert(result == Endpoint::Result::Queued);
        transport.fail_write = true;
        assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::TransportError);
        transport.fail_write = false;
        assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::TransportError);
        transport.input.clear();
        transport.position = 0;
        endpoint.reset();
        assert(endpoint.poll(transport, Status::Ready) == Endpoint::Result::Idle);
    }
}
