#ifndef UDP_TELEMETRY_HPP
#define UDP_TELEMETRY_HPP

#include <cstdint>
#include <string>

namespace Network {

class UdpTelemetrySender {
public:
    UdpTelemetrySender(const std::string& host = "127.0.0.1", uint16_t port = 8080);
    ~UdpTelemetrySender();

    UdpTelemetrySender(const UdpTelemetrySender&) = delete;
    UdpTelemetrySender& operator=(const UdpTelemetrySender&) = delete;

    bool is_ready() const { return fd_ >= 0; }
    bool send_json(const std::string& json_payload) const;

private:
    int fd_ = -1;
    std::string host_;
    uint16_t port_;
    void* addr_ = nullptr;
};

} // namespace Network

#endif // UDP_TELEMETRY_HPP
