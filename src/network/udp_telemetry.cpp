#include "network/udp_telemetry.hpp"
#include <cstring>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace Network {

UdpTelemetrySender::UdpTelemetrySender(const std::string& host, uint16_t port)
    : host_(host), port_(port) {
#if !defined(_WIN32)
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ >= 0) {
        auto* sa = new sockaddr_in();
        std::memset(sa, 0, sizeof(*sa));
        sa->sin_family = AF_INET;
        sa->sin_port = htons(port_);
        ::inet_pton(AF_INET, host_.c_str(), &sa->sin_addr);
        addr_ = sa;
    }
#else
    (void)host_;
    (void)port_;
#endif
}

UdpTelemetrySender::~UdpTelemetrySender() {
#if !defined(_WIN32)
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    delete static_cast<sockaddr_in*>(addr_);
    addr_ = nullptr;
#endif
}

bool UdpTelemetrySender::send_json(const std::string& json_payload) const {
#if !defined(_WIN32)
    if (fd_ < 0 || !addr_) {
        return false;
    }
    const auto* sa = static_cast<const sockaddr*>(addr_);
    const ssize_t sent = ::sendto(
        fd_,
        json_payload.c_str(),
        json_payload.size(),
        MSG_DONTWAIT,
        sa,
        sizeof(sockaddr_in));
    return sent == static_cast<ssize_t>(json_payload.size());
#else
    (void)json_payload;
    return false;
#endif
}

} // namespace Network
