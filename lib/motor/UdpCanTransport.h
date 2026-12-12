#pragma once

#include "CanTransport.h"
#include <netinet/in.h>
#include <string>

/**
 * CAN frames carried over the EByte E810 DTU style UDP bridge.
 *
 * Wire format, 13 bytes per frame, one datagram per frame:
 *   [0]     DLC byte (0x08)
 *   [1..4]  CAN ID, big-endian uint32
 *   [5..12] 8 payload bytes
 *
 * Transitional: kept only until the robot runs on SocketCAN, then removed
 * together with the udp: configuration block.
 */
class UdpCanTransport final : public CanTransport {
public:
    static constexpr size_t kWireFrameSize = 13;

    UdpCanTransport(int busId, std::string localIp, uint16_t localPort,
                    std::string remoteIp, uint16_t remotePort);
    ~UdpCanTransport() override { close(); }

    bool open() override;
    void close() override;
    int fd() const override { return m_fd; }
    bool send(const CanMsg &msg) override;
    int recv(CanMsg *out, int max) override;
    const char *name() const override { return m_name.c_str(); }

private:
    int m_busId;
    std::string m_localIp;
    uint16_t m_localPort;
    std::string m_remoteIp;
    uint16_t m_remotePort;
    std::string m_name;

    int m_fd = -1;
    sockaddr_in m_remote{};
    uint64_t m_sendErrors = 0;
    uint64_t m_shortFrames = 0;
};
