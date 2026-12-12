#pragma once

#include "CanTransport.h"
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

/**
 * CAN frames over a Linux SocketCAN interface (PF_CAN / CAN_RAW), e.g. the
 * MCP2518FD channels of the Waveshare 2-CH CAN FD HAT exposed as can0/can1.
 *
 * - Classic CAN only (no CAN_RAW_FD_FRAMES).
 * - Optional CAN_RAW_FILTER on an exact list of IDs so a bus shared with the
 *   IMU never delivers IMU frames to the motor consumer and vice versa.
 * - CAN_RAW_ERR_FILTER so bus-off / error-passive reach the application as
 *   CanMsg::is_error frames (needs `berr-reporting on` on the interface).
 * - Kernel receive timestamps (SO_TIMESTAMPNS), converted to CLOCK_MONOTONIC
 *   so they compare directly with mercury::get_monotonic_ns().
 * - Receive queue at the kernel default size; overflow drops are counted via
 *   SO_RXQ_OVFL and exposed through rxDropped() rather than hidden by a big buffer.
 * - Non-blocking: send() never waits; a full txqueue is reported as failure.
 * - Kernel loopback stays on (other local sockets see our frames; the filter
 *   drops what they do not want); receiving our own frames is off.
 */
class SocketCanTransport final : public CanTransport {
public:
    /**
     * @param busId     bus index for logging
     * @param ifname    interface name, e.g. "can0"
     * @param acceptIds exact CAN IDs to receive; empty = receive everything
     */
    SocketCanTransport(int busId, std::string ifname, std::vector<uint32_t> acceptIds);
    ~SocketCanTransport() override { close(); }

    bool open() override;
    void close() override;
    int fd() const override { return m_fd; }
    bool send(const CanMsg &msg) override;
    int recv(CanMsg *out, int max) override;
    const char *name() const override { return m_ifname.c_str(); }

    /// Frames refused by the kernel on send (ENOBUFS/EAGAIN).
    uint64_t sendErrors() const { return m_sendErrors; }
    /// Frames the kernel dropped because this socket's receive queue was full (SO_RXQ_OVFL).
    uint64_t rxDropped() const override { return m_rxDropped.load(std::memory_order_relaxed); }

private:
    int m_busId;
    std::string m_ifname;
    std::vector<uint32_t> m_acceptIds;
    int m_fd = -1;
    uint64_t m_sendErrors = 0;
    std::atomic<uint32_t> m_rxDropped{0};
    uint64_t m_dropLogs = 0;
};
