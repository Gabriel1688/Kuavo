#pragma once

#include <cstddef>
#include <cstdint>

/**
 * One classic CAN frame as seen by the application, independent of how it
 * travelled (UDP bridge today, SocketCAN on the Pi's SPI controllers next).
 */
struct CanMsg {
    uint32_t id = 0;        ///< 11-bit standard ID, host byte order (0x7FF = Damiao broadcast)
    uint8_t len = 0;        ///< 0..8 payload bytes valid in data[]
    uint8_t data[8] = {0};
    uint64_t rx_ns = 0;     ///< CLOCK_MONOTONIC receive time; 0 on transmit
    bool is_error = false;  ///< transport-level error frame (bus-off, error-passive, ...)
};

/**
 * Raw frame I/O for one CAN bus.  The CanBus owner handles threading,
 * dispatch, pending replies and subscribers; a transport only moves frames.
 *
 * All methods are called from the owning CanBus: open()/close() from the
 * control thread, recv() from the RX thread, send() from any producer thread.
 * send() and recv() must therefore be safe to call concurrently with each other.
 */
class CanTransport {
public:
    virtual ~CanTransport() = default;

    /// Open the underlying socket.  Returns false (after logging why) on failure.
    virtual bool open() = 0;
    virtual void close() = 0;

    /// Readable file descriptor for epoll; -1 while closed.
    virtual int fd() const = 0;

    /// Non-blocking send of one frame.  Returns false if the frame could not be
    /// queued (EAGAIN / ENOBUFS / socket error); never blocks the caller.
    virtual bool send(const CanMsg &msg) = 0;

    /// Drain up to @p max frames without blocking.  Returns the number of
    /// frames written to @p out, 0 if none were pending, -1 on a socket error.
    virtual int recv(CanMsg *out, int max) = 0;

    /// Short human-readable identity for logs, e.g. "udp:8887->127.0.0.1:8886" or "can0".
    virtual const char *name() const = 0;

    /// Frames the kernel dropped on receive because the consumer fell behind; 0 if unknown.
    virtual uint64_t rxDropped() const { return 0; }
};
