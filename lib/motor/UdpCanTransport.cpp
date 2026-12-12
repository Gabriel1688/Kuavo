#include "UdpCanTransport.h"
#include "../../include/mercury_shm.h"
#include "spdlog/spdlog.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

UdpCanTransport::UdpCanTransport(int busId, std::string localIp, uint16_t localPort,
                                 std::string remoteIp, uint16_t remotePort)
    : m_busId(busId),
      m_localIp(std::move(localIp)),
      m_localPort(localPort),
      m_remoteIp(std::move(remoteIp)),
      m_remotePort(remotePort) {
    m_name = "udp:" + std::to_string(m_localPort) + "->" + m_remoteIp + ":" + std::to_string(m_remotePort);
}

static bool resolve(const std::string &host, in_addr *out) {
    if (inet_aton(host.c_str(), out)) {
        return true;
    }
    // Not dotted-quad: try a hostname lookup.
    struct hostent *he = gethostbyname(host.c_str());
    if (he == nullptr || he->h_addr_list[0] == nullptr) {
        return false;
    }
    *out = *reinterpret_cast<in_addr *>(he->h_addr_list[0]);
    return true;
}

bool UdpCanTransport::open() {
    if (m_fd >= 0) {
        return true;
    }
    int fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        SPDLOG_ERROR("CanBus[{}] {}: socket() failed: {}", m_busId, m_name, strerror(errno));
        return false;
    }

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(m_localPort);
    if (!resolve(m_localIp, &local.sin_addr)) {
        SPDLOG_ERROR("CanBus[{}] {}: cannot resolve local address '{}'", m_busId, m_name, m_localIp);
        ::close(fd);
        return false;
    }

    int optval = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &optval, sizeof(optval));

    if (::bind(fd, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) {
        SPDLOG_ERROR("CanBus[{}] {}: bind({}:{}) failed: {}", m_busId, m_name,
                     m_localIp, m_localPort, strerror(errno));
        ::close(fd);
        return false;
    }

    m_remote = sockaddr_in{};
    m_remote.sin_family = AF_INET;
    m_remote.sin_port = htons(m_remotePort);
    if (!resolve(m_remoteIp, &m_remote.sin_addr)) {
        SPDLOG_ERROR("CanBus[{}] {}: cannot resolve remote address '{}'", m_busId, m_name, m_remoteIp);
        ::close(fd);
        return false;
    }

    fcntl(fd, F_SETFL, O_NONBLOCK);
    m_fd = fd;
    SPDLOG_INFO("CanBus[{}] transport {} open (listening {}:{}, bridge {}:{})",
                m_busId, m_name, m_localIp, m_localPort, m_remoteIp, m_remotePort);
    return true;
}

void UdpCanTransport::close() {
    if (m_fd >= 0) {
        if (::close(m_fd) == -1) {
            SPDLOG_ERROR("CanBus[{}] {}: close() failed: {}", m_busId, m_name, strerror(errno));
        }
        m_fd = -1;
    }
}

bool UdpCanTransport::send(const CanMsg &msg) {
    if (m_fd < 0) {
        return false;
    }
    uint8_t frame[kWireFrameSize];
    frame[0] = 0x08;  // DLC byte as the bridge expects it; always a full 8-byte payload on the wire
    const uint32_t idBE = __builtin_bswap32(msg.id);
    std::memcpy(frame + 1, &idBE, sizeof(idBE));
    std::memset(frame + 5, 0, 8);
    const size_t n = msg.len > 8 ? 8 : msg.len;
    std::memcpy(frame + 5, msg.data, n);

    const ssize_t sent = ::sendto(m_fd, frame, sizeof(frame), 0,
                                  reinterpret_cast<const sockaddr *>(&m_remote), sizeof(m_remote));
    if (sent != static_cast<ssize_t>(sizeof(frame))) {
        // Log the first failure and then every 1000th so a dead bridge cannot flood the log at 200 Hz.
        if ((m_sendErrors++ % 1000) == 0) {
            if (sent < 0) {
                SPDLOG_ERROR("CanBus[{}] {}: sendto failed ({} so far): {}", m_busId, m_name,
                             m_sendErrors, strerror(errno));
            } else {
                SPDLOG_ERROR("CanBus[{}] {}: short send, {} of {} bytes", m_busId, m_name, sent, sizeof(frame));
            }
        }
        return false;
    }
    return true;
}

int UdpCanTransport::recv(CanMsg *out, int max) {
    int n = 0;
    while (n < max) {
        uint8_t buf[32];
        const ssize_t len = ::recvfrom(m_fd, buf, sizeof(buf), 0, nullptr, nullptr);
        if (len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;  // drained
            }
            if (errno == EINTR) {
                continue;
            }
            SPDLOG_ERROR("CanBus[{}] {}: recvfrom failed: {}", m_busId, m_name, strerror(errno));
            return n > 0 ? n : -1;
        }
        if (len < static_cast<ssize_t>(kWireFrameSize)) {
            if ((m_shortFrames++ % 1000) == 0) {
                SPDLOG_WARN("CanBus[{}] {}: dropped {}-byte datagram, expected {} ({} so far)",
                            m_busId, m_name, len, kWireFrameSize, m_shortFrames);
            }
            continue;
        }
        CanMsg &m = out[n++];
        uint32_t idBE;
        std::memcpy(&idBE, buf + 1, sizeof(idBE));
        m.id = __builtin_bswap32(idBE);
        const uint8_t dlc = buf[0] & 0x0F;
        m.len = (dlc >= 1 && dlc <= 8) ? dlc : 8;
        std::memcpy(m.data, buf + 5, 8);
        m.rx_ns = mercury::get_monotonic_ns();
        m.is_error = false;
    }
    return n;
}
