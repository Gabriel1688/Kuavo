#include "SocketCanTransport.h"
#include "../../include/mercury_shm.h"
#include "spdlog/spdlog.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

SocketCanTransport::SocketCanTransport(int busId, std::string ifname, std::vector<uint32_t> acceptIds)
    : m_busId(busId), m_ifname(std::move(ifname)), m_acceptIds(std::move(acceptIds)) {}

bool SocketCanTransport::open() {
    if (m_fd >= 0) {
        return true;
    }
    int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        SPDLOG_ERROR("CanBus[{}] {}: socket(PF_CAN) failed: {}", m_busId, m_ifname, strerror(errno));
        return false;
    }

    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, m_ifname.c_str(), IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        SPDLOG_ERROR("CanBus[{}]: interface '{}' does not exist ({}). Create or check it with: ip link show {}",
                     m_busId, m_ifname, strerror(errno), m_ifname);
        ::close(fd);
        return false;
    }
    const int ifindex = ifr.ifr_ifindex;

    if (ioctl(fd, SIOCGIFFLAGS, &ifr) == 0 && !(ifr.ifr_flags & IFF_UP)) {
        SPDLOG_ERROR("CanBus[{}]: interface '{}' is down. Bring it up with: "
                     "ip link set {} type can bitrate 1000000 restart-ms 100 berr-reporting on && ip link set up {}",
                     m_busId, m_ifname, m_ifname, m_ifname);
        ::close(fd);
        return false;
    }

    // Receive only what this bus's consumers care about.
    if (!m_acceptIds.empty()) {
        std::vector<struct can_filter> filters;
        filters.reserve(m_acceptIds.size());
        for (uint32_t id : m_acceptIds) {
            struct can_filter f{};
            f.can_id = id & CAN_SFF_MASK;
            f.can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;  // exact standard ID, data frames only
            filters.push_back(f);
        }
        if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                       static_cast<socklen_t>(filters.size() * sizeof(struct can_filter))) < 0) {
            SPDLOG_WARN("CanBus[{}] {}: CAN_RAW_FILTER failed, receiving all IDs: {}", m_busId, m_ifname, strerror(errno));
        }
    }

    // Bus state changes as error frames.
    const can_err_mask_t errMask = CAN_ERR_BUSOFF | CAN_ERR_CRTL | CAN_ERR_RESTARTED;
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errMask, sizeof(errMask)) < 0) {
        SPDLOG_WARN("CanBus[{}] {}: CAN_RAW_ERR_FILTER failed: {}", m_busId, m_ifname, strerror(errno));
    }

    // Keep the kernel default loopback ON: it is what lets other sockets on this
    // host (simulators on vcan, candump, the IMU reader on a shared channel) see
    // our frames; the ID filter already discards what they do not want. Only
    // our own transmissions are suppressed on this socket.
    int off = 0;
    setsockopt(fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &off, sizeof(off));

    int on = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) < 0) {
        SPDLOG_WARN("CanBus[{}] {}: SO_TIMESTAMPNS failed, using host receive time: {}", m_busId, m_ifname, strerror(errno));
    }

    // Receive buffer stays at the kernel default (208 KiB, about 240 frames or
    // 200 ms of one bus). Feedback older than the 100 ms staleness threshold is
    // useless for control, so a stalled consumer should show up as drops, not as
    // seconds of old data. SO_RXQ_OVFL makes the kernel report the drop count.
    int rcvbuf = 0;
    socklen_t optlen = sizeof(rcvbuf);
    getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, &optlen);
    if (setsockopt(fd, SOL_SOCKET, SO_RXQ_OVFL, &on, sizeof(on)) < 0) {
        SPDLOG_WARN("CanBus[{}] {}: SO_RXQ_OVFL failed, receive drops will not be counted: {}", m_busId, m_ifname, strerror(errno));
    }

    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifindex;
    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
        SPDLOG_ERROR("CanBus[{}] {}: bind failed: {}", m_busId, m_ifname, strerror(errno));
        ::close(fd);
        return false;
    }

    fcntl(fd, F_SETFL, O_NONBLOCK);
    m_fd = fd;
    SPDLOG_INFO("CanBus[{}] transport {} open (ifindex {}, {} accepted IDs, error frames on, rcvbuf {} KiB)",
                m_busId, m_ifname, ifindex, m_acceptIds.size(), rcvbuf / 1024);
    return true;
}

void SocketCanTransport::close() {
    if (m_fd >= 0) {
        ::close(m_fd);
        m_fd = -1;
    }
}

bool SocketCanTransport::send(const CanMsg &msg) {
    if (m_fd < 0) {
        return false;
    }
    struct can_frame frame{};
    frame.can_id = msg.id & CAN_SFF_MASK;
    frame.len = msg.len > 8 ? 8 : msg.len;
    std::memcpy(frame.data, msg.data, frame.len);

    const ssize_t n = ::write(m_fd, &frame, sizeof(frame));
    if (n != static_cast<ssize_t>(sizeof(frame))) {
        // ENOBUFS: txqueuelen full (bus stalled or overloaded); never block the control thread.
        if ((m_sendErrors++ % 1000) == 0) {
            SPDLOG_ERROR("CanBus[{}] {}: write failed ({} so far): {}", m_busId, m_ifname,
                         m_sendErrors, n < 0 ? strerror(errno) : "short write");
        }
        return false;
    }
    return true;
}

int SocketCanTransport::recv(CanMsg *out, int max) {
    // Kernel timestamps are CLOCK_REALTIME; convert to CLOCK_MONOTONIC with an
    // offset sampled once per batch so they compare with get_monotonic_ns().
    struct timespec rt{}, mono{};
    clock_gettime(CLOCK_REALTIME, &rt);
    clock_gettime(CLOCK_MONOTONIC, &mono);
    const int64_t rt_ns = static_cast<int64_t>(rt.tv_sec) * 1'000'000'000LL + rt.tv_nsec;
    const int64_t mono_ns = static_cast<int64_t>(mono.tv_sec) * 1'000'000'000LL + mono.tv_nsec;
    const int64_t realToMono = mono_ns - rt_ns;

    int n = 0;
    while (n < max) {
        struct can_frame frame{};
        struct iovec iov{};
        iov.iov_base = &frame;
        iov.iov_len = sizeof(frame);
        alignas(struct cmsghdr) char control[CMSG_SPACE(sizeof(struct timespec)) + CMSG_SPACE(sizeof(uint32_t))];
        struct msghdr mh{};
        mh.msg_iov = &iov;
        mh.msg_iovlen = 1;
        mh.msg_control = control;
        mh.msg_controllen = sizeof(control);

        const ssize_t len = ::recvmsg(m_fd, &mh, 0);
        if (len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            if (errno == EINTR) {
                continue;
            }
            SPDLOG_ERROR("CanBus[{}] {}: recvmsg failed: {}", m_busId, m_ifname, strerror(errno));
            return n > 0 ? n : -1;
        }
        if (len < static_cast<ssize_t>(sizeof(struct can_frame))) {
            continue;  // not a classic frame (would be CAN FD if enabled); ignore
        }

        CanMsg &m = out[n++];
        m.rx_ns = static_cast<uint64_t>(mono_ns);
        for (struct cmsghdr *c = CMSG_FIRSTHDR(&mh); c != nullptr; c = CMSG_NXTHDR(&mh, c)) {
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SO_TIMESTAMPNS) {
                struct timespec ts;
                std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
                const int64_t t = static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec + realToMono;
                m.rx_ns = t > 0 ? static_cast<uint64_t>(t) : static_cast<uint64_t>(mono_ns);
            } else if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SO_RXQ_OVFL) {
                uint32_t dropped;  // cumulative count of frames the kernel dropped on this socket
                std::memcpy(&dropped, CMSG_DATA(c), sizeof(dropped));
                if (dropped != m_rxDropped.load(std::memory_order_relaxed)) {
                    m_rxDropped.store(dropped, std::memory_order_relaxed);
                    if ((m_dropLogs++ % 100) == 0) {
                        SPDLOG_WARN("CanBus[{}] {}: kernel dropped frames, receive queue overflow (total {})", m_busId, m_ifname, dropped);
                    }
                }
            }
        }

        if (frame.can_id & CAN_ERR_FLAG) {
            m.is_error = true;
            m.id = frame.can_id & CAN_ERR_MASK;  // error class bits (CAN_ERR_BUSOFF, CAN_ERR_CRTL, ...)
        } else {
            m.is_error = false;
            m.id = frame.can_id & CAN_SFF_MASK;
        }
        m.len = frame.len > 8 ? 8 : frame.len;
        std::memset(m.data, 0, sizeof(m.data));
        std::memcpy(m.data, frame.data, m.len);
    }
    return n;
}
