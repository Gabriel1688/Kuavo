#include "UdpServer.h"
#include "common/Config.h"
#include "common/ThreadPolicy.h"
#include "spdlog/fmt/ranges.h"
#include "spdlog/spdlog.h"
#include "utility/Utility.h"
#include <array>
#include <cmath>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sys/epoll.h>

bool UdpServer::init(const std::string address, uint16_t localPort, uint16_t remotePort) {
    // bind socket to UDP Server port.
    m_sockfd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    int status = inet_aton(address.c_str(), &m_server.sin_addr);
    if (!status) {
        // if hostname is not in IP strings and dots format, try resolve it
        struct hostent *host;
        struct in_addr **addrList;
        if ((host = gethostbyname(address.c_str())) == nullptr) {
            throw std::runtime_error("Failed to resolve hostname");
        }
        addrList = (struct in_addr **) host->h_addr_list;
        m_server.sin_addr = *addrList[0];
    }
    m_server.sin_family = AF_INET;
    m_server.sin_port = htons(localPort);
    status = bind(m_sockfd, (struct sockaddr *) &m_server, sizeof(m_server));
    if (status == -1) {
        SPDLOG_ERROR("Error binding socket to local address {}:{}, errno:{}.", address, localPort, strerror(errno));
        m_isClosed = true;
        return false;
    }
    /* Disable socket blocking */
    fcntl(m_sockfd, F_SETFL, O_NONBLOCK);

    /* Initialize the UDP client for left right leg*/
    const auto &cfg = Config::instance().udp();
    inet_aton(cfg.clientIpLeft.c_str(), &m_clientLeft.sin_addr);
    m_clientLeft.sin_family = AF_INET;
    m_clientLeft.sin_port = htons(remotePort);

    inet_aton(cfg.clientIpRight.c_str(), &m_clientRight.sin_addr);
    m_clientRight.sin_family = AF_INET;
    m_clientRight.sin_port = htons(remotePort);

    m_isClosed = false;
    SPDLOG_INFO("UdpServer[{}] listening on port {}, remote port {}", m_serverId, localPort, remotePort);
    return true;
}

void UdpServer::start() {
    const auto &udpCfg = Config::instance().udp();
    int localPort = udpCfg.baseLocalPort + m_serverId * 2;
    int remotePort = udpCfg.baseRemotePort + m_serverId * 2;
    if (init(udpCfg.serverIp, localPort, remotePort) == false) {
        SPDLOG_ERROR("Failed to initialize sockets for UdpServer[{}]", m_serverId);
    } else {
        pthread_attr_t attr;
        pthread_attr_init(&attr);
        pthread_attr_setstacksize(&attr, 128 * 1024);
        int rc = pthread_create(&m_threadId, &attr, EntryOfThread, this);
        pthread_attr_destroy(&attr);
        if (rc != 0) {
            SPDLOG_ERROR("Failed to initialize thread for UdpServer[{}]", m_serverId);
        } else {
            m_threadStarted = true;
            
            // Set thread name for debugging
            char thread_name[32];
            snprintf(thread_name, sizeof(thread_name), "udp-server-%d", m_serverId);
            pthread_setname_np(m_threadId, thread_name);
            
            struct sched_param param{};
            param.sched_priority = 88;
            int ret = pthread_setschedparam(m_threadId, SCHED_FIFO, &param);
            if (ret != 0) {
                SPDLOG_WARN("UdpServer[{}]: failed to set SCHED_FIFO/88: {}",
                            m_serverId, strerror(ret));
            } else {
                SPDLOG_INFO("UdpServer[{}]: SCHED_FIFO priority 88", m_serverId);
            }

            // Pin this UdpServer instance to the leg's real-time core.
            ThreadPolicy::Role role = (m_serverId == 0)
                ? ThreadPolicy::Role::UdpServerLeft
                : ThreadPolicy::Role::UdpServerRight;
            int cpu = ThreadPolicy::cpuFor(role);
            if (!ThreadPolicy::pinThread(m_threadId, role)) {
                SPDLOG_WARN("UdpServer[{}]: failed to pin thread to CPU {}: {}",
                            m_serverId, cpu, strerror(errno));
            } else {
                SPDLOG_INFO("UdpServer[{}]: pinned to CPU {}", m_serverId, cpu);
            }
        }
    }
}

/*static*/
void *UdpServer::EntryOfThread(void *argv) {
    UdpServer *server = static_cast<UdpServer *>(argv);
    server->run();
    return (void *) server;
}

void UdpServer::sendMsg(CANFrameId frameId, const uint8_t *data, uint8_t dataSize, bool reply,
                        __attribute__((unused)) int32_t *status) {
    sockaddr_in *client = getClientAddrByDeviceId(frameId.deviceId);
    CANFrame frame;
    frame.modify(frameId.forwardCANId, data, dataSize);
    auto p = reinterpret_cast<const uint8_t *>(&frame);
    SPDLOG_TRACE("<------ {:04x} : {:#04x}", frame.FrameId, fmt::join(p, p + 13, " "));

    // Register pending reply BEFORE sending to prevent race with receive thread
    if (reply) {
        std::scoped_lock lock(m_frameIdsMutex);
        auto it = m_frameIds.find(frameId.replyCANId);
        if (it != m_frameIds.end()) {
            // Overwrite stale entry — previous reply was never consumed (timeout or lost)
            SPDLOG_WARN("sendMsg: overwriting stale pending reply for device={} replyCANId={:04x} (old handle={}, new handle={})",
                        frameId.deviceId, frameId.replyCANId, it->second, frameId.hanlde);
            it->second = frameId.hanlde;
        } else {
            m_frameIds.insert(std::make_pair(frameId.replyCANId, frameId.hanlde));
            SPDLOG_INFO("sendMsg: registered pending reply for device={} replyCANId={:04x} handle={}",
                        frameId.deviceId, frameId.replyCANId, frameId.hanlde);
        }
    }

    const size_t numBytesSent = sendto(m_sockfd, (uint8_t *) &frame, 13, 0, (struct sockaddr *) client, sizeof(m_server));
    if (numBytesSent < dataSize) {
        // Remove pending reply on send failure
        if (reply) {
            std::scoped_lock lock(m_frameIdsMutex);
            m_frameIds.erase(frameId.replyCANId);
        }
        if (numBytesSent <= 0) {
            SPDLOG_ERROR("Failed to send data to client, error : {} ", strerror(errno));
        } else {
            SPDLOG_ERROR("Only {} bytes out of {} was sent to client", numBytesSent, dataSize);
        }
    }
}

void UdpServer::subscribe(const int32_t deviceId, const client_observer_t<uint8_t> &observer) {
    if (deviceId < 0 || deviceId > MAX_DEVICE_ID) {
        SPDLOG_ERROR("UdpServer::subscribe: deviceId {} out of range [1..{}]", deviceId, MAX_DEVICE_ID);
        return;
    }
    std::lock_guard<std::mutex> lock(m_subscribersMtx);
    m_subscribers[deviceId] = observer;
    m_subscriberActive[deviceId].store(true, std::memory_order_release);
}

sockaddr_in *UdpServer::getClientAddrByDeviceId(int deviceId) {
    if (deviceId < 0 || deviceId > MAX_DEVICE_ID || m_deviceIPs[deviceId] == nullptr) {
        SPDLOG_ERROR("Device with device ID {:d} does not exist", deviceId);
        return nullptr;
    }
    return m_deviceIPs[deviceId];
}

void UdpServer::bindDevicesToServer(int deviceId) {
    if (deviceId < 0 || deviceId > MAX_DEVICE_ID) {
        SPDLOG_ERROR("UdpServer::bindDevicesToServer: deviceId {} out of range [1..{}]", deviceId, MAX_DEVICE_ID);
        return;
    }
    std::lock_guard<std::mutex> lock(m_subscribersMtx);
    if (deviceId < Config::instance().motor().maxCanDevice) {
        m_deviceIPs[deviceId] = &m_clientLeft;
    } else {
        m_deviceIPs[deviceId] = &m_clientRight;
    }
}

/*
 * Publish message to observer.
 */
void UdpServer::dispatchMessage(const CANFrame &frame, size_t msgSize) {
    auto FrameId = __builtin_bswap32(frame.FrameId);

    // Parameter query response path (CAN ID 0x7FF, D[2] == 0x33 or 0x55).
    // Update the lock-free MotorParamCache for the Composer's 400 Hz reads,
    // and also deliver the response to the per-motor subscriber so that
    // Motor::getParam() works for RIDs that are not cached there.
    if (FrameId == 0x7ff && (frame.data[2] == 0x33 || frame.data[2] == 0x55)) {
        const uint16_t canId = static_cast<uint16_t>(frame.data[0]) |
                              (static_cast<uint16_t>(frame.data[1]) << 8);
        const int32_t deviceId = static_cast<int32_t>(canId);

        if (m_paramCache != nullptr) {
            const uint8_t rid = frame.data[3];
            double value;
            if ((7 <= rid && rid <= 10) || (13 <= rid && rid <= 16) || (35 <= rid && rid <= 36)) {
                value = static_cast<double>(utility::uint8sToUint32(frame.data[4], frame.data[5], frame.data[6], frame.data[7]));
            } else {
                const std::array<uint8_t, 4> floatBytes = {frame.data[4], frame.data[5], frame.data[6], frame.data[7]};
                value = static_cast<double>(utility::uint8sToFloat(floatBytes));
            }

            constexpr uint8_t RID_BUS_VOLTAGE = 0x50;
            constexpr uint8_t RID_BUS_CURRENT = 0x51;
            constexpr uint8_t RID_REFLECTED_ROTOR_INERTIA = 0x52;

            const size_t cacheIndex = static_cast<size_t>(deviceId) - 1;
            if (cacheIndex < mercury::MotorParamCache::NUM_MOTORS) {
                if (rid == RID_BUS_VOLTAGE) {
                    m_paramCache->store_bus_voltage(cacheIndex, value);
                } else if (rid == RID_BUS_CURRENT) {
                    m_paramCache->store_bus_current(cacheIndex, value);
                } else if (rid == RID_REFLECTED_ROTOR_INERTIA) {
                    m_paramCache->store_reflected_rotor_inertia(cacheIndex, value);
                }
            }

            SPDLOG_TRACE("param-cache --> {:04x} motor={} rid={:02x} value={}",
                         frame.FrameId, deviceId, rid, value);
        } else {
            static std::atomic<bool> warned = false;
            if (!warned.exchange(true)) {
                SPDLOG_WARN("UdpServer[{}]: parameter response received but MotorParamCache is not set; delivering to Motor callback only", m_serverId);
            }
        }

        // Consume any pending reply keyed by the expected response CAN ID
        // (masterId = deviceId + 0x10) and signal its event.
        {
            std::scoped_lock lock(m_frameIdsMutex);
            auto itmap = m_frameIds.find(deviceId + 0x10);
            if (itmap != m_frameIds.end()) {
                auto handle = itmap->second;
                m_frameIds.erase(itmap);
                std::scoped_lock canLock(canHandlesMutex);
                if (m_canHandles) {
                    auto canIt = m_canHandles->find(handle);
                    if (canIt != m_canHandles->end()) {
                        auto storage = canIt->second;
                        storage->replyEvent.set();
                    }
                }
            }
        }

        // Deliver to the motor subscriber so Motor::getParam() works for all RIDs.
        if (deviceId >= 0 && deviceId <= MAX_DEVICE_ID &&
            m_subscriberActive[deviceId].load(std::memory_order_acquire)) {
            auto handler = m_subscribers[deviceId].packetHandler;
            auto handler_ctx = m_subscribers[deviceId].packetCtx;
            if (handler) {
                handler(handler_ctx, frame.data, 8);
            }
        }

        return;
    }

    if (FrameId == 0x7ff) {
        FrameId = frame.data[0];// overwrite it with the real canId because data[0] is the low byte of CAN ID.
    }

    // Try pending reply lookup first (release lock before callback)
    void (*handler)(void*, const uint8_t*, size_t) = nullptr;
    void* handler_ctx = nullptr;
    std::shared_ptr<CANStorage> storage;
    {
        std::scoped_lock lock(m_frameIdsMutex);
        auto itmap = m_frameIds.find(FrameId);
        if (itmap != m_frameIds.end()) {
            auto handle = itmap->second;
            m_frameIds.erase(itmap);// always consume the pending reply entry
            SPDLOG_DEBUG("dispatchMessage: pending reply consumed for FrameId={:04x} handle={}", FrameId, handle);
            {
                std::scoped_lock canLock(canHandlesMutex);
                auto canIt = m_canHandles->find(handle);
                if (canIt == m_canHandles->end()) {
                    SPDLOG_WARN("dispatchMessage: handle {} not found in m_canHandles", handle);
                    return;
                }
                storage = canIt->second;
            }
            auto devId = storage->deviceId;
            if (devId >= 0 && devId <= MAX_DEVICE_ID &&
                m_subscriberActive[devId].load(std::memory_order_acquire)) {
                handler     = m_subscribers[devId].packetHandler;
                handler_ctx = m_subscribers[devId].packetCtx;
            }
        } else {
            SPDLOG_DEBUG("dispatchMessage: no pending reply for FrameId={:04x}, m_frameIds size={}", FrameId, m_frameIds.size());
        }
    }

    if (handler) {
        handler(handler_ctx, frame.data, 8);
        storage->replyEvent.set();
        auto pr = reinterpret_cast<const uint8_t *>(&frame);
        SPDLOG_TRACE("------> {:04x} : {:#04x}", frame.FrameId, fmt::join(pr, pr + 13, " "));
        return;
    }

    // No pending reply - deliver to subscriber by deriving deviceId from masterId
    // DAMIAO protocol: response CAN ID (masterId) = deviceId + 0x10
    int32_t derivedDeviceId = static_cast<int32_t>(FrameId) - 0x10;
    if (derivedDeviceId >= 0 && derivedDeviceId <= MAX_DEVICE_ID &&
        m_subscriberActive[derivedDeviceId].load(std::memory_order_acquire)) {
        handler     = m_subscribers[derivedDeviceId].packetHandler;
        handler_ctx = m_subscribers[derivedDeviceId].packetCtx;
    }

    if (handler) {
        handler(handler_ctx, frame.data, 8);
        auto pr = reinterpret_cast<const uint8_t *>(&frame);
        SPDLOG_TRACE("unsolicited --> {:04x} : {:#04x}", frame.FrameId, fmt::join(pr, pr + 13, " "));
    } else {
        auto pd = reinterpret_cast<const uint8_t *>(&frame);
        SPDLOG_TRACE("drop--> {:04x} : {:#04x}", frame.FrameId, fmt::join(pd, pd + 13, " "));
    }
}

void UdpServer::run() {
    /* Initialize variables for epoll */
    struct epoll_event ev;
    int epfd = epoll_create(2);
    ev.data.fd = m_sockfd;
    ev.events = EPOLLIN;
    epoll_ctl(epfd, EPOLL_CTL_ADD, m_sockfd, &ev);

    struct epoll_event events[1];
    SPDLOG_INFO("UdpServer ::receiveTask is running.");
    while (!m_isClosed) {
        int ready = epoll_wait(epfd, events, 1, 100 /* 100ms timeout */);
        if (ready < 0) {
            if (errno == EINTR)
                continue;
            perror("epoll_wait error.");
            return;
        }
        if (ready == 0) continue; // timeout, no data
        for (int i = 0; i < ready; i++) {
            if (events[i].data.fd == m_sockfd) {
                CANFrame frame;
                const size_t length = recvfrom(m_sockfd, (uint8_t *) &frame, sizeof(frame) - 1, 0, nullptr, nullptr);
                if (length < 1) {
                    if (length == 0) {
                        SPDLOG_INFO("receive empty package");
                    } else {
                        SPDLOG_ERROR("Failed to receive data {}", strerror(errno));
                    }
                } else {
                    dispatchMessage(frame, length);
                }
            }
        }
    }
}

bool UdpServer::close() {
    if (m_isClosed.exchange(true)) {
        return false;  // already closed (or never opened)
    }
    if (m_threadStarted) {
        void *result;
        if (pthread_join(m_threadId, &result) != 0) {
            SPDLOG_ERROR("Failed to join UdpServer[{}] thread.", m_serverId);
        }
        m_threadStarted = false;
    }
    if (m_sockfd >= 0) {
        if (::close(m_sockfd) == -1) {
            SPDLOG_ERROR("failed to close socket, error:{} ", strerror(errno));
            return false;
        }
        m_sockfd = -1;
    }
    return true;
}
