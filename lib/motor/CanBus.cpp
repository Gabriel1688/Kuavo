#include "CanBus.h"
#include "spdlog/fmt/ranges.h"
#include "spdlog/spdlog.h"
#include "utility/Utility.h"
#include <linux/can.h>
#include <linux/can/error.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <sched.h>
#include <sys/epoll.h>

void CanBus::start(std::unique_ptr<CanTransport> transport) {
    if (!transport) {
        SPDLOG_ERROR("CanBus[{}]: start() called without a transport", m_busId);
        return;
    }
    if (!m_isClosed.load(std::memory_order_acquire)) {
        SPDLOG_WARN("CanBus[{}]: already started on {}", m_busId, transportName());
        return;
    }
    m_transport = std::move(transport);
    if (!m_transport->open()) {
        SPDLOG_ERROR("CanBus[{}]: failed to open transport {}", m_busId, m_transport->name());
        return;
    }
    m_isClosed.store(false, std::memory_order_release);

    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 128 * 1024);
    int rc = pthread_create(&m_threadId, &attr, EntryOfThread, this);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        SPDLOG_ERROR("CanBus[{}]: failed to create RX thread: {}", m_busId, strerror(rc));
        m_isClosed.store(true, std::memory_order_release);
        m_transport->close();
        return;
    }
    m_threadStarted = true;

    char thread_name[16];
    snprintf(thread_name, sizeof(thread_name), "can-rx-%d", m_busId);
    pthread_setname_np(m_threadId, thread_name);

    struct sched_param param{};
    param.sched_priority = 88;
    int ret = pthread_setschedparam(m_threadId, SCHED_FIFO, &param);
    if (ret != 0) {
        SPDLOG_WARN("CanBus[{}]: failed to set SCHED_FIFO/88: {}", m_busId, strerror(ret));
    } else {
        SPDLOG_INFO("CanBus[{}]: SCHED_FIFO priority 88", m_busId);
    }
    SPDLOG_INFO("CanBus[{}] started on {}", m_busId, m_transport->name());
}

/*static*/
void *CanBus::EntryOfThread(void *argv) {
    auto *bus = static_cast<CanBus *>(argv);
    bus->run();
    return argv;
}

void CanBus::sendMsg(CANFrameId frameId, const uint8_t *data, uint8_t dataSize, bool reply,
                     __attribute__((unused)) int32_t *status) {
    if (m_isClosed.load(std::memory_order_acquire)) {
        m_txFailures.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (frameId.deviceId > MAX_DEVICE_ID ||
        !m_deviceBound[frameId.deviceId].load(std::memory_order_acquire)) {
        SPDLOG_ERROR("CanBus[{}]: device ID {:d} is not bound to this bus", m_busId, frameId.deviceId);
        return;
    }

    CanMsg msg;
    msg.id = frameId.forwardCANId;
    msg.len = (data == nullptr || dataSize > 8) ? 0 : dataSize;
    if (msg.len > 0) {
        std::memcpy(msg.data, data, msg.len);
    }
    SPDLOG_TRACE("<------ {:04x} : {:#04x}", msg.id, fmt::join(msg.data, msg.data + 8, " "));

    // Register pending reply BEFORE sending to prevent a race with the RX thread.
    if (reply) {
        std::scoped_lock lock(m_frameIdsMutex);
        auto it = m_frameIds.find(frameId.replyCANId);
        if (it != m_frameIds.end()) {
            // Overwrite stale entry: previous reply was never consumed (timeout or lost)
            SPDLOG_WARN("sendMsg: overwriting stale pending reply for device={} replyCANId={:04x} (old handle={}, new handle={})",
                        frameId.deviceId, frameId.replyCANId, it->second, frameId.hanlde);
            it->second = frameId.hanlde;
        } else {
            m_frameIds.insert(std::make_pair(frameId.replyCANId, frameId.hanlde));
            SPDLOG_INFO("sendMsg: registered pending reply for device={} replyCANId={:04x} handle={}",
                        frameId.deviceId, frameId.replyCANId, frameId.hanlde);
        }
    }

    if (m_transport->send(msg)) {
        m_txFrames.fetch_add(1, std::memory_order_relaxed);
    } else {
        m_txFailures.fetch_add(1, std::memory_order_relaxed);
        if (reply) {
            std::scoped_lock lock(m_frameIdsMutex);
            m_frameIds.erase(frameId.replyCANId);
        }
    }
}

void CanBus::subscribe(const int32_t deviceId, const client_observer_t<uint8_t> &observer) {
    if (deviceId < 0 || deviceId > MAX_DEVICE_ID) {
        SPDLOG_ERROR("CanBus::subscribe: deviceId {} out of range [1..{}]", deviceId, MAX_DEVICE_ID);
        return;
    }
    std::lock_guard<std::mutex> lock(m_subscribersMtx);
    m_subscribers[deviceId] = observer;
    m_subscriberActive[deviceId].store(true, std::memory_order_release);
}

void CanBus::bindDevice(int deviceId) {
    if (deviceId < 0 || deviceId > MAX_DEVICE_ID) {
        SPDLOG_ERROR("CanBus::bindDevice: deviceId {} out of range [1..{}]", deviceId, MAX_DEVICE_ID);
        return;
    }
    m_deviceBound[deviceId].store(true, std::memory_order_release);
}

/*
 * Deliver one received frame: parameter-cache path, pending reply, or
 * unsolicited feedback to the subscriber derived from the CAN ID.
 */
void CanBus::dispatch(const CanMsg &msg) {
    if (msg.is_error) {
        m_rxErrorFrames.fetch_add(1, std::memory_order_relaxed);
        updateStateFromErrorFrame(msg);
        return;
    }
    m_rxFrames.fetch_add(1, std::memory_order_relaxed);
    uint32_t FrameId = msg.id;

    // Parameter query response path (CAN ID 0x7FF, D[2] == 0x33 or 0x55).
    // D[0..1] carry the motor CAN ID (little-endian). Cached RIDs go to the
    // shared MotorParamCache; every response is also delivered to the motor's
    // subscriber so Motor::getParam() works for RIDs the cache does not hold,
    // and any pending reply (keyed by the master ID = CAN ID + 0x10) is released.
    if (FrameId == 0x7ff && (msg.data[2] == 0x33 || msg.data[2] == 0x55)) {
        const uint16_t motorCanId = static_cast<uint16_t>(msg.data[0]) | (static_cast<uint16_t>(msg.data[1]) << 8);
        const int32_t deviceId = static_cast<int32_t>(motorCanId);
        const uint8_t rid = msg.data[3];

        if (m_paramCache != nullptr) {
            double value;
            if ((7 <= rid && rid <= 10) || (13 <= rid && rid <= 16) || (35 <= rid && rid <= 36)) {
                value = static_cast<double>(utility::uint8sToUint32(msg.data[4], msg.data[5], msg.data[6], msg.data[7]));
            } else {
                const std::array<uint8_t, 4> floatBytes = {msg.data[4], msg.data[5], msg.data[6], msg.data[7]};
                value = static_cast<double>(utility::uint8sToFloat(floatBytes));
            }
            constexpr uint8_t RID_BUS_VOLTAGE = 0x50;
            constexpr uint8_t RID_BUS_CURRENT = 0x51;
            constexpr uint8_t RID_REFLECTED_ROTOR_INERTIA = 0x52;
            const size_t cacheIndex = static_cast<size_t>(deviceId) - 1;
            if (deviceId >= 1 && cacheIndex < mercury::MotorParamCache::NUM_MOTORS) {
                if (rid == RID_BUS_VOLTAGE) {
                    m_paramCache->store_bus_voltage(cacheIndex, value);
                } else if (rid == RID_BUS_CURRENT) {
                    m_paramCache->store_bus_current(cacheIndex, value);
                } else if (rid == RID_REFLECTED_ROTOR_INERTIA) {
                    m_paramCache->store_reflected_rotor_inertia(cacheIndex, value);
                }
            }
            SPDLOG_TRACE("param-cache --> {:04x} motor={} rid={:02x} value={}", msg.id, deviceId, rid, value);
        }

        // Release a synchronous waiter, if any.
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
                        canIt->second->replyEvent.set();
                    }
                }
            }
        }

        if (deviceId >= 0 && deviceId <= MAX_DEVICE_ID &&
            m_subscriberActive[deviceId].load(std::memory_order_acquire)) {
            auto handler = m_subscribers[deviceId].packetHandler;
            auto handler_ctx = m_subscribers[deviceId].packetCtx;
            if (handler) {
                handler(handler_ctx, msg.data, 8);
            }
        }
        return;
    }

    if (FrameId == 0x7ff) {
        FrameId = msg.data[0];  // overwrite with the real CAN ID: data[0] is the low byte of the CAN ID.
    }

    // Try pending reply lookup first (release lock before callback)
    void (*handler)(void *, const uint8_t *, size_t) = nullptr;
    void *handler_ctx = nullptr;
    std::shared_ptr<CANStorage> storage;
    {
        std::scoped_lock lock(m_frameIdsMutex);
        auto itmap = m_frameIds.find(FrameId);
        if (itmap != m_frameIds.end()) {
            auto handle = itmap->second;
            m_frameIds.erase(itmap);  // always consume the pending reply entry
            SPDLOG_DEBUG("dispatch: pending reply consumed for FrameId={:04x} handle={}", FrameId, handle);
            {
                std::scoped_lock canLock(canHandlesMutex);
                auto canIt = m_canHandles->find(handle);
                if (canIt == m_canHandles->end()) {
                    SPDLOG_WARN("dispatch: handle {} not found in m_canHandles", handle);
                    return;
                }
                storage = canIt->second;
            }
            auto devId = storage->deviceId;
            if (devId <= MAX_DEVICE_ID &&
                m_subscriberActive[devId].load(std::memory_order_acquire)) {
                handler = m_subscribers[devId].packetHandler;
                handler_ctx = m_subscribers[devId].packetCtx;
            }
        } else {
            SPDLOG_DEBUG("dispatch: no pending reply for FrameId={:04x}, m_frameIds size={}", FrameId, m_frameIds.size());
        }
    }

    if (handler) {
        handler(handler_ctx, msg.data, 8);
        storage->replyEvent.set();
        SPDLOG_TRACE("------> {:04x} : {:#04x}", msg.id, fmt::join(msg.data, msg.data + 8, " "));
        return;
    }

    // No pending reply: deliver to the subscriber derived from the master ID.
    // DAMIAO protocol: response CAN ID (masterId) = deviceId + 0x10
    int32_t derivedDeviceId = static_cast<int32_t>(FrameId) - 0x10;
    if (derivedDeviceId >= 0 && derivedDeviceId <= MAX_DEVICE_ID &&
        m_subscriberActive[derivedDeviceId].load(std::memory_order_acquire)) {
        handler = m_subscribers[derivedDeviceId].packetHandler;
        handler_ctx = m_subscribers[derivedDeviceId].packetCtx;
    }

    if (handler) {
        handler(handler_ctx, msg.data, 8);
        SPDLOG_TRACE("unsolicited --> {:04x} : {:#04x}", msg.id, fmt::join(msg.data, msg.data + 8, " "));
    } else {
        SPDLOG_TRACE("drop--> {:04x} : {:#04x}", msg.id, fmt::join(msg.data, msg.data + 8, " "));
    }
}

// Map a SocketCAN error frame onto the bus state. Transitions are logged once.
void CanBus::updateStateFromErrorFrame(const CanMsg &msg) {
    State next = m_state.load(std::memory_order_relaxed);
    if (msg.id & CAN_ERR_BUSOFF) {
        next = State::BUS_OFF;
    } else if (msg.id & CAN_ERR_RESTARTED) {
        next = State::OK;
    } else if (msg.id & CAN_ERR_CRTL) {
        const uint8_t ctrl = msg.data[1];
        if (ctrl & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE)) {
            next = State::PASSIVE;
        } else if (ctrl & (CAN_ERR_CRTL_RX_WARNING | CAN_ERR_CRTL_TX_WARNING)) {
            next = State::WARNING;
        } else if (ctrl & CAN_ERR_CRTL_ACTIVE) {
            next = State::OK;
        }
    }
    const State prev = m_state.exchange(next, std::memory_order_acq_rel);
    if (prev != next) {
        static const char *names[] = {"OK", "WARNING", "PASSIVE", "BUS_OFF"};
        if (next > prev) {
            SPDLOG_WARN("CanBus[{}] {}: bus state {} -> {}", m_busId, transportName(), names[static_cast<int>(prev)], names[static_cast<int>(next)]);
        } else {
            SPDLOG_INFO("CanBus[{}] {}: bus state {} -> {}", m_busId, transportName(), names[static_cast<int>(prev)], names[static_cast<int>(next)]);
        }
    }
}

void CanBus::run() {
    int epfd = epoll_create1(0);
    if (epfd < 0) {
        SPDLOG_ERROR("CanBus[{}]: epoll_create1 failed: {}", m_busId, strerror(errno));
        return;
    }
    struct epoll_event ev{};
    ev.data.fd = m_transport->fd();
    ev.events = EPOLLIN;
    if (epoll_ctl(epfd, EPOLL_CTL_ADD, m_transport->fd(), &ev) < 0) {
        SPDLOG_ERROR("CanBus[{}]: epoll_ctl failed: {}", m_busId, strerror(errno));
        ::close(epfd);
        return;
    }

    static constexpr int kBatch = 32;
    CanMsg batch[kBatch];
    struct epoll_event events[1];
    SPDLOG_INFO("CanBus[{}] RX thread running on {}", m_busId, m_transport->name());
    while (!m_isClosed.load(std::memory_order_acquire)) {
        int ready = epoll_wait(epfd, events, 1, 100 /* ms, lets close() be noticed */);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            SPDLOG_ERROR("CanBus[{}]: epoll_wait failed: {}", m_busId, strerror(errno));
            break;
        }
        if (ready == 0) {
            continue;  // timeout, no data
        }
        int n = m_transport->recv(batch, kBatch);
        for (int i = 0; i < n; i++) {
            dispatch(batch[i]);
        }
    }
    ::close(epfd);
}

bool CanBus::close() {
    if (m_isClosed.exchange(true)) {
        return false;  // already closed (or never opened)
    }
    if (m_threadStarted) {
        void *result;
        if (pthread_join(m_threadId, &result) != 0) {
            SPDLOG_ERROR("CanBus[{}]: failed to join RX thread", m_busId);
        }
        m_threadStarted = false;
    }
    if (m_transport) {
        m_transport->close();
    }
    return true;
}
