#pragma once

#include "CANAPI.h"
#include "CanTransport.h"
#include "Common.h"
#include "composer/MotorParamCache.h"

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <string>

/**
 * One CAN bus: owns the RX thread and the Damiao-protocol dispatch
 * (pending replies, per-device subscribers, parameter-cache path) on top of
 * an injected CanTransport.  Bus 0 serves the left leg, bus 1 the right leg;
 * the device-to-bus routing itself lives in CANAPI.cpp.
 *
 * Formerly UdpServer; the dispatch logic is unchanged, only the frame I/O
 * moved behind CanTransport.
 */
class CanBus {
public:
    /// Maximum device ID (1-based). Array slots 0..MAX_DEVICE_ID are allocated;
    /// index 0 is unused. Device IDs 1..12 map directly to array indices.
    static constexpr int MAX_DEVICE_ID = 12;

    /// Bus state derived from transport error frames (SocketCAN); UDP never leaves OK.
    enum class State : uint8_t { OK = 0, WARNING, PASSIVE, BUS_OFF };

    static CanBus &getInstance(int id = 0) {
        static std::mutex instances_mtx;
        static std::map<int, CanBus> instances;
        std::lock_guard<std::mutex> lock(instances_mtx);
        if (instances.find(id) == instances.end()) {
            instances.emplace(std::piecewise_construct,
                              std::forward_as_tuple(id),
                              std::forward_as_tuple(id));
        }
        return instances.at(id);
    }

    explicit CanBus(int id) : m_busId(id) {}
    CanBus(const CanBus &) = delete;
    CanBus &operator=(const CanBus &) = delete;
    ~CanBus() { close(); }

    /// Open the transport and start the RX thread.  Logs and leaves the bus
    /// closed if the transport cannot be opened.
    void start(std::unique_ptr<CanTransport> transport);
    bool close();

    int busId() const { return m_busId; }
    bool isOpen() const { return !m_isClosed.load(std::memory_order_acquire); }
    const char *transportName() const { return m_transport ? m_transport->name() : "none"; }
    State state() const { return m_state.load(std::memory_order_acquire); }

    /**
     * Send one CAN frame.
     * @param frameId   routing info (device, forward ID, expected reply ID, handle)
     * @param data      0..8 payload bytes
     * @param dataSize  payload length
     * @param reply     register a pending reply keyed by frameId.replyCANId before sending
     * @param status    unused, kept for the HAL signature
     */
    void sendMsg(CANFrameId frameId, const uint8_t *data, uint8_t dataSize, bool reply, int32_t *status);

    void subscribe(int32_t deviceId, const client_observer_t<uint8_t> &observer);
    /// Declare that @p deviceId lives on this bus; sendMsg() refuses unknown devices.
    void bindDevice(int deviceId);

    void setCanHandles(std::map<HAL_CANHandle, std::shared_ptr<CANStorage>> *p_canHandles) {
        m_canHandles = p_canHandles;
    }
    void setParamCache(mercury::MotorParamCache *p_paramCache) {
        m_paramCache = p_paramCache;
    }

    // Counters for telemetry / soak tests (relaxed atomics, read anywhere).
    uint64_t rxFrames() const { return m_rxFrames.load(std::memory_order_relaxed); }
    uint64_t txFrames() const { return m_txFrames.load(std::memory_order_relaxed); }
    uint64_t txFailures() const { return m_txFailures.load(std::memory_order_relaxed); }
    uint64_t rxErrorFrames() const { return m_rxErrorFrames.load(std::memory_order_relaxed); }
    uint64_t rxDropped() const { return m_transport ? m_transport->rxDropped() : 0; }

private:
    void dispatch(const CanMsg &msg);
    void updateStateFromErrorFrame(const CanMsg &msg);
    void run();
    static void *EntryOfThread(void *argv);

    int m_busId;
    std::unique_ptr<CanTransport> m_transport;

    std::atomic<bool> m_isClosed{true};  // true until start() succeeds
    bool m_threadStarted = false;        // true after pthread_create succeeds
    pthread_t m_threadId{};

    // Flat arrays indexed by device_id (1-based) for O(1) hot-path lookup.
    client_observer_t<uint8_t> m_subscribers[MAX_DEVICE_ID + 1]{};
    std::atomic<bool> m_subscriberActive[MAX_DEVICE_ID + 1]{};
    std::atomic<bool> m_deviceBound[MAX_DEVICE_ID + 1]{};
    std::mutex m_subscribersMtx;

    std::mutex m_frameIdsMutex;
    std::map<int32_t, HAL_CANHandle> m_frameIds;  // pending reply: reply CAN ID -> CAN handle
    std::map<HAL_CANHandle, std::shared_ptr<CANStorage>> *m_canHandles = nullptr;
    mercury::MotorParamCache *m_paramCache = nullptr;

    std::atomic<State> m_state{State::OK};
    std::atomic<uint64_t> m_rxFrames{0};
    std::atomic<uint64_t> m_txFrames{0};
    std::atomic<uint64_t> m_txFailures{0};
    std::atomic<uint64_t> m_rxErrorFrames{0};
};
