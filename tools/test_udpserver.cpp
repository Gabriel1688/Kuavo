#include <gtest/gtest.h>

#include "composer/MotorParamCache.h"
#include "common/Synchronization.h"
#include "motor/CANAPI.h"
#include "motor/UdpServer.h"
#include "utility/Utility.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

namespace {

void captureCallback(void *ctx, const uint8_t *data, size_t size) {
    auto *out = static_cast<std::vector<uint8_t> *>(ctx);
    out->assign(data, data + size);
}

} // namespace

class UdpServerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Use a high instance id to avoid interfering with real singletons.
        server_ = &UdpServer::getInstance(999);

        cache_ = std::make_unique<mercury::MotorParamCache>();
        can_handles_ = std::make_unique<CanHandleMap>();

        storage_ = std::make_shared<CANStorage>();
        storage_->deviceId = 1;
        storage_->masterId = 0x11;
        (*can_handles_)[1] = storage_;

        server_->setParamCache(cache_.get());
        server_->setCanHandles(can_handles_.get());

        // Reset per-instance state so each test is isolated.
        for (int i = 0; i <= UdpServer::MAX_DEVICE_ID; ++i) {
            server_->m_subscribers[i] = client_observer_t<uint8_t>{};
            server_->m_subscriberActive[i].store(false, std::memory_order_relaxed);
        }
        server_->m_frameIds.clear();
    }

    void TearDown() override {
        for (int i = 0; i <= UdpServer::MAX_DEVICE_ID; ++i) {
            server_->m_subscribers[i] = client_observer_t<uint8_t>{};
            server_->m_subscriberActive[i].store(false, std::memory_order_relaxed);
        }
        server_->m_frameIds.clear();
        server_->setParamCache(nullptr);
        server_->setCanHandles(nullptr);
    }

    CANFrame makeParamResponse(int16_t canId, uint8_t command, uint8_t rid,
                               const std::array<uint8_t, 4> &valueBytes) {
        CANFrame frame;
        const uint8_t payload[8] = {
            static_cast<uint8_t>(canId & 0xFF),
            static_cast<uint8_t>((canId >> 8) & 0xFF),
            command,
            rid,
            valueBytes[0],
            valueBytes[1],
            valueBytes[2],
            valueBytes[3],
        };
        frame.modify(0x7FF, payload, 8);
        return frame;
    }

    CANFrame makeStatusResponse(uint32_t responseCanId, const uint8_t *payload) {
        CANFrame frame;
        frame.modify(responseCanId, payload, 8);
        return frame;
    }

    void subscribeDevice(int32_t deviceId, client_observer_t<uint8_t> &observer,
                         std::vector<uint8_t> &received) {
        observer.packetHandler = captureCallback;
        observer.packetCtx = &received;
        server_->subscribe(deviceId, observer);
    }

    UdpServer *server_ = nullptr;
    std::unique_ptr<mercury::MotorParamCache> cache_;
    using CanHandleMap = std::map<HAL_CANHandle, std::shared_ptr<CANStorage>>;
    std::unique_ptr<CanHandleMap> can_handles_;
    std::shared_ptr<CANStorage> storage_;
};

TEST_F(UdpServerTest, ParameterResponseStoresBusVoltageAndSignalsReply) {
    std::vector<uint8_t> received;
    client_observer_t<uint8_t> observer;
    subscribeDevice(1, observer, received);

    // Pending reply for device 1: masterId = deviceId + 0x10.
    server_->m_frameIds[0x11] = 1;

    const float expectedVoltage = 24.5f;
    CANFrame frame = makeParamResponse(1, 0x33, 0x50, utility::floatToUint8s(expectedVoltage));

    server_->dispatchMessage(frame, 13);

    EXPECT_FLOAT_EQ(cache_->load_bus_voltage(0), expectedVoltage);

    bool timedOut = true;
    EXPECT_TRUE(wpi::waitForObject(storage_->replyEvent.getHandle(), 0.0, &timedOut));
    EXPECT_FALSE(timedOut);

    ASSERT_EQ(received.size(), 8u);
    for (size_t i = 0; i < 8; ++i) {
        EXPECT_EQ(received[i], frame.data[i]);
    }

    EXPECT_EQ(server_->m_frameIds.find(0x11), server_->m_frameIds.end());
}

TEST_F(UdpServerTest, ParameterResponseStoresBusCurrentAndInertia) {
    std::vector<uint8_t> receivedCurrent;
    client_observer_t<uint8_t> observerCurrent;
    subscribeDevice(2, observerCurrent, receivedCurrent);
    server_->m_frameIds[0x12] = 1;

    const float expectedCurrent = 1.25f;
    CANFrame frameCurrent = makeParamResponse(2, 0x33, 0x51, utility::floatToUint8s(expectedCurrent));
    server_->dispatchMessage(frameCurrent, 13);

    EXPECT_FLOAT_EQ(cache_->load_bus_current(1), expectedCurrent);

    std::vector<uint8_t> receivedInertia;
    client_observer_t<uint8_t> observerInertia;
    subscribeDevice(3, observerInertia, receivedInertia);
    server_->m_frameIds[0x13] = 1;

    const float expectedInertia = 0.05f;
    CANFrame frameInertia = makeParamResponse(3, 0x33, 0x52, utility::floatToUint8s(expectedInertia));
    server_->dispatchMessage(frameInertia, 13);

    EXPECT_FLOAT_EQ(cache_->load_reflected_rotor_inertia(2), expectedInertia);
}

TEST_F(UdpServerTest, ParameterResponseWithNullCacheStillDeliversToSubscriber) {
    server_->setParamCache(nullptr);

    std::vector<uint8_t> received;
    client_observer_t<uint8_t> observer;
    subscribeDevice(1, observer, received);

    server_->m_frameIds[0x11] = 1;

    const float expectedVoltage = 24.5f;
    CANFrame frame = makeParamResponse(1, 0x33, 0x50, utility::floatToUint8s(expectedVoltage));

    server_->dispatchMessage(frame, 13);

    ASSERT_EQ(received.size(), 8u);
    for (size_t i = 0; i < 8; ++i) {
        EXPECT_EQ(received[i], frame.data[i]);
    }

    bool timedOut = true;
    EXPECT_TRUE(wpi::waitForObject(storage_->replyEvent.getHandle(), 0.0, &timedOut));
    EXPECT_FALSE(timedOut);

    EXPECT_EQ(server_->m_frameIds.find(0x11), server_->m_frameIds.end());
}

TEST_F(UdpServerTest, ParameterResponseUses16BitCanId) {
    // Use a 16-bit canId that is out of the supported device range.  The code
    // should still form the pending reply key from the full canId, but it
    // must not crash or write out-of-bounds.
    server_->m_frameIds[0x112] = 1;

    CANFrame frame = makeParamResponse(0x0102, 0x33, 0x50, utility::floatToUint8s(12.3f));
    server_->dispatchMessage(frame, 13);

    // Device 0x0102 is outside MAX_DEVICE_ID, so no subscriber or cache write.
    EXPECT_EQ(server_->m_frameIds.find(0x112), server_->m_frameIds.end());

    bool timedOut = true;
    EXPECT_TRUE(wpi::waitForObject(storage_->replyEvent.getHandle(), 0.0, &timedOut));
    EXPECT_FALSE(timedOut);
}

TEST_F(UdpServerTest, ParameterResponseIntegerRidCallsSubscriberAndClearsReply) {
    std::vector<uint8_t> received;
    client_observer_t<uint8_t> observer;
    subscribeDevice(1, observer, received);

    server_->m_frameIds[0x11] = 1;

    // RID 7 is decoded as a uint32 (MST_ID, ESC_ID, etc.).
    const uint32_t expectedValue = 0xDEADBEEF;
    const std::array<uint8_t, 4> valueBytes = {
        static_cast<uint8_t>(expectedValue & 0xFF),
        static_cast<uint8_t>((expectedValue >> 8) & 0xFF),
        static_cast<uint8_t>((expectedValue >> 16) & 0xFF),
        static_cast<uint8_t>((expectedValue >> 24) & 0xFF),
    };
    CANFrame frame = makeParamResponse(1, 0x33, 7, valueBytes);

    server_->dispatchMessage(frame, 13);

    // RID 7 is not cached, but the subscriber must still receive the payload.
    ASSERT_EQ(received.size(), 8u);
    for (size_t i = 0; i < 8; ++i) {
        EXPECT_EQ(received[i], frame.data[i]);
    }

    bool timedOut = true;
    EXPECT_TRUE(wpi::waitForObject(storage_->replyEvent.getHandle(), 0.0, &timedOut));
    EXPECT_FALSE(timedOut);

    EXPECT_EQ(server_->m_frameIds.find(0x11), server_->m_frameIds.end());
}

TEST_F(UdpServerTest, NonParameterResponseUsesPendingReplyIfRegistered) {
    std::vector<uint8_t> received;
    client_observer_t<uint8_t> observer;
    subscribeDevice(1, observer, received);

    // Pending reply for the unsolicited response canId.
    server_->m_frameIds[0x11] = 1;

    const uint8_t payload[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    CANFrame frame = makeStatusResponse(0x11, payload);

    server_->dispatchMessage(frame, 13);

    ASSERT_EQ(received.size(), 8u);
    for (size_t i = 0; i < 8; ++i) {
        EXPECT_EQ(received[i], payload[i]);
    }

    bool timedOut = true;
    EXPECT_TRUE(wpi::waitForObject(storage_->replyEvent.getHandle(), 0.0, &timedOut));
    EXPECT_FALSE(timedOut);

    EXPECT_EQ(server_->m_frameIds.find(0x11), server_->m_frameIds.end());
}

TEST_F(UdpServerTest, NonParameterResponseFallsBackToSubscriberByDerivedDeviceId) {
    std::vector<uint8_t> received;
    client_observer_t<uint8_t> observer;
    subscribeDevice(1, observer, received);

    const uint8_t payload[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    // responseCanId = deviceId + 0x10 = 0x11
    CANFrame frame = makeStatusResponse(0x11, payload);

    server_->dispatchMessage(frame, 13);

    ASSERT_EQ(received.size(), 8u);
    for (size_t i = 0; i < 8; ++i) {
        EXPECT_EQ(received[i], payload[i]);
    }
}
