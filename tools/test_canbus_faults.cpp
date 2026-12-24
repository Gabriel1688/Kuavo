/**
 * @file test_canbus_faults.cpp
 * @brief Fault-path check of CanBus on a fake transport: send failures
 *        (ENOBUFS), error-frame state transitions, transport read errors,
 *        unbound devices and sends after close.  No CAN hardware, no vcan.
 *
 * CAN-over-SPI plan, section 7.5 ("remaining fault paths").  Run anywhere:
 *     ./tools/test_canbus_faults
 */
#include "motor/CanBus.h"
#include "motor/CanTransport.h"
#include "robot/ControlTick.h"
#include "common/Config.h"
#include "spdlog/sinks/base_sink.h"
#include "spdlog/spdlog.h"

#include <linux/can/error.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

namespace {

int g_failures = 0;

void check(bool ok, const char *what) {
    printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++g_failures;
}

/// In-memory CanTransport: frames are injected from the test thread, the RX
/// thread is woken through an eventfd, and send() can be made to fail.
class FakeTransport final : public CanTransport {
public:
    bool open() override {
        m_efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
        return m_efd >= 0;
    }
    void close() override {
        if (m_efd >= 0) ::close(m_efd);
        m_efd = -1;
    }
    int fd() const override { return m_efd; }

    bool send(const CanMsg &) override {
        if (failSend.load()) {
            errno = ENOBUFS;
            return false;
        }
        sent.fetch_add(1);
        return true;
    }

    int recv(CanMsg *out, int max) override {
        uint64_t v;
        (void)::read(m_efd, &v, sizeof v);  // drain the wake-up
        if (recvError.load()) return -1;
        std::lock_guard<std::mutex> lock(m_mtx);
        int n = 0;
        while (n < max && !m_queue.empty()) {
            out[n++] = m_queue.front();
            m_queue.pop_front();
        }
        if (!m_queue.empty()) wake();  // more than one batch: re-arm
        return n;
    }

    const char *name() const override { return "fake"; }

    void inject(const CanMsg &m) {
        {
            std::lock_guard<std::mutex> lock(m_mtx);
            m_queue.push_back(m);
        }
        wake();
    }
    void wake() {
        uint64_t one = 1;
        (void)::write(m_efd, &one, sizeof one);
    }

    std::atomic<bool> failSend{false};
    std::atomic<bool> recvError{false};
    std::atomic<int> sent{0};

private:
    int m_efd = -1;
    std::mutex m_mtx;
    std::deque<CanMsg> m_queue;
};

struct Subscriber {
    std::atomic<int> calls{0};
    uint8_t last[8] = {0};
    static void handler(void *ctx, const uint8_t *payload, size_t size) {
        auto *s = static_cast<Subscriber *>(ctx);
        std::memcpy(s->last, payload, size < 8 ? size : 8);
        s->calls.fetch_add(1);
    }
};

template <typename Pred>
bool waitFor(Pred pred, int timeoutMs = 500) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return pred();
}

CanMsg feedback(uint32_t id, uint8_t marker) {
    CanMsg m;
    m.id = id;
    m.len = 8;
    m.data[0] = marker;
    return m;
}

CanMsg errorFrame(uint32_t errClass, uint8_t ctrl = 0) {
    CanMsg m;
    m.is_error = true;
    m.id = errClass;
    m.len = 8;
    m.data[1] = ctrl;
    return m;
}

CANFrameId frameFor(uint8_t device) {
    CANFrameId f;
    f.deviceId = device;
    f.forwardCANId = device;
    f.replyCANId = device + 0x10;
    f.hanlde = 1;
    return f;
}


// A tick member standing in for one leg: counts steps, records the step at
// which it was first faulted and stays "disabled" afterwards (design D10).
class LegStub final : public ControlTickMember {
public:
    explicit LegStub(std::string n) : m_name(std::move(n)) {}
    std::string getName() const override { return m_name; }
    void tickDrainMessages() override {}
    bool tickStep(uint64_t) override {
        steps.fetch_add(1);
        return true;
    }
    void onMotorBusFault() override {
        if (faults.fetch_add(1) == 0) faultedAtStep = steps.load();
        disabled = true;
    }
    void onRateCheck(bool refused, uint32_t, uint32_t) override {
        rateChecks.fetch_add(1);
        enableRefused = refused;
    }
    std::atomic<int> rateChecks{0};
    std::atomic<bool> enableRefused{false};
    std::atomic<int> steps{0};
    std::atomic<int> faults{0};
    std::atomic<int> faultedAtStep{-1};
    std::atomic<bool> disabled{false};
private:
    std::string m_name;
};

// Counts messages at one level whose text contains a needle (for "exactly once").
class CountingSink final : public spdlog::sinks::base_sink<std::mutex> {
public:
    explicit CountingSink(std::string needle, spdlog::level::level_enum level = spdlog::level::warn)
        : m_needle(std::move(needle)), m_level(level) {}
    std::atomic<int> hits{0};
protected:
    void sink_it_(const spdlog::details::log_msg &msg) override {
        if (msg.level == m_level &&
            std::string(msg.payload.data(), msg.payload.size()).find(m_needle) != std::string::npos) {
            hits.fetch_add(1);
        }
    }
    void flush_() override {}
private:
    std::string m_needle;
    spdlog::level::level_enum m_level;
};
}  // namespace

int main(int argc, char **argv) {
    // The tick applies the scheduling: block of config.yaml to its thread.
    Config::init(argc > 1 ? argv[1] : "config/config.yaml");
    spdlog::set_level(spdlog::level::warn);  // the fault paths log; keep the console readable
    printf("CanBus fault paths on a fake transport\n");

    auto owned = std::make_unique<FakeTransport>();
    FakeTransport *fake = owned.get();
    std::map<HAL_CANHandle, std::shared_ptr<CANStorage>> handles;  // empty: no synchronous waiters

    CanBus bus(7);
    bus.setCanHandles(&handles);
    bus.bindDevice(1);
    Subscriber sub;
    client_observer_t<uint8_t> obs;
    obs.packetHandler = &Subscriber::handler;
    obs.packetCtx = &sub;
    bus.subscribe(1, obs);
    bus.start(std::move(owned));
    check(bus.isOpen(), "bus opens on the fake transport and starts its RX thread");

    // 1. normal path: unsolicited feedback reaches the subscriber derived from the master ID
    const uint8_t payload[8] = {0x01, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 0x00, 0x00};
    bus.sendMsg(frameFor(1), payload, 8, false, nullptr);
    check(fake->sent.load() == 1 && bus.txFrames() == 1, "a successful send counts once");
    fake->inject(feedback(0x11, 0xA1));
    check(waitFor([&] { return sub.calls.load() == 1; }) && sub.last[0] == 0xA1,
          "feedback 0x11 is delivered to device 1's subscriber");
    check(bus.rxFrames() == 1, "rxFrames counts the delivered frame");

    // 2. ENOBUFS on send: counted, never blocks, bus stays usable
    fake->failSend.store(true);
    bus.sendMsg(frameFor(1), payload, 8, true, nullptr);
    check(bus.txFailures() == 1 && bus.txFrames() == 1, "a refused send counts as a failure, not a frame");
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 1000; ++i) bus.sendMsg(frameFor(1), payload, 8, false, nullptr);
    const auto burstMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    check(bus.txFailures() == 1001, "1000 refused sends are all counted");
    check(burstMs < 50.0, "1000 refused sends return without blocking (< 50 ms)");
    fake->failSend.store(false);
    bus.sendMsg(frameFor(1), payload, 8, false, nullptr);
    fake->inject(feedback(0x11, 0xA2));
    check(waitFor([&] { return sub.calls.load() == 2; }) && sub.last[0] == 0xA2 && bus.txFrames() == 2,
          "after the failures the bus sends and receives again");

    // 3. error frames drive the bus state and never reach subscribers
    fake->inject(errorFrame(CAN_ERR_CRTL, CAN_ERR_CRTL_TX_WARNING));
    check(waitFor([&] { return bus.state() == CanBus::State::WARNING; }), "controller warning -> WARNING");
    fake->inject(errorFrame(CAN_ERR_CRTL, CAN_ERR_CRTL_RX_PASSIVE));
    check(waitFor([&] { return bus.state() == CanBus::State::PASSIVE; }), "error-passive -> PASSIVE");
    fake->inject(errorFrame(CAN_ERR_BUSOFF));
    check(waitFor([&] { return bus.state() == CanBus::State::BUS_OFF; }), "bus-off -> BUS_OFF");
    fake->inject(errorFrame(CAN_ERR_RESTARTED));
    check(waitFor([&] { return bus.state() == CanBus::State::OK; }), "restarted -> OK");
    fake->inject(errorFrame(CAN_ERR_CRTL, CAN_ERR_CRTL_ACTIVE));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    check(bus.state() == CanBus::State::OK, "error-active while OK stays OK");
    check(bus.rxErrorFrames() == 5 && bus.rxFrames() == 2 && sub.calls.load() == 2,
          "5 error frames counted separately, none delivered as data");

    // 4. a transport read error does not kill the RX thread
    fake->recvError.store(true);
    fake->wake();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    fake->recvError.store(false);
    fake->inject(feedback(0x11, 0xA3));
    check(waitFor([&] { return sub.calls.load() == 3; }) && sub.last[0] == 0xA3,
          "RX thread survives recv() == -1 and delivers the next frame");

    // 5. a frame for a device nobody subscribed to is dropped quietly
    fake->inject(feedback(0x15, 0xA4));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    check(sub.calls.load() == 3 && bus.rxFrames() == 4, "unsubscribed device 5: counted, not delivered elsewhere");

    // 6. sending to a device not bound to this bus is refused without touching the transport
    const int sentBefore = fake->sent.load();
    bus.sendMsg(frameFor(5), payload, 8, false, nullptr);
    check(fake->sent.load() == sentBefore, "unbound device 5: nothing reaches the transport");

    // 6b. a stray IMU frame on the motor bus is counted but reaches no motor
    {
        const auto rxBefore = bus.rxFrames();
        const int callsBefore = sub.calls.load();
        fake->inject(feedback(0x515, 0xEE));
        check(waitFor([&] { return bus.rxFrames() == rxBefore + 1; }), "0x515 on the motor bus is counted as received");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        check(sub.calls.load() == callsBefore, "0x515 is delivered to no motor subscriber");
    }

    // 6c. one shared motor bus, one tick: bus-off disables both legs in the
    //     same tick and they stay disabled after the bus recovers (D10)
    {
        ControlTick tick("legs-test", 2'500'000);
        LegStub left("left"), right("right");
        tick.add(left);
        tick.add(right);
        tick.setBusMonitor([&] { return bus.state() == CanBus::State::BUS_OFF; });
        tick.start();
        check(waitFor([&] { return left.steps.load() > 20; }), "tick steps both leg stubs while the bus is OK");
        check(left.faults.load() == 0 && right.faults.load() == 0, "no fault while the bus is OK");
        fake->inject(errorFrame(CAN_ERR_BUSOFF));
        check(waitFor([&] { return bus.state() == CanBus::State::BUS_OFF; }), "shared bus goes BUS_OFF");
        check(waitFor([&] { return left.faults.load() > 0 && right.faults.load() > 0; }),
              "both legs receive the bus fault");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        check(left.faultedAtStep.load() == right.faultedAtStep.load(),
              "both legs were disabled in the same tick");
        fake->inject(errorFrame(CAN_ERR_RESTARTED));
        check(waitFor([&] { return bus.state() == CanBus::State::OK; }), "shared bus returns to OK");
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        const int lf = left.faults.load(), rf = right.faults.load();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        check(left.faults.load() == lf && right.faults.load() == rf, "no further fault calls once the bus is OK");
        check(left.disabled.load() && right.disabled.load(), "both legs are still disabled after the bus recovered");
        tick.stop();
    }

    // 6d. a rate mismatch refuses enable (leg-tick-controller-sync D4): one
    //     error naming both rates, every member told not to enable; matching
    //     rates clear the refusal and log nothing
    {
        auto sink = std::make_shared<CountingSink>("differs from", spdlog::level::err);
        auto prev = spdlog::default_logger();
        spdlog::set_default_logger(std::make_shared<spdlog::logger>("count", sink));
        spdlog::set_level(spdlog::level::warn);
        ControlTick slow("legs-test", 5'000'000);   // 200 Hz legs
        LegStub left("left"), right("right");
        slow.add(left);
        slow.add(right);
        const bool first = slow.checkRate(400, "controller");   // 400 Hz controller
        slow.checkRate(400, "controller");
        slow.checkRate(400, "controller");
        check(!first, "checkRate reports the mismatch");
        check(sink->hits.load() == 1, "leg_hz 200 against a 400 Hz controller logs one error naming both rates");
        check(left.enableRefused.load() && right.enableRefused.load(), "mismatch refuses enable on both legs");
        check(left.rateChecks.load() == 3 && right.rateChecks.load() == 3, "every check reaches every member");
        ControlTick same("legs-test", 2'500'000);
        LegStub ok("ok");
        same.add(ok);
        const bool match = same.checkRate(400, "controller");
        spdlog::set_default_logger(prev);
        spdlog::set_level(spdlog::level::warn);
        check(match && sink->hits.load() == 1, "matching rates log nothing");
        check(!ok.enableRefused.load() && ok.rateChecks.load() == 1, "matching rates leave enable allowed");
    }

    // 7. after close(), sends fail fast and the RX thread is gone
    check(bus.close(), "close() stops the bus");
    check(!bus.isOpen(), "bus reports closed");
    const auto failsBefore = bus.txFailures();
    bus.sendMsg(frameFor(1), payload, 8, false, nullptr);
    check(bus.txFailures() == failsBefore + 1, "send after close counts as a failure and does not crash");
    check(!bus.close(), "second close() is a no-op");

    printf("%s: %d failure%s\n", g_failures == 0 ? "ALL PASSED" : "FAILED", g_failures, g_failures == 1 ? "" : "s");
    return g_failures == 0 ? 0 : 1;
}
