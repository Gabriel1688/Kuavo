#pragma once
/**
 * ControlTick: one real-time thread that steps several control subsystems in a
 * fixed order once per period, paced on the absolute CLOCK_MONOTONIC timeline.
 *
 * Both legs of the robot are members of one tick (config control.leg_hz), so
 * the controller reads both legs' samples from the same tick and the motor bus
 * sees one deterministic burst per period (left leg, then right leg).
 *
 * Policy (change one-tick-leg-control-canfd, design D10 to D12):
 *  - a tick that starts a full period or more late skips the missed slot and
 *    re-bases from now: one late burst, never two back to back; counted;
 *  - once per tick the motor bus is checked and a bus-off faults every member;
 *  - the rate is compared once with the controller's published rate and a
 *    mismatch is logged, not refused.
 */
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <pthread.h>
#include <string>
#include <vector>

class ControlTickMember {
public:
    virtual ~ControlTickMember() = default;
    virtual std::string getName() const = 0;
    /** Run queued message handlers (non-blocking). Called before tickStep(). */
    virtual void tickDrainMessages() = 0;
    /** One control step. tickStartNs is the tick's wake time. Returns false when skipped (paused). */
    virtual bool tickStep(uint64_t tickStartNs) = 0;
    /** The motor bus the member drives reported bus-off. */
    virtual void onMotorBusFault() = 0;
};

class ControlTick {
public:
    struct Stats {
        uint64_t ticks = 0;
        uint64_t overruns = 0;       // slots skipped because the tick ran a period or more late
        uint64_t worstLateNs = 0;    // worst wake lateness seen
        uint64_t lastLateNs = 0;
    };

    ControlTick(std::string threadName, uint64_t periodNs);
    ~ControlTick();
    ControlTick(const ControlTick &) = delete;
    ControlTick &operator=(const ControlTick &) = delete;

    /** Add a member; members step in the order they were added. Not while running. */
    void add(ControlTickMember &m);
    /** Predicate polled once per tick; true means the motor bus is off. */
    void setBusMonitor(std::function<bool()> busOff) { m_busOff = std::move(busOff); }
    /** Log once if `peerHz` differs from this tick's rate. */
    void checkRate(uint32_t peerHz, const char *peerName);

    void start();
    void stop();
    bool running() const { return m_running.load(std::memory_order_acquire); }

    uint64_t periodNs() const { return m_periodNs; }
    uint32_t rateHz() const { return static_cast<uint32_t>(1'000'000'000ULL / m_periodNs); }
    Stats stats() const;
    /** Duration of member i's last step, microseconds. */
    uint32_t lastDurationUs(size_t i) const;

private:
    static void *entry(void *arg);
    void run();
    static uint64_t nowNs();

    std::string m_name;
    uint64_t m_periodNs;
    std::vector<ControlTickMember *> m_members;
    std::vector<std::atomic<uint32_t>> m_durationsUs;  // sized in start()
    std::function<bool()> m_busOff;
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_busWasOff{false};
    pthread_t m_thread{};
    bool m_threadStarted = false;
    bool m_rateWarned = false;

    mutable std::mutex m_statsMutex;
    Stats m_stats;
};
