#pragma once
/**
 * ControlTick: one real-time thread that steps several control subsystems in a
 * fixed order once per period, paced on the absolute CLOCK_MONOTONIC timeline.
 *
 * Both legs of the robot are members of one tick (config control.leg_hz), so
 * the controller reads both legs' samples from the same tick and the motor bus
 * sees one deterministic burst per period (left leg, then right leg).
 *
 * Policy (changes one-tick-leg-control-canfd and leg-tick-controller-sync):
 *  - wakes lie on grid points of CLOCK_MONOTONIC, whole multiples of the
 *    period, so the phase is set by the clock, not by when the thread started,
 *    and a peer that uses the same grid (the controller) holds a fixed phase;
 *  - a tick that starts a full period or more late skips the missed slot and
 *    re-bases to the next grid point: one late burst, never two back to back;
 *    counted;
 *  - once per tick the motor bus is checked and a bus-off faults every member;
 *  - every member steps (validate, read the command, sample, publish) before
 *    any member dispatches; between the two phases an optional frame hook runs
 *    with the grid time (the robot uses it to signal the controller through
 *    shared memory), so the controller wakes on the published frame and not
 *    after the bus work;
 *  - the rate is compared with the controller's published rate at attach and a
 *    mismatch is an error that members must treat as "do not enable".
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
    /** Publish phase of one control step: validate, read the command, sample, publish. tickStartNs is the tick's scheduled grid time (a multiple of the period). Returns false when skipped (paused). */
    virtual bool tickStep(uint64_t tickStartNs) = 0;
    /** Dispatch phase: send the command decided in tickStep(). Runs after every member's tickStep() and the frame hook; not called when tickStep() returned false. */
    virtual void tickDispatch() {}
    /** The motor bus the member drives reported bus-off. */
    virtual void onMotorBusFault() = 0;
    /**
     * Result of ControlTick::checkRate(): `refused` is true when the peer's
     * published rate differs from the tick's. A refused member must not enable
     * its actuators until a later check passes; observation continues.
     */
    virtual void onRateCheck(bool refused, uint32_t tickHz, uint32_t peerHz) { (void)refused; (void)tickHz; (void)peerHz; }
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
    /**
     * Called once per tick after the last member's tickStep() (every frame is
     * published) and before the first member's tickDispatch(), with the tick's
     * grid time. Set before start(); not while running.
     */
    void setFrameHook(std::function<void(uint64_t gridNs)> hook) { m_frameHook = std::move(hook); }
    /**
     * Compare `peerHz` with this tick's rate and tell every member the result
     * (ControlTickMember::onRateCheck). A mismatch is logged as an error once
     * per attach (reset by stop()). Returns true when the rates agree.
     * `peerHz` 0 (no peer) counts as agreement.
     */
    bool checkRate(uint32_t peerHz, const char *peerName);

    void start();
    void stop();
    bool running() const { return m_running.load(std::memory_order_acquire); }

    uint64_t periodNs() const { return m_periodNs; }
    uint32_t rateHz() const { return static_cast<uint32_t>(1'000'000'000ULL / m_periodNs); }
    Stats stats() const;
    /** Duration of member i's last step, both phases, microseconds. */
    uint32_t lastDurationUs(size_t i) const;

private:
    static void *entry(void *arg);
    void run();
    static uint64_t nowNs();

    std::string m_name;
    uint64_t m_periodNs;
    std::vector<ControlTickMember *> m_members;
    std::vector<std::atomic<uint32_t>> m_durationsUs;  // sized in start()
    std::vector<char> m_stepped;                        // member i's tickStep() returned true this tick; sized in start()
    std::function<bool()> m_busOff;
    std::function<void(uint64_t)> m_frameHook;
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_busWasOff{false};
    pthread_t m_thread{};
    bool m_threadStarted = false;
    bool m_rateLogged = false;

    mutable std::mutex m_statsMutex;
    Stats m_stats;
};
