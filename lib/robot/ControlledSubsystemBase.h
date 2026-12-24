
#pragma once

#include "SubsystemBase.h"
#include "ControlTick.h"
#include "common/Config.h"
#include "common/FdEvent.h"
#include "common/ThreadPolicy.h"
#include "message.h"
#include "spdlog/spdlog.h"
#include <array>
#include <atomic>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <chrono>
#include <ctime>
#include <thread>

/**
 * A base class for subsystems with controllers.
 *
 * State, Inputs, and Outputs indices should be specified what they represent in
 * the derived class.
 *
 * @tparam States the number of state estimates in the state vector
 * @tparam Inputs the number of control inputs in the input vector
 * @tparam Outputs the number of local outputs in the output vector
 */
template<int States, int Inputs, int Outputs>
class ControlledSubsystemBase : public SubsystemBase, public ControlTickMember {
public:
    /**
     * Constructs a ControlledSubsystemBase.
     *
     * @param controllerName Name of the controller log file.
     * @param stateLabels    Labels for states each consisting of its name and
     *                       unit.
     * @param inputLabels    Labels for inputs each consisting of its name and
     *                       unit.
     * @param outputLabels   Labels for outputs each consisting of its name and
     *                       unit.
     */

    /**
     * Returns the human-readable name of this subsystem.
     * Used for thread naming and logging.
     */
    std::string getName() const override { return "subsystem"; }

    /**
     * No thread is created here. A subsystem runs either as a member of a
     * ControlTick (attachTo(), the robot's legs) or on its own thread started
     * with startThread(); both pace on the absolute CLOCK_MONOTONIC timeline
     * with the period of config control.leg_hz.
     */
    ControlledSubsystemBase() = default;

    /**
     * Names the RT thread after getName() and applies its scheduling entry
     * (policy, priority, CPU) from config. Must be called by derived class
     * constructors once getName() is valid, and again by startThread().
     */
    void setThreadName() {
        if (m_entryThreadRunning) {
            std::string name = getName();
            pthread_setname_np(thread_id, name.c_str());
            rt::applyThreadConfig(name, rt::ThreadSpec{"fifo", 90, 0, {}}, thread_id);
        }
    }

    /**
     * Move constructor.
     */
    ControlledSubsystemBase(ControlledSubsystemBase &&) = default;

    /**
     * Move assignment operator.
     */
    ControlledSubsystemBase &operator=(ControlledSubsystemBase &&) = default;

    ~ControlledSubsystemBase() override {
        stopThread();
    }

    /**
     * Stops the RT thread and joins it.  Safe to call multiple times.
     * Derived destructors MUST call this before destroying any state that
     * controllerPeriodic() depends on, so the thread exits while the
     * derived vtable is still installed.
     */
    void stopThread() {
        bool wasRunning = m_entryThreadRunning.exchange(false);
        if (wasRunning) {
            void *res;
            pthread_join(thread_id, &res);
        }
    }

    /**
     * Restarts the RT thread after a stopThread() call.
     * No-op if the thread is already running.
     */
    /**
     * Join a ControlTick: every period the tick calls tickDrainMessages() and
     * tickStep() on each member in the order they were added, runs its frame
     * hook, then calls tickDispatch() on each member; no thread of our own.
     */
    void attachTo(ControlTick &tick) {
        stopThread();
        m_tick = &tick;
        tick.add(*this);
    }
    bool attached() const { return m_tick != nullptr; }

    void startThread() {
        if (m_tick) {
            SPDLOG_WARN("{}: startThread ignored, subsystem is a member of ControlTick", getName());
            return;
        }
        if (m_entryThreadRunning.load(std::memory_order_acquire))
            return;  // already running
        m_entryThreadRunning.store(true, std::memory_order_release);
        m_pauseRequested.store(false, std::memory_order_release);

        pthread_attr_t attr;
        pthread_attr_init(&attr);
        pthread_attr_setstacksize(&attr, 256 * 1024);
        if (pthread_create(&thread_id, &attr, EntryOfThread, this) != 0) {
            m_entryThreadRunning.store(false, std::memory_order_release);
            SPDLOG_ERROR("startThread: failed to recreate RT thread.");
        }
        pthread_attr_destroy(&attr);

        if (m_entryThreadRunning.load(std::memory_order_acquire)) {
            setThreadName();  // name + scheduling from config
        }
    }

    /**
     * Enables the control loop.
     */
    void enable() {
        // m_lastTime is reset so that a large time delta isn't generated from
        // Update() not being called in a while.
        // m_lastTime = frc::Timer::GetFPGATimestamp() - Constants::kControllerPeriod;
        m_isEnabled = true;
    }

    /**
     * Disables the control loop.
     */
    void disable() { m_isEnabled = false; }

    /**
     * Returns true if the control loop is enabled.
     */
    bool isEnabled() const { return m_isEnabled; }

    /**
     * Pauses the real-time control loop so callers can safely modify shared
     * state (e.g., unmap the shared memory backing the subsystem). Blocks until
     * the current controllerPeriodic() or controllerDispatch() call finishes or
     * a short timeout expires. A pause granted between the two phases of one
     * tick skips that tick's dispatch.
     */
    void pause() {
        m_pauseRequested.store(true, std::memory_order_release);
        uint64_t start = monotonic_ns();
        while (m_inControllerPeriodic.load(std::memory_order_acquire)) {
            std::this_thread::yield();
            if (monotonic_ns() - start > 5'000'000ULL) { // 5 ms
                SPDLOG_ERROR("ControlledSubsystemBase::pause timeout");
                break;
            }
        }
    }

    /**
     * Resumes the real-time control loop after pause().
     */
    void resume() {
        m_pauseRequested.store(false, std::memory_order_release);
    }

    // ---- ControlTickMember ----
    void tickDrainMessages() override {
        auto f = send_queue_.pop();
        while (f) {
            (*f)();
            f = send_queue_.pop();
        }
    }
    bool tickStep(uint64_t tickStartNs) override {
        if (!m_ready.load(std::memory_order_acquire)) return false;
        m_inControllerPeriodic.store(true, std::memory_order_release);
        if (m_pauseRequested.load(std::memory_order_acquire)) {
            m_inControllerPeriodic.store(false, std::memory_order_release);
            return false;
        }
        m_prevTickStartNs = m_tickStartNs;
        m_tickStartNs = tickStartNs;
        controllerPeriodic();
        m_inControllerPeriodic.store(false, std::memory_order_release);
        return true;
    }
    void tickDispatch() override {
        if (!m_ready.load(std::memory_order_acquire)) return;
        m_inControllerPeriodic.store(true, std::memory_order_release);
        if (!m_pauseRequested.load(std::memory_order_acquire)) controllerDispatch();
        m_inControllerPeriodic.store(false, std::memory_order_release);
    }
    void onMotorBusFault() override {}
    /** Wake time of the tick that is running (or last ran) this subsystem's step. */
    uint64_t tickStartNs() const { return m_tickStartNs; }
    /** Wake time of the previous tick, 0 before the second tick. */
    uint64_t prevTickStartNs() const { return m_prevTickStartNs; }

protected:
    /**
     * Marks the subsystem as ready for periodic execution.  Must be called
     * at the end of the derived class constructor so the RT thread does not
     * invoke the pure-virtual controllerPeriodic() before the vtable is
     * fully installed.
     */
    void markReady() { m_ready.store(true, std::memory_order_release); }

public:

    /**
     * Returns the most recent timestep.
     */
    // units::second_t GetDt() const { return m_dt; }

    /**
     * Publish phase of one step: observe, read the command, sample, publish.
     * Must not start the bus work; that belongs in controllerDispatch().
     */
    virtual void controllerPeriodic() = 0;
    /**
     * Dispatch phase of the same step, after every tick member has published
     * and the tick's frame hook ran. Default: nothing.
     */
    virtual void controllerDispatch() {}

    virtual void onMessage(std::shared_ptr<MESSAGE> message, TCallback callback) = 0;

    void message(std::shared_ptr<MESSAGE> message, TCallback callback) {
        using ThisType = typename std::remove_pointer<decltype(this)>::type;

        auto functor = std::make_unique<std::function<void()>>(
            std::bind(&ThisType::onMessage, this, message, callback));
        send_queue_.push(std::move(functor));
    }
    /**
     * Computes current timestep's dt.
     */
    void updateDt() {
        //        m_nowBegin = frc::Timer::GetFPGATimestamp();
        //        m_dt = m_nowBegin - m_lastTime;
        //
        //        if (m_dt == 0_s) {
        //            m_dt = Constants::kControllerPeriod;
        //            fmt::print(stderr, "ERROR @ t = {}: dt = 0\n", m_nowBegin);
        //        }
        //
        //        // Clamp spikes in scheduling latency
        //        if (m_dt > 10_ms) {
        //            m_dt = Constants::kControllerPeriod;
        //        }
    }

private:
    static void *EntryOfThread(void *argv) {
        ControlledSubsystemBase *base = static_cast<ControlledSubsystemBase *>(argv);
        base->Run();
        return nullptr;
    }

    // Helper: read CLOCK_MONOTONIC as nanoseconds (vDSO, ~20 ns).
    static uint64_t monotonic_ns() {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + ts.tv_nsec;
    }

    /**
     * Standalone loop (subsystem not attached to a ControlTick): the same
     * absolute-clock pacing as the tick, one member.
     */
    void Run() {
        const uint64_t period_ns = Config::instance().control().legPeriodNs();
        uint64_t next_wake_ns = monotonic_ns() + period_ns;
        while (m_entryThreadRunning) {
            struct timespec deadline;
            deadline.tv_sec = static_cast<time_t>(next_wake_ns / 1'000'000'000ULL);
            deadline.tv_nsec = static_cast<long>(next_wake_ns % 1'000'000'000ULL);
            int rc;
            do {
                rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
            } while (rc == EINTR && m_entryThreadRunning);
            if (!m_entryThreadRunning) break;
            const uint64_t t0 = monotonic_ns();
            tickDrainMessages();
            // Always step so observation (feedback staging) continues while
            // disabled; the subclass gates actuation on isEnabled().
            if (tickStep(t0)) tickDispatch();
            next_wake_ns += period_ns;
            const uint64_t t1 = monotonic_ns();
            if (t1 >= next_wake_ns || t0 >= next_wake_ns) {
                next_wake_ns = t1 + period_ns;  // missed slot: skip it, never double-step
            }
            pthread_testcancel();
        }
    }
    //units::second_t m_dt = Constants::kControllerPeriod;  //5ms
    int m_dt = 5;
    std::atomic<bool> m_isEnabled{false};
    std::atomic<bool> m_ready{false};
    std::atomic<bool> m_entryThreadRunning{false};
    std::atomic<bool> m_pauseRequested{false};
    std::atomic<bool> m_inControllerPeriodic{false};
    pthread_t thread_id{};
    ControlTick *m_tick = nullptr;
    uint64_t m_tickStartNs = 0;
    uint64_t m_prevTickStartNs = 0;
    Fifo<std::function<void()>> send_queue_;
};
