#include "ControlTick.h"
#include "common/ThreadPolicy.h"
#include "spdlog/spdlog.h"
#include <cerrno>
#include <cstring>
#include <ctime>

ControlTick::ControlTick(std::string threadName, uint64_t periodNs)
    : m_name(std::move(threadName)), m_periodNs(periodNs) {}

ControlTick::~ControlTick() { stop(); }

uint64_t ControlTick::nowNs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + ts.tv_nsec;
}

void ControlTick::add(ControlTickMember &m) {
    if (running()) {
        SPDLOG_ERROR("ControlTick[{}]: add({}) while running is ignored", m_name, m.getName());
        return;
    }
    m_members.push_back(&m);
}

bool ControlTick::checkRate(uint32_t peerHz, const char *peerName) {
    const bool refused = peerHz != 0 && peerHz != rateHz();
    if (refused && !m_rateLogged) {
        m_rateLogged = true;
        SPDLOG_ERROR("ControlTick[{}]: tick rate {} Hz (control.leg_hz) differs from {} rate {} Hz: "
                     "members will not enable until the rates agree; tick and staging continue",
                     m_name, rateHz(), peerName, peerHz);
    }
    for (auto *m : m_members) m->onRateCheck(refused, rateHz(), peerHz);
    return !refused;
}

void ControlTick::start() {
    if (running()) return;
    m_durationsUs = std::vector<std::atomic<uint32_t>>(m_members.size());
    m_stepped.assign(m_members.size(), 0);
    {
        std::lock_guard<std::mutex> lock(m_statsMutex);
        m_stats = Stats{};
    }
    m_running.store(true, std::memory_order_release);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 256 * 1024);
    int rc = pthread_create(&m_thread, &attr, entry, this);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        m_running.store(false, std::memory_order_release);
        SPDLOG_ERROR("ControlTick[{}]: pthread_create failed: {}", m_name, strerror(rc));
        return;
    }
    m_threadStarted = true;
    pthread_setname_np(m_thread, m_name.c_str());
    rt::applyThreadConfig(m_name, rt::ThreadSpec{"fifo", 90, 0, {}}, m_thread);
    std::string order;
    for (auto *m : m_members) order += (order.empty() ? "" : ", ") + m->getName();
    SPDLOG_INFO("ControlTick[{}]: started at {} Hz (period {} us), members in order: {}",
                m_name, rateHz(), m_periodNs / 1000, order);
}

void ControlTick::stop() {
    if (!m_running.exchange(false)) return;
    if (m_threadStarted) {
        pthread_join(m_thread, nullptr);
        m_threadStarted = false;
    }
    m_rateLogged = false;  // the next attach may log a mismatch again
    Stats s = stats();
    SPDLOG_INFO("ControlTick[{}]: stopped after {} ticks, {} overruns, worst lateness {} us",
                m_name, s.ticks, s.overruns, s.worstLateNs / 1000);
}

void *ControlTick::entry(void *arg) {
    static_cast<ControlTick *>(arg)->run();
    return nullptr;
}

ControlTick::Stats ControlTick::stats() const {
    std::lock_guard<std::mutex> lock(m_statsMutex);
    return m_stats;
}

uint32_t ControlTick::lastDurationUs(size_t i) const {
    return i < m_durationsUs.size() ? m_durationsUs[i].load(std::memory_order_relaxed) : 0;
}

void ControlTick::run() {
    const uint64_t period = m_periodNs;
    const uint64_t ticksPerLog = (1'000'000'000ULL + period - 1) / period;  // about one line per second
    // Grid alignment (leg-tick-controller-sync D2): the first wake and every
    // re-base land on a whole multiple of the period on CLOCK_MONOTONIC, so a
    // peer computing the same grid from the same period holds a fixed phase.
    uint64_t next = (nowNs() / period + 1) * period;
    uint64_t sinceLog = 0;
    Stats local;
    uint64_t logOverruns = 0, logWorstLate = 0;

    while (m_running.load(std::memory_order_acquire)) {
        struct timespec deadline;
        deadline.tv_sec = static_cast<time_t>(next / 1'000'000'000ULL);
        deadline.tv_nsec = static_cast<long>(next % 1'000'000'000ULL);
        int rc;
        do {
            rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
        } while (rc == EINTR && m_running.load(std::memory_order_acquire));
        if (!m_running.load(std::memory_order_acquire)) break;

        const uint64_t grid = next;  // the scheduled wake: a grid point
        const uint64_t t0 = nowNs();
        const uint64_t late = t0 > grid ? t0 - grid : 0;
        local.ticks++;
        local.lastLateNs = late;
        if (late > local.worstLateNs) local.worstLateNs = late;
        if (late > logWorstLate) logWorstLate = late;

        // D10: one bus check per tick; a bus-off faults every member in this tick.
        if (m_busOff) {
            const bool off = m_busOff();
            if (off && !m_busWasOff.exchange(true)) {
                SPDLOG_ERROR("ControlTick[{}]: motor bus off, disabling every member", m_name);
            } else if (!off && m_busWasOff.exchange(false)) {
                SPDLOG_INFO("ControlTick[{}]: motor bus back to OK; members stay disabled until re-enabled", m_name);
            }
            if (off) {
                for (auto *m : m_members) m->onMotorBusFault();
            }
        }

        // Publish phase: every member validates, reads its command, samples and
        // publishes its frame.
        for (size_t i = 0; i < m_members.size(); i++) {
            m_members[i]->tickDrainMessages();
            const uint64_t s0 = nowNs();
            m_stepped[i] = m_members[i]->tickStep(grid) ? 1 : 0;
            m_durationsUs[i].store(static_cast<uint32_t>((nowNs() - s0) / 1000ULL), std::memory_order_relaxed);
        }

        // D3 (leg-tick-controller-sync, revised 2026-12-24): the frame hook runs
        // once every member has published and before any member dispatches, so
        // the controller wakes on the frame and not after the bus work. The
        // robot signals the controller from here.
        if (m_frameHook) m_frameHook(grid);

        // Dispatch phase: the bus work, after the controller has been woken.
        for (size_t i = 0; i < m_members.size(); i++) {
            if (!m_stepped[i]) continue;
            const uint64_t s1 = nowNs();
            m_members[i]->tickDispatch();
            m_durationsUs[i].fetch_add(static_cast<uint32_t>((nowNs() - s1) / 1000ULL), std::memory_order_relaxed);
        }

        // D11: a slot already missed is skipped, never run back to back; the
        // re-base snaps to the next grid point after the late finish.
        next += period;
        const uint64_t t1 = nowNs();
        if (t1 >= next || late >= period) {
            local.overruns++;
            logOverruns++;
            next = (t1 / period + 1) * period;
        }

        if (++sinceLog >= ticksPerLog) {
            sinceLog = 0;
            std::string durs;
            for (size_t i = 0; i < m_members.size(); i++) {
                durs += (i ? " " : "") + m_members[i]->getName() + "=" +
                        std::to_string(m_durationsUs[i].load(std::memory_order_relaxed)) + "us";
            }
            SPDLOG_INFO("[tick] {} {}Hz ticks={} overruns_1s={} worst_late_1s_us={} overruns_total={} dur: {}",
                        m_name, rateHz(), local.ticks, logOverruns, logWorstLate / 1000, local.overruns, durs);
            logOverruns = 0;
            logWorstLate = 0;
            std::lock_guard<std::mutex> lock(m_statsMutex);
            m_stats = local;
        }
    }
    std::lock_guard<std::mutex> lock(m_statsMutex);
    m_stats = local;
}
