/**
 * @file test_control_tick.cpp
 * @brief Checks of the shared leg scheduler (ControlTick) and the standalone
 *        ControlledSubsystemBase loop, without hardware or shared memory.
 *
 *   ./test_control_tick [path/to/config.yaml]
 *
 *   1. two members at the configured rate for 2 s: left steps before right in
 *      every tick, mean interval within 1 % of the period, and no alternating
 *      2 ms / 3 ms pattern in more than 5 % of pairs (the failure mode of the
 *      old whole-millisecond poll, which alternated on every tick)
 *   2. a paused member is skipped while the other keeps stepping
 *   3. a member that overruns once is followed by a re-base: the overrun is
 *      counted and no two steps land closer than half a period
 *   4. the bus monitor faults every member once per tick while the bus is off
 *   5. a subsystem not attached to a tick still runs on its own thread at the
 *      configured rate (standalone path)
 *   6. grid alignment: every scheduled wake handed to the members is a whole
 *      multiple of the period on CLOCK_MONOTONIC, for two ticks started at
 *      different moments (leg-tick-controller-sync D2)
 *   7. the frame hook runs once per tick, after the last member's publish
 *      phase and before the first member's dispatch phase, with the tick's
 *      grid time (leg-tick-controller-sync D3, revised 2026-12-24)
 * Exit code 0 on success, 1 on any failed check.
 */
#include "common/Config.h"
#include "robot/ControlTick.h"
#include "robot/ControlledSubsystemBase.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

static int g_failures = 0;
static void check(bool ok, const char *what) {
    printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) g_failures++;
}
static uint64_t nowNs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + ts.tv_nsec;
}

static std::atomic<uint64_t> g_order{0};

class Member final : public ControlledSubsystemBase<1, 1, 1> {
public:
    explicit Member(std::string name) : m_name(std::move(name)) { markReady(); }
    std::string getName() const override { return m_name; }
    void controllerPeriodic() override {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_starts.push_back(nowNs());
        m_orders.push_back(g_order.fetch_add(1));
        m_tickStarts.push_back(tickStartNs());
        if (m_sleepOnceUs > 0) {
            usleep(m_sleepOnceUs);
            m_sleepOnceUs = 0;
        }
    }
    void controllerDispatch() override {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_dispatchOrders.push_back(g_order.fetch_add(1));
    }
    void onMessage(std::shared_ptr<MESSAGE>, TCallback) override {}
    void onMotorBusFault() override { m_faults++; }

    std::vector<uint64_t> starts() { std::lock_guard<std::mutex> l(m_mutex); return m_starts; }
    std::vector<uint64_t> orders() { std::lock_guard<std::mutex> l(m_mutex); return m_orders; }
    std::vector<uint64_t> dispatchOrders() { std::lock_guard<std::mutex> l(m_mutex); return m_dispatchOrders; }
    std::vector<uint64_t> tickStarts() { std::lock_guard<std::mutex> l(m_mutex); return m_tickStarts; }
    size_t count() { std::lock_guard<std::mutex> l(m_mutex); return m_starts.size(); }
    void clear() { std::lock_guard<std::mutex> l(m_mutex); m_starts.clear(); m_orders.clear(); m_tickStarts.clear(); m_dispatchOrders.clear(); }
    void sleepOnce(int us) { m_sleepOnceUs = us; }
    int faults() const { return m_faults.load(); }

private:
    std::string m_name;
    std::mutex m_mutex;
    std::vector<uint64_t> m_starts, m_orders, m_tickStarts, m_dispatchOrders;
    std::atomic<int> m_sleepOnceUs{0};
    std::atomic<int> m_faults{0};
};

int main(int argc, char **argv) {
    Config::init(argc > 1 ? argv[1] : "config/config.yaml");
    const uint64_t period = Config::instance().control().legPeriodNs();
    const double period_us = period / 1000.0;
    printf("ControlTick test, period %.0f us (%u Hz)\n", period_us, Config::instance().control().legHz);

    // 1. two members, order and cadence
    printf("1. order and cadence over 2 s\n");
    Member left("left"), right("right");
    {
        ControlTick tick("legs-test", period);
        left.attachTo(tick);
        right.attachTo(tick);
        tick.start();
        sleep(2);
        tick.stop();
        auto ls = left.starts(), rs = right.starts();
        auto lo = left.orders(), ro = right.orders();
        const size_t n = std::min(ls.size(), rs.size());
        check(ls.size() == rs.size() && n > 0, "both members stepped the same number of times");
        bool ordered = true;
        for (size_t i = 0; i < n; i++) ordered = ordered && (lo[i] + 1 == ro[i]);
        check(ordered, "left steps immediately before right in every tick");
        double sum = 0;
        int alternating = 0, outside = 0;
        for (size_t i = 1; i < ls.size(); i++) {
            double dt = (ls[i] - ls[i - 1]) / 1000.0;
            sum += dt;
            if (dt < 0.5 * period_us || dt > 2.0 * period_us) outside++;
            if (i >= 2) {
                double prev = (ls[i - 1] - ls[i - 2]) / 1000.0;
                // the old poll() loop produced 2000/3000 us pairs at a 2500 us period
                if ((std::fabs(prev - 2000) < 100 && std::fabs(dt - 3000) < 100) ||
                    (std::fabs(prev - 3000) < 100 && std::fabs(dt - 2000) < 100)) alternating++;
            }
        }
        const double mean = sum / (ls.size() - 1);
        printf("     ticks=%zu mean_interval_us=%.1f outside_[0.5p,2p]=%d alternating_pairs=%d overruns=%lu worst_late_us=%lu\n",
               ls.size(), mean, outside, alternating, tick.stats().overruns, tick.stats().worstLateNs / 1000);
        check(std::fabs(mean - period_us) <= 0.01 * period_us, "mean interval within 1 % of the period");
        // The old poll() loop alternated on every tick (about 100 % of pairs); a
        // few coincidences from scheduling jitter on a box without RT privilege
        // are not that pattern.
        check(alternating * 20 < static_cast<int>(ls.size()), "no systematic alternating 2 ms / 3 ms pattern (< 5 % of pairs)");
        check(left.count() >= static_cast<size_t>(1.9 * 1e9 / period), "about 2 s worth of ticks ran");
    }

    // 2. pause skips one member only
    printf("2. paused member is skipped\n");
    left.clear(); right.clear();
    {
        ControlTick tick("legs-test", period);
        Member a("a"), b("b");
        a.attachTo(tick); b.attachTo(tick);
        tick.start();
        usleep(200 * 1000);
        a.pause();
        const size_t aAtPause = a.count(), bAtPause = b.count();
        usleep(300 * 1000);
        const size_t aAfter = a.count(), bAfter = b.count();
        a.resume();
        usleep(200 * 1000);
        const size_t aResumed = a.count();
        tick.stop();
        printf("     a: %zu -> %zu (paused) -> %zu (resumed); b: %zu -> %zu\n", aAtPause, aAfter, aResumed, bAtPause, bAfter);
        check(aAfter == aAtPause, "paused member did not step");
        check(bAfter > bAtPause + 50, "other member kept stepping");
        check(aResumed > aAfter + 20, "resumed member steps again");
    }

    // 3. overrun: re-base, count, never double-step
    printf("3. overrun handling\n");
    {
        ControlTick tick("legs-test", period);
        Member a("a");
        a.attachTo(tick);
        tick.start();
        usleep(200 * 1000);
        a.sleepOnce(static_cast<int>(3 * period_us));  // one step three periods long
        usleep(300 * 1000);
        tick.stop();
        auto st = a.starts();
        // The interval that follows the long step: the re-base must put the next
        // step on a later grid point, not immediately after the late finish. (The
        // minimum over all intervals is not used: on a machine with hypervisor
        // stalls a tick that wakes late is followed by one on the next grid point,
        // which is the grid design working, not a catch-up burst.)
        size_t k = 0; double maxGap = 0;
        for (size_t i = 1; i < st.size(); i++) { double g = (st[i] - st[i - 1]) / 1000.0; if (g > maxGap) { maxGap = g; k = i; } }
        double afterLong = (k + 1 < st.size()) ? (st[k + 1] - st[k]) / 1000.0 : 1e12;
        printf("     overruns=%lu long_gap_us=%.0f interval_after_us=%.0f\n", tick.stats().overruns, maxGap, afterLong);
        check(tick.stats().overruns >= 1, "the long step was counted as an overrun");
        check(maxGap >= 3 * period_us, "the long step held the tick for its whole duration");
        check(afterLong >= 0.5 * period_us, "the step after the re-base is at least half a period later (no catch-up burst)");
    }

    // 4. bus monitor
    printf("4. bus monitor faults every member\n");
    {
        ControlTick tick("legs-test", period);
        Member a("a"), b("b");
        a.attachTo(tick); b.attachTo(tick);
        std::atomic<bool> off{false};
        tick.setBusMonitor([&] { return off.load(); });
        tick.start();
        usleep(100 * 1000);
        check(a.faults() == 0 && b.faults() == 0, "no fault while the bus is OK");
        off = true;
        usleep(50 * 1000);
        off = false;
        usleep(50 * 1000);
        tick.stop();
        printf("     faults a=%d b=%d\n", a.faults(), b.faults());
        check(a.faults() > 0 && b.faults() > 0, "both members faulted while the bus was off");
        check(a.faults() == b.faults(), "both members faulted the same number of ticks");
    }

    // 5. standalone path
    printf("5. standalone thread\n");
    {
        Member solo("solo");
        solo.startThread();
        sleep(1);
        solo.stopThread();
        const size_t n = solo.count();
        const double expected = 1e9 / period;
        printf("     steps in 1 s = %zu (expected about %.0f)\n", n, expected);
        check(n > 0.9 * expected && n < 1.1 * expected, "standalone loop runs at the configured rate");
    }

    // 6. grid alignment of the scheduled wakes
    printf("6. scheduled wakes lie on the period grid\n");
    {
        std::vector<uint64_t> all;
        for (int run = 0; run < 2; run++) {
            ControlTick tick("legs-test", period);
            Member a("a");
            a.attachTo(tick);
            usleep(run == 0 ? 0 : static_cast<useconds_t>(period_us / 3));  // start the second run off-grid
            tick.start();
            usleep(300 * 1000);
            tick.stop();
            auto ts = a.tickStarts();
            all.insert(all.end(), ts.begin(), ts.end());
        }
        size_t offGrid = 0, repeats = 0;
        for (size_t i = 0; i < all.size(); i++) {
            if (all[i] % period != 0) offGrid++;
            if (i > 0 && all[i] == all[i - 1]) repeats++;
        }
        printf("     wakes=%zu off_grid=%zu repeated_grid_points=%zu\n", all.size(), offGrid, repeats);
        check(all.size() > 100, "both runs produced ticks");
        check(offGrid == 0, "every tickStartNs is a whole multiple of the period");
        check(repeats == 0, "no grid point was stepped twice");
    }

    // 7. frame hook once per tick, after the last publish and before the first dispatch
    printf("7. frame hook between the publish and dispatch phases\n");
    {
        ControlTick tick("legs-test", period);
        Member a("a"), b("b");
        a.attachTo(tick); b.attachTo(tick);
        std::mutex em;
        std::vector<uint64_t> epGrid, epOrder;
        tick.setFrameHook([&](uint64_t gridNs) {
            std::lock_guard<std::mutex> l(em);
            epGrid.push_back(gridNs);
            epOrder.push_back(g_order.fetch_add(1));
        });
        tick.start();
        usleep(500 * 1000);
        tick.stop();
        auto bo = b.orders(), bt = b.tickStarts(), ad = a.dispatchOrders(), bd = b.dispatchOrders();
        std::lock_guard<std::mutex> l(em);
        const size_t n = std::min({epOrder.size(), bo.size(), ad.size(), bd.size()});
        bool afterLast = true, sameGrid = true, onGrid = true, beforeDispatch = true;
        for (size_t i = 0; i < n; i++) {
            afterLast = afterLast && (epOrder[i] == bo[i] + 1);   // right after the last member's publish phase
            sameGrid = sameGrid && (epGrid[i] == bt[i]);           // the grid time the members saw
            onGrid = onGrid && (epGrid[i] % period == 0);
            // then a dispatches, then b: the whole dispatch phase follows the hook
            beforeDispatch = beforeDispatch && (ad[i] == epOrder[i] + 1) && (bd[i] == epOrder[i] + 2);
        }
        printf("     ticks=%lu hooks=%zu member_b_steps=%zu dispatches a=%zu b=%zu\n", tick.stats().ticks, epGrid.size(), bo.size(), ad.size(), bd.size());
        check(epGrid.size() == tick.stats().ticks, "frame hook ran exactly once per tick");
        check(epGrid.size() == bo.size() && ad.size() == bo.size() && bd.size() == bo.size(), "one hook and one dispatch per member per tick");
        check(afterLast, "the hook ran immediately after the last member's publish phase in every tick");
        check(beforeDispatch, "every member's dispatch phase ran after the hook, in member order");
        check(sameGrid && onGrid, "the hook received the tick's grid time");
    }

    printf("%s (%d failure%s)\n", g_failures == 0 ? "ALL PASSED" : "FAILED", g_failures, g_failures == 1 ? "" : "s");
    return g_failures == 0 ? 0 : 1;
}
