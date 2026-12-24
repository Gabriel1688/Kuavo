/**
 * @file mercury_controller.cpp
 * @brief Whole-body controller test: reads the three source blocks (layout v8)
 *
 * Reads imu_stage, motor_group_a_stage and motor_group_b_stage directly, the
 * way the real controller does, and measures per-source age and staleness.
 * Free-running at -freq (no grid, no wait on the tick counter); each command
 * carries the tick counter it saw as frame_tick_seq, and the report shows the
 * ticks seen and the legs' applied sequence and replies mask (v8 fields).
 *
 * Usage:
 *   ./mercury_controller [-freq 200] [-dur 10] [-joints 10]
 *
 *   -dur 0 means run forever (until SIGINT/SIGTERM).
 */

#include <mercury_shm.h>

#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <cerrno>

using namespace mercury;

static volatile bool g_running = true;
static void signal_handler(int) { g_running = false; }

/**
 * Wake-up latency histogram: how late clock_nanosleep returned relative to the
 * requested wake time. The plan (section 6.5) asks for p99 under 50 us and max
 * under 200 us on the controller's dedicated core.
 */
struct WakeLatency {
    static constexpr uint64_t kEdgesUs[] = {10, 20, 50, 100, 200, 500, 1000};
    static constexpr int kBuckets = 8;  // 7 edges + overflow
    uint64_t buckets[kBuckets] = {};
    TimingStats stats;

    void record(uint64_t late_ns) {
        stats.record(late_ns);
        uint64_t us = late_ns / 1000;
        int b = 0;
        while (b < kBuckets - 1 && us >= kEdgesUs[b]) b++;
        buckets[b]++;
    }

    double percentile_us(double p) const {
        if (stats.count == 0) return 0.0;
        uint64_t target = static_cast<uint64_t>(p * stats.count + 0.999999);
        uint64_t acc = 0;
        for (int b = 0; b < kBuckets; b++) {
            acc += buckets[b];
            if (acc >= target) return b < kBuckets - 1 ? static_cast<double>(kEdgesUs[b]) : stats.max_us();
        }
        return stats.max_us();
    }

    void print() const {
        printf("  Wake-up latency (late vs. requested wake):\n");
        printf("    avg=%.1f us  p99<=%.0f us  max=%.1f us  (n=%lu)\n",
               stats.avg_us(), percentile_us(0.99), stats.max_us(), stats.count);
        uint64_t lo = 0;
        for (int b = 0; b < kBuckets; b++) {
            if (b < kBuckets - 1) printf("    [%4lu, %4lu) us: %lu\n", lo, kEdgesUs[b], buckets[b]);
            else printf("    [%4lu,  inf) us: %lu\n", lo, buckets[b]);
            if (b < kBuckets - 1) lo = kEdgesUs[b];
        }
    }
};

/**
 * Pin the calling thread to `cpu` (-1 = leave alone) and give it SCHED_FIFO
 * `prio` (0 = leave alone). Failures are reported, never fatal: the controller
 * still runs, just not on the dedicated core.
 */
static void apply_rt(int cpu, int prio) {
    if (cpu >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpu, &set);
        if (sched_setaffinity(0, sizeof(set), &set) != 0)
            fprintf(stderr, "[sched] affinity cpu=%d refused: %s\n", cpu, strerror(errno));
    }
    if (prio > 0) {
        struct sched_param sp{};
        sp.sched_priority = prio;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
            fprintf(stderr, "[sched] SCHED_FIFO/%d refused: %s (needs cap_sys_nice and RT cgroup bandwidth)\n",
                    prio, strerror(errno));
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        struct rlimit rl{};
        getrlimit(RLIMIT_MEMLOCK, &rl);
        fprintf(stderr, "[sched] mlockall refused: %s (RLIMIT_MEMLOCK=%ld KiB; use LimitMEMLOCK=infinity)\n",
                strerror(errno), rl.rlim_cur == RLIM_INFINITY ? -1L : static_cast<long>(rl.rlim_cur / 1024));
    }
    int policy = sched_getscheduler(0);
    struct sched_param got{};
    sched_getparam(0, &got);
    cpu_set_t cur;
    CPU_ZERO(&cur);
    sched_getaffinity(0, sizeof(cur), &cur);
    printf("[sched] control thread: %s/%d cpu=", policy == SCHED_FIFO ? "fifo" : policy == SCHED_RR ? "rr" : "other",
           got.sched_priority);
    bool first = true;
    for (int c = 0; c < CPU_SETSIZE; c++)
        if (CPU_ISSET(c, &cur)) { printf("%s%d", first ? "" : ",", c); first = false; }
    printf("\n");
}

class ControllerTestBench {
public:
    bool init(uint32_t num_joints, uint32_t control_freq) {
        num_joints_ = num_joints;
        control_freq_ = control_freq;
        loop_period_ns_ = 1'000'000'000ULL / control_freq;

        int fd = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
        if (fd < 0) { perror("shm_open"); return false; }
        // The robot attaches as an unprivileged user while this runs as a root service:
        // make the segment world-writable regardless of the service umask (0022 -> 0644).
        if (fchmod(fd, 0666) < 0) { perror("fchmod"); close(fd); return false; }
        if (ftruncate(fd, sizeof(SharedMemoryLayout)) < 0) {
            perror("ftruncate"); close(fd); return false;
        }
        void* ptr = mmap(nullptr, sizeof(SharedMemoryLayout),
                         PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        close(fd);
        if (ptr == MAP_FAILED) { perror("mmap"); return false; }

        layout_ = static_cast<SharedMemoryLayout*>(ptr);

        // Initialize header (magic is written LAST as the release-acquire sentinel)
        layout_->version = SHM_VERSION;  // v4 layout
        layout_->num_joints = num_joints;
        layout_->control_freq_hz = control_freq;
        layout_->robot_id = 1;
        layout_->emergency_stop.store(false, std::memory_order_relaxed);
        layout_->controller_heartbeat_ns.store(get_monotonic_ns(), std::memory_order_relaxed);
        layout_->lifecycle_state.store(
            static_cast<uint32_t>(ShmLifecycle::RUNNING),
            std::memory_order_release);
        layout_->magic.store(SHM_MAGIC, std::memory_order_release);

        std::memset(layout_->cmd_buffers, 0, sizeof(layout_->cmd_buffers));

        for (uint32_t i = 0; i < num_joints; i++) {
            layout_->motor_can_ids[i] = static_cast<uint16_t>(i + 1);
        }

        printf("Controller initialized: %u joints @ %u Hz (layout v%u)\n",
               num_joints, control_freq, SHM_VERSION);
        printf("SHM layout size: %zu bytes\n", sizeof(SharedMemoryLayout));
        printf("  ImuStageData:        %zu bytes\n", sizeof(ImuStageData));
        printf("  MotorGroupStageData: %zu bytes\n", sizeof(MotorGroupStageData));
        printf("  Command:             %zu bytes\n\n", sizeof(Command));
        return true;
    }

    void run(double duration_seconds) {
        bool finite = (duration_seconds > 0.0);
        if (finite) {
            printf("Running controller for %.1f seconds...\n\n", duration_seconds);
        } else {
            printf("Running controller indefinitely (dur=0); press Ctrl-C to stop...\n\n");
        }

        uint64_t total_iterations = finite
            ? static_cast<uint64_t>(duration_seconds * control_freq_)
            : UINT64_MAX;
        uint64_t iteration = 0;
        uint64_t missed_deadlines = 0;

        // Per-source staleness counters
        uint64_t last_imu_seq = 0, last_grpA_seq = 0, last_grpB_seq = 0;
        uint64_t imu_stale_count = 0, grpA_stale_count = 0, grpB_stale_count = 0;

        Command cmd{};
        ImuStageData imu{};
        MotorGroupStageData grpA{}, grpB{};

        for (uint32_t j = 0; j < num_joints_; j++) {
            cmd.enabled[j] = 1;
            cmd.control_mode[j] = 0;  // MIT mode [2]
            cmd.kp[j] = 50.0;         // Kp [0, 500] [2]
            cmd.kd[j] = 1.0;          // Kd [0, 5] [2]
        }

        uint64_t next_wakeup = get_monotonic_ns();

        while (g_running && (duration_seconds <= 0 || iteration < total_iterations)) {
            uint64_t cycle_start = get_monotonic_ns();

            // ---- Generate sinusoidal trajectory ----
            double t = static_cast<double>(iteration) / control_freq_;
            for (uint32_t j = 0; j < num_joints_; j++) {
                double phase = 2.0 * M_PI * 0.5 * t + j * M_PI / 6.0;
                cmd.jpos_cmd[j] = 1.0 * std::sin(phase);
                cmd.jvel_cmd[j] = 1.0 * M_PI * std::cos(phase);
                cmd.jtorque_cmd[j] = 0.0;
            }
            cmd.sequence = iteration;
            // v8: tag the command with the frame (tick) it was computed from
            uint32_t tick = layout_->leg_tick_seq.load(std::memory_order_acquire);
            if (tick != last_tick_) { ticks_seen_++; last_tick_ = tick; }
            cmd.frame_tick_seq = tick;

            // ---- Timed SHM Write (command) ----
            uint64_t write_start = get_monotonic_ns();
            cmd.timestamp_ns = write_start;
            uint32_t wb = 1 - layout_->cmd_write_idx.load(std::memory_order_acquire);
            std::memcpy(&layout_->cmd_buffers[wb], &cmd, sizeof(Command));
            layout_->cmd_write_idx.store(wb, std::memory_order_release);
            layout_->cmd_sequence.fetch_add(1, std::memory_order_release);
            layout_->controller_heartbeat_ns.store(write_start, std::memory_order_release);
            uint64_t write_end = get_monotonic_ns();
            write_stats_.record(write_end - write_start);

            // ---- Timed SHM Read (three source blocks, tear-safe) ----
            uint64_t read_start = get_monotonic_ns();
            imu  = layout_->imu_stage.read();
            grpA = layout_->motor_group_a_stage.read();
            grpB = layout_->motor_group_b_stage.read();
            uint64_t read_end = get_monotonic_ns();
            read_stats_.record(read_end - read_start);

            // ---- Per-source staleness check ----
            if (imu.sequence == last_imu_seq && iteration > 10)
                imu_stale_count++;
            if (grpA.sequence == last_grpA_seq && iteration > 10)
                grpA_stale_count++;
            if (grpB.sequence == last_grpB_seq && iteration > 10)
                grpB_stale_count++;

            last_imu_seq  = imu.sequence;
            last_grpA_seq = grpA.sequence;
            last_grpB_seq = grpB.sequence;

            // ---- Per-source age measurement ----
            uint64_t now = get_monotonic_ns();
            if (imu.timestamp_ns > 0) {
                imu_age_stats_.record(now - imu.timestamp_ns);
            }
            if (grpA.timestamp_ns > 0) {
                grpA_age_stats_.record(now - grpA.timestamp_ns);
            }
            if (grpB.timestamp_ns > 0) {
                grpB_age_stats_.record(now - grpB.timestamp_ns);
            }

            // ---- Full cycle timing ----
            uint64_t cycle_end = get_monotonic_ns();
            uint64_t cycle_dur = cycle_end - cycle_start;
            cycle_stats_.record(cycle_dur);
            if (cycle_dur > loop_period_ns_) missed_deadlines++;

            // ---- Sleep ----
            next_wakeup += loop_period_ns_;
            uint64_t now2 = get_monotonic_ns();
            if (next_wakeup > now2) {
                struct timespec ts;
                uint64_t sleep_ns = next_wakeup - now2;
                ts.tv_sec = sleep_ns / 1'000'000'000ULL;
                ts.tv_nsec = sleep_ns % 1'000'000'000ULL;
                clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);
                uint64_t woke = get_monotonic_ns();
                wake_latency_.record(woke > next_wakeup ? woke - next_wakeup : 0);
            } else {
                next_wakeup = now2 + loop_period_ns_;
            }

            iteration++;

            if (iteration % (control_freq_ * 2) == 0) {
                printf("  [%6.1fs] iter=%lu  imu_seq=%lu  grpA_seq=%lu  grpB_seq=%lu  "
                       "cycle=%.1fus  wake_p99<=%.0fus  wake_max=%.1fus\n",
                       t, iteration,
                       imu.sequence,
                       grpA.sequence,
                       grpB.sequence,
                       cycle_stats_.avg_us(),
                       wake_latency_.percentile_us(0.99),
                       wake_latency_.stats.max_us());
            }
        }

        printf("\n");
        printf("============================================================\n");
        printf("  CONTROLLER TIMING REPORT (layout v%u)\n", SHM_VERSION);
        printf("============================================================\n");
        printf("  Total iterations:     %lu\n", iteration);
        printf("  Effective frequency:  %.1f Hz\n",
               static_cast<double>(iteration) * 1e9 /
               (cycle_stats_.total_ns > 0 ? cycle_stats_.total_ns : 1));
        printf("  Missed deadlines:     %lu (%.2f%%)\n",
               missed_deadlines,
               100.0 * missed_deadlines / std::max(iteration, 1UL));
        printf("\n");
        printf("  Per-Source Staleness:\n");
        printf("    IMU stale reads:        %lu (%.2f%%)\n",
               imu_stale_count, 100.0 * imu_stale_count / std::max(iteration, 1UL));
        printf("    Motor Grp A stale:      %lu (%.2f%%)\n",
               grpA_stale_count, 100.0 * grpA_stale_count / std::max(iteration, 1UL));
        printf("    Motor Grp B stale:      %lu (%.2f%%)\n",
               grpB_stale_count, 100.0 * grpB_stale_count / std::max(iteration, 1UL));
        printf("\n");
        wake_latency_.print();
        printf("\n");
        printf("  SHM Latency:\n");
        write_stats_.print("SHM write (cmd publish)");
        read_stats_.print("SHM read (3 source blocks)");
        cycle_stats_.print("Full cycle (compute+IO)");
        printf("\n");
        printf("  Per-Source Data Age (at read time):\n");
        imu_age_stats_.print("IMU data age");
        grpA_age_stats_.print("Motor Grp A data age");
        grpB_age_stats_.print("Motor Grp B data age");
        printf("============================================================\n\n");

        printf("  Last sensor snapshot:\n");
        printf("    IMU ang_vel:     [%.3f, %.3f, %.3f]\n",
               imu.imu_ang_vel[0], imu.imu_ang_vel[1], imu.imu_ang_vel[2]);
        printf("    Joint 0 pos:     %.4f rad\n", grpA.joint_jpos[0]);
        printf("    Joint %d pos:     %.4f rad  (from Grp B)\n", MOTORS_PER_GROUP, grpB.joint_jpos[0]);
        printf("    foot contact:    L %u  R %u\n", grpA.foot_contact, grpB.foot_contact);
        printf("    leg ticks seen:  %lu (counter now %u)\n", ticks_seen_, layout_->leg_tick_seq.load(std::memory_order_acquire));
        printf("    applied seq:     L %lu  R %lu   replies mask: L 0x%02x  R 0x%02x\n",
               grpA.cmd_sequence_applied, grpB.cmd_sequence_applied, grpA.replies_mask, grpB.replies_mask);
        printf("    IMU ts age:      %.1f us\n",
               (get_monotonic_ns() - imu.timestamp_ns) / 1000.0);
        printf("    Grp A ts age:    %.1f us\n",
               (get_monotonic_ns() - grpA.timestamp_ns) / 1000.0);
        printf("    Grp B ts age:    %.1f us\n",
               (get_monotonic_ns() - grpB.timestamp_ns) / 1000.0);
        printf("\n");
    }

    ~ControllerTestBench() {
        if (layout_) {
            layout_->lifecycle_state.store(
                static_cast<uint32_t>(ShmLifecycle::SHUTTING_DOWN),
                std::memory_order_release);
            layout_->emergency_stop.store(true, std::memory_order_release);
            layout_->lifecycle_state.store(
                static_cast<uint32_t>(ShmLifecycle::TERMINATED),
                std::memory_order_release);
            munmap(layout_, sizeof(SharedMemoryLayout));
        }
        shm_unlink(SHM_NAME);
    }

private:
    SharedMemoryLayout* layout_ = nullptr;
    uint32_t num_joints_ = NUM_ACT_JOINT;
    uint32_t control_freq_ = 1000;
    uint64_t loop_period_ns_ = 1'000'000;

    TimingStats write_stats_, read_stats_, cycle_stats_;
    TimingStats imu_age_stats_, grpA_age_stats_, grpB_age_stats_;
    WakeLatency wake_latency_;
    uint32_t last_tick_ = 0;
    uint64_t ticks_seen_ = 0;
};

int main(int argc, char* argv[]) {
    setvbuf(stdout, nullptr, _IOLBF, 0);  // one line per write under systemd (journal) or a file, not only on a tty
    uint32_t freq = 200;
    double duration = 10.0;
    uint32_t joints = NUM_ACT_JOINT;
    int cpu = 1;      // the dedicated controller core (CAN-over-SPI plan, section 6)
    int prio = 84;    // SCHED_FIFO priority; 0 keeps SCHED_OTHER

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-freq") == 0 && i + 1 < argc)
            freq = atoi(argv[++i]);
        else if (strcmp(argv[i], "-dur") == 0 && i + 1 < argc)
            duration = atof(argv[++i]);
        else if (strcmp(argv[i], "-joints") == 0 && i + 1 < argc)
            joints = atoi(argv[++i]);
        else if (strcmp(argv[i], "-cpu") == 0 && i + 1 < argc)
            cpu = atoi(argv[++i]);
        else if (strcmp(argv[i], "-prio") == 0 && i + 1 < argc)
            prio = atoi(argv[++i]);
        else if (strcmp(argv[i], "-h") == 0) {
            printf("Usage: %s [-freq Hz] [-dur sec (0=forever)] [-joints N] [-cpu N|-1] [-prio P|0]\n", argv[0]);
            printf("  -cpu   pin the control thread to this core (default 1, -1 = no pinning)\n");
            printf("  -prio  SCHED_FIFO priority of the control thread (default 84, 0 = SCHED_OTHER)\n");
            return 0;
        }
    }

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    // The control loop runs on the main thread; pin and lock before touching SHM
    // so every page it will ever use is resident and faulted in on the right core.
    apply_rt(cpu, prio);

    ControllerTestBench bench;
    if (!bench.init(joints, freq)) return 1;

    printf("Waiting 2 seconds for actuator threads to attach...\n\n");
    std::this_thread::sleep_for(std::chrono::seconds(2));

    bench.run(duration);
    return 0;
}
