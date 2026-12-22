#pragma once
/**
 * @file mercury_shm.h
 * @brief Shared-memory contract between the Kuavo robot process and the controller.
 *
 * One segment, SHM_NAME, laid out as SharedMemoryLayout. Every block has one
 * writer; readers copy through SourceDoubleBuffer::read(), which is lock-free
 * and tear-safe. Struct packing is pinned by the static_asserts at the end:
 * the ARM robot and any x86 tool must agree byte for byte.
 *
 * Layout v7 (2026-12-20): 5 motors per leg, no composed frame. The controller
 * reads the three source blocks (IMU, left leg, right leg) itself; the Kuavo
 * process no longer runs a composer thread or an MQTT logger. Logging is the
 * controller's job.
 *
 * Damiao feedback [2]: D[1:2]=POS(16-bit), D[3:4]=VEL(12-bit),
 *   D[4:5]=T(12-bit), D[6]=T_MOS, D[7]=T_Rotor
 */

#include <atomic>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cstdio>
#include <ctime>


// Cross-platform endianness guard — both ARM64 and x86-64 are LE
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "Shared-memory layout requires little-endian architecture");

// Verify lock-free atomics on target platform
static_assert(std::atomic<uint32_t>::is_always_lock_free,
              "std::atomic<uint32_t> must be lock-free for staging buffer correctness");

namespace mercury {

static constexpr int MOTORS_PER_GROUP = 5;                   // motors on one leg (one CAN bus)
static constexpr int NUM_ACT_JOINT = 2 * MOTORS_PER_GROUP;  // both legs
static constexpr const char* SHM_NAME = "/mercury_robot_ipc";
static constexpr uint32_t SHM_MAGIC = 0x4D455243; // "MERC"
static constexpr uint32_t SHM_VERSION = 7;
static constexpr uint64_t HEARTBEAT_STALE_NS = 100'000'000ULL;  // 100ms

// Source staleness, measured against each block's heartbeat_ns (CLOCK_MONOTONIC,
// written by the producer with every publish). Shared by the robot process and
// the controller so both sides draw the same line.
static constexpr uint64_t IMU_STALE_TIMEOUT_MS         = 50;
static constexpr uint64_t MOTOR_GROUP_STALE_TIMEOUT_MS = 100;
static constexpr uint64_t IMU_CRITICAL_TIMEOUT_MS      = 200;

enum class ShmLifecycle : uint32_t {
    UNINITIALIZED = 0,
    INITIALIZING  = 1,
    RUNNING       = 2,
    SHUTTING_DOWN = 3,
    TERMINATED    = 4,
};

// ============================================================
// Timing
// ============================================================
struct TimingStats {
    uint64_t min_ns   = UINT64_MAX;
    uint64_t max_ns   = 0;
    uint64_t total_ns = 0;
    uint64_t count    = 0;

    void record(uint64_t d) {
        if (d < min_ns) min_ns = d;
        if (d > max_ns) max_ns = d;
        total_ns += d;
        count++;
    }

    double avg_us() const { return count > 0 ? (total_ns / count) / 1000.0 : 0; }
    double min_us() const { return count > 0 ? min_ns / 1000.0 : 0; }
    double max_us() const { return max_ns / 1000.0; }

    void print(const char* label) const {
        printf("  %-40s avg=%.2f us  min=%.2f us  max=%.2f us  (n=%lu)\n",
               label, avg_us(), min_us(), max_us(), count);
    }
};

inline uint64_t get_monotonic_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + ts.tv_nsec;
}

inline uint64_t get_wallclock_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + ts.tv_nsec;
}

// ============================================================
// Command — written by the controller, read by both leg threads
// ============================================================

#pragma pack(push, 1)

struct Command {
    double jtorque_cmd[NUM_ACT_JOINT];
    double jpos_cmd[NUM_ACT_JOINT];     // Damiao p_des [-PMAX,PMAX] [2]
    double jvel_cmd[NUM_ACT_JOINT];     // Damiao v_des [-VMAX,VMAX] [2]
    double kp[NUM_ACT_JOINT];           // Damiao Kp [0,500] [2]
    double kd[NUM_ACT_JOINT];           // Damiao Kd [0,5] [2]
    uint8_t control_mode[NUM_ACT_JOINT]; // 0=MIT,1=PosVel,2=Vel,3=PosForce [3]
    uint8_t enabled[NUM_ACT_JOINT];     // nonzero=enable, 0=disable (controllers write 1/0)
    uint8_t _pad_cmd[4];               // Explicit padding: 2*NUM_ACT_JOINT + pad = 24 (8-byte boundary)
    uint64_t timestamp_ns;
    uint64_t sequence;
};

#pragma pack(pop)

static_assert(sizeof(Command) % 8 == 0,
              "Command must be 8-byte aligned");

// ============================================================
// Per-source staging blocks (one writer each)
//   imu_stage            ImuReader, 250 Hz
//   motor_group_a_stage  left leg, leg tick at control.leg_hz (default 400)   (joints 0..MOTORS_PER_GROUP-1)
//   motor_group_b_stage  right leg, same tick, stepped after the left leg      (joints MOTORS_PER_GROUP..NUM_ACT_JOINT-1)
// A simulated plant writes all three in place of the robot process.
// ============================================================

struct alignas(64) ImuStageData {   // 64 bytes: exactly one cache line
    double imu_ang_vel[3];          // body frame [rad/s]
    double imu_acc[3];              // body frame [g], as the IMU sends it
    uint64_t timestamp_ns;
    uint64_t sequence;
};

struct alignas(64) MotorGroupStageData {
    // Joint state — Damiao POS/VEL/T, output side of the actuator [2]. One encoder
    // per actuator and no transmission model, so there is no separate motor-side copy.
    double joint_jpos[MOTORS_PER_GROUP];
    double joint_jvel[MOTORS_PER_GROUP];
    double jtorque[MOTORS_PER_GROUP];
    uint8_t motor_status[MOTORS_PER_GROUP];   // Damiao state byte per motor
    uint8_t foot_contact;                     // this leg's foot, nonzero = in contact (0 until a sensor exists)
    uint8_t _pad[2];                          // MOTORS_PER_GROUP + 1 + pad = 8 (4-byte boundary)
    // Controller timing (populated by the leg thread; diagnostics)
    uint32_t controller_duration_us;   // this leg's own step duration within the tick
    uint32_t controller_interval_us;   // interval since the previous tick start

    uint64_t timestamp_ns;
    uint64_t sequence;
};

template<typename T>
struct SourceDoubleBuffer {
    T buffers[2];
    std::atomic<uint32_t> write_idx{0};
    std::atomic<uint64_t> sequence{0};
    std::atomic<uint64_t> heartbeat_ns{0};

    void publish(const T& data) {
        uint32_t wb = 1 - write_idx.load(std::memory_order_acquire);
        std::memcpy(&buffers[wb], &data, sizeof(T));
        // Update metadata BEFORE flipping write_idx so readers who see
        // the new index also see consistent sequence/heartbeat.
        sequence.fetch_add(1, std::memory_order_relaxed);
        heartbeat_ns.store(data.timestamp_ns, std::memory_order_relaxed);
        write_idx.store(wb, std::memory_order_release);  // release fence
    }

    // Tear-safe copy of the current buffer. The writer only ever touches the
    // buffer that is not current, so a copy can tear only if a whole publish
    // completes while it runs (then a second publish may land in the buffer
    // being read). A completed publish bumps sequence, so an unchanged
    // sequence across the copy proves the copy is clean. Retries are rare:
    // the copy is a few hundred bytes, a producer period is milliseconds.
    T read() const {
        T result;
        for (;;) {
            uint64_t s0 = sequence.load(std::memory_order_acquire);
            uint32_t rb = write_idx.load(std::memory_order_acquire);
            std::memcpy(&result, &buffers[rb], sizeof(T));
            std::atomic_thread_fence(std::memory_order_acquire);
            if (sequence.load(std::memory_order_relaxed) == s0) return result;
        }
    }

    // Age of the newest sample in ms; UINT64_MAX when nothing was ever published.
    uint64_t age_ms(uint64_t now_ns) const {
        uint64_t hb = heartbeat_ns.load(std::memory_order_acquire);
        if (hb == 0) return UINT64_MAX;
        return hb >= now_ns ? 0 : (now_ns - hb) / 1'000'000ULL;
    }
};

// ============================================================
// Debug blocks (first appended in layout v6, one writer each)
// debug_truth: written by a simulated plant (ground truth from the physics
//   engine); hardware never writes it, so its sequence stays 0.
// debug_estimate: written by the controller (its base state estimate).
// No Kuavo logic reads either block; they serve external tooling only.
// ============================================================

struct alignas(64) DebugTruthData {
    uint32_t source;           // 0 = none, 1 = MuJoCo plant
    uint32_t event_code;       // reserved for simulation scenarios (0 = none)
    double base_pos[3];        // world frame [m]
    double base_quat[4];       // w, x, y, z
    double base_lin_vel[3];    // world frame [m/s]
    double base_ang_vel[3];    // body frame [rad/s]
    double foot_grf[2][3];     // [left, right] ground reaction force [N]
    uint8_t foot_contact[2];   // [left, right] nonzero = in contact
    uint8_t _pad2[6];          // Explicit padding to 8-byte boundary
    double sim_time_s;
    uint64_t timestamp_ns;
    uint64_t sequence;
};

struct alignas(64) DebugEstimateData {
    double base_pos[3];        // estimator frame (origin: stance foot) [m]
    double base_quat[4];       // w, x, y, z
    double base_lin_vel[3];    // [m/s]
    double base_ang_vel[3];    // body frame [rad/s]
    int32_t stance_foot;
    int32_t phase;             // controller phase, -1 when no test runs
    double ctrl_time_s;        // controller running time since start [s]
    double test_time_s;        // time since the test took over from settling [s]
    uint64_t timestamp_ns;
    uint64_t sequence;
};

static_assert(sizeof(DebugTruthData) == 192, "DebugTruthData size mismatch");
static_assert(sizeof(DebugEstimateData) == 192, "DebugEstimateData size mismatch");

// ============================================================
// Shared Memory Layout (between controller and robot process)
// ============================================================

struct SharedMemoryLayout {
    std::atomic<uint32_t> magic;
    uint32_t version;
    uint32_t num_joints;
    uint32_t control_freq_hz;
    std::atomic<uint32_t> lifecycle_state;

    // Sensor sources, robot process (or simulated plant) -> controller.
    SourceDoubleBuffer<ImuStageData>        imu_stage;
    SourceDoubleBuffer<MotorGroupStageData> motor_group_a_stage;
    SourceDoubleBuffer<MotorGroupStageData> motor_group_b_stage;

    // Command, controller -> leg threads. Same double-buffer protocol, spelled
    // out because Command is packed and carries no alignas.
    Command cmd_buffers[2];
    std::atomic<uint32_t> cmd_write_idx{0};
    std::atomic<uint64_t> cmd_sequence{0};

    std::atomic<uint64_t> controller_heartbeat_ns{0};
    std::atomic<bool> emergency_stop{false};
    // Set by the Mercury controller to request an immediate motor disable;
    // mirrored into emergency_stop by Robot::robotPeriodic().
    std::atomic<bool> controller_emergency_stop{false};

    uint16_t motor_can_ids[NUM_ACT_JOINT];
    uint32_t robot_id;

    // Debug blocks, see above (appended in v6).
    SourceDoubleBuffer<DebugTruthData>    debug_truth;
    SourceDoubleBuffer<DebugEstimateData> debug_estimate;
};

static_assert(sizeof(std::atomic<uint32_t>) == sizeof(uint32_t),
              "atomic<uint32_t> must match uint32_t size for SHM compatibility");
static_assert(alignof(std::atomic<uint32_t>) == alignof(uint32_t),
              "atomic<uint32_t> must match uint32_t alignment for SHM compatibility");
static_assert(sizeof(std::atomic<uint64_t>) == sizeof(uint64_t),
              "atomic<uint64_t> must match uint64_t size for SHM compatibility");
static_assert(alignof(std::atomic<uint64_t>) == alignof(uint64_t),
              "atomic<uint64_t> must match uint64_t alignment for SHM compatibility");
static_assert(sizeof(SharedMemoryLayout) % 8 == 0,
              "SharedMemoryLayout must be 8-byte aligned for cross-platform compatibility");

// v7 layout pins: 5 motors per leg, 10 joints, three source blocks and the
// command, no composed frame, no imu_inc, no motor telemetry, no motor-side
// position/velocity copy. Nothing past the header keeps a v6 offset; a v6 peer
// is rejected by the SHM_VERSION check. Any change here requires a bump.
static_assert(sizeof(ImuStageData) == 64, "ImuStageData size mismatch");
static_assert(sizeof(MotorGroupStageData) == 192, "MotorGroupStageData size mismatch");
static_assert(sizeof(Command) == 440, "Command size mismatch");
static_assert(offsetof(SharedMemoryLayout, lifecycle_state) == 16,
              "offset of lifecycle_state changed");
static_assert(offsetof(SharedMemoryLayout, imu_stage) == 64,
              "offset of imu_stage changed");
static_assert(offsetof(SharedMemoryLayout, motor_group_a_stage) == 256,
              "offset of motor_group_a_stage changed");
static_assert(offsetof(SharedMemoryLayout, motor_group_b_stage) == 704,
              "offset of motor_group_b_stage changed");
static_assert(offsetof(SharedMemoryLayout, cmd_buffers) == 1152,
              "offset of cmd_buffers changed");
static_assert(offsetof(SharedMemoryLayout, controller_heartbeat_ns) == 2048,
              "offset of controller_heartbeat_ns changed");
static_assert(offsetof(SharedMemoryLayout, robot_id) == 2080,
              "offset of robot_id changed");
static_assert(offsetof(SharedMemoryLayout, debug_truth) == 2112,
              "offset of debug_truth changed");
static_assert(offsetof(SharedMemoryLayout, debug_estimate) == 2560,
              "offset of debug_estimate changed");
static_assert(sizeof(SharedMemoryLayout) == 3008,
              "SharedMemoryLayout v7 size mismatch");

// Damiao motor protocol constants [2]
static constexpr double P_MAX = 12.5;
static constexpr double V_MAX = 45.0;
static constexpr double T_MAX = 18.0;

// Protocol helpers [2][3]
inline uint16_t double_to_uint(double x, double x_min, double x_max, int bits) {
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    return static_cast<uint16_t>(((x - x_min) / (x_max - x_min)) * ((1 << bits) - 1));
}

inline double uint_to_double(uint16_t x, double min_v, double max_v, int bits) {
    return (static_cast<double>(x) / ((1 << bits) - 1)) * (max_v - min_v) + min_v;
}

} // namespace mercury
