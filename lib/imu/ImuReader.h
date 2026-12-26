#pragma once

#include <mercury_shm.h>
#include "motor/CanTransport.h"
#include <atomic>
#include <cstdint>
#include <memory>
#include <pthread.h>
#include <string>

/**
 * LPMS-IG1 sequential CAN reader (32-bit float mode).
 *
 * A dedicated thread receives the IMU's CAN frames through a CanTransport
 * (the E810 UDP bridge today, a SocketCAN channel shared with the left leg
 * from the cut-over on), keeps the frames in [base_id, base_id + num_frames)
 * and unpacks two IEEE-754 float32 values per 8-byte payload.
 *
 * Device configuration: 3 frames per cycle, 0x515 0x516 0x517 in that order,
 * 500 Hz since 2026-12-23 (250 Hz before), channels gyroscope (3, rad/s,
 * bias calibrated) then accelerometer (3, g), two IEEE-754 float32 values per
 * 8-byte frame:
 *   +0  (0x515)  gyro X   gyro Y
 *   +1  (0x516)  gyro Z   acc X
 *   +2  (0x517)  acc Y    acc Z
 * Until 2026-12-26 the acceleration channel was the device's linear
 * (gravity-compensated) output (test/LPMS_IG2.csv, 2026-12-12), which the
 * controller cannot initialise from. It is now the calibrated accelerometer.
 * Bench test 2026-12-26 (robot hanging, nose lifted 90 degrees): the gyro is
 * right-handed body rates in rad/s and needs no change; the accelerometer
 * reports the gravity direction in the body frame, the negative of specific
 * force on all three axes (z = -1.0 g upright, x went to -1.0 g nose up).
 * The reader negates the three acceleration values when
 * imu.acc_convention is gravity_vector (the default) so that the staged
 * imu_acc is specific force in g, +1 on z when upright, as the MuJoCo
 * simulator publishes and the controller's orientation init expects. This is
 * a device convention, not a mounting flip: the mounting pose (tech_debt
 * 7c.1) is a separate, still unmeasured transform that applies to both
 * sensors. Gyro values are passed on as transmitted. Further frames, if the
 * device is ever configured to send them, are counted toward the cycle but
 * not copied into ImuStageData.
 *
 * config/config.yaml, imu: base_id, num_frames, rate_hz, transport, interface,
 * acc_convention.
 *
 * After the last frame of a cycle the aggregated ImuStageData is published to
 * a lock-free SourceDoubleBuffer, stamped with the kernel receive time of that
 * frame when the transport provides one.
 */
class ImuReader {
public:
    /// Upper bound on frames per cycle the reader accepts from config.
    static constexpr int kMaxFrames = 8;

    ImuReader();
    ~ImuReader();

    ImuReader(const ImuReader &) = delete;
    ImuReader &operator=(const ImuReader &) = delete;

    /// Open the transport and start the receiver thread. Reads Config::instance().imu().
    void start();

    /// Signal the thread to stop, join it and close the transport.
    void shutdown();

    /// Inject the lock-free staging buffer before start().
    void setStagingBuffer(mercury::SourceDoubleBuffer<mercury::ImuStageData> *ptr) {
        m_stage.store(ptr, std::memory_order_release);
    }

    // Counters for telemetry / soak tests.
    uint64_t framesReceived() const { return m_framesReceived.load(std::memory_order_relaxed); }
    uint64_t cyclesPublished() const { return m_cyclesPublished.load(std::memory_order_relaxed); }
    uint64_t framesOutOfRange() const { return m_framesOutOfRange.load(std::memory_order_relaxed); }

private:
    void run();
    static void *threadEntry(void *arg);
    std::unique_ptr<CanTransport> makeTransport() const;

    uint32_t m_baseId{0x515};
    int m_numFrames{3};
    double m_rateHz{500.0};
    double m_accSign{-1.0};   // -1: device reports the gravity direction (gravity_vector); +1: specific_force
    std::unique_ptr<CanTransport> m_transport;

    // Thread
    pthread_t m_threadId{};
    std::atomic<bool> m_shutdown{false};
    bool m_threadCreated{false};

    // Staging buffer (set before start(), cleared on detach; atomic so the
    // reader thread sees nullptr promptly after setStagingBuffer(nullptr)).
    std::atomic<mercury::SourceDoubleBuffer<mercury::ImuStageData> *> m_stage{nullptr};

    // Per-cycle accumulator (accessed only by the reader thread)
    int m_frameCount{0};
    mercury::ImuStageData m_accumulator{};
    uint64_t m_sequence{0};

    std::atomic<uint64_t> m_framesReceived{0};
    std::atomic<uint64_t> m_cyclesPublished{0};
    std::atomic<uint64_t> m_framesOutOfRange{0};
};
