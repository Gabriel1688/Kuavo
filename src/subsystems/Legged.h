#pragma once

#include "Eigen/Core"
#include "Eigen/SparseCore"
#include "common/TrajectoryConfig.h"

#include "robot/ControlledSubsystemBase.h"
#include <mercury_shm.h>
#include "string"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <vector>

// Forward declarations
class Motor;

namespace mercury {
struct SharedMemoryLayout;
struct MotorGroupStageData;
template<typename T> struct SourceDoubleBuffer;
}  // namespace mercury

/**
 * The Legged subsystem.
 *
 * The Legged uses an unscented Kalman filter for state estimation.
 */
class Legged : public ControlledSubsystemBase<7, 2, 6> {
public:
    /// The Legged length.  unit <meter>
    static constexpr float kLength = 0.9398;

    /**
     * Distance from middle of robot to intake. unit <meter>
     */
    static constexpr float kMiddleOfRobotToIntake = 0.656;

    /**
     * Producer-consumer queue for global pose measurements from Vision
     * subsystem.
     */
    //wpi::static_circular_buffer<Vision::GlobalMeasurement, 8> visionQueue;

    Legged(int baseId,
           mercury::SharedMemoryLayout* shm = nullptr,
           mercury::SourceDoubleBuffer<mercury::MotorGroupStageData>* staging = nullptr);

    ~Legged();

    Legged(const Legged &) = delete;

    Legged &operator=(const Legged &) = delete;

    /**
     * Fault reasons passed to disableAllMotorsOnce().
     */
    enum DisableReason {
        SHM_INVALID_MAGIC = 1,
        SHM_VERSION_MISMATCH,
        SHM_LIFECYCLE_NOT_RUNNING,
        HEARTBEAT_STALE,
        EMERGENCY_STOP_ACTIVE,
        CMD_WRITE_IDX_INVALID,
        CAN_BUS_OFF
    };

    /**
     * Returns encoder displacement. unit<meter>
     */
    float getPosition() const;

    /**
     * Returns encoder velocity. unit<meters_per_second>
     */
    float getVelocity() const;

    /**
     * Resets all sensors and controller.
     */
    void reset(const Pose2d &initialPose = Pose2d());

    /**
     * Set global measurements.
     *
     * @param x         X position of the robot in meters.
     * @param y         Y position of the robot in meters.
     * @param timestamp Absolute time the translation data comes from.
     */
    void correctWithGlobalOutputs(float x, float y, long timestamp);

    /**
     * Adds a trajectory with the given waypoints.
     *
     * This can be called more than once to create a queue of trajectories.
     * Closed-loop control will be enabled to track the first trajectory.
     *
     * @param start    Starting pose.
     * @param interior Intermediate waypoints excluding heading.
     * @param end      Ending pose.
     */
    //    void addTrajectory(const frc::Pose2d& start,
    //                       const std::vector<frc::Translation2d>& interior,
    //                       const frc::Pose2d& end);

    /**
     * Adds a trajectory with the given waypoints.
     *
     * This can be called more than once to create a queue of trajectories.
     * Closed-loop control will be enabled to track the first trajectory.
     *
     * @param start    Starting pose.
     * @param interior Intermediate waypoints excluding heading.
     * @param end      Ending pose.
     * @param config   TrajectoryConfig for this trajectory. This can include
     *                 constraints on the trajectory dynamics. If adding custom
     *                 constraints, it is recommended to start with the config
     *                 returned by makeTrajectoryConfig() so differential drive
     *                 dynamics constraints are included automatically.
     */
    //    void addTrajectory(const frc::Pose2d& start,
    //                       const std::vector<frc::Translation2d>& interior,
    //                       const frc::Pose2d& end,
    //                       const frc::TrajectoryConfig& config);

    /**
     * Adds a trajectory with the given waypoints.
     *
     * This can be called more than once to create a queue of trajectories.
     * Closed-loop control will be enabled to track the first trajectory.
     *
     * @param waypoints Waypoints.
     */
    void addTrajectory(const std::vector<Pose2d> &waypoints);

    /**
     * Adds a trajectory with the given waypoints.
     *
     * This can be called more than once to create a queue of trajectories.
     * Closed-loop control will be enabled to track the first trajectory.
     *
     * @param waypoints Waypoints.
     * @param config    TrajectoryConfig for this trajectory. This can include
     *                  constraints on the trajectory dynamics. If adding custom
     *                  constraints, it is recommended to start with the config
     *                  returned by makeTrajectoryConfig() so differential drive
     *                  dynamics constraints are included automatically.
     */
    void addTrajectory(const std::vector<Pose2d> &waypoints,
                       const TrajectoryConfig &config);

    /**
     * Returns a TrajectoryConfig containing a differential drive dynamics
     * constraint with the start and end velocities set to zero.
     */
    static TrajectoryConfig makeTrajectoryConfig();

    /**
     * Returns a TrajectoryConfig containing a differential drive dynamics
     * constraint and the specified start and end velocities.
     *
     * @param startVelocity The start velocity of the trajectory.
     * @param endVelocity   The end velocity of the trajectory.
     */
    static TrajectoryConfig makeTrajectoryConfig(
        float startVelocity,
        float endVelocity);

    /**
     * Returns whether the Legged controller is at the goal waypoint.
     */
    bool atGoal() const;

    //TODO:: need to optimize the state/input/output of legged.
    /**
     * Returns the Legged state estimate.
     */
    const Eigen::Vector<double, 7> &getStates() const;

    /**
     * Returns the Legged inputs.
     */
    const Eigen::Vector<double, 2> &getInputs() const;

    /**
     * Returns how many times the vision measurement was too far from the
     * Legged pose estimate.
     */
    int getPoseMeasurementFaultCounter();

    void disabledInit() override;

    void autonomousInit() override;

    void teleopInit() override;

    void robotPeriodic() override;

    void teleopPeriodic() override;

    void controllerPeriodic() override;
    /** Dispatch phase: the MIT frames for the command controllerPeriodic() read this tick. */
    void controllerDispatch() override;
    /** ControlTick found the motor bus off: disable this leg once (operator re-enables). */
    void onMotorBusFault() override;
    /** ControlTick compared control.leg_hz with the controller's rate: a mismatch refuses enable. */
    void onRateCheck(bool refused, uint32_t tickHz, uint32_t peerHz) override;

    void onMessage(std::shared_ptr<MESSAGE> message, TCallback callback) override;

    void setEnable(bool _enable);
    void reboot();

    void updateState(TCallback &callback);

    /** Read-only access to motors for telemetry. */
    const std::vector<std::shared_ptr<Motor>> &getMotors() const { return motors; }

    /** Base CAN id (1 = left, 7 = right). */
    int getBaseId() const { return baseId; }

    // leg-tick-controller-sync D6/D9 counters, read by Robot's per-second [legs] line.
    uint64_t appliedSequence() const { return m_appliedSeqSeen.load(std::memory_order_relaxed); }
    uint64_t repeats() const { return m_cntRepeats.load(std::memory_order_relaxed); }
    uint64_t skips() const { return m_cntSkips.load(std::memory_order_relaxed); }
    uint64_t lateCommands() const { return m_cntLateCommands.load(std::memory_order_relaxed); }
    uint64_t incompleteExchanges() const { return m_cntIncomplete.load(std::memory_order_relaxed); }

    /** Human-readable subsystem name. */
    std::string getName() const { return baseId == 1 ? "left" : "right"; }

    /** Returns bitmask of responsive motors (bit i = motor i is responsive). */
    uint32_t getMotorStatusBits() const;

    /** Set SHM and staging buffer pointers (called from Robot::robotInit after SHM attach). */
    void setShmPointers(mercury::SharedMemoryLayout* shm,
                        mercury::SourceDoubleBuffer<mercury::MotorGroupStageData>* staging);

private:
    static const Eigen::Matrix<double, 2, 2> kGlobalR;

    float m_headingOffset = 0.0;

    int m_poseMeasurementFaultCounter = 0;

    void init();

    void setJointSpeed(float _speed);

    void setJointAcceleration(float _acc);

    void updateJointAngles();

    void updateJointAnglesCallback();

    void updateJointPose6D();

    void homing();

    void resting();

    void disableAllMotorsOnce(int reason);

    void setCommandMode(uint32_t _mode);

    std::vector<std::shared_ptr<Motor>> motors;
    std::atomic<bool> contact{false};
    int baseId = 0;
    int m_groupOffset = 0;  // Joint index offset: 0 for left, MOTORS_PER_GROUP for right
    std::chrono::steady_clock::time_point m_lastCheckTime{};
    std::vector<bool> m_motorResponsive;
    class CanBus* m_bus = nullptr;  // the bus this leg's motors live on (config motor.legs[].server_id)

    // Cross-process shared memory pointers (owned by Robot, not by Legged).
    // Atomic so the RT thread's snapshot in controllerPeriodic() sees the
    // nullptr written by setShmPointers() without requiring pause()/resume()
    // to act as a full memory-visibility barrier for non-atomic stores.
    std::atomic<mercury::SharedMemoryLayout*> m_shm{nullptr};
    std::atomic<mercury::SourceDoubleBuffer<mercury::MotorGroupStageData>*> m_staging{nullptr};

    // Motor safety state
    std::atomic<bool> m_motorsFaultDisabled{false};

    // Rate guard (leg-tick-controller-sync D4): set from the tick thread's owner
    // at attach, read wherever setEnable(true) is called.
    std::atomic<bool> m_rateRefused{false};
    std::atomic<bool> m_rateRefusalLogged{false};
    uint32_t m_rateTickHz = 0;
    uint32_t m_ratePeerHz = 0;
    // Step state carried from controllerPeriodic() (publish phase) to
    // controllerDispatch() (dispatch phase) within one tick; tick thread only.
    mercury::Command m_pendingCmd{};
    bool m_pendingDispatch = false;       // the command read this tick is fresh and the leg is enabled
    uint64_t m_stepStartNs = 0;           // start of this tick's controllerPeriodic()

    // Timing state
    uint64_t m_lastControllerStartNs = 0;
    uint32_t m_lastStepDurationUs = 0;    // whole step of the previous tick, published in this tick's block
    uint64_t m_stageSequence = 0;         // per-leg publish counter for the staging block

    // Command pipeline state (leg-tick-controller-sync D6, D9). Written on the tick
    // thread; the counters are atomics so the 100 Hz supervisor can log them.
    uint64_t m_lastAppliedSeq = 0;        // Command::sequence dispatched in the previous tick, 0 when none
    uint64_t m_lastDispatchNs = 0;        // when the previous tick's dispatch began (first frame out), 0 when none
    uint8_t  m_lastDispatchMask = 0;      // bit i: motor i was commanded in the previous tick
    std::atomic<uint64_t> m_appliedSeqSeen{0};
    std::atomic<uint64_t> m_cntRepeats{0};      // same sequence dispatched in two consecutive ticks
    std::atomic<uint64_t> m_cntSkips{0};        // sequences never dispatched (controller ran ahead)
    std::atomic<uint64_t> m_cntLateCommands{0}; // new command whose frame tag is older than the previous tick
    std::atomic<uint64_t> m_cntIncomplete{0};   // ticks whose previous dispatch did not get every reply
};
