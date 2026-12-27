#include "Legged.h"
#include <mercury_shm.h>
#include <cstring>
#include "Eigen/Core"
#include "common/Config.h"
#include "ds/DriverStation.h"
#include "motor/Motor.h"
#include "motor/CanBus.h"
#include "robot/ControlledSubsystemBase.h"
#include "robot/RobotBase.h"
#include "spdlog/sinks/rotating_file_sink.h"// For size-based rotation
#include "spdlog/spdlog.h"
#include <cmath>
#include <cstdio>
#include <unistd.h>
//TODO:: refactor the base class of subsystem.

static constexpr uint64_t COMMAND_STALE_THRESHOLD_NS = mercury::HEARTBEAT_STALE_NS;
static constexpr uint64_t HEARTBEAT_TIMEOUT_NS = mercury::HEARTBEAT_STALE_NS;

Legged::Legged(int baseId,
               mercury::SharedMemoryLayout* shm,
               mercury::SourceDoubleBuffer<mercury::MotorGroupStageData>* staging)
    : baseId(baseId), m_shm(shm), m_staging(staging) {
    // Compute joint index offset: left leg = 0, right leg = MOTORS_PER_GROUP
    m_groupOffset = (baseId == 1) ? 0 : mercury::MOTORS_PER_GROUP;
    {
        const int busId = Config::instance().busForDevice(baseId);
        m_bus = &CanBus::getInstance(busId < 0 ? 0 : busId);
    }

    // Reset the pose estimate to the field's bottom-left corner with the turret
    // facing in the target's general direction. This is relatively close to the
    // robot's testing configuration, so the turret won't hit the soft limits.
    reset(Pose2d{0.0, 0.0, 0.0});
    int motorsPerLeg = Config::instance().motor().motorsPerLeg;
    for (int idx = baseId; idx < baseId + motorsPerLeg; idx++) {
        motors.emplace_back(std::make_shared<Motor>(MotorType::DM8009, idx));
    }
    m_motorResponsive.resize(motors.size(), false);
    // Enable all motors
    SPDLOG_INFO("Enabling Subsystem {}", baseId == 1 ? "Left" : "Right");
    for (auto motor : motors) {
        motor->enableMotor();
    }
    usleep(200);
    // Signal that the derived class is fully constructed and
    // controllerPeriodic() is safe to call from the RT thread.
    markReady();
    
    // Set thread name now that derived class is fully constructed
    setThreadName();
}

void Legged::reset(const Pose2d &initialPose) {
}

void Legged::controllerPeriodic() {
    uint64_t cp_start = mercury::get_monotonic_ns();
    uint64_t now_ns = cp_start;
    // Publish phase. Whatever happens below, the dispatch phase of this tick
    // (controllerDispatch) only sends when m_pendingDispatch is set here.
    m_stepStartNs = cp_start;
    m_pendingDispatch = false;

    // Snapshot the SHM pointer into a local so it cannot change mid-function.
    // The atomic load ensures we see the nullptr written by setShmPointers()
    // even if the munmap has already reclaimed the underlying pages.
    auto* shm = m_shm.load(std::memory_order_acquire);

    // SHM lifecycle validation (every 5ms / 200Hz)
    if (!shm) {
        SPDLOG_TRACE("[{}] controllerPeriodic: SHM not attached, skipping.", getName());
        return;
    }

    uint32_t magic = shm->magic.load(std::memory_order_acquire);
    if (magic != mercury::SHM_MAGIC) {
        SPDLOG_TRACE("[{}] controllerPeriodic: invalid SHM magic, skipping.", getName());
        disableAllMotorsOnce(SHM_INVALID_MAGIC);
        return;
    }

    if (shm->version != mercury::SHM_VERSION) {
        SPDLOG_WARN("[{}] controllerPeriodic: SHM version mismatch (expected {}, got {}), disabling motors.",
                    getName(), mercury::SHM_VERSION, shm->version);
        disableAllMotorsOnce(SHM_VERSION_MISMATCH);
        return;
    }

    auto lifecycle = static_cast<mercury::ShmLifecycle>(
        shm->lifecycle_state.load(std::memory_order_acquire));
    if (lifecycle != mercury::ShmLifecycle::RUNNING) {
        SPDLOG_TRACE("[{}] controllerPeriodic: SHM lifecycle not RUNNING, skipping.", getName());
        disableAllMotorsOnce(SHM_LIFECYCLE_NOT_RUNNING);
        return;
    }

    uint64_t heartbeat = shm->controller_heartbeat_ns.load(std::memory_order_acquire);
    uint64_t hb_age_ns = (heartbeat != 0 && heartbeat <= now_ns)
                        ? (now_ns - heartbeat) : 0;
    if (heartbeat == 0 || hb_age_ns > HEARTBEAT_TIMEOUT_NS) {
        SPDLOG_WARN("[{}] controllerPeriodic: producer heartbeat stale ({}ms), disabling motors.",
                    getName(), hb_age_ns / 1'000'000ULL);
        disableAllMotorsOnce(HEARTBEAT_STALE);
        return;
    }

    // CAN bus off (reported by SocketCAN error frames): nothing can reach the
    // motors and no feedback can arrive, so fail safe exactly like a stale
    // heartbeat. Recovery needs an operator re-enable, as for every other fault.
    if (m_bus && m_bus->state() == CanBus::State::BUS_OFF) {
        disableAllMotorsOnce(CAN_BUS_OFF);  // logs once; the bus-state transition is logged by CanBus
        return;
    }

    // Emergency stop (mercury_shm.h, emergency_stop state machine; tech_debt 1.3): the latched robot-wide
    // stop set by the operator (Back+Start), by Robot::robotPeriodic on a critically stale IMU or
    // controller heartbeat, by the controller on shutdown, or mirrored from controller_emergency_stop.
    // Disable the motors once (Damiao disable frame, free joints) and dispatch nothing while it is set.
    // Only an explicit operator enable clears the flag (Robot.cpp) and re-enables the motors; a cause
    // that persists sets it again within one robotPeriodic.
    if (shm->emergency_stop.load(std::memory_order_acquire)) {
        SPDLOG_TRACE("[{}] controllerPeriodic: emergency_stop active, disabling motors.", getName());
        disableAllMotorsOnce(EMERGENCY_STOP_ACTIVE);
        return;
    }

    // MIT mapping read-back (Controller_Bip tech_debt 5.4, 7e.3). The host encodes every command and
    // decodes every feedback value with MOTOR_LIMIT_PARAMS; a motor whose PMAX/VMAX/TMAX registers differ
    // (two hardware revisions, a re-flash, a vendor-tool edit) would receive torques scaled by the ratio.
    // A mismatch is a fault like any other: motors disabled, nothing dispatched, until the registers are
    // fixed and the sweep reads them back equal (then an operator enable clears the fault latch). Until
    // every motor of the leg has been read back, commands are not dispatched either (the motors stay
    // enabled with no MIT command, i.e. free); motor.require_mapping_check: false in config.yaml
    // disables that wait, not the mismatch check.
    bool mappingUnknown = false;
    for (const auto& motor : motors) {
        const auto check = motor->mappingCheck();
        if (check == Motor::MappingCheck::MISMATCH) {
            disableAllMotorsOnce(MAPPING_MISMATCH);
            return;
        }
        if (check == Motor::MappingCheck::UNKNOWN) mappingUnknown = true;
    }
    const bool mappingGate = mappingUnknown && Config::instance().motor().requireMappingCheck;
    if (mappingGate && !m_mappingWaitLogged) {
        m_mappingWaitLogged = true;
        SPDLOG_INFO("[{}] controllerPeriodic: holding MIT dispatch until every motor's PMAX/VMAX/TMAX are read back "
                    "(10 Hz sweep, about {} s for the leg)", getName(), 3 * 2 * motors.size() / 10.0);
    } else if (!mappingGate && m_mappingWaitLogged && !mappingUnknown) {
        SPDLOG_INFO("[{}] controllerPeriodic: MIT mapping of every motor read back and verified; dispatch allowed.", getName());
        m_mappingWaitLogged = false;
    }

    // Order (leg-tick-controller-sync D5): read the command and decide whether it
    // will be dispatched, sample the motors, publish the frame. The dispatch is
    // the second phase (controllerDispatch), which the tick runs after both legs
    // have published and after its frame hook has woken the controller. The
    // frame holds the replies to the previous tick's commands and the sequence
    // this tick is about to dispatch; nothing in it depends on this tick's dispatch.
    mercury::Command &cmd = m_pendingCmd;
    cmd = mercury::Command{};
    bool dispatchThisTick = false;
    if (isEnabled()) {
        uint32_t cmd_idx = shm->cmd_write_idx.load(std::memory_order_acquire);
        if (cmd_idx > 1) {
            SPDLOG_WARN("[{}] controllerPeriodic: invalid cmd_write_idx ({}), disabling motors.",
                        getName(), cmd_idx);
            disableAllMotorsOnce(CMD_WRITE_IDX_INVALID);
        } else {
            std::memcpy(&cmd, &shm->cmd_buffers[cmd_idx], sizeof(cmd));
            // Command freshness (guard unsigned underflow when cmd.timestamp_ns is
            // slightly ahead of the captured now_ns)
            uint64_t cmd_age_ns = (cmd.timestamp_ns > 0 && cmd.timestamp_ns <= now_ns)
                                ? (now_ns - cmd.timestamp_ns) : 0;
            if (cmd.timestamp_ns > 0 && cmd_age_ns > COMMAND_STALE_THRESHOLD_NS) {
                SPDLOG_WARN("[{}] controllerPeriodic: command stale ({}ms), skipping MIT dispatch.",
                            getName(), cmd_age_ns / 1'000'000ULL);
            } else if (cmd.timestamp_ns > 0 && !mappingGate) {
                dispatchThisTick = true;
            }
        }
    }
    // Pipeline counters (D9). The header counter at this point is the previous
    // tick's value (its frame hook incremented it), so a fresh command carries
    // that value as its frame tag; an older tag means the controller computed
    // it from an earlier frame.
    uint64_t appliedSeq = 0;
    if (dispatchThisTick) {
        appliedSeq = cmd.sequence;
        const uint32_t tickNow = shm->leg_tick_seq.load(std::memory_order_acquire);
        if (m_lastAppliedSeq != 0 && cmd.sequence == m_lastAppliedSeq) {
            m_cntRepeats.fetch_add(1, std::memory_order_relaxed);
        } else {
            if (m_lastAppliedSeq != 0 && cmd.sequence > m_lastAppliedSeq + 1)
                m_cntSkips.fetch_add(cmd.sequence - m_lastAppliedSeq - 1, std::memory_order_relaxed);
            if (tickNow != 0 && cmd.frame_tick_seq < tickNow)
                m_cntLateCommands.fetch_add(1, std::memory_order_relaxed);
        }
        m_appliedSeqSeen.store(cmd.sequence, std::memory_order_relaxed);
    }

    // 4.8: Aggregate motor feedback into MotorGroupStageData
    // 6.3: Check motor responsiveness (100ms timeout)
    auto* staging = m_staging.load(std::memory_order_acquire);
    if (staging) {
        mercury::MotorGroupStageData stageData{};
        static constexpr uint64_t MOTOR_RESPONSIVE_TIMEOUT_NS = 100'000'000ULL;
        uint8_t replies = 0;
        for (size_t i = 0; i < motors.size(); i++) {
            stageData.joint_jpos[i]  = motors[i]->getPosition();
            stageData.joint_jvel[i]  = motors[i]->getVelocity();
            stageData.jtorque[i]     = motors[i]->getTorque();
            stageData.motor_status[i] = static_cast<uint8_t>(motors[i]->getState());
            uint64_t lastUpdate = motors[i]->getLastUpdateTime();
            // Guard against unsigned underflow: if lastUpdate > now_ns the
            // motor callback fired after we sampled cp_start — treat as
            // responsive (age = 0).
            uint64_t age_ns = (lastUpdate != 0 && lastUpdate <= now_ns)
                            ? (now_ns - lastUpdate) : 0;
            bool responsive = (lastUpdate != 0) && (age_ns < MOTOR_RESPONSIVE_TIMEOUT_NS);
            m_motorResponsive[i] = responsive;
            // D6: replied since the previous tick's dispatch
            if (m_lastDispatchNs != 0 && lastUpdate > m_lastDispatchNs && i < 8) replies |= static_cast<uint8_t>(1u << i);
        }
        if (m_lastDispatchMask != 0 && (replies & m_lastDispatchMask) != m_lastDispatchMask)
            m_cntIncomplete.fetch_add(1, std::memory_order_relaxed);
        stageData.replies_mask = replies;
        stageData.cmd_sequence_applied = appliedSeq;
        // Embed timing into staging data (lock-free, no MQTT): this leg's whole
        // step duration (publish phase to end of dispatch phase) as measured at
        // the end of the previous tick, since the publish precedes the dispatch,
        // and the interval between tick starts (the tick's grid time when
        // driven by a ControlTick, our own start otherwise).
        stageData.controller_duration_us = m_lastStepDurationUs;
        const uint64_t tick_now  = tickStartNs() != 0 ? tickStartNs() : cp_start;
        const uint64_t tick_prev = tickStartNs() != 0 ? prevTickStartNs() : m_lastControllerStartNs;
        stageData.controller_interval_us = (tick_prev != 0 && tick_now >= tick_prev)
            ? static_cast<uint32_t>((tick_now - tick_prev) / 1000ULL) : 0;
        m_lastControllerStartNs = cp_start;
        // 4.9: Publish to staging buffer with current timestamp
        // No sole sensor yet (Controller_Bip tech_debt 5.1, 7b.9): say so, and the controller derives touchdown
        // itself. A switch or load cell sets foot_contact and names itself in contact_source (7b.7).
        stageData.foot_contact = contact.load(std::memory_order_relaxed) ? 1 : 0;
        stageData.contact_source = mercury::CONTACT_SOURCE_NONE;
        stageData.timestamp_ns = now_ns;
        stageData.sequence = ++m_stageSequence;
        staging->publish(stageData);
    }
    m_pendingDispatch = dispatchThisTick;
}

void Legged::controllerDispatch() {
    // Dispatch phase. The publish phase always runs so the staging block heartbeat
    // keeps the leg observable and clears staleness even while the leg is disabled;
    // this phase only sends. The enable state is re-read: a disable between the
    // two phases (bus fault, operator) must not be followed by command frames.
    // The replies reference (D6) is the moment before the first command frame
    // goes out: a motor that answers while the later frames are still being
    // written has still answered this dispatch.
    const mercury::Command &cmd = m_pendingCmd;
    const bool dispatchThisTick = m_pendingDispatch && isEnabled();
    m_pendingDispatch = false;
    uint8_t dispatchedMask = 0;
    const uint64_t dispatchStartNs = mercury::get_monotonic_ns();
    if (dispatchThisTick) {
        for (size_t i = 0; i < motors.size(); i++) {
            int j = m_groupOffset + static_cast<int>(i);
            // Bounds check: j must be within NUM_ACT_JOINT
            if (j < 0 || j >= mercury::NUM_ACT_JOINT) {
                SPDLOG_ERROR("[{}] controllerDispatch: joint index {} out of range [0,{}), skipping.",
                             getName(), j, mercury::NUM_ACT_JOINT);
                continue;
            }
            // 4.6: Check enabled field — skip MIT dispatch if motor not enabled
            // Controllers write 1 (boolean true) for enabled, 0 for disabled.
            if (!cmd.enabled[j]) {
                continue;
            }
            // A non-finite value would pass the driver's clamp (comparisons are false for NaN) and be cast to
            // an integer field, undefined behaviour reaching the motor (Controller_Bip tech_debt 2.1). The
            // controller latches its own stop on such a command; this is the last gate before the bus: treat
            // it as a fault, disable this leg's motors once and dispatch nothing more this tick.
            if (!std::isfinite(cmd.jpos_cmd[j]) || !std::isfinite(cmd.jvel_cmd[j]) || !std::isfinite(cmd.jtorque_cmd[j]) ||
                !std::isfinite(cmd.kp[j]) || !std::isfinite(cmd.kd[j])) {
                SPDLOG_ERROR("[{}] controllerDispatch: non-finite command on joint {} (q {}, dq {}, tau {}, kp {}, kd {}), disabling motors.",
                             getName(), j, cmd.jpos_cmd[j], cmd.jvel_cmd[j], cmd.jtorque_cmd[j], cmd.kp[j], cmd.kd[j]);
                disableAllMotorsOnce(COMMAND_NOT_FINITE);
                break;
            }
            // 4.5: Extract per-joint command
            // 4.7: Construct MITParam and call setMitControl
            MITParam mit;
            mit.kp  = cmd.kp[j];
            mit.kd  = cmd.kd[j];
            mit.q   = cmd.jpos_cmd[j];
            mit.dq  = cmd.jvel_cmd[j];
            mit.tau = cmd.jtorque_cmd[j];
            motors[i]->setMitControl(mit);
            if (i < 8) dispatchedMask |= static_cast<uint8_t>(1u << i);
        }
    }
    if (dispatchedMask != 0) {
        m_lastDispatchNs = dispatchStartNs;
        m_lastDispatchMask = dispatchedMask;
        m_lastAppliedSeq = cmd.sequence;
    } else {
        // no command went out this tick: the next tick has no exchange to judge
        // and no previous sequence to compare with
        m_lastDispatchNs = 0;
        m_lastDispatchMask = 0;
        m_lastAppliedSeq = 0;
    }
    // Whole-step duration (publish phase, the other leg's publish phase and the
    // frame hook in between, dispatch phase) for the next tick's staging block.
    m_lastStepDurationUs = static_cast<uint32_t>((mercury::get_monotonic_ns() - m_stepStartNs) / 1000ULL);
    SPDLOG_DEBUG("[timing] {} step duration_us={}", getName(), m_lastStepDurationUs);
}

void Legged::onMessage(std::shared_ptr<MESSAGE> message, TCallback callback) {
    SPDLOG_TRACE("[{}] leg received message type = [{}]", baseId == 1 ? "Left" : "Right", message->type);
    std::string response;
    switch (message->type) {
    case MSG_ENABLE_SUBSYSTEM:
        setEnable(true);
        response = getName() + " leg enabled by subsystem message";
        break;
    case MSG_DISABLE_SUBSYSTEM:
        setEnable(false);
        response = getName() + " leg disabled by subsystem message";
        break;
    case MSG_EMERGENCY_STOP:
        SPDLOG_INFO("[{}] Received MSG_EMERGENCY_STOP", getName());
        setEnable(false);
        response = getName() + " leg emergency stopped";
        break;
    default:
        response = getName() + " leg reply to message type =" + std::to_string(message->sid);
        break;
    }

    callback(response);
}

void Legged::updateState(TCallback &callback) {
    char data[4] = {1, 2, 3, 4};
    MESSAGE msg = {};
    msg.sid = COM_DS;
    msg.did = COM_AGENT;
    msg.length = 4;
    msg.type = SMM_OutGoingRequest;
    memcpy(msg.Union.smm_OutGoingRequest.PhoneNumber, data, 4);

    std::shared_ptr<MESSAGE> msgPtr = std::make_shared<MESSAGE>(msg);
    message(msgPtr, callback);
}

void Legged::onMotorBusFault() {
    // The ControlTick checked the shared motor bus once for this tick (design D10):
    // disable this leg once; recovery is an operator re-enable, as for every fault.
    disableAllMotorsOnce(CAN_BUS_OFF);
}

void Legged::onRateCheck(bool refused, uint32_t tickHz, uint32_t peerHz) {
    // leg-tick-controller-sync D4: the controller's published rate must equal
    // control.leg_hz, or the two grids are not the same grid. A mismatch keeps
    // the leg from enabling; sampling and staging continue so the controller
    // and the operator can still see the leg.
    m_rateTickHz = tickHz;
    m_ratePeerHz = peerHz;
    m_rateRefusalLogged.store(false, std::memory_order_relaxed);
    m_rateRefused.store(refused, std::memory_order_release);
    if (refused && isEnabled()) setEnable(false);
}

void Legged::robotPeriodic() {
    // 7.1: Lightweight supervisory-only: no motor I/O, no MIT commands.
    // Motor control (setMitControl, getMotorStatus) moved to controllerPeriodic() at 200Hz.
    SPDLOG_TRACE("[{}] Leg robotPeriodic is called.", baseId == 1 ? "Left" : "Right");

    // No motor I/O here since 2026-12-24: the 10 Hz RID 21 query was removed; register reads are
    // Robot::robotPeriodic's identity sweep (one place, all motors; tech_debt 5.4).
}
//TODO:: get reference documents for control command of subsystem via the gamepad?
void Legged::disabledInit() {
    //TODO::consider what to be done here. <documents to be written>
    disable();
}

void Legged::autonomousInit() {
    setEnable(true);
}

void Legged::teleopInit() {
    setEnable(true);

    //    setJointAcceleration(DEFAULT_JOINT_ACCELERATION_LOW);

    //    setJointSpeed(DEFAULT_JOINT_SPEED);
    // If the robot was disabled while still following a trajectory in
    // autonomous, it will continue to do so in teleop. This aborts any
    // trajectories so teleop driving can occur.
    // m_controller.AbortTrajectories();

    // If the robot was disabled while still turning in place in
    // autonomous, it will continue to do so in teleop. This aborts any
    // turning action so teleop driving can occur.
    // AbortTurnInPlace();

    //enable();
}

void Legged::teleopPeriodic() {
    /*
    using Input = Controller::Input;

    static frc::Joystick driveStick1{HWConfig::kDriveStick1Port};
    static frc::Joystick driveStick2{HWConfig::kDriveStick2Port};

    double y = frc::ApplyDeadband(-driveStick1.GetY(), Constants::kJoystickDeadband);
    double x = frc::ApplyDeadband(driveStick2.GetX(), Constants::kJoystickDeadband);

    if (driveStick2.getRawButton(2)) {
        x *= 0.4;
    }

    auto [left, right] = frc::DifferentialDrive::CurvatureDriveIK(
            y, x, driveStick2.getRawButton(2));

    // Implicit model following
    // TODO: Velocities need filtering
    Eigen::Vector<double, 2> u =
            m_imf.calculate(Eigen::Vector<double, 2>{GetLeftVelocity().value(),
                                                     GetRightVelocity().value()},
                            Eigen::Vector<double, 2>{left * 12.0, right * 12.0});

    if (!IsVisionAiming()) {
        m_leftGrbx.SetVoltage(units::volt_t{u(Input::kLeftVoltage)});
        m_rightGrbx.SetVoltage(units::volt_t{u(Input::kRightVoltage)});
    }

    m_headingGoalEntry.SetBoolean(AtHeading());
    m_hasHeadingGoalEntry.SetBoolean(HasHeadingGoal());

    m_yawControllerEntry.SetDouble(GetVisionYaw().value());
    m_rangeControllerEntry.SetDouble(m_controller.GetVisionRange().value());
*/
}

uint32_t Legged::getMotorStatusBits() const {
    uint32_t bits = 0;
    for (size_t i = 0; i < m_motorResponsive.size(); i++) {
        if (m_motorResponsive[i])
            bits |= (1u << i);
    }
    return bits;
}

Legged::~Legged() {
    // Stop the RT thread while Legged's vtable is still installed,
    // preventing a "pure virtual method called" crash.
    stopThread();

    // 9.2: Reset all motors on shutdown (setZeroCommand + disableMotor)
    for (auto& motor : motors) {
        motor->setZeroCommand();
        motor->disableMotor();
    }
}

void Legged::reboot() {
    SPDLOG_INFO("[{}] Leg is rebooted.", baseId == 1 ? "Left" : "Right");
    //usleep(50);
}

void Legged::setEnable(bool _enable) {
    if (_enable && m_rateRefused.load(std::memory_order_acquire)) {
        if (!m_rateRefusalLogged.exchange(true)) {
            SPDLOG_ERROR("[{}] enable refused: controller publishes {} Hz, control.leg_hz is {} Hz; "
                         "motors stay disabled until the rates agree (restart with matching configuration)",
                         getName(), m_ratePeerHz, m_rateTickHz);
        }
        return;
    }
    if (_enable && !isEnabled()) {
        m_motorsFaultDisabled.store(false, std::memory_order_release);
        // Reset responsiveness tracking so the first controllerPeriodic()
        // after enable does not produce spurious "unresponsive" warnings
        // before enable-feedback has arrived.
        std::fill(m_motorResponsive.begin(), m_motorResponsive.end(), false);
        std::for_each(motors.begin(),motors.end(), [](const auto &motor) {
            motor->enableMotor();
        } );
        enable();
        SPDLOG_INFO("[{}] Leg  is Enabled.", baseId == 1 ? "Left" : "Right");
    }
    else if (!_enable && isEnabled()) {
        std::for_each(motors.begin(),motors.end(), [](const auto &motor) {
            motor->disableMotor();
        });
        disable();
        SPDLOG_INFO("[{}] Leg  is Disabled.", baseId == 1 ? "Left" : "Right");
    }
}

static const char* disableReasonString(int reason) {
    switch (reason) {
        case Legged::SHM_INVALID_MAGIC:
            return "invalid SHM magic";
        case Legged::SHM_VERSION_MISMATCH:
            return "SHM version mismatch";
        case Legged::SHM_LIFECYCLE_NOT_RUNNING:
            return "SHM lifecycle not RUNNING";
        case Legged::HEARTBEAT_STALE:
            return "producer heartbeat stale";
        case Legged::EMERGENCY_STOP_ACTIVE:
            return "emergency_stop active";
        case Legged::COMMAND_NOT_FINITE:
            return "non-finite command value";
        case Legged::CMD_WRITE_IDX_INVALID:
            return "invalid cmd_write_idx";
        case Legged::CAN_BUS_OFF:
            return "CAN bus off";
        case Legged::MAPPING_MISMATCH:
            return "MIT mapping registers differ from the host's encoding table";
        default:
            return "unknown";
    }
}

void Legged::disableAllMotorsOnce(int reason) {
    bool expected = false;
    if (m_motorsFaultDisabled.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        for (auto& motor : motors) {
            motor->disableMotor();
        }
        SPDLOG_WARN("[{}] All motors disabled (fault shutdown): reason={} ({}).",
                    getName(), reason, disableReasonString(reason));
    }
}

void Legged::setShmPointers(mercury::SharedMemoryLayout* shm,
                            mercury::SourceDoubleBuffer<mercury::MotorGroupStageData>* staging) {
    m_shm.store(shm, std::memory_order_release);
    m_staging.store(staging, std::memory_order_release);
}
