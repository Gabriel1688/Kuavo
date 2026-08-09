#include "Robot.h"
#include "common/ThreadPolicy.h"
#include "message.h"
#include "motor/Motor.h"
#include "motor/UdpServer.h"
#include "Test1.hpp"
#include "spdlog/sinks/rotating_file_sink.h"// For size-based rotation
#include "spdlog/sinks/stdout_color_sinks.h"
#include "spdlog/spdlog.h"
#include <cerrno>
#include <cstdio>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <sys/stat.h>
#include <unistd.h>

using namespace spdlog;
//TODO::
// 2. Added support for the button handling, command handling for the imu/legged.
// 3. add the interface with the kuavo controller.
// 5. Implement the controller interface for each leg;
// 6. Integrate the dynacore to the robot controller.
// 7. measure the performance of the robot controller.
// Reference: https://github.com/frc3512/Robot-2020/blob/b416c202794fb7deea0081beff2f986de7001ed9/docs/system-architecture.md?plain=1#L120
//https://github.com/bridgedp/hunter_bipedal_control/blob/37310dde100e2e8373fc7c2c02e825c358e6fd2e/legged_hw/include/legged_hw/LeggedHW.h#L32
//https://github.com/collin80/GEVCU6/blob/DEV/DeviceManager.h

namespace {
std::shared_ptr<MESSAGE> makeSubsystemMessage(uint8_t msgType) {
    MESSAGE m = {};
    m.sid = COM_DS;
    m.did = COM_AGENT;
    m.type = msgType;
    m.length = 0;
    return std::make_shared<MESSAGE>(m);
}
}  // namespace

void Robot::robotInit() {

    // Wire the shared MotorParamCache into both UdpServer instances
    // before any parameter queries are dispatched by robotPeriodic().
    UdpServer::getInstance(0).setParamCache(&m_paramCache);
    UdpServer::getInstance(1).setParamCache(&m_paramCache);

    // Create and own the POSIX shared memory segment. The Robot is the sole
    // owner — it creates, initializes, and unlinks the SHM. The Mercury
    // Controller attaches as a consumer.
    int fd = shm_open(mercury::SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (fd < 0) {
        SPDLOG_ERROR("shm_open({}) failed: {}", mercury::SHM_NAME, strerror(errno));
        std::exit(EXIT_FAILURE);
    }
    // Ensure the shared memory object is writable by any user that can attach,
    // regardless of the process umask.
    if (fchmod(fd, 0666) < 0) {
        SPDLOG_ERROR("fchmod({}) failed: {}", mercury::SHM_NAME, strerror(errno));
        close(fd);
        std::exit(EXIT_FAILURE);
    }
    if (ftruncate(fd, sizeof(mercury::SharedMemoryLayout)) < 0) {
        SPDLOG_ERROR("ftruncate({}) failed: {}", mercury::SHM_NAME, strerror(errno));
        close(fd);
        std::exit(EXIT_FAILURE);
    }
    void* ptr = mmap(nullptr, sizeof(mercury::SharedMemoryLayout),
                     PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (ptr == MAP_FAILED) {
        SPDLOG_ERROR("mmap({}) failed: {}", mercury::SHM_NAME, strerror(errno));
        std::exit(EXIT_FAILURE);
    }
    m_shm = static_cast<mercury::SharedMemoryLayout*>(ptr);

    // Zero the entire layout, then initialize fields.
    // magic is written LAST as the release-acquire sentinel.
    std::memset(m_shm, 0, sizeof(mercury::SharedMemoryLayout));
    m_shm->version = mercury::SHM_VERSION;
    m_shm->num_joints = mercury::NUM_ACT_JOINT;
    m_shm->control_freq_hz = 200;  // default controller freq
    m_shm->robot_id = 1;
    m_shm->emergency_stop.store(false, std::memory_order_relaxed);
    m_shm->controller_emergency_stop.store(false, std::memory_order_relaxed);
    for (uint32_t i = 0; i < mercury::NUM_ACT_JOINT; i++) {
        m_shm->motor_can_ids[i] = static_cast<uint16_t>(i + 1);
    }
    m_shm->lifecycle_state.store(
        static_cast<uint32_t>(mercury::ShmLifecycle::RUNNING),
        std::memory_order_release);
    m_shm->magic.store(mercury::SHM_MAGIC, std::memory_order_release);

    SPDLOG_INFO("Created SHM {} ({}B) v{}", mercury::SHM_NAME,
                sizeof(mercury::SharedMemoryLayout), mercury::SHM_VERSION);
    attachSharedMemory();

    // Helper no-op callback for async subsystem messages
    TCallback noop = [](std::string &) {};

    const auto &dsButtons = Config::instance().driverStation().buttons;
    SPDLOG_INFO("DriverStation button mapping loaded:");
    for (const auto &kv : dsButtons) {
        SPDLOG_INFO("  button {} -> {}", kv.first, kv.second);
    }

    // Resolve button numbers from config (default to design mapping if missing)
    auto buttonNumber = [&dsButtons](const std::string &action) -> int {
        for (const auto &kv : dsButtons) {
            if (kv.second == action) {
                try {
                    return std::stoi(kv.first);
                } catch (...) {
                    return -1;
                }
            }
        }
        return -1;
    };

    int btnEnableLeft = buttonNumber("enable_left_leg");
    int btnDisableLeft = buttonNumber("disable_left_leg");
    int btnEnableRight = buttonNumber("enable_right_leg");
    int btnDisableRight = buttonNumber("disable_right_leg");
    if (btnEnableLeft <= 0) btnEnableLeft = 1;
    if (btnDisableLeft <= 0) btnDisableLeft = 2;
    if (btnEnableRight <= 0) btnEnableRight = 3;
    if (btnDisableRight <= 0) btnDisableRight = 4;

    // Per-button BooleanEvent objects for the four main face buttons
    auto rawButton = [&](int number) -> std::function<bool()> {
        return [&joystick = m_joystick, number] { return joystick.getRawButton(number); };
    };

    BooleanEvent enableLeftButton{&m_loop, rawButton(btnEnableLeft)};
    BooleanEvent disableLeftButton{&m_loop, rawButton(btnDisableLeft)};
    BooleanEvent enableRightButton{&m_loop, rawButton(btnEnableRight)};
    BooleanEvent disableRightButton{&m_loop, rawButton(btnDisableRight)};

    enableLeftButton.rising().ifHigh([this, noop] { leftLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop); });
    disableLeftButton.rising().ifHigh([this, noop] { leftLeg.message(makeSubsystemMessage(MSG_DISABLE_SUBSYSTEM), noop); });
    enableRightButton.rising().ifHigh([this, noop] { rightLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop); });
    disableRightButton.rising().ifHigh([this, noop] { rightLeg.message(makeSubsystemMessage(MSG_DISABLE_SUBSYSTEM), noop); });

    // LB (5) + RB (6) -> enable both legs
    BooleanEvent lb{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(5); }};
    BooleanEvent rb{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(6); }};
    auto enableAll = lb && [&rb] { return rb.getAsBoolean(); };
    enableAll.rising().ifHigh([this, noop] {
        leftLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop);
        rightLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop);
    });

    // Back (7) + Start (8) -> operator emergency stop: latch locally and
    // disable both legs. The SHM emergency_stop flag is written once per cycle
    // by robotPeriodic() so operator and recoverable faults can be managed
    // separately.
    BooleanEvent back{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(7); }};
    BooleanEvent start{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(8); }};
    auto emergency = back && [&start] { return start.getAsBoolean(); };
    emergency.rising().ifHigh([this, noop] {
        m_operatorEmergencyStop.store(true, std::memory_order_release);
        leftLeg.message(makeSubsystemMessage(MSG_EMERGENCY_STOP), noop);
        rightLeg.message(makeSubsystemMessage(MSG_EMERGENCY_STOP), noop);
        SPDLOG_ERROR("EMERGENCY STOP activated by operator");
    });
}
Robot::~Robot() {
    // Signal shutdown to the Mercury Controller via lifecycle state.
    if (m_shm) {
        m_shm->lifecycle_state.store(
            static_cast<uint32_t>(mercury::ShmLifecycle::SHUTTING_DOWN),
            std::memory_order_release);
    }

    // detachSharedMemory() stops all threads that touch SHM (IMU, legs),
    // clears pointers, shuts down Logger & Composer, then munmaps and unlinks.
    // This must happen before member destructors run, otherwise leg threads
    // would still be accessing unmapped memory.
    // Write TERMINATED just before detach (which does munmap + shm_unlink).
    if (m_shm) {
        m_shm->lifecycle_state.store(
            static_cast<uint32_t>(mercury::ShmLifecycle::TERMINATED),
            std::memory_order_release);
    }
    detachSharedMemory();

    // Stop UDP server threads before Robot members (Legged, MotorParamCache)
    // are destroyed.  UdpServer instances are static singletons — their
    // static-destruction order relative to Robot is undefined, and their
    // receive threads reference subscribers owned by Legged.
    UdpServer::getInstance(0).close();
    UdpServer::getInstance(1).close();
}

void Robot::autonomousInit() {
    // D4: Enable both legs on mode entry
    leftLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), [](std::string &) {});
    rightLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), [](std::string &) {});
    SubsystemBase::runAllAutonomousInit();
}

/**
 * Initialization code for teleop mode should go here.
 */
void Robot::teleopInit() {
    // D4: Enable both legs on mode entry
    leftLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), [](std::string &) {});
    rightLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), [](std::string &) {});
    SubsystemBase::runAllTeleopInit();
}

/**
 * Periodic code for all modes should go here.
 */
void Robot::robotPeriodic() {
    uint64_t rp_start = mercury::get_monotonic_ns();

    // D4 Task 2: Button event polling
    m_loop.poll();

    // D4 Tasks 4-5: Health monitoring + safety validation via composed SHM buffer
    if (m_composer && m_shm) {
        // D5: Check per-source staleness via Composer bitmask
        uint8_t stale = m_composer->check_staleness();

        // D5: IMU two-tier staleness
        if (stale & mercury::Composer::STALE_IMU) {
            if (m_imu_stale_counter == 0) {
                SPDLOG_WARN("IMU data stale (>{}ms)", mercury::Composer::IMU_STALE_TIMEOUT_MS);
            }
            m_imu_stale_counter++;
            if (m_imu_stale_counter > 20) {  // 200ms at 100Hz
                SPDLOG_ERROR("IMU critically stale (>200ms)");
            }
        } else {
            m_imu_stale_counter = 0;
        }

        // D5: Motor group staleness -> disable affected leg
        if (stale & mercury::Composer::STALE_MOTOR_GROUP_A) {
            SPDLOG_WARN("Motor Group A stale — disabling left leg");
            leftLeg.setEnable(false);
        }
        if (stale & mercury::Composer::STALE_MOTOR_GROUP_B) {
            SPDLOG_WARN("Motor Group B stale — disabling right leg");
            rightLeg.setEnable(false);
        }

        // Evaluate controller command freshness.  A missing or stale command
        // is treated as a recoverable fault below; fresh commands let the
        // emergency_stop flag clear automatically.
        bool command_fresh = false;
        bool command_stale = false;
        uint32_t crb = m_shm->cmd_write_idx.load(std::memory_order_acquire);
        if (crb <= 1) {
            uint64_t cmd_ts = m_shm->cmd_buffers[crb].timestamp_ns;
            if (cmd_ts > 0) {
                uint64_t now_ns = mercury::get_monotonic_ns();
                if (cmd_ts > now_ns || (now_ns - cmd_ts) > mercury::HEARTBEAT_STALE_NS) {
                    SPDLOG_ERROR("Mercury Controller commands stale (>100ms)");
                    command_stale = true;
                } else {
                    command_fresh = true;
                }
            }
        }

        // Compute the desired emergency_stop state from all safety sources.
        // Operator stop is latched locally and is never auto-cleared.
        // Recoverable faults (IMU critical, controller emergency, stale command)
        // are OR'd here and naturally clear once they resolve and fresh
        // commands are available.
        bool want_emergency_stop = false;
        if (m_operatorEmergencyStop.load(std::memory_order_acquire)) {
            want_emergency_stop = true;
        }
        if (m_imu_stale_counter > 20) {
            want_emergency_stop = true;
        }
        if (m_shm->controller_emergency_stop.load(std::memory_order_acquire)) {
            SPDLOG_ERROR("Controller-initiated emergency stop");
            want_emergency_stop = true;
        }
        if (command_stale) {
            want_emergency_stop = true;
        }

        // Write the final flag once per cycle.  This is the auto-clear path:
        // when the recoverable fault goes away and fresh controller commands
        // resume, emergency_stop becomes false.  Operator stop remains true
        // because m_operatorEmergencyStop is latched.
        bool was_emergency_stop = m_shm->emergency_stop.load(std::memory_order_acquire);
        m_shm->emergency_stop.store(want_emergency_stop, std::memory_order_release);

        if (!was_emergency_stop && want_emergency_stop) {
            SPDLOG_ERROR("emergency_stop asserted");
        } else if (was_emergency_stop && !want_emergency_stop && command_fresh) {
            SPDLOG_INFO("Fresh commands resumed — emergency_stop cleared");
        }
    }

    // D6: Parameter query round-robin at 10Hz (every 10th cycle)
    if (m_cycle % 10 == 0) {
        size_t motor_idx = (m_cycle / 10) % mercury::NUM_ACT_JOINT;
        // Route to appropriate leg based on motor index
        if (motor_idx < mercury::MOTORS_PER_GROUP) {
            auto& leg_motors = leftLeg.getMotors();
            if (motor_idx < leg_motors.size()) {
                leg_motors[motor_idx]->getRegParam(21);  // Query PMAX register
            }
        } else {
            size_t right_idx = motor_idx - mercury::MOTORS_PER_GROUP;
            auto& leg_motors = rightLeg.getMotors();
            if (right_idx < leg_motors.size()) {
                leg_motors[right_idx]->getRegParam(21);
            }
        }
    }

    // D4 Task 7: Subsystem periodic dispatch (lightweight)
    SubsystemBase::runAllRobotPeriodic();

    uint64_t rp_end = mercury::get_monotonic_ns();
    uint32_t robot_us = static_cast<uint32_t>((rp_end - rp_start) / 1000ULL);
    uint32_t robot_jitter_us = 0;
    if (m_lastRobotStartNs != 0) {
        robot_jitter_us = static_cast<uint32_t>((rp_start - m_lastRobotStartNs) / 1000ULL);
    }
    m_lastRobotStartNs = rp_start;

    // Timing is now piggybacked through Composer batch via SensorData fields
    // (leg_a/b_duration_us, leg_a/b_interval_us). No MQTT publish from
    // real-time threads — avoids priority inversion on m_mqttMutex.
    SPDLOG_DEBUG("[timing] robotPeriodic cycle={} duration_us={} jitter_us={}", m_cycle, robot_us, robot_jitter_us);

    m_cycle++;

    //https://github.com/frc3512/Robot-2020/blob/b416c202794fb7deea0081beff2f986de7001ed9/src/main/cpp/Robot.cpp#L126
}

void Robot::autonomousPeriodic() {
    SubsystemBase::runAllAutonomousPeriodic();
    driveWithJoystick(false);
}

void Robot::teleopPeriodic() {
    driveWithJoystick(true);
    // TODO:: Test behavior of mode switch<test->autonomous->teleop->autonomous->test>.
}

void Robot::driveWithJoystick(__attribute__((unused)) bool fieldRelative) {
    // Joystick axis values (for future drive commands)
    // const auto xSpeed = m_controller.getLeftY();
    // const auto ySpeed = m_controller.getLeftX();
    // const auto rot = m_controller.getRightX();
    //TODO:: consider what need to be done here.
}

void Robot::updateStateCallback(std::string result) {
    SPDLOG_TRACE("Async command response :[{}].", result);
    //TODO:: consider what need to be done here.
}

void Robot::detachSharedMemory() {
    if (!m_shm) return;

    SPDLOG_INFO("Detaching from SHM {} (m_shm={})", mercury::SHM_NAME, reinterpret_cast<uintptr_t>(m_shm));

    // Save pointer for deferred munmap.
    auto* shm_to_unmap = m_shm;
    m_shm = nullptr;

    // ---- Stop ALL threads that touch SHM BEFORE munmap ----

    // 1. Stop the IMU reader thread (joins).
    imu_subsystem.stop();

    // 2. Stop leg RT threads (joins — waits for controllerPeriodic() to finish
    //    and the thread to exit, so no thread can dereference the SHM pointer
    //    after this point).
    leftLeg.setEnable(false);
    rightLeg.setEnable(false);
    leftLeg.stopThread();
    rightLeg.stopThread();

    // 3. Clear subsystem SHM pointers (threads are stopped, no races).
    leftLeg.setShmPointers(nullptr, nullptr);
    rightLeg.setShmPointers(nullptr, nullptr);
    imu_subsystem.setStagingBuffer(nullptr);

    // 4. Shutdown Logger before Composer (Logger drains from the ring that
    //    Composer writes to).
    if (m_logger) {
        m_logger->shutdown();
        m_logger.reset();
    }
    if (m_composer) {
        m_composer->shutdown();
        m_composer.reset();
    }

    // 5. Now safe to unmap — no threads hold references to shm_to_unmap.
    munmap(shm_to_unmap, sizeof(mercury::SharedMemoryLayout));
    // 6. Unlink the SHM — Robot is the owner.
    shm_unlink(mercury::SHM_NAME);
    SPDLOG_INFO("SHM detached, unmapped, and unlinked");
    m_imu_stale_counter = 0;
}

void Robot::attachSharedMemory() {
    if (!m_shm) return;

    SPDLOG_INFO("Attaching subsystems to SHM {}", mercury::SHM_NAME);

    imu_subsystem.setStagingBuffer(&m_shm->imu_stage);
    imu_subsystem.start();

    // Set SHM pointers while threads are stopped (no races), then restart.
    leftLeg.setShmPointers(m_shm, &m_shm->motor_group_a_stage);
    rightLeg.setShmPointers(m_shm, &m_shm->motor_group_b_stage);

    leftLeg.startThread();
    rightLeg.startThread();

    m_composer = std::make_unique<mercury::Composer>(
        m_shm->imu_stage,
        m_shm->motor_group_a_stage,
        m_shm->motor_group_b_stage,
        m_paramCache,
        *m_shm,
        m_logRing);
    m_composer->start();
    SPDLOG_INFO("Composer thread started");

    MqttClient* globalMqtt = g_mqttClient_ptr.load();
    m_mqtt = globalMqtt;
    if (globalMqtt) {
        m_logger = std::make_unique<mercury::Logger>(m_logRing, *globalMqtt,
                                                     static_cast<uint32_t>(Config::instance().mqtt().robotId),
                                                     static_cast<size_t>(Config::instance().dataLogger().downsampleEvery));
        m_logger->start();
        SPDLOG_INFO("Logger thread started");
    } else {
        SPDLOG_ERROR("Global MqttClient not available — Logger not started");
    }
}

void setupLogger();

static void handle_sigterm(int) {
    std::exit(0);
}

int main() {
    // Abort early if the target does not have enough cores for the
    // hardcoded real-time affinity mapping.
    ThreadPolicy::requireMinimumCores(4);

    // Set main thread name for debugging
    pthread_setname_np(pthread_self(), "main");
    
    std::signal(SIGTERM, handle_sigterm);
    setupLogger();
    //https://github.com/wpilibsuite/allwpilib/blob/7ca35e5678cf32caec6a1a866ca51d0136c4c398/wpilibcExamples/src/main/cpp/examples/HAL/c/Robot.c#L52
    return StartRobot<Robot>();
}

void setupLogger() {
    const auto &cfg = Config::instance().logger();
    std::string pattern = "[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [%s:%#] %v";
    auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    auto file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(cfg.path, cfg.maxSize, cfg.rotation);
    auto logger = std::make_shared<spdlog::logger>("multi_sink", spdlog::sinks_init_list{console_sink, file_sink});
    if (cfg.level == "debug") {
        console_sink->set_level(spdlog::level::debug);
        file_sink->set_level(spdlog::level::debug);
        logger->set_level(spdlog::level::debug);
        logger->flush_on(spdlog::level::debug);
    }
    console_sink->set_pattern(pattern);
    file_sink->set_pattern(pattern);
    spdlog::set_default_logger(logger);
}