#include "Robot.h"
#include "common/ThreadPolicy.h"
#include "message.h"
#include "motor/Motor.h"
#include "motor/CanBus.h"
#include "spdlog/sinks/rotating_file_sink.h"// For size-based rotation
#include "spdlog/sinks/stdout_color_sinks.h"
#include "spdlog/spdlog.h"
#include <cerrno>
#include <cstdio>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <memory>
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
    // Section 6 of the CAN-over-SPI plan: the CAN/SPI interrupt threads must
    // live on the CAN core (scheduling.irq_cpu) or they starve behind our RT threads.
    rt::checkIrqPlacement();

    // Both legs are members of one ControlTick: one thread, left then right,
    // one burst of commands per period on the shared motor bus. The tick also
    // checks the motor bus once per period and faults both legs on bus-off.
    leftLeg.attachTo(m_legTick);
    rightLeg.attachTo(m_legTick);
    m_legTick.setBusMonitor([] {
        for (int busId : Config::instance().motorBuses()) {
            if (CanBus::getInstance(busId).state() == CanBus::State::BUS_OFF) return true;
        }
        return false;
    });

    // Attach to the producer's POSIX shared memory. The controller is managed
    // by the mercury-controller systemd service; poll until the SHM appears
    // instead of exiting immediately on startup.
    constexpr uint64_t kAttachRetryMs = 100;
    constexpr uint64_t kAttachTimeoutMs = 30'000;  // 30 seconds
    uint64_t elapsedMs = 0;
    m_shm = nullptr;
    while (!m_shm && elapsedMs < kAttachTimeoutMs) {
        m_shm = tryAttachSharedMemory();
        if (!m_shm) {
            SPDLOG_INFO("Waiting for controller service SHM ({} ms / {} ms)...",
                        elapsedMs, kAttachTimeoutMs);
            usleep(kAttachRetryMs * 1000);
            elapsedMs += kAttachRetryMs;
        }
    }
    if (!m_shm) {
        SPDLOG_ERROR("Failed to attach to producer SHM after {} ms — exiting",
                     kAttachTimeoutMs);
        std::exit(EXIT_FAILURE);
    }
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

    // An explicit operator enable is the only thing that clears the latched emergency_stop
    // (mercury_shm.h state machine): the legs act on the flag every tick, so without this the
    // re-enabled motors would be disabled again 5 ms later. A cause that persists (stale IMU,
    // stale heartbeat, controller_emergency_stop still set) raises the flag again in robotPeriodic.
    auto clearEmergencyStop = [this] {
        if (m_shm && m_shm->emergency_stop.exchange(false, std::memory_order_acq_rel)) {
            SPDLOG_WARN("emergency_stop cleared by operator enable");
        }
    };
    enableLeftButton.rising().ifHigh([this, noop, clearEmergencyStop] { clearEmergencyStop(); leftLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop); });
    disableLeftButton.rising().ifHigh([this, noop] { leftLeg.message(makeSubsystemMessage(MSG_DISABLE_SUBSYSTEM), noop); });
    enableRightButton.rising().ifHigh([this, noop, clearEmergencyStop] { clearEmergencyStop(); rightLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop); });
    disableRightButton.rising().ifHigh([this, noop] { rightLeg.message(makeSubsystemMessage(MSG_DISABLE_SUBSYSTEM), noop); });

    // LB (5) + RB (6) -> enable both legs
    BooleanEvent lb{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(5); }};
    BooleanEvent rb{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(6); }};
    auto enableAll = lb && [&rb] { return rb.getAsBoolean(); };
    enableAll.rising().ifHigh([this, noop, clearEmergencyStop] {
        clearEmergencyStop();
        leftLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop);
        rightLeg.message(makeSubsystemMessage(MSG_ENABLE_SUBSYSTEM), noop);
    });

    // Back (7) + Start (8) -> emergency stop: set SHM flag and disable both legs
    BooleanEvent back{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(7); }};
    BooleanEvent start{&m_loop, [&joystick = m_joystick] { return joystick.getRawButton(8); }};
    auto emergency = back && [&start] { return start.getAsBoolean(); };
    emergency.rising().ifHigh([this, noop] {
        if (m_shm) {
            m_shm->emergency_stop.store(true, std::memory_order_release);
        }
        leftLeg.message(makeSubsystemMessage(MSG_EMERGENCY_STOP), noop);
        rightLeg.message(makeSubsystemMessage(MSG_EMERGENCY_STOP), noop);
        SPDLOG_ERROR("EMERGENCY STOP activated by operator");
    });
}
Robot::~Robot() {
    // detachSharedMemory() stops all threads that touch SHM (IMU, legs),
    // clears pointers, then munmaps.
    // This must happen before member destructors run, otherwise leg threads
    // would still be accessing unmapped memory.
    detachSharedMemory();

    // Stop CAN bus RX threads before Robot members (Legged)
    // are destroyed.  CanBus instances are static singletons — their
    // static-destruction order relative to Robot is undefined, and their
    // receive threads reference subscribers owned by Legged.
    for (int busId : Config::instance().motorBuses()) {
        CanBus::getInstance(busId).close();
    }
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

    // IPC SHM lifecycle: check producer liveness and reattach if needed
    if (m_shm) {
        uint64_t now_ns = mercury::get_monotonic_ns();
        uint32_t magic = m_shm->magic.load(std::memory_order_acquire);
        auto lifecycle = static_cast<mercury::ShmLifecycle>(
            m_shm->lifecycle_state.load(std::memory_order_acquire));
        uint64_t heartbeat = m_shm->controller_heartbeat_ns.load(std::memory_order_acquire);
        // The controller stamps its heartbeat with its own CLOCK_MONOTONIC read and
        // writes it every tick, so a heartbeat taken after our now_ns is normal
        // (age 0), not a loss. Until 2026-12-24 "heartbeat > now_ns" counted as
        // lost, which detached the segment and disabled the legs about once a
        // minute on the Pi.
        const uint64_t hb_age_ns = (heartbeat != 0 && heartbeat <= now_ns) ? (now_ns - heartbeat) : 0;
        const bool lost_magic = magic != mercury::SHM_MAGIC;
        const bool lost_version = m_shm->version != mercury::SHM_VERSION;
        const bool lost_lifecycle = lifecycle != mercury::ShmLifecycle::RUNNING;
        const bool lost_heartbeat = heartbeat == 0 || hb_age_ns > mercury::HEARTBEAT_STALE_NS;

        if (lost_magic || lost_version || lost_lifecycle || lost_heartbeat) {
            SPDLOG_ERROR("Producer SHM lost (magic {} version {} lifecycle {} heartbeat age {} ms) — detaching and disabling subsystems",
                         lost_magic ? "bad" : "ok", lost_version ? "mismatch" : "ok",
                         lost_lifecycle ? "not running" : "ok", hb_age_ns / 1000000ULL);
            leftLeg.setEnable(false);
            rightLeg.setEnable(false);
            detachSharedMemory();
        }
    }

    if (!m_shm && (m_cycle % 10 == 0)) {
        SPDLOG_INFO("Attempting SHM reattach (cycle={})", m_cycle);
        m_shm = tryAttachSharedMemory();
        if (m_shm) {
            SPDLOG_INFO("Reconnected to producer SHM");
            attachSharedMemory();
        }
    }

    // D4 Tasks 4-5: Health monitoring + safety validation from the source blocks'
    // own heartbeats: each SourceDoubleBuffer carries its producer's timestamp.
    if (m_shm) {
        const uint64_t hb_now = mercury::get_monotonic_ns();
        const bool imu_stale  = m_shm->imu_stage.age_ms(hb_now)           >= mercury::IMU_STALE_TIMEOUT_MS;
        const bool grpA_stale = m_shm->motor_group_a_stage.age_ms(hb_now) >= mercury::MOTOR_GROUP_STALE_TIMEOUT_MS;
        const bool grpB_stale = m_shm->motor_group_b_stage.age_ms(hb_now) >= mercury::MOTOR_GROUP_STALE_TIMEOUT_MS;

        // D5: IMU two-tier staleness
        if (imu_stale) {
            if (m_imu_stale_counter == 0) {
                SPDLOG_WARN("IMU data stale (>{}ms)", mercury::IMU_STALE_TIMEOUT_MS);
            }
            m_imu_stale_counter++;
            if (m_imu_stale_counter > 20) {  // 200ms at 100Hz
                SPDLOG_ERROR("IMU critically stale (>200ms) — emergency stop");
                m_shm->emergency_stop.store(true, std::memory_order_release);
            }
        } else {
            m_imu_stale_counter = 0;
        }

        // D5: Motor group staleness -> disable affected leg
        if (grpA_stale) {
            SPDLOG_WARN("Motor Group A stale — disabling left leg");
            leftLeg.setEnable(false);
        }
        if (grpB_stale) {
            SPDLOG_WARN("Motor Group B stale — disabling right leg");
            rightLeg.setEnable(false);
        }

        // D5: Mercury Controller heartbeat check
        uint64_t hb = m_shm->controller_heartbeat_ns.load(std::memory_order_acquire);
        if (hb > 0) {
            uint64_t now_ns = mercury::get_monotonic_ns();
            if (hb > now_ns || (now_ns - hb) > mercury::HEARTBEAT_STALE_NS) {  // > 100ms stale
                SPDLOG_ERROR("Mercury Controller heartbeat stale (>100ms) — emergency stop");
                m_shm->emergency_stop.store(true, std::memory_order_release);
            }
        }

        // The controller's stop request (controller_emergency_stop, mercury_shm.h) is mirrored into
        // the latched emergency_stop the legs act on. The controller owns its request; while it stays
        // set, an operator enable is undone here within 10 ms.
        if (m_shm->controller_emergency_stop.load(std::memory_order_acquire)) {
            if (!m_shm->emergency_stop.exchange(true, std::memory_order_acq_rel)) {
                SPDLOG_ERROR("Controller requested an emergency stop (controller_emergency_stop) — emergency stop");
            }
        }
    }

    // CAN bus health: frame counters once per second (100 Hz loop) so the
    // transport can be watched in the log and in soak tests.
    if (m_cycle % 100 == 0) {
        for (int bus : Config::instance().motorBuses()) {
            auto &b = CanBus::getInstance(bus);
            SPDLOG_INFO("[can] bus{} {} tx={} rx={} txfail={} rxdrop={} errframes={} state={}",
                        bus, b.transportName(), b.txFrames(), b.rxFrames(), b.txFailures(),
                        b.rxDropped(), b.rxErrorFrames(), static_cast<int>(b.state()));
        }
        // Command pipeline per leg (leg-tick-controller-sync D9): the sequence
        // last dispatched, repeats and skips of the controller's sequence, commands
        // tagged with a frame older than the previous tick, and ticks whose previous
        // dispatch did not get every motor's reply. tick_seq is the header counter.
        if (m_shm) {
            for (Legged* leg : {&leftLeg, &rightLeg}) {
                SPDLOG_INFO("[legs] {} tick_seq={} applied={} repeats={} skips={} late_cmds={} incomplete={}",
                            leg->getName(), m_shm->leg_tick_seq.load(std::memory_order_relaxed),
                            leg->appliedSequence(), leg->repeats(), leg->skips(), leg->lateCommands(),
                            leg->incompleteExchanges());
            }
        }
    }

    // Register read-back sweep at 10 Hz (Controller_Bip tech_debt 5.4, 7e.3): one register of one motor
    // per 10th cycle over Motor::IDENTITY_REGISTERS, mapping ranges first. The reply lands in
    // Motor::setTempParam, which checks PMAX/VMAX/TMAX against MOTOR_LIMIT_PARAMS; Legged refuses to
    // dispatch to a leg whose motors are unverified or mismatched. After the first full pass each
    // motor's identity (firmware, pole pairs, gear ratio, KT, inertia, mapping, protections) is logged
    // once; the sweep keeps running so a motor swapped or re-flashed at runtime is seen too.
    if (m_cycle % 10 == 0) {
        std::vector<std::shared_ptr<Motor>> all;
        for (const auto& m : leftLeg.getMotors()) all.push_back(m);
        for (const auto& m : rightLeg.getMotors()) all.push_back(m);
        if (!all.empty()) {
            const uint64_t step = m_cycle / 10;
            const size_t motor_idx = step % all.size();
            const size_t reg_idx = (step / all.size()) % Motor::IDENTITY_REGISTER_COUNT;
            all[motor_idx]->getRegParam(Motor::IDENTITY_REGISTERS[reg_idx]);
            if (!m_identityLogged && step == all.size() * Motor::IDENTITY_REGISTER_COUNT) {
                m_identityLogged = true;
                for (const auto& m : all)
                    SPDLOG_INFO("[motor] id {} identity: {} mapping {}", m->getSendId(), m->identityString(),
                                m->mappingCheck() == Motor::MappingCheck::OK ? "OK" :
                                m->mappingCheck() == Motor::MappingCheck::MISMATCH ? "MISMATCH" : "not read back");
            }
        }
    }
    // The 10 Hz round-robin query of RID 21 alone that stood here and in Legged::robotPeriodic until
    // 2026-12-24 read a value nobody consumed and put a 0x7FF frame on the bus about three times a
    // second per motor. This sweep issues one frame per 100 ms across all motors; each query still
    // takes that motor's transaction mutex once (a 114 us wait against the RT dispatch was seen).

    // D4 Task 7: Subsystem periodic dispatch (lightweight)
    SubsystemBase::runAllRobotPeriodic();

    uint64_t rp_end = mercury::get_monotonic_ns();
    uint32_t robot_us = static_cast<uint32_t>((rp_end - rp_start) / 1000ULL);
    uint32_t robot_jitter_us = 0;
    if (m_lastRobotStartNs != 0) {
        robot_jitter_us = static_cast<uint32_t>((rp_start - m_lastRobotStartNs) / 1000ULL);
    }
    m_lastRobotStartNs = rp_start;

    // Leg timing rides in MotorGroupStageData (controller_duration_us / interval_us);
    // no MQTT publish from real-time threads.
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

mercury::SharedMemoryLayout* Robot::tryAttachSharedMemory() {
    int fd = shm_open(mercury::SHM_NAME, O_RDWR, 0666);
    if (fd < 0) {
        SPDLOG_INFO("SHM {} not found: {}", mercury::SHM_NAME, strerror(errno));
        return nullptr;
    }

    struct stat st;
    if (fstat(fd, &st) < 0) {
        SPDLOG_WARN("SHM {} fstat failed: {}", mercury::SHM_NAME, strerror(errno));
        close(fd);
        return nullptr;
    }

    if (st.st_size < static_cast<off_t>(sizeof(mercury::SharedMemoryLayout))) {
        SPDLOG_WARN("SHM {} too small: {} < {}", mercury::SHM_NAME, st.st_size, sizeof(mercury::SharedMemoryLayout));
        close(fd);
        return nullptr;
    }

    void* ptr = mmap(nullptr, sizeof(mercury::SharedMemoryLayout),
                     PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (ptr == MAP_FAILED) {
        SPDLOG_WARN("SHM {} mmap failed: {}", mercury::SHM_NAME, strerror(errno));
        return nullptr;
    }

    auto* shm = static_cast<mercury::SharedMemoryLayout*>(ptr);

    uint32_t magic = shm->magic.load(std::memory_order_acquire);
    if (magic != mercury::SHM_MAGIC) {
        SPDLOG_INFO("SHM {} invalid magic: 0x{:08X}", mercury::SHM_NAME, magic);
        munmap(shm, sizeof(mercury::SharedMemoryLayout));
        return nullptr;
    }

    if (shm->version != mercury::SHM_VERSION) {
        SPDLOG_WARN("SHM {} version mismatch: expected {}, got {}",
                     mercury::SHM_NAME, mercury::SHM_VERSION, shm->version);
        munmap(shm, sizeof(mercury::SharedMemoryLayout));
        return nullptr;
    }

    auto lifecycle = static_cast<mercury::ShmLifecycle>(
        shm->lifecycle_state.load(std::memory_order_acquire));
    if (lifecycle != mercury::ShmLifecycle::RUNNING) {
        SPDLOG_INFO("SHM {} not RUNNING: {}", mercury::SHM_NAME,
                     static_cast<uint32_t>(lifecycle));
        munmap(shm, sizeof(mercury::SharedMemoryLayout));
        return nullptr;
    }

    uint64_t now = mercury::get_monotonic_ns();
    uint64_t heartbeat = shm->controller_heartbeat_ns.load(std::memory_order_acquire);
    if (heartbeat == 0 || heartbeat > now || (now - heartbeat) > mercury::HEARTBEAT_STALE_NS) {
        SPDLOG_INFO("SHM {} heartbeat stale ({} ms)", mercury::SHM_NAME,
                     heartbeat > now ? 0 : (now - heartbeat) / 1'000'000ULL);
        munmap(shm, sizeof(mercury::SharedMemoryLayout));
        return nullptr;
    }

    SPDLOG_INFO("Attached to SHM {} ({}B) v{}", mercury::SHM_NAME,
                sizeof(mercury::SharedMemoryLayout), shm->version);
    return shm;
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
    m_legTick.stop();  // joins: no step runs after this line
    m_legTick.setFrameHook(nullptr);  // the hook holds the segment pointer

    // 3. Clear subsystem SHM pointers (threads are stopped, no races).
    leftLeg.setShmPointers(nullptr, nullptr);
    rightLeg.setShmPointers(nullptr, nullptr);
    imu_subsystem.setStagingBuffer(nullptr);

    // 4. Now safe to unmap — no threads hold references to shm_to_unmap.
    munmap(shm_to_unmap, sizeof(mercury::SharedMemoryLayout));
    SPDLOG_INFO("SHM detached and unmapped");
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
    // leg-tick-controller-sync D4: the controller publishes its compile-time
    // rate; a mismatch with control.leg_hz is an error and both legs refuse to
    // enable (Legged::onRateCheck). The tick, staging and heartbeat observation
    // continue so the mismatch is visible.
    m_legTick.checkRate(m_shm->control_freq_hz, "controller");
    // leg-tick-controller-sync D1, D3, D7: once both legs have published their
    // frames and before either dispatches its command frames, publish the
    // tick: grid point, wake time, counter (the futex word), then the wake.
    // The controller waits on the counter with tick_wait; a controller that
    // only polls still sees the counter move. control.wake_controller false
    // leaves the counter and timestamps but skips the FUTEX_WAKE syscall.
    {
        mercury::SharedMemoryLayout* shm = m_shm;
        const bool wake = Config::instance().control().wakeController;
        m_legTick.setFrameHook([shm, wake](uint64_t gridNs) {
            shm->leg_tick_ns.store(gridNs, std::memory_order_relaxed);
            shm->leg_wake_ns.store(mercury::get_monotonic_ns(), std::memory_order_relaxed);
            shm->leg_tick_seq.fetch_add(1, std::memory_order_release);
            if (wake) mercury::tick_wake(shm->leg_tick_seq);
        });
    }
    m_legTick.start();

}

void setupLogger();

static void handle_sigterm(int) {
    std::exit(0);
}

int main() {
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