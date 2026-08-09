#pragma once

#include "../src/subsystems/Imu.h"
#include "../src/subsystems/Legged.h"
#include "Constants.h"
#include "common/Config.h"
#include "composer/Composer.h"
#include "composer/MotorParamCache.h"
#include "ds/BooleanEvent.h"
#include "ds/EventLoop.h"
#include "ds/GenericHID.h"
#include "ds/XboxController.h"
#include "logger/Logger.h"
#include "mercury_shm.h"
#include "mqtt/MqttClient.h"
#include "robot/TimedRobot.h"
#include "spdlog/cfg/env.h"
#include "spdlog/fmt/ostr.h"
#include "spdlog/spdlog.h"
#include <assert.h>
#include <atomic>
#include <chrono>
#include <fcntl.h>
#include <iostream>
#include <memory>
#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>

using namespace spdlog;

class Robot : public TimedRobot {
public:
    void robotInit() override;

    void driveWithJoystick(bool fieldRelative);

    /**
     * Periodic code for all modes should go here.
     */
    void robotPeriodic() override;

    /**
     * Initialization code for autonomous mode should go here.
     */
    void autonomousInit() override;

    /**
     * Initialization code for teleop mode should go here.
     */
    void teleopInit() override;

    /**
     * Periodic code for autonomous mode should go here.
     */
    void autonomousPeriodic() override;

    /**
     * Periodic code for teleop mode should go here.
     */
    void teleopPeriodic() override;

    Robot() : TimedRobot(10) {}  // 100 Hz main loop

    ~Robot();

    //Async callback function
    void updateStateCallback(std::string result);

private:
    EventLoop m_loop{};
    XboxController m_controller{0};
    GenericHID m_joystick{0};

    mercury::MotorParamCache m_paramCache;
    Legged leftLeg{Config::instance().findLeg("left")->baseId, nullptr, nullptr, &m_paramCache};
    Legged rightLeg{Config::instance().findLeg("right")->baseId, nullptr, nullptr, &m_paramCache};
    Imu imu_subsystem;

    // SHM lifecycle helpers
    void detachSharedMemory();
    void attachSharedMemory();

    // Shared memory for health monitoring (lock-free composed buffer)
    mercury::SharedMemoryLayout* m_shm = nullptr;

    // Composer thread and supporting infrastructure
    mercury::SPSCRingBuffer<mercury::BatchLogRecord, mercury::LOG_RING_CAPACITY> m_logRing;
    std::unique_ptr<mercury::Composer> m_composer;
    std::unique_ptr<mercury::Logger> m_logger;

    // Supervisory loop state
    uint64_t m_cycle = 0;
    uint32_t m_imu_stale_counter = 0;
    std::atomic<bool> m_operatorEmergencyStop{false};

    // Timing state
    MqttClient* m_mqtt = nullptr;
    uint64_t m_lastRobotStartNs = 0;

};
