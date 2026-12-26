#pragma once

#include "../src/subsystems/Imu.h"
#include "../src/subsystems/Legged.h"
#include "robot/ControlTick.h"
#include "Constants.h"
#include "common/Config.h"
#include "ds/BooleanEvent.h"
#include "ds/EventLoop.h"
#include "ds/GenericHID.h"
#include "ds/XboxController.h"
#include <mercury_shm.h>
#include "robot/TimedRobot.h"
#include "spdlog/cfg/env.h"
#include "spdlog/fmt/ostr.h"
#include "spdlog/spdlog.h"
#include <assert.h>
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

    // One tick for both legs (config control.leg_hz): left steps first, then right.
    ControlTick m_legTick{"legs", Config::instance().control().legPeriodNs()};
    Legged leftLeg{Config::instance().findLeg("left")->baseId};
    Legged rightLeg{Config::instance().findLeg("right")->baseId};
    Imu imu_subsystem;

    // SHM lifecycle helpers
    mercury::SharedMemoryLayout* tryAttachSharedMemory();
    void detachSharedMemory();
    void attachSharedMemory();

    // Shared memory: command relay and per-source health monitoring (block heartbeats)
    mercury::SharedMemoryLayout* m_shm = nullptr;

    // Supervisory loop state
    uint64_t m_cycle = 0;
    bool m_identityLogged = false;   // motor identity lines after the first register sweep (tech_debt 5.4)
    uint32_t m_imu_stale_counter = 0;
    // Timing state
    uint64_t m_lastRobotStartNs = 0;

};
