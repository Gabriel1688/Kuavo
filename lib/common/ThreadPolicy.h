#pragma once

/**
 * @file ThreadPolicy.h
 * @brief Hardcoded CPU affinity policy for the Kuavo real-time threads.
 *
 * Target: Raspberry Pi 4B and similar 4-core hosts.
 * The policy is intentionally hardcoded; hosts with fewer than 4 logical CPUs
 * are rejected by requireMinimumCores(4), and hosts with more cores leave the
 * extras to the OS while the real-time threads stay on CPUs 0-3.
 */

#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ThreadPolicy {

enum class Role {
    Main,
    LeftLeg,
    RightLeg,
    UdpServerLeft,
    UdpServerRight,
    Composer,
    ImuReader,
    MqttClient,
    Logger,
    MercuryController
};

constexpr const char* roleName(Role role) noexcept {
    switch (role) {
    case Role::Main:             return "Main";
    case Role::LeftLeg:          return "LeftLeg";
    case Role::RightLeg:         return "RightLeg";
    case Role::UdpServerLeft:    return "UdpServerLeft";
    case Role::UdpServerRight:   return "UdpServerRight";
    case Role::Composer:         return "Composer";
    case Role::ImuReader:        return "ImuReader";
    case Role::MqttClient:       return "MqttClient";
    case Role::Logger:           return "Logger";
    case Role::MercuryController: return "MercuryController";
    }
    return "Unknown";
}

constexpr int cpuFor(Role role) noexcept {
    switch (role) {
    // Housekeeping / best-effort core
    case Role::Main:
    case Role::Composer:
    case Role::ImuReader:
    case Role::MqttClient:
    case Role::Logger:
        return 0;

    // Left leg real-time core
    case Role::LeftLeg:
    case Role::UdpServerLeft:
        return 1;

    // Right leg real-time core
    case Role::RightLeg:
    case Role::UdpServerRight:
        return 2;

    // Mercury controller core
    case Role::MercuryController:
        return 3;
    }
    return 0;
}

inline long onlineCores() noexcept {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? n : 0;
}

inline void requireMinimumCores(int n) {
    long available = onlineCores();
    if (available < n) {
        std::fprintf(stderr,
                     "[ThreadPolicy] FATAL: require %d logical CPUs, found %ld. Aborting.\n",
                     n, available);
        std::abort();
    }
}

inline bool pinThread(pthread_t tid, Role role) noexcept {
    int cpu = cpuFor(role);
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);

    int ret = pthread_setaffinity_np(tid, sizeof(set), &set);
    if (ret != 0) {
        return false;
    }
    return true;
}

inline bool pinCurrentThread(Role role) noexcept {
    return pinThread(pthread_self(), role);
}

} // namespace ThreadPolicy
