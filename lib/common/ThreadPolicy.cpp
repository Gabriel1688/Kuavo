#include "ThreadPolicy.h"

#include "Config.h"

#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cctype>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <sstream>

#include "spdlog/spdlog.h"

namespace rt {

namespace {

int policyFromString(const std::string &s) {
    if (s == "fifo") return SCHED_FIFO;
    if (s == "rr") return SCHED_RR;
    return SCHED_OTHER;
}

const char *policyName(int p) {
    switch (p) {
    case SCHED_FIFO: return "fifo";
    case SCHED_RR: return "rr";
    case SCHED_OTHER: return "other";
    default: return "?";
    }
}

std::string cpuListString(const cpu_set_t &set) {
    std::ostringstream os;
    bool first = true;
    long n = sysconf(_SC_NPROCESSORS_CONF);
    for (int c = 0; c < n && c < CPU_SETSIZE; c++) {
        if (CPU_ISSET(c, &set)) {
            if (!first) os << ",";
            os << c;
            first = false;
        }
    }
    return first ? "any" : os.str();
}

}  // namespace

ThreadSpec specFor(const std::string &name, const ThreadSpec &fallback) {
    const auto &sched = Config::instance().scheduling();
    if (!sched.enabled) return fallback;
    auto it = sched.threads.find(name);
    if (it == sched.threads.end()) return fallback;
    ThreadSpec s;
    s.policy = it->second.policy;
    s.priority = it->second.priority;
    s.nice = it->second.nice;
    s.cpus = it->second.cpus;
    return s;
}

bool applyThreadConfig(const std::string &name, const ThreadSpec &fallback, pthread_t tid) {
    const ThreadSpec spec = specFor(name, fallback);
    bool ok = true;

    // 1. policy and priority
    int policy = policyFromString(spec.policy);
    struct sched_param param{};
    param.sched_priority = (policy == SCHED_OTHER) ? 0 : spec.priority;
    int rc = pthread_setschedparam(tid, policy, &param);
    if (rc != 0) {
        ok = false;
        SPDLOG_WARN("[sched] {}: {}/{} refused: {} (needs cap_sys_nice and RT cgroup bandwidth, "
                    "see installation.md section 3)",
                    name, spec.policy, spec.priority, strerror(rc));
    }

    // 2. affinity
    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    if (!spec.cpus.empty()) {
        cpu_set_t set;
        CPU_ZERO(&set);
        int usable = 0;
        for (int c : spec.cpus) {
            if (c >= 0 && c < ncpu && c < CPU_SETSIZE) {
                CPU_SET(c, &set);
                usable++;
            }
        }
        if (usable == 0) {
            ok = false;
            SPDLOG_WARN("[sched] {}: none of the configured CPUs exist on this {}-core host; affinity left alone",
                        name, ncpu);
        } else {
            rc = pthread_setaffinity_np(tid, sizeof(set), &set);
            if (rc != 0) {
                ok = false;
                SPDLOG_WARN("[sched] {}: affinity {} refused: {}", name, cpuListString(set), strerror(rc));
            }
        }
    }

    // 3. nice (only meaningful for SCHED_OTHER, only settable for self without the kernel tid)
    if (policy == SCHED_OTHER && spec.nice != 0) {
        if (pthread_equal(tid, pthread_self())) {
            if (setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), spec.nice) != 0) {
                ok = false;
                SPDLOG_WARN("[sched] {}: nice {} refused: {}", name, spec.nice, strerror(errno));
            }
        } else {
            SPDLOG_DEBUG("[sched] {}: nice {} must be applied by the thread itself", name, spec.nice);
        }
    }

    SPDLOG_INFO("[sched] {}: {}{}", name, describe(tid), ok ? "" : " (partial, see warnings above)");
    return ok;
}

std::string describe(pthread_t tid) {
    int policy = 0;
    struct sched_param param{};
    std::ostringstream os;
    if (pthread_getschedparam(tid, &policy, &param) == 0) {
        os << policyName(policy);
        if (policy != SCHED_OTHER) os << "/" << param.sched_priority;
    } else {
        os << "?";
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    if (pthread_getaffinity_np(tid, sizeof(set), &set) == 0) {
        os << " cpu=" << cpuListString(set);
    }
    return os.str();
}

bool lockMemory() {
    const auto &sched = Config::instance().scheduling();
    if (!sched.enabled || !sched.lockMemory) {
        SPDLOG_INFO("[sched] memory locking disabled by config");
        return true;
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        struct rlimit rl{};
        getrlimit(RLIMIT_MEMLOCK, &rl);
        SPDLOG_WARN("[sched] mlockall failed: {} (RLIMIT_MEMLOCK={} KiB). Fix: 'ulimit -l unlimited' in the "
                    "shell, LimitMEMLOCK=infinity in the service, or setcap cap_ipc_lock+ep on the binary",
                    strerror(errno), rl.rlim_cur == RLIM_INFINITY ? -1L : static_cast<long>(rl.rlim_cur / 1024));
        return false;
    }
    SPDLOG_INFO("[sched] mlockall(MCL_CURRENT|MCL_FUTURE) ok");
    return true;
}

int checkIrqPlacement() {
    const auto &sched = Config::instance().scheduling();
    std::ifstream in("/proc/interrupts");
    if (!in) return 0;
    std::string line;
    int found = 0, misplaced = 0;
    while (std::getline(in, line)) {
        if (line.find("mcp251") == std::string::npos && line.find("spi") == std::string::npos) continue;
        auto colon = line.find(':');
        if (colon == std::string::npos) continue;
        std::string irq = line.substr(0, colon);
        irq.erase(0, irq.find_first_not_of(' '));
        if (irq.empty() || !isdigit(static_cast<unsigned char>(irq[0]))) continue;
        found++;
        std::ifstream aff("/proc/irq/" + irq + "/smp_affinity_list");
        std::string cpus;
        std::getline(aff, cpus);
        std::string label = line.substr(line.find_last_of(' ') + 1);
        bool onExpected = (cpus == std::to_string(sched.irqCpu));
        if (!onExpected) {
            misplaced++;
            SPDLOG_WARN("[sched] IRQ {} ({}) is on CPU {} not CPU {}: is can-rt-tune.service running?",
                        irq, label, cpus, sched.irqCpu);
        } else {
            SPDLOG_INFO("[sched] IRQ {} ({}) on CPU {}", irq, label, cpus);
        }
    }
    if (found == 0) SPDLOG_INFO("[sched] no mcp251xfd/SPI interrupt lines registered (UDP transport or no HAT)");
    return misplaced;
}

}  // namespace rt
