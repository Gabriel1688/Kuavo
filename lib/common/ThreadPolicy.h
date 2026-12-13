#pragma once

/**
 * @file ThreadPolicy.h
 * @brief Config-driven scheduling policy, priority and CPU affinity for the
 *        Kuavo real-time threads (CAN-over-SPI plan, section 6).
 *
 * Every thread that matters is described once in config.yaml under
 * `scheduling.threads.<name>` and applied through rt::applyThreadConfig()
 * from the place that creates it. The compiled-in fallback keeps today's
 * behaviour when the config has no entry for a thread, so an old config
 * never silently drops a thread to SCHED_OTHER.
 *
 * Nothing here aborts: on a host without cap_sys_nice or without enough
 * cores the failure is logged with the fix and the thread keeps running.
 */

#include <pthread.h>
#include <string>
#include <vector>

namespace rt {

struct ThreadSpec {
    std::string policy = "other";  // fifo | rr | other
    int priority = 0;              // 1..99 for fifo/rr, ignored for other
    int nice = 0;                  // for other; applied only by the thread itself
    std::vector<int> cpus;         // empty = inherit the process mask
};

/**
 * Apply the `scheduling.threads.<name>` entry (or `fallback` when the entry
 * is missing or scheduling is disabled) to thread `tid`. Logs one line with
 * what was actually obtained. Returns true if every requested attribute took.
 * Nice is applied only when tid is the calling thread.
 */
bool applyThreadConfig(const std::string &name, const ThreadSpec &fallback, pthread_t tid = pthread_self());

/** The spec that applyThreadConfig() would use for `name`. */
ThreadSpec specFor(const std::string &name, const ThreadSpec &fallback);

/**
 * mlockall(MCL_CURRENT | MCL_FUTURE) if `scheduling.lock_memory` is true.
 * Call once per process before the first RT thread starts. Logs the fix
 * (LimitMEMLOCK / ulimit -l / cap_ipc_lock) when the kernel refuses.
 */
bool lockMemory();

/**
 * Warn if the mcp251xfd / SPI interrupt lines are routed to a CPU other than
 * `scheduling.irq_cpu`. Reads /proc/interrupts and /proc/irq/N/smp_affinity_list.
 * Informational on hosts without those IRQs. Returns the number of misplaced lines.
 */
int checkIrqPlacement();

/** "fifo/90 cpu=2" style description of a thread's current state, for logs. */
std::string describe(pthread_t tid);

}  // namespace rt
