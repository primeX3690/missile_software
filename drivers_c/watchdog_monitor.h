#ifndef WATCHDOG_MONITOR_H
#define WATCHDOG_MONITOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WD_STATUS_NOMINAL = 0,
    WD_STATUS_WARNING_OVERRUN = 1,
    WD_STATUS_FALLBACK_TRIGGERED = 2
} WatchdogStatus_t;

typedef struct {
    uint64_t deadline_us;
    uint32_t max_consecutive_overruns;
    uint32_t consecutive_overruns;
    uint64_t total_cycles;
    uint64_t total_overruns;
    uint64_t min_exec_us;
    uint64_t max_exec_us;
    uint64_t max_jitter_us;
    double avg_exec_us;
    WatchdogStatus_t status;
} WatchdogMonitor_t;

void watchdog_init(WatchdogMonitor_t* wd, uint64_t deadline_us, uint32_t max_consecutive_overruns);
WatchdogStatus_t watchdog_record_cycle(WatchdogMonitor_t* wd, uint64_t exec_time_us);
uint8_t watchdog_is_fallback_active(const WatchdogMonitor_t* wd);

#ifdef __cplusplus
}
#endif

#endif // WATCHDOG_MONITOR_H
