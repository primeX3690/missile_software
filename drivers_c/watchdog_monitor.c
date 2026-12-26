#include "watchdog_monitor.h"
#include <limits.h>

void watchdog_init(WatchdogMonitor_t* wd, uint64_t deadline_us, uint32_t max_consecutive_overruns) {
    if (!wd) {
        return;
    }
    wd->deadline_us = (deadline_us > 0U) ? deadline_us : 200U;
    wd->max_consecutive_overruns = (max_consecutive_overruns > 0U) ? max_consecutive_overruns : 1U;
    wd->consecutive_overruns = 0U;
    wd->total_cycles = 0U;
    wd->total_overruns = 0U;
    wd->min_exec_us = UINT64_MAX;
    wd->max_exec_us = 0U;
    wd->max_jitter_us = 0U;
    wd->avg_exec_us = 0.0;
    wd->status = WD_STATUS_NOMINAL;
}

WatchdogStatus_t watchdog_record_cycle(WatchdogMonitor_t* wd, uint64_t exec_time_us) {
    if (!wd) {
        return WD_STATUS_FALLBACK_TRIGGERED;
    }
    if (wd->status == WD_STATUS_FALLBACK_TRIGGERED) {
        return WD_STATUS_FALLBACK_TRIGGERED;
    }

    wd->total_cycles++;
    if (exec_time_us < wd->min_exec_us) {
        wd->min_exec_us = exec_time_us;
    }
    if (exec_time_us > wd->max_exec_us) {
        wd->max_exec_us = exec_time_us;
    }
    wd->max_jitter_us = wd->max_exec_us - wd->min_exec_us;

    if (wd->total_cycles == 1U) {
        wd->avg_exec_us = (double)exec_time_us;
    } else {
        wd->avg_exec_us = 0.95 * wd->avg_exec_us + 0.05 * (double)exec_time_us;
    }

    if (exec_time_us > wd->deadline_us) {
        wd->total_overruns++;
        wd->consecutive_overruns++;
        if (wd->consecutive_overruns >= wd->max_consecutive_overruns) {
            wd->status = WD_STATUS_FALLBACK_TRIGGERED;
        } else {
            wd->status = WD_STATUS_WARNING_OVERRUN;
        }
    } else {
        wd->consecutive_overruns = 0U;
        wd->status = WD_STATUS_NOMINAL;
    }

    return wd->status;
}

uint8_t watchdog_is_fallback_active(const WatchdogMonitor_t* wd) {
    if (!wd) {
        return 1U;
    }
    return (wd->status == WD_STATUS_FALLBACK_TRIGGERED) ? 1U : 0U;
}
