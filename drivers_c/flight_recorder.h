#ifndef FLIGHT_RECORDER_H
#define FLIGHT_RECORDER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Zero-allocation, lock-free SPSC ring-buffer binary Flight Data Recorder (1kHz / 1ms) */
#define FDR_MAGIC        0x46445231U /* "FDR1" */
#define FDR_RING_CAP     4096U       /* Must be power of 2 */
#define FDR_RING_MASK    (FDR_RING_CAP - 1U)

#pragma pack(push, 1)
typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint64_t timestamp_us;
    float pos_n, pos_e, pos_d;
    float vel_n, vel_e, vel_d;
    float raw_ax, raw_ay, raw_az;
    float raw_gx, raw_gy, raw_gz;
    float cmd_pitch, cmd_yaw, cmd_roll;
    uint8_t tmr_health;
    uint8_t safety_gates;
    uint8_t interlock_state;
    uint8_t reserved;
} FlightRecorderFrame_t;
#pragma pack(pop)

typedef struct {
    FlightRecorderFrame_t ring[FDR_RING_CAP];
    volatile uint32_t head;
    volatile uint32_t tail;
    uint32_t dropped_count;
    uint32_t written_count;
} FlightRecorder_t;

void fdr_init(FlightRecorder_t* rec);
uint8_t fdr_push(FlightRecorder_t* rec, const FlightRecorderFrame_t* frame);
uint8_t fdr_pop(FlightRecorder_t* rec, FlightRecorderFrame_t* out_frame);
uint32_t fdr_flush_to_file(FlightRecorder_t* rec, const char* path);
uint32_t fdr_count(const FlightRecorder_t* rec);

#ifdef __cplusplus
}
#endif

#endif // FLIGHT_RECORDER_H
