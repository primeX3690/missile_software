#include "flight_recorder.h"
#include <stdio.h>
#include <string.h>

void fdr_init(FlightRecorder_t* rec) {
    if (!rec) {
        return;
    }
    rec->head = 0U;
    rec->tail = 0U;
    rec->dropped_count = 0U;
    rec->written_count = 0U;
}

uint8_t fdr_push(FlightRecorder_t* rec, const FlightRecorderFrame_t* frame) {
    if (!rec || !frame) {
        return 0U;
    }
    const uint32_t head = rec->head;
    const uint32_t next = (head + 1U) & FDR_RING_MASK;
    if (next == rec->tail) {
        rec->dropped_count++;
        return 0U;
    }
    rec->ring[head] = *frame;
    rec->ring[head].magic = FDR_MAGIC;
    rec->head = next;
    return 1U;
}

uint8_t fdr_pop(FlightRecorder_t* rec, FlightRecorderFrame_t* out_frame) {
    if (!rec || !out_frame) {
        return 0U;
    }
    const uint32_t tail = rec->tail;
    if (tail == rec->head) {
        return 0U;
    }
    *out_frame = rec->ring[tail];
    rec->tail = (tail + 1U) & FDR_RING_MASK;
    return 1U;
}

uint32_t fdr_count(const FlightRecorder_t* rec) {
    if (!rec) {
        return 0U;
    }
    return (rec->head - rec->tail) & FDR_RING_MASK;
}

uint32_t fdr_flush_to_file(FlightRecorder_t* rec, const char* path) {
    if (!rec || !path) {
        return 0U;
    }
    FILE* fp = fopen(path, "ab");
    if (!fp) {
        return 0U;
    }
    uint32_t flushed = 0U;
    FlightRecorderFrame_t f;
    while (fdr_pop(rec, &f) != 0U) {
        if (fwrite(&f, sizeof(f), 1U, fp) == 1U) {
            flushed++;
            rec->written_count++;
        }
    }
    fclose(fp);
    return flushed;
}
