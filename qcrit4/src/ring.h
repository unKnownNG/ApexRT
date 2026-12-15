#ifndef QCRIT_RING_H
#define QCRIT_RING_H

#include "types.h"

typedef struct {
    JobRec buf[RING_CAP];
    _Atomic uint32_t head, tail, dropped;
} Ring;

extern Ring g_rings[NUM_TASKS + 1];

static inline void ring_init(Ring *r)
{
    atomic_store_explicit(&r->head, 0U, memory_order_relaxed);
    atomic_store_explicit(&r->tail, 0U, memory_order_relaxed);
    atomic_store_explicit(&r->dropped, 0U, memory_order_relaxed);
}

static inline int ring_push(Ring *r, const JobRec *x) /* producer only */
{
    uint32_t h = atomic_load_explicit(&r->head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&r->tail, memory_order_acquire);
    if (h - t >= RING_CAP) {
        atomic_fetch_add_explicit(&r->dropped, 1U, memory_order_relaxed);
        return 0;
    }
    r->buf[h & (RING_CAP - 1U)] = *x;
    atomic_store_explicit(&r->head, h + 1U, memory_order_release);
    return 1;
}

static inline int ring_pop(Ring *r, JobRec *x) /* consumer only */
{
    uint32_t t = atomic_load_explicit(&r->tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&r->head, memory_order_acquire);
    if (t == h) {
        return 0;
    }
    *x = r->buf[t & (RING_CAP - 1U)];
    atomic_store_explicit(&r->tail, t + 1U, memory_order_release);
    return 1;
}

#endif
