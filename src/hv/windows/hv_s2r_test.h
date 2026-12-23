/* SPDX-License-Identifier: MIT */

#ifndef HV_S2R_TEST_H
#define HV_S2R_TEST_H

#include "../../types.h"

/*
 * The standby steps of hv_s2r.h under a running Windows desktop, one step per epoch.
 *
 * In Modern Standby all of them run in the same epoch with the panel off, so a crash there does
 * not say which one it was. A payload line wins2rtest=<seconds>[:<steps>] in a bounded trial
 * (hv_trial.h) runs them apart instead: from <seconds> after the guest's start, aura opens an epoch
 * of its own for each step in <steps>, closes it when the step has passed often enough, failed or
 * run out of time, and goes on with the next. After a failure nothing more runs. <steps> has one
 * digit for each step, in the order they run: a step that may end the session goes last, so that
 * the others have had their turn. 5 is such a step, and only runs where the line names it.
 *
 * The guest does not take part: its own requests for an epoch are refused while the line is there,
 * and the SoC never sleeps. Without the line, or in a boot that is not a trial, nothing changes.
 *
 * Each attempt leaves a mark in the PMU before it starts (hv_exit_record.h), so that a Mac that
 * just stops says which core and which part of the attempt it was.
 */
enum hv_s2r_test_step {
    HV_S2R_TEST_NONE,
    HV_S2R_TEST_REHEARSE, /* 1: save, clobber and restore each core's registers */
    HV_S2R_TEST_CYCLE,    /* 2: one core at a time loses its power */
    HV_S2R_TEST_PART,     /* 3: all but the boot core and one core of each other cluster */
    HV_S2R_TEST_WHOLE,    /* 4: all but the boot core */
    HV_S2R_TEST_RELEASE,  /* 5: as 2, with debug's hold on the core released first */
    HV_S2R_TEST_STEPS,
};

#define HV_S2R_TEST_ORDER "1342"
#define HV_S2R_TEST_MAX_S 3000
/* Between two epochs, and the least time one stays open. */
#define HV_S2R_TEST_GAP_S 3
#define HV_S2R_TEST_MIN_S 5
/* A desktop always has a timer due within its clock tick (15.6 ms). The cores' timers are masked
 * while they are off, so one that is due then is only late by the few milliseconds a freeze takes;
 * this is the time the cores need to go down before it would wake one. */
#define HV_S2R_TEST_HEADROOM_MS 2

enum hv_s2r_test_event {
    HV_S2R_TEST_NOTHING,
    HV_S2R_TEST_OPEN,
    HV_S2R_TEST_CLOSE,
};

enum hv_s2r_test_result {
    HV_S2R_TEST_NOT_RUN,
    HV_S2R_TEST_PASSED,
    HV_S2R_TEST_TIME_UP, /* not often enough, without a failure */
    HV_S2R_TEST_FAILED,
};

struct hv_s2r_test {
    u32 start_s;                 /* 0: no test */
    u8 order[HV_S2R_TEST_STEPS]; /* ends with HV_S2R_TEST_NONE */
    u32 pos;                     /* the next one in order[] */
    u32 step;                    /* the open one, or the last one */
    bool open;
    bool done;
    u64 next;         /* when to look for the next step */
    u64 since, until; /* of the open epoch */
    u8 result[HV_S2R_TEST_STEPS];
};

/* What one step may take, in seconds. */
static inline u32 hv_s2r_test_budget_s(u32 step)
{
    return step == HV_S2R_TEST_REHEARSE                            ? 20
           : step == HV_S2R_TEST_PART || step == HV_S2R_TEST_WHOLE ? 60
                                                                   : 45;
}

/* The steps, each at most once: false for anything else. */
static inline bool hv_s2r_test_order(const char *s, struct hv_s2r_test *t)
{
    u32 seen = 0, n = 0;

    for (; *s && *s != '\n'; s++) {
        u32 step = (u32)(*s - '0');

        if (step <= HV_S2R_TEST_NONE || step >= HV_S2R_TEST_STEPS || (seen >> step & 1))
            return false;
        seen |= 1u << step;
        t->order[n++] = (u8)step;
    }
    return n;
}

/* wins2rtest=<seconds>[:<steps>]: true and *t set only for a line that is right. */
static inline bool hv_s2r_test_parse(const char *s, struct hv_s2r_test *t)
{
    struct hv_s2r_test new = {0};

    for (int digits = 0; *s >= '0' && *s <= '9' && digits < 5; s++, digits++)
        new.start_s = new.start_s * 10 + (u32)(*s - '0');
    if (!new.start_s || new.start_s > HV_S2R_TEST_MAX_S || (*s && *s != '\n' && *s != ':'))
        return false;
    if (!hv_s2r_test_order(*s == ':' ? s + 1 : HV_S2R_TEST_ORDER, &new))
        return false;
    *t = new;
    return true;
}

static inline void hv_s2r_test_begin(struct hv_s2r_test *t, u64 now, u64 freq)
{
    t->next = now + t->start_s * freq;
}

/*
 * One look at the clock, from the host tick. passed: the open step has run often enough; failed:
 * something did not come back. The caller opens or closes the epoch of t->step.
 */
static inline enum hv_s2r_test_event hv_s2r_test_tick(struct hv_s2r_test *t, u64 now, u64 freq,
                                                      bool passed, bool failed)
{
    if (!t->start_s || t->done)
        return HV_S2R_TEST_NOTHING;
    if (t->open) {
        bool enough = passed && now >= t->since + HV_S2R_TEST_MIN_S * freq;

        if (!failed && !enough && now < t->until)
            return HV_S2R_TEST_NOTHING;
        t->result[t->step] = failed   ? HV_S2R_TEST_FAILED
                             : passed ? HV_S2R_TEST_PASSED
                                      : HV_S2R_TEST_TIME_UP;
        t->open = false;
        t->done = failed;
        t->next = now + HV_S2R_TEST_GAP_S * freq;
        return HV_S2R_TEST_CLOSE;
    }
    if (now < t->next)
        return HV_S2R_TEST_NOTHING;

    u32 step = t->order[t->pos];

    if (step == HV_S2R_TEST_NONE) {
        t->done = true;
        return HV_S2R_TEST_NOTHING;
    }
    t->pos++;
    t->step = step;
    t->open = true;
    t->since = now;
    t->until = now + hv_s2r_test_budget_s(step) * freq;
    return HV_S2R_TEST_OPEN;
}

/* The parts of one attempt; the `where` byte of its record has the step too. */
enum hv_s2r_test_phase {
    HV_S2R_PHASE_ASK = 1, /* the request is out; the cores save and go down */
    HV_S2R_PHASE_OFF,     /* waiting until they are off */
    HV_S2R_PHASE_HOLD,    /* they are off */
    HV_S2R_PHASE_START,   /* started again, waiting for them */
    HV_S2R_PHASE_COMPARE,
};

/* What HV_S2R_TEST_RELEASE found on the core. */
enum hv_s2r_debug {
    HV_S2R_DEBUG_OSLK = 1, /* the guest had the OS lock set, */
    HV_S2R_DEBUG_DLK = 2,  /* the OS double lock */
    HV_S2R_DEBUG_HELD = 4, /* debug asked for the core to stay powered */
    HV_S2R_DEBUG_DONE = 8, /* all of the accesses ended */
};

static inline u8 hv_s2r_test_where(u32 step, u32 phase)
{
    return (u8)(0x80 | (step & 7) << 4 | (phase & 0xf));
}

/* The low bits of an S2R_FAIL record's syndrome have the details, bits 28..31 one of these. */
enum hv_s2r_test_fail {
    HV_S2R_FAIL_LOST = 1, /* a core did not come back: bits 0..7 its state, 8 off, 9 off now */
    HV_S2R_FAIL_DIFFERS,  /* a register did: bits 0..15 its index, 0xffff for one of EL2's */
    HV_S2R_FAIL_NOT_OFF,  /* came back, but was never seen off: bits 0..7 its state */
    HV_S2R_FAIL_FREEZE,   /* not all of the cores: bits 0..9 went down, 10..19 were off */
    HV_S2R_FAIL_TWICE,    /* through its reset again for one request: bits 0..7 its state */
};

static inline u32 hv_s2r_test_fail_word(enum hv_s2r_test_fail what, u32 details)
{
    return (u32)what << 28 | (details & 0xfffffff);
}

/* hv_s2r.c: payload.c's line, the guest's start, and what the host tick and the steps ask. */
void hv_s2r_test_set(const char *line);
void hv_s2r_test_start(u64 now, u64 freq);
bool hv_s2r_test_armed(void);
/* The step whose epoch is open, HV_S2R_TEST_NONE outside of the test. */
enum hv_s2r_test_step hv_s2r_test_now(void);
enum hv_s2r_test_event hv_s2r_test_poll(u64 now, u64 freq);
/* After the epoch of a CLOSE has ended. */
void hv_s2r_test_closed(void);
/* For the tick's record once the first step has started: the counts and results so far. */
bool hv_s2r_test_record(u64 *esr, u64 *addr);
/* Two bits of enum hv_s2r_test_result for each step, HV_S2R_TEST_REHEARSE lowest. The records have
 * room for the first four. */
u32 hv_s2r_test_results(void);
/* Whether its first step has begun. */
bool hv_s2r_test_started(void);
/* Bits 0..3 the number of cores that passed the rehearsal, 4..7 its last enum hv_vcpu_refusal. */
u8 hv_s2r_test_rehearsed(void);

/* hv.c: one attempt of the boot core in the exit record; no-ops outside of a trial. */
void hv_windows_s2r_mark(u32 step, int cpu, u64 cores, u32 attempt);
void hv_windows_s2r_phase(u32 step, u32 phase);
void hv_windows_s2r_mark_end(void);
/* The first failure stays in the record. lost: the guest misses a core, so the session ends. */
void hv_windows_s2r_fail(int cpu, u32 word, u64 was, u64 is, bool lost);

#endif
