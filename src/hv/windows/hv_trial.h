/* SPDX-License-Identifier: MIT */

#ifndef HV_TRIAL_H
#define HV_TRIAL_H

#include "../../types.h"

/*
 * A bounded trial of a standalone Windows boot, for a Mac nobody is watching.
 *
 * aura-try (chainload.c) boots an image once and leaves the next boot on the configured one, and
 * every aura stage of it runs under the trial watchdog. Windows does not feed that watchdog, so
 * the guest is normally entered with it off and a hang in Windows lasts until somebody holds the
 * power button. A payload line wintrial=<seconds> keeps it on instead, in a trial boot only:
 *
 *  - the host tick re-arms it, so it also ends a session whose host tick has stopped;
 *  - after <seconds> the guest is stopped and the Mac restarts by the path of a SYSTEM_RESET, with
 *    the guest's NVMe controller shut down first;
 *  - SYSTEM_OFF closes everything as for a power-off, then restarts, so that the Mac comes back.
 *
 * The exit note (pmu_counter.h) tells the three endings apart. Without the line, or in a boot that
 * is not a trial, nothing changes.
 */
#define HV_TRIAL_MIN_S 60
#define HV_TRIAL_MAX_S 3600
/* The watchdog's period, and how often the tick re-arms it: one late tick must not end a trial. */
#define HV_TRIAL_WDT_S  90
#define HV_TRIAL_FEED_S 10

enum hv_trial_event {
    HV_TRIAL_NOTHING,
    HV_TRIAL_FEED,     /* re-arm the watchdog */
    HV_TRIAL_DEADLINE, /* once: end the session */
};

struct hv_trial {
    bool active;
    bool ending;
    u64 deadline;
    u64 next_feed;
};

/* wintrial=<seconds>: 0 for anything but a plain number in range. */
static inline u32 hv_trial_parse(const char *s)
{
    u32 v = 0;
    int digits = 0;
    for (; *s >= '0' && *s <= '9' && digits < 5; s++, digits++)
        v = v * 10 + (u32)(*s - '0');
    if (!digits || (*s && *s != '\n') || v < HV_TRIAL_MIN_S || v > HV_TRIAL_MAX_S)
        return 0;
    return v;
}

static inline void hv_trial_begin(struct hv_trial *t, u64 now, u64 freq, u32 seconds)
{
    t->active = seconds != 0 && freq != 0;
    t->ending = false;
    t->deadline = now + seconds * freq;
    t->next_feed = now + HV_TRIAL_FEED_S * freq;
}

/* Once the session ends, by itself or at the deadline, the exit path owns the watchdog. */
static inline enum hv_trial_event hv_trial_step(struct hv_trial *t, u64 now, u64 freq)
{
    if (!t->active || t->ending)
        return HV_TRIAL_NOTHING;
    if (now >= t->deadline) {
        t->ending = true;
        return HV_TRIAL_DEADLINE;
    }
    if (now < t->next_feed)
        return HV_TRIAL_NOTHING;
    t->next_feed = now + HV_TRIAL_FEED_S * freq;
    return HV_TRIAL_FEED;
}

/* payload.c: the wintrial= line. */
void hv_windows_set_trial(u32 seconds);

#endif
