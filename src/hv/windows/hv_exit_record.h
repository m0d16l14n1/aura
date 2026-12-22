/* SPDX-License-Identifier: MIT */

#ifndef HV_EXIT_RECORD_H
#define HV_EXIT_RECORD_H

#include "../../types.h"

/*
 * What ended a standalone Windows session, for the boot after it: the detail bytes of the PMU exit
 * note (pmu_counter.h), which survive the reset that loses the panel, the console and DRAM.
 *
 *  0      kind << 4 | CPU
 *  1      where the CPU was: a host tick stage (hv_fatal.h), or the exit note's step
 *  2..7   PC, low 48 bits; relative to aura's image for aura's own faults
 *  8..11  ESR, low 32 bits
 *  12..16 address, low 40 bits: the IPA of a guest abort, FAR of an aura abort, AFSR1 of an SError
 *  17     SPSR, low 8 bits
 *
 * All fields are little endian. The first fault of a session stays; a trial (hv_trial.h) also keeps
 * the record current while the guest runs, so that one that just stops says where it was.
 */
enum hv_exit_kind {
    HV_EXIT_START = 1,    /* the session began and nothing was recorded since */
    HV_EXIT_TICK,         /* trial: the guest PC the last host tick interrupted */
    HV_EXIT_GUEST_SYNC,   /* a guest trap nobody handled */
    HV_EXIT_GUEST_SERROR, /* a guest SError */
    HV_EXIT_OWN_SYNC,     /* an exception in aura */
    HV_EXIT_OWN_SERROR,   /* an SError taken in aura; the guest can have caused it */
    HV_EXIT_RESET,        /* aura gave up without an exception: PC is the caller */
    HV_EXIT_CALL,         /* the guest called SYSTEM_OFF or SYSTEM_RESET */
    HV_EXIT_LOCK,         /* trial: this CPU keeps the hypervisor lock; its last trap */
    HV_EXIT_NO_TICK,      /* trial: this CPU owns the host tick and has none; its last trap */
};

#define HV_EXIT_RECORD_LEN 18

struct hv_exit_record {
    u8 kind;
    u8 cpu;
    u8 where;
    u64 pc;
    u64 esr;
    u64 addr;
    u64 spsr;
};

static inline void hv_exit_record_encode(const struct hv_exit_record *r, u8 out[HV_EXIT_RECORD_LEN])
{
    out[0] = (u8)(r->kind << 4 | (r->cpu & 0xf));
    out[1] = r->where;
    for (int i = 0; i < 6; i++)
        out[2 + i] = (u8)(r->pc >> (8 * i));
    for (int i = 0; i < 4; i++)
        out[8 + i] = (u8)(r->esr >> (8 * i));
    for (int i = 0; i < 5; i++)
        out[12 + i] = (u8)(r->addr >> (8 * i));
    out[17] = (u8)r->spsr;
}

static inline bool hv_exit_kind_is_fault(u8 kind)
{
    return kind >= HV_EXIT_GUEST_SYNC && kind <= HV_EXIT_RESET;
}

/* The address a lower-EL abort names, 0 for any other syndrome (HPFAR and FAR are stale there). */
static inline u64 hv_exit_abort_ipa(u64 esr, u64 far, u64 hpfar)
{
    u64 ec = (esr >> 26) & 0x3f;
    if (ec != 0x20 && ec != 0x24)
        return 0;
    return (((hpfar >> 4) & ((1ul << 44) - 1)) << 12) | (far & 0xfff);
}

/* A fault of a standalone session, before anything is printed or held. No-op in any other. */
void hv_windows_exit_fault(u8 kind, u64 pc, u64 esr, u64 addr, u64 spsr);
/* Every guest exit with its context read; keeps a CPU's last trap in a trial. */
void hv_windows_trial_note_trap(u64 esr, u64 elr, u64 far, u64 spsr);
/* Before taking the hypervisor lock, and at every FIQ: in a trial, report who is stuck. */
void hv_windows_trial_lock_wait(void);
void hv_windows_trial_watch(void);
/* A trial session: nobody can read a panel that is held. */
bool hv_windows_trial_running(void);

#endif
