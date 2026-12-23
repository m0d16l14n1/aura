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
 * TICK: ESR counts, from bit 16, the vectors found redirected before (a resumed guest), and has
 * the register accesses since then (enum hv_exit_seen); the address is the CPU's last trap.
 *
 * BUGCHECK: ESR is the code. The PC and the address are the parameters that say where it happened
 * (hv_bugcheck_place()), the first two for most codes. SPSR has the low bits of the interrupt this
 * CPU was servicing, 0xff for none.
 *
 * LOCK and NO_TICK: a trap without an address has the CPU's last breadcrumbs (hv_wdt.c) there.
 *
 * S2R: `where` is the step and the part of the attempt (hv_s2r_test_where()), the CPU the core
 * asked, 15 for more than one. The PC has the cores that go down, ESR the attempt's number.
 *
 * S2R_TICK: ESR has the attempts with a core that stayed up in bits 28..31 (15: or more), the CPU
 * last asked in bits 24..27, the attempts so far in bits 12..23, whether a core came back by itself
 * while its power was awaited to go in bit 10, whether step 5 passed in bit 11 and the cores that
 * came back whole in bits 0..9; the address has two bits per step up to 4 from bit 0 (enum
 * hv_s2r_test_result), the step in bits 8..11, what step 5 found in bits 12..15 (enum
 * hv_s2r_debug), the freezes in part and whole from bits 16 and 24, and from bit 32 why most others
 * were not taken (hv_s2r_freeze_not_byte()).
 *
 * CALL: without the test of the standby steps, ESR, the address and SPSR are zero. After it, the
 * first two are as in S2R_TICK, and SPSR is hv_s2r_test_rehearsed().
 *
 * S2R_SERROR: an SError with an empty syndrome once standby steps have run. The PC and SPSR are as
 * in the other faults, and SPSR's level tells whose it is; the address is the L2's error address,
 * and ESR is hv_exit_s2r_serror_word().
 *
 * S2R_FAIL: ESR is hv_s2r_test_fail_word(); the PC and the address are the value a register had and
 * the one it came back with, or the cores asked and those that came back.
 *
 * The other faults have the steps that passed in bits of SPSR that a guest never sets
 * (hv_exit_s2r_passed()). An SError without an address in AFSR1 has the L2's there.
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
    HV_EXIT_BUGCHECK,     /* the guest crashed by itself and goes on to write its dump */
    HV_EXIT_S2R,          /* trial: a standby step's attempt that did not end (hv_s2r_test.h) */
    HV_EXIT_S2R_TICK,     /* as TICK, once the test of the standby steps has started */
    HV_EXIT_S2R_FAIL,     /* trial: what a standby step lost */
    HV_EXIT_S2R_SERROR,   /* an SError of either level, with the standby step's attempt */
};

/* The emulated GIC CPU interface as a resumed guest brings it up again; TICK records. */
enum hv_exit_seen {
    HV_EXIT_SEEN_IAR1 = BIT(0), /* bits 0..7: ICC_*_EL1 of CRm 12, by op2 */
    HV_EXIT_SEEN_IGRPEN1 = BIT(7),
    HV_EXIT_SEEN_SGI1R = BIT(8),
    HV_EXIT_SEEN_PMR = BIT(9),
    HV_EXIT_SEEN_OTHER = BIT(10),
    HV_EXIT_SEEN_INTID = BIT(11), /* an acknowledge that returned an interrupt */
};

/* The bit of an access to one of the absent registers; out is what a read returned. */
static inline u32 hv_exit_seen_bit(u32 insn, u64 out)
{
    u32 crn = (insn >> 12) & 0xf, crm = (insn >> 8) & 0xf, op2 = (insn >> 5) & 7;

    if (crn == 12 && crm == 12)
        return (u32)HV_EXIT_SEEN_IAR1 << op2 |
               (op2 == 0 && (out & 0xffffff) < 1020 ? HV_EXIT_SEEN_INTID : 0);
    if (crn == 12 && crm == 11 && op2 == 5)
        return HV_EXIT_SEEN_SGI1R;
    return crn == 4 ? HV_EXIT_SEEN_PMR : HV_EXIT_SEEN_OTHER;
}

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
    return (kind >= HV_EXIT_GUEST_SYNC && kind <= HV_EXIT_RESET) || kind == HV_EXIT_BUGCHECK ||
           kind == HV_EXIT_S2R_FAIL || kind == HV_EXIT_S2R_SERROR;
}

/* The syndrome of an SError that says something. */
#define HV_EXIT_SERROR_ISS 0x1ffffff

struct hv_exit_s2r_serror {
    u32 core;     /* the one asked to lose its power, 14 for several, 15 for none so far */
    u32 state;    /* enum hv_s2r_cpu_state: its, or this CPU's among several */
    u32 resets;   /* how often it came through the reset vector */
    u32 polls;    /* the looks at whether it was off */
    u32 attempts; /* so far */
    u32 results;  /* hv_s2r_test_results() */
    u32 release;  /* it was step 5's, */
    u32 debug;    /* which had found this: enum hv_s2r_debug */
    bool off;     /* it was seen off */
    bool l2c;     /* the L2's error registers could be read: */
    u64 l2c_sts, l2c_adr;
};

/*
 * Bits 0..3 core, 4..6 state, 7 off, 8..10 resets, 11 l2c, 12 and 13 the L2's recursive and access
 * faults, 14 and 15 bits 40 and 41 of its address, 16..23 results, 24..27 the length of polls in
 * bits, 28..31 attempts, or debug for an attempt of step 5. Counts stop at the most their bits can
 * have.
 */
static inline u32 hv_exit_s2r_serror_word(const struct hv_exit_s2r_serror *s)
{
    u32 polls = 0, last = s->release ? s->debug & 0xf : s->attempts < 15 ? s->attempts : 15;

    while (polls < 15 && s->polls >> polls)
        polls++;
    return (s->core & 0xf) | (s->state & 7) << 4 | (u32)s->off << 7 |
           (s->resets < 7 ? s->resets : 7) << 8 | (u32)s->l2c << 11 |
           (u32)(s->l2c_sts >> 1 & 1) << 12 | (u32)(s->l2c_sts >> 7 & 1) << 13 |
           (u32)(s->l2c_adr >> 40 & 3) << 14 | (s->results & 0xff) << 16 | polls << 24 | last << 28;
}

/* Bits 1, 4 and 5 of SPSR: steps 1, 3 and 4 passed, by hv_s2r_test_results() (1: passed). */
static inline u8 hv_exit_s2r_passed(u32 results)
{
    return (u8)(((results & 3) == 1) << 1 | ((results >> 4 & 3) == 1) << 4 |
                ((results >> 6 & 3) == 1) << 5);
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
/* The guest's own crash: only a record, the session goes on so that Windows can write its dump. */
void hv_windows_exit_bugcheck(u64 code, u64 where, u64 what);
/* Every guest exit with its context read; keeps a CPU's last trap in a trial. */
void hv_windows_trial_note_trap(u64 esr, u64 elr, u64 far, u64 spsr);
/* In a trial: a vector was found redirected before; an absent register was emulated. */
void hv_windows_trial_note_adopted(void);
void hv_windows_trial_note_site(u32 insn, u64 out);
/* Before taking the hypervisor lock, and at every FIQ: in a trial, report who is stuck. */
void hv_windows_trial_lock_wait(void);
void hv_windows_trial_watch(void);
/* A trial session: nobody can read a panel that is held. */
bool hv_windows_trial_running(void);

#endif
