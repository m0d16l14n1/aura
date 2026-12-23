/* SPDX-License-Identifier: MIT */
/*
 * Guest cores through a real power loss and back, during Modern Standby: one at a time
 * (winsleep=3), then all but the boot core together (winsleep=4).
 *
 * A sleep of the SoC takes every core's registers, caches and EL2 set-up with it.  This does the
 * same to idle cores while the rest of the machine stays up, so that the way back
 * (reset vector, EL2's translation, the hypervisor's registers, the guest's) is proven before a
 * sleep depends on it, and a mistake costs one core's log line and not a dead machine.
 *
 * The boot core runs it from its own idle hook: it asks an idle core, waits for it to go down,
 * starts it again and reads the result.  The core that goes down only answers.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The last core of a cluster takes the cluster's registers and cache along, and the start
 *     registers may not answer.  smp_cycle_arm() refuses without another started core there.
 *     One at a time, the rest of the cluster stays up; together, see 11.
 *  2. The asked core never answers (it runs the guest, or left standby).  The request is taken
 *     back after a short wait.  Asking and answering are one compare-and-swap each way, so a late
 *     answer cannot meet a request that is already gone.
 *  3. The core does not power off and keeps waiting.  It is told to give up and started all the
 *     same: whichever it did, it comes back through one of the two ways, and both put back what
 *     the last steps changed.
 *  4. The core powers off and does not come back.  The guest has lost a core and will stop in
 *     time.  Nothing at EL2 can repair it, which is why this is an opt-in of its own.  It is
 *     printed with how far the core got, and no other core is asked.
 *  5. On the way back the MMU is off, and a cached copy is invisible.  What is read then is
 *     cleaned to memory before, and the stack used then is uncached memory of its own: the
 *     core's normal stack holds the frames it returns to.
 *  6. The core's caches may be lost with it.  Its stack and its saved registers are cleaned by
 *     address.  Other dirty lines are the hardware's to write back, as in any core power-down.
 *  7. A register that the snapshot tables do not list comes back with its reset value and is
 *     silent corruption.  After the return everything is saved again and compared, the
 *     hypervisor's registers included; the first difference is printed and stops the rest.
 *     A register in neither list stays invisible here too.
 *  8. An interrupt for the core while it is off is lost with it.  It sends itself one after the
 *     return, so anything pending for the guest is looked at again.
 *  9. A fault on the way back would fault again on an incomplete set-up.  There is nothing to
 *     run then; `state` tells the boot core how far it got.
 *
 * All together (the freeze), also:
 *
 * 10. A core still has work, or will in a moment.  The boot core asks only when every other core
 *     waits at EL2, each came back whole from a power cycle of its own, no guest timer is near
 *     and nothing is pending for the boot core (hv_s2r_freeze_decide()).  A core that aura knows
 *     and the guest does not run would stay awake through a sleep, so it blocks too.  If one
 *     core then does not go down, all come back.
 * 11. With its last core, a cluster may go off, and a read of a core's own registers then hangs
 *     the bus.  So the freeze first leaves one core up in each cluster without the boot core,
 *     and takes the whole cluster only after that worked.  A freeze reads only the power
 *     manager's words, and in standby takes a whole cluster only if they were seen to follow
 *     each core's own status on its way off before.  That a core was off is known once it is
 *     back, by the way it came.
 * 12. Cores started at once hide which of them failed.  They are started one by one, each
 *     waited for, and the others are still started if one is lost.
 * 13. A core that is back would run the guest while others are off, and an interrupt it sends
 *     them, or a rendezvous, is lost or late.  Each waits at EL2 until all are back.
 * 14. What a cluster keeps for itself, its clock state for one, may come back different.  Nothing
 *     here checks that.  The cluster words read while all are down are printed, which tells
 *     whether the cluster went off at all.
 * 15. A core that is off comes back by itself, through its reset, before it is started.  Alone
 *     it runs the guest on, with its stop request still set, and is started all the same.  If it
 *     goes off once more in between, it wakes into a context that is used up: it stays at EL2,
 *     and the session ends.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_CPU_H
#define HV_S2R_CPU_H

/*
 * Who moves it: the boot core sets REQUEST and takes it back (REQUEST to IDLE); the core moves
 * REQUEST to SAVING and everything after; the boot core ends with IDLE.
 */
enum hv_s2r_cpu_state {
    HV_S2R_CPU_IDLE = 0,
    HV_S2R_CPU_REQUEST,
    HV_S2R_CPU_SAVING,
    HV_S2R_CPU_DOWN,    /* everything saved, on its way off */
    HV_S2R_CPU_MMU_ON,  /* back, on its own stack again */
    HV_S2R_CPU_REFUSED, /* not a core that can be saved now (enum hv_vcpu_refusal) */
    HV_S2R_CPU_ABORTED, /* gave up before it was off, and runs on */
    HV_S2R_CPU_AWAKE,   /* was off, and runs on */
};

/* The core is done with this one, whatever the outcome. */
static inline int hv_s2r_cpu_settled(unsigned int state)
{
    return state == HV_S2R_CPU_REFUSED || state == HV_S2R_CPU_ABORTED || state == HV_S2R_CPU_AWAKE;
}

/* The next of `cores` after `last`, round and round; -1 if there is none. */
static inline int hv_s2r_cpu_next(unsigned long long cores, int last)
{
    for (int i = 1; i <= 64; i++) {
        int cpu = (last + i) & 63;

        if ((cores >> cpu) & 1)
            return cpu;
    }
    return -1;
}

/*
 * T8142: the external debug registers of the core with this MPIDR, or 0.  A core that debug
 * power-up requests keep powered only goes through the motions of powering off.
 */
static inline unsigned long long hv_s2r_cpu_debug_base(unsigned long long mpidr)
{
    unsigned long long cluster = (mpidr >> 16) & 0xff, core = mpidr & 0xff;

    if (cluster >= 2 || core >= 6)
        return 0;
    return 0x210010000ULL + cluster * 0x1000000ULL + core * 0x100000ULL;
}

/* Why the cores are not all taken down now (failure mode 10). */
enum hv_s2r_freeze_verdict {
    HV_S2R_FREEZE_OK = 0,
    HV_S2R_FREEZE_NOT_PROVEN, /* a core has not come back from a cycle of its own yet */
    HV_S2R_FREEZE_NOT_GUEST,  /* a core is up that the guest does not run */
    HV_S2R_FREEZE_AWAKE,      /* a core runs the guest */
    HV_S2R_FREEZE_TIMER,      /* a guest timer is near */
    HV_S2R_FREEZE_PENDING,    /* the boot core has an interrupt */
    HV_S2R_FREEZE_VERDICTS,
};

struct hv_s2r_freeze_state {
    unsigned long long others;   /* every started core but the boot core, by CPU index */
    unsigned long long proven;   /* passed this epoch's rehearsal and a power cycle */
    unsigned long long in_guest; /* running the guest */
    unsigned long long idle;     /* waiting at EL2 for it */
    unsigned long long deadline; /* the nearest guest timer, every core's, host counter */
    unsigned long long now, freq;
    int pending; /* the boot core's own interrupts */
};

/* The freeze should take under 20 ms.  This leaves room for a core or two that are slow. */
#define HV_S2R_FREEZE_HEADROOM_MS 200

/* For a record: the verdict most freezes were not taken for in bits 0..2, and in bits 3..7 how
 * often that was, as the number of bits of the count.  0: none was refused. */
static inline unsigned char hv_s2r_freeze_not_byte(const unsigned int not[HV_S2R_FREEZE_VERDICTS])
{
    unsigned int most = HV_S2R_FREEZE_OK, bits = 0;

    for (unsigned int v = HV_S2R_FREEZE_OK + 1; v < HV_S2R_FREEZE_VERDICTS; v++)
        if (not[v] && (most == HV_S2R_FREEZE_OK || not[v] > not[most]))
            most = v;
    if (most == HV_S2R_FREEZE_OK)
        return 0;
    for (unsigned int n = not[most]; n; n >>= 1)
        bits++;
    return (unsigned char)((bits < 31 ? bits : 31) << 3 | most);
}

static inline enum hv_s2r_freeze_verdict hv_s2r_freeze_decide(const struct hv_s2r_freeze_state *s)
{
    if (!s->others || (s->others & ~s->proven))
        return HV_S2R_FREEZE_NOT_PROVEN;
    if (s->others & ~s->in_guest)
        return HV_S2R_FREEZE_NOT_GUEST;
    if (s->others & ~s->idle)
        return HV_S2R_FREEZE_AWAKE;
    if (s->deadline <= s->now || s->deadline - s->now < s->freq / 1000 * HV_S2R_FREEZE_HEADROOM_MS)
        return HV_S2R_FREEZE_TIMER;
    if (s->pending)
        return HV_S2R_FREEZE_PENDING;
    return HV_S2R_FREEZE_OK;
}

/*
 * Failure mode 11: `others` without one core of each cluster that the boot core is not in.
 * `cluster` has each core's, by CPU index.
 */
static inline unsigned long long hv_s2r_freeze_partial(unsigned long long others,
                                                       const unsigned char *cluster,
                                                       unsigned int ncpus, unsigned int boot)
{
    unsigned long long kept = 0;

    for (unsigned int i = 0; i < ncpus && i < 64; i++) {
        if (!((others >> i) & 1) || cluster[i] == cluster[boot] ||
            ((kept >> (cluster[i] & 63)) & 1))
            continue;
        kept |= 1ULL << (cluster[i] & 63);
        others &= ~(1ULL << i);
    }
    return others;
}

/*
 * X(name, bits compared): EL2's own live registers on an idle core, past what the snapshot's host
 * table has.  In restore order: a timer's compare value before its control.  ELR and SPSR are the
 * way back to the guest and are read again after the idle wait.
 */
#define HV_S2R_ALL_BITS   (~0ULL)
#define HV_S2R_TIMER_BITS (~4ULL) /* ISTATUS moves with the counter */

#define HV_S2R_EL2_REGS(X)                                                                         \
    X(VBAR_EL2, HV_S2R_ALL_BITS)                                                                   \
    X(SYS_IMP_APL_SIQ_CFG_EL1, HV_S2R_ALL_BITS)                                                    \
    X(SYS_IMP_APL_C1_6_EL1, HV_S2R_ALL_BITS)                                                       \
    X(SYS_IMP_APL_DEEP_SLEEP_EL1, HV_S2R_ALL_BITS)                                                 \
    X(SYS_IMP_APL_PMCR0, ~(1ULL << 11)) /* the interrupt status */                                 \
    X(ICH_VMCR_EL2, HV_S2R_ALL_BITS)                                                               \
    X(ICH_AP0R0_EL2, HV_S2R_ALL_BITS)                                                              \
    X(ICH_AP1R0_EL2, HV_S2R_ALL_BITS)                                                              \
    X(CNTP_CVAL_EL0, HV_S2R_ALL_BITS)                                                              \
    X(CNTP_CTL_EL0, HV_S2R_TIMER_BITS)                                                             \
    X(CNTV_CVAL_EL0, HV_S2R_ALL_BITS)                                                              \
    X(CNTV_CTL_EL0, HV_S2R_TIMER_BITS)                                                             \
    X(ESR_EL2, HV_S2R_ALL_BITS)                                                                    \
    X(FAR_EL2, HV_S2R_ALL_BITS)                                                                    \
    X(HPFAR_EL2, HV_S2R_ALL_BITS)                                                                  \
    X(ELR_EL2, HV_S2R_ALL_BITS)                                                                    \
    X(SPSR_EL2, HV_S2R_ALL_BITS)

/* hv_s2r_cpu.c, at EL2 */
void hv_s2r_cpu_init(int freeze);
void hv_s2r_cpu_limit(int cycle, int freeze);
/* For the test of the steps (hv_s2r_test.h): the cores that can go down; whether its step has
 * passed; whether something failed; the counts for the tick's record. */
unsigned long long hv_s2r_cpu_cores(void);
int hv_s2r_cpu_passed(unsigned int step);
int hv_s2r_cpu_stopped(void);
void hv_s2r_cpu_test_record(unsigned long *esr, unsigned long *addr);
/* The attempt an SError meets, or the last one before it (hv_exit_record.h). */
struct hv_exit_s2r_serror;
void hv_s2r_cpu_fault(struct hv_exit_s2r_serror *s);
/* From hv_s2r_idle().  `proven` has the cores whose registers passed the rehearsal. */
void hv_s2r_cpu_idle(int standby, unsigned long long proven);
struct hv_s2r_report;
/* Prints the epoch and adds its power cycles and freezes to `r`. */
void hv_s2r_cpu_epoch_end(struct hv_s2r_report *r);

/* winsleep=5 (hv_s2r_soc.h): the boot core's own context and wake stack, set up at boot. */
int hv_s2r_cpu_boot_init(void);
/* Points the boot core's reset at its wake stack and the context; right before the commit. */
int hv_s2r_cpu_boot_arm(void);
/* Cleans the boot core's stack from the caller up, and the context, to memory. */
void hv_s2r_cpu_boot_clean(void);
/* Moves every saved timer of @cores and the boot core by @add, saturating. */
void hv_s2r_cpu_shift_saved(unsigned long long cores, unsigned long long add);

enum hv_s2r_cpu_boot {
    HV_S2R_CPU_BOOT_NOT_DOWN, /* down() returned: nothing was committed */
    HV_S2R_CPU_BOOT_WHOLE,    /* slept, and every register came back */
    HV_S2R_CPU_BOOT_DIFF,     /* slept, and one did not */
    HV_S2R_CPU_BOOT_REFUSED,  /* the guest's registers cannot be saved now */
};
enum hv_s2r_cpu_boot hv_s2r_cpu_boot_cycle(unsigned long (*down)(void *arg),
                                           void (*early)(void *arg), void (*up)(void *arg),
                                           void *arg);

#endif
