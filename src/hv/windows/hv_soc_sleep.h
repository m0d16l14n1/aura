/* SPDX-License-Identifier: MIT */
/*
 * Whether the SoC could be put to sleep (suspend to RAM) under a Windows guest right now, and
 * every reason it could not.  The query answers a question and changes nothing.  No power word
 * is written, no coprocessor is asked to stop, no core is parked.  HV_SOC_SLEEP_NO_COMMIT stays
 * set unless winsleep=5 is set up and not stopped, and HV_SOC_SLEEP_PROTOCOL_UNOWNED unless the
 * guest gave its devices up for the epoch (HV_STANDBY_CTL_SOC_ALLOW): only then can the answer
 * be HV_SOC_SLEEP_VALID alone, which is what hv_s2r_soc.h's sleep needs.
 *
 * The rules come from the Linux sleep driver that put a J815 through a deep sleep and back:
 * the display, PMP and GPU coprocessors must be stopped, the SMC/SEP/AOP/NVMe/MTP need a
 * protocol with their owner, every other core must be quiet, and resets must come back into
 * this image.  Under Windows those coprocessors belong to Windows drivers, so a stop is not
 * aura's to make; aura can only see whether their power domains are off.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A read of a coprocessor's own registers (its ASC CPU_CONTROL) while its domain is below
 *     full power can stall the bus and SError at EL2.  The domain can also be gated by a
 *     Windows driver between a power-state read and a register read, because this runs
 *     unlocked while other cores run the guest.  So nothing here reads a coprocessor
 *     register.  Only PMGR power-state words are read, and a domain counts as stopped only
 *     when every one of its gates reads off.  A domain that is on, even clock-gated, blocks.
 *  2. A domain can have a target of off and still be on.  Only the ACTUAL field counts.
 *  3. A node or gate the ADT does not resolve could make a check pass by being skipped.  Every
 *     table entry that cannot be resolved blocks (HV_SOC_SLEEP_GATE_MISSING) and sets its bit
 *     in the coprocessor mask.
 *  4. A firmware without this op answers 0 for an unknown AURASTBY op.  Every answer from this
 *     op has HV_SOC_SLEEP_VALID set, so a guest reads 0 as "not supported", never as "ready".
 *  5. The answer is a snapshot taken without the hypervisor lock: another core can wake, or a
 *     domain power up, as soon as it is taken.  It is advisory.  A commit path must take its
 *     own answer with every other core stopped.
 *  6. Other cores' state is read with atomic loads.  A core parked by PSCI CPU_OFF is not in
 *     the guest and does not block.  A core counts as quiet only while it waits at EL2 for the
 *     guest (hv_guest_idle_wait()).
 *  7. Allocation, ASC set-up, or a print on every call would make a guest that polls this op
 *     slow the system or fill the log.  The table is resolved once at boot; the op does a
 *     fixed, small number of MMIO reads and prints only when its answer changes.
 *  8. A check that writes (the Linux boot path points an unlocked RVBAR here) must not run
 *     from a query.  The reset-vector check used here only reads, once at boot.
 *  9. Hardware facts as literals would hold for one machine.  Nodes are found by name and
 *     their gates and power words come from the ADT's PMGR tables.
 * 10. Until a guest asks, nothing shows which blockers are real during a Modern Standby
 *     epoch.  So aura samples the query itself from its idle path, hv_soc_sleep_sample().
 *     That path is hot and runs on every core, so the sampler:
 *       - only samples during a standby epoch, once set-up has finished;
 *       - lets one core sample at most once a second (a compare-exchange on the next time);
 *       - runs before the core marks itself idle, so it never widens the idle window;
 *       - prints only through the query's log-on-change.
 *     Outside a standby epoch it costs a few loads.
 * 11. A real sleep stops the arch timers, so the guest's next timer deadline must become the
 *     AON wake time, and a sleep is only worth its entry and exit cost if that deadline is far
 *     enough away.  Nothing measured that yet.  So each idle core records its own next guest
 *     deadline as it goes idle in a standby epoch, and every sample puts the nearest one among
 *     the idle cores into a histogram, printed once when the epoch ends.  It is a measurement
 *     only and changes no timer.  Its own risks:
 *       - a disabled timer raises nothing, so it is no deadline;
 *       - a timer that has already fired is due now, masked or not: aura's own timer
 *         reflection sets IMASK on a fired guest timer while its interrupt is delivered, so
 *         IMASK alone means "no deadline" only while the condition has not been met;
 *       - a virtual compare value plus CNTVOFF past the counter's range never fires, and must
 *         not wrap round to look imminent;
 *       - a deadline already passed counts as the nearest bucket, not as far away;
 *       - a core not idle, or not in the guest, adds no deadline; a sample with another core
 *         awake has its own bucket, so it is never counted as headroom;
 *       - only this core's own registers are read, at EL2, in the same counter domain as
 *         hv_guest_timer_counter(); no other core's registers are touched.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_SOC_SLEEP_H
#define HV_SOC_SLEEP_H

/*
 * AURASTBY op 3 (HV_STANDBY_CTL_SOC_SLEEP_QUERY).  Returns:
 *   x0  HV_SOC_SLEEP_VALID | the reasons the SoC cannot sleep now (0 from a firmware without
 *       the op)
 *   x1  the coprocessors that block, one bit per HV_SOC_SLEEP_COPROC_* entry
 *   x2  the other cores that block: in the guest and not waiting at EL2, by CPU index
 */
#define HV_SOC_SLEEP_VALID            (1ULL << 63)
#define HV_SOC_SLEEP_NOT_QUALIFIED    (1ULL << 0)  /* not offered on this SoC, or set-up failed */
#define HV_SOC_SLEEP_RVBAR            (1ULL << 1)  /* a core reset would not return here */
#define HV_SOC_SLEEP_CTXR             (1ULL << 2)  /* the reset core's execute window refuses */
#define HV_SOC_SLEEP_PCIE_WDT         (1ULL << 3)  /* wake would set PCIe up without a watchdog */
#define HV_SOC_SLEEP_NO_STANDBY_EPOCH (1ULL << 4)  /* the guest is not in Modern Standby */
#define HV_SOC_SLEEP_VCPU_AWAKE       (1ULL << 5)  /* another core is running the guest */
#define HV_SOC_SLEEP_COPROC_ON        (1ULL << 6)  /* a coprocessor that must stop has power */
#define HV_SOC_SLEEP_GATE_MISSING     (1ULL << 7)  /* a table entry the ADT does not resolve */
#define HV_SOC_SLEEP_PROTOCOL_UNOWNED (1ULL << 8)  /* SMC/SEP/AOP/NVMe/MTP have no sleep owner */
#define HV_SOC_SLEEP_EL2_USER         (1ULL << 9)  /* aura itself still drives a device */
#define HV_SOC_SLEEP_NO_COMMIT        (1ULL << 10) /* this build cannot commit a sleep */
#define HV_SOC_SLEEP_REASONS          0x7ffULL

/* The table hv_soc_sleep.c resolves from the ADT, by node name, in this order. */
enum hv_soc_sleep_coproc {
    /* Must be stopped: the commit resets the SoC over a running one. */
    HV_SOC_SLEEP_COPROC_DCP,
    HV_SOC_SLEEP_COPROC_DCPEXT0,
    HV_SOC_SLEEP_COPROC_DCPEXT1,
    HV_SOC_SLEEP_COPROC_PMP,
    HV_SOC_SLEEP_COPROC_GPU,
    /* Must be told by its owner; aura only checks that the node is there. */
    HV_SOC_SLEEP_COPROC_ANS,
    HV_SOC_SLEEP_COPROC_MTP,
    HV_SOC_SLEEP_COPROC_AOP,
    HV_SOC_SLEEP_COPROC_SMC,
    HV_SOC_SLEEP_COPROC_SEP,
    HV_SOC_SLEEP_COPROC_COUNT,
};
#define HV_SOC_SLEEP_COPROC_FIRST_PROTOCOL HV_SOC_SLEEP_COPROC_ANS

/* At most this many PMGR gates are checked for one node (PMP lists two). */
#define HV_SOC_SLEEP_MAX_GATES 4

/* A PMGR power-state word: bits 7:4 are the state the domain is in, 3:0 the one asked for. */
#define HV_SOC_SLEEP_PS_ACTUAL_SHIFT 4
#define HV_SOC_SLEEP_PS_ACTUAL_MASK  0xfU

static inline int hv_soc_sleep_ps_off(unsigned int ps_word)
{
    return ((ps_word >> HV_SOC_SLEEP_PS_ACTUAL_SHIFT) & HV_SOC_SLEEP_PS_ACTUAL_MASK) == 0;
}

/* Everything one answer is made from. */
struct hv_soc_sleep_state {
    int qualified;                   /* this SoC offers it and set-up resolved */
    unsigned long long boot_reasons; /* RVBAR, CTXR, PCIE_WDT, as found at boot */
    unsigned long long unresolved;   /* coprocessor entries the ADT did not resolve */
    unsigned long long coproc_on;    /* must-stop entries with a gate not reading off */
    int standby_active;              /* the guest's Modern Standby epoch */
    unsigned long long in_guest;     /* cores running the guest, by CPU index */
    unsigned long long idle_at_el2;  /* cores waiting at EL2 for the guest */
    unsigned int self;               /* the asking core */
    int el2_user;                    /* aura's MTP is not idle, or its shadow framebuffer runs */
    int can_commit;                  /* winsleep=5 is set up and not stopped (hv_s2r_soc.h) */
    int guest_allowed;               /* the guest gave its devices up: HV_STANDBY_CTL_SOC_ALLOW */
};

struct hv_soc_sleep_answer {
    unsigned long long reasons; /* x0 */
    unsigned long long coprocs; /* x1 */
    unsigned long long vcpus;   /* x2 */
};

static inline struct hv_soc_sleep_answer hv_soc_sleep_decide(const struct hv_soc_sleep_state *s)
{
    struct hv_soc_sleep_answer a = {
        .reasons = HV_SOC_SLEEP_VALID | (s->can_commit ? 0 : HV_SOC_SLEEP_NO_COMMIT) |
                   (s->guest_allowed ? 0 : HV_SOC_SLEEP_PROTOCOL_UNOWNED),
    };
    unsigned long long self = s->self < 64 ? 1ULL << s->self : 0;

    if (!s->qualified) {
        a.reasons |= HV_SOC_SLEEP_NOT_QUALIFIED;
        return a;
    }
    a.reasons |= s->boot_reasons & (HV_SOC_SLEEP_RVBAR | HV_SOC_SLEEP_CTXR | HV_SOC_SLEEP_PCIE_WDT);
    if (!s->standby_active)
        a.reasons |= HV_SOC_SLEEP_NO_STANDBY_EPOCH;

    a.vcpus = s->in_guest & ~s->idle_at_el2 & ~self;
    if (a.vcpus)
        a.reasons |= HV_SOC_SLEEP_VCPU_AWAKE;

    a.coprocs = s->unresolved | s->coproc_on;
    if (s->unresolved)
        a.reasons |= HV_SOC_SLEEP_GATE_MISSING;
    if (s->coproc_on)
        a.reasons |= HV_SOC_SLEEP_COPROC_ON;
    if (s->el2_user)
        a.reasons |= HV_SOC_SLEEP_EL2_USER;
    return a;
}

/* Whether the idle-path sampler takes a sample now (failure mode 10). */
static inline int hv_soc_sleep_sample_due(int ready, int standby_active, unsigned long long now,
                                          unsigned long long next)
{
    return ready && standby_active && now >= next;
}

/* Failure mode 11.  CNTx_CTL bits (Arm ARM): ENABLE 0, IMASK 1, ISTATUS 2. */
#define HV_SOC_SLEEP_TIMER_ENABLE  1ULL
#define HV_SOC_SLEEP_TIMER_IMASK   2ULL
#define HV_SOC_SLEEP_TIMER_ISTATUS 4ULL
#define HV_SOC_SLEEP_NO_DEADLINE   (~0ULL)

/* When one guest timer fires, in the host counter: its compare value plus the offset between
 * the host counter and the guest's view of it.  0 if it has fired already, NO_DEADLINE if it
 * can raise nothing. */
static inline unsigned long long hv_soc_sleep_timer_deadline(unsigned long long ctl,
                                                             unsigned long long cval,
                                                             unsigned long long offset)
{
    if (!(ctl & HV_SOC_SLEEP_TIMER_ENABLE))
        return HV_SOC_SLEEP_NO_DEADLINE;
    if (ctl & HV_SOC_SLEEP_TIMER_ISTATUS)
        return 0;
    if (ctl & HV_SOC_SLEEP_TIMER_IMASK)
        return HV_SOC_SLEEP_NO_DEADLINE;
    if (cval >= HV_SOC_SLEEP_NO_DEADLINE - offset)
        return HV_SOC_SLEEP_NO_DEADLINE;
    return cval + offset;
}

/* The nearest recorded deadline of the cores in mask. */
static inline unsigned long long hv_soc_sleep_min_deadline(const unsigned long long *per_cpu,
                                                           unsigned int ncpus,
                                                           unsigned long long mask)
{
    unsigned long long min = HV_SOC_SLEEP_NO_DEADLINE;

    for (unsigned int i = 0; i < ncpus && i < 64; i++)
        if ((mask >> i) & 1 && per_cpu[i] < min)
            min = per_cpu[i];
    return min;
}

/* Headroom buckets: under 1 ms, 10 ms, 100 ms, 1 s, 10 s; 10 s or more; no guest timer armed;
 * another core awake. */
enum hv_soc_sleep_headroom {
    HV_SOC_SLEEP_HEADROOM_1MS,
    HV_SOC_SLEEP_HEADROOM_10MS,
    HV_SOC_SLEEP_HEADROOM_100MS,
    HV_SOC_SLEEP_HEADROOM_1S,
    HV_SOC_SLEEP_HEADROOM_10S,
    HV_SOC_SLEEP_HEADROOM_LONGER,
    HV_SOC_SLEEP_HEADROOM_NONE,
    HV_SOC_SLEEP_HEADROOM_AWAKE,
    HV_SOC_SLEEP_HEADROOM_COUNT,
};

static inline unsigned int hv_soc_sleep_headroom_bucket(unsigned long long deadline,
                                                        unsigned long long now,
                                                        unsigned long long freq)
{
    unsigned long long limit = freq / 1000;

    if (deadline == HV_SOC_SLEEP_NO_DEADLINE || !limit)
        return HV_SOC_SLEEP_HEADROOM_NONE;
    if (deadline <= now)
        return HV_SOC_SLEEP_HEADROOM_1MS;
    for (unsigned int b = HV_SOC_SLEEP_HEADROOM_1MS; b < HV_SOC_SLEEP_HEADROOM_LONGER; b++) {
        if (deadline - now < limit)
            return b;
        limit *= 10;
    }
    return HV_SOC_SLEEP_HEADROOM_LONGER;
}

/* hv_soc_sleep.c, at EL2 */
void hv_soc_sleep_init(void);
int hv_soc_sleep_supported(void);
struct hv_soc_sleep_answer hv_soc_sleep_query(void);
void hv_soc_sleep_sample(void);
/* The nearest guest timer deadline recorded by the cores in mask, in the host counter. */
unsigned long long hv_soc_sleep_nearest_deadline(unsigned long long mask);
void hv_soc_sleep_epoch_end(void);

#endif
