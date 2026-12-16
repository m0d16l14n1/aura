/* SPDX-License-Identifier: MIT */
/*
 * One guest core through a real power loss and back, during Modern Standby (winsleep=3).
 *
 * A sleep of the SoC takes every core's registers, caches and EL2 set-up with it.  This does the
 * same to one idle core at a time while the rest of the machine stays up, so that the way back
 * (reset vector, EL2's translation, the hypervisor's registers, the guest's) is proven before a
 * sleep depends on it, and a mistake costs one core's log line and not a dead machine.
 *
 * The boot core runs it from its own idle hook: it asks an idle core, waits for it to go down,
 * starts it again and reads the result.  The core that goes down only answers.
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The last core of a cluster takes the cluster's registers and cache along, and the start
 *     registers may not answer.  smp_cycle_arm() refuses without another started core there, and
 *     only one core is down at a time.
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
void hv_s2r_cpu_init(void);
/* From hv_s2r_idle().  `proven` has the cores whose registers passed the rehearsal. */
void hv_s2r_cpu_idle(int standby, unsigned long long proven);
void hv_s2r_cpu_epoch_end(void);

#endif
