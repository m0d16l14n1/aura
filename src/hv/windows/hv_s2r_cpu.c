/* SPDX-License-Identifier: MIT */
/* One guest core through a real power loss and back: see hv_s2r_cpu.h. */

#include "hv_s2r_cpu.h"
#include "cpu_regs.h"
#include "hv.h"
#include "hv_vcpu_snapshot.h"
#include "hv_vgic.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "windows_compat.h"

#define S2R_CPU_WAKE_STACK SZ_16K

#define S2R_CPU_ANSWER_US 10000
#define S2R_CPU_DOWN_US   10000
#define S2R_CPU_OFF_US    50000
#define S2R_CPU_SETTLE_US 1000
#define S2R_CPU_BACK_US   100000

#define S2R_TIMER_MASKED BIT(1)

#define ED_EDPRCR 0x310
#define ED_EDLAR  0xfb0
#define ED_KEY    0xc5acce55

struct s2r_el2 {
#define X(name, bits) u64 v_##name;
    HV_S2R_EL2_REGS(X)
#undef X
    u64 ich_hcr;
    u64 lr[8];
};

struct s2r_cpu {
    /* Read with the MMU off (failure mode 5). */
    u64 mair, tcr, ttbr0, ttbr1, sctlr;
    u64 sp; /* hv_s2r_ctx_call() */

    u32 state; /* enum hv_s2r_cpu_state */
    u32 cancel;
    u32 refusal;
    int diff;             /* what did not come back: a snapshot index, or */
    const char *el2_diff; /* the name of an EL2 register */
    u64 was, is;

    u8 *wake_stack;
    struct s2r_el2 el2, el2_after;
    struct hv_vcpu_snapshot guest, guest_after;
} ALIGNED(128);

/* hv_asm.S: call fn(arg) with everything needed to come back to this point kept on the stack and
 * its address in *sp.  Returns what fn returns, or 1 when hv_s2r_ctx_resume(sp) brings it back. */
u64 hv_s2r_ctx_call(u64 *sp, u64 (*fn)(void *arg), void *arg);
void hv_s2r_ctx_resume(u64 *sp) __attribute__((noreturn));

extern u64 hv_cpus_in_guest;
extern u64 hv_cpus_idle_el2;

static struct s2r_cpu *s2r_cpus[MAX_CPUS];
static bool s2r_cpu_on;

/* The boot core's; the epoch's end, on any core, reads and clears the counts for its one line. */
static int s2r_cpu_last = -1;
static u64 s2r_cpu_due;
static u64 s2r_cpu_ok_mask, s2r_cpu_seen;
static u32 s2r_cpu_ok, s2r_cpu_unanswered, s2r_cpu_refused, s2r_cpu_last_refusal;

void hv_s2r_cpu_init(void)
{
    int n = 0;

    if (chip_id != T8142)
        return;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx || !smp_is_alive(i))
            continue;

        struct s2r_cpu *c = memalign(__alignof__(*c), sizeof(*c));
        u8 *stack = memalign(SZ_16K, S2R_CPU_WAKE_STACK);

        if (!c || !stack) {
            printf("HV: s2r: no memory to power-cycle CPU %d\n", i);
            free(c);
            free(stack);
            break;
        }
        memset(c, 0, sizeof(*c));
        memset(stack, 0, S2R_CPU_WAKE_STACK);
        dc_civac_range(stack, S2R_CPU_WAKE_STACK);
        sysop("dsb sy");
        mmu_map_uncached((u64)stack, S2R_CPU_WAKE_STACK);
        c->wake_stack = stack;
        __atomic_store_n(&s2r_cpus[i], c, __ATOMIC_RELEASE);
        n++;
    }
    if (!n)
        return;
    __atomic_store_n(&s2r_cpu_on, true, __ATOMIC_RELEASE);
    printf("HV: s2r: %d cores power-cycle one at a time during standby (winsleep=3)\n", n);
}

/* ---- the core that goes down ---- */

static void s2r_el2_save(struct s2r_el2 *r)
{
/* mrs() and msr() from the inside: here `name` is already the list that sys_reg() makes. */
#define X(name, bits) r->v_##name = _mrs(sr_tkn(name));
    HV_S2R_EL2_REGS(X)
#undef X
    r->ich_hcr = mrs(ICH_HCR_EL2);
    for (u32 i = 0; i < hv_vgic3_num_lrs() && i < ARRAY_SIZE(r->lr); i++)
        r->lr[i] = hv_vgic3_read_lr(i);
}

static void s2r_el2_restore(const struct s2r_el2 *r)
{
#define X(name, bits) _msr(sr_tkn(name), r->v_##name);
    HV_S2R_EL2_REGS(X)
#undef X
    for (u32 i = 0; i < hv_vgic3_num_lrs() && i < ARRAY_SIZE(r->lr); i++)
        hv_vgic3_write_lr(i, r->lr[i]);
    msr(ICH_HCR_EL2, r->ich_hcr);
    sysop("isb");
}

/* Failure mode 7, the hypervisor's half. */
static const char *s2r_el2_diff(struct s2r_cpu *c)
{
    const struct s2r_el2 *a = &c->el2, *b = &c->el2_after;

#define X(name, bits)                                                                              \
    if ((a->v_##name ^ b->v_##name) & (bits)) {                                                    \
        c->was = a->v_##name;                                                                      \
        c->is = b->v_##name;                                                                       \
        return #name;                                                                              \
    }
    HV_S2R_EL2_REGS(X)
#undef X
    for (u32 i = 0; i < ARRAY_SIZE(a->lr); i++) {
        if (a->lr[i] != b->lr[i]) {
            c->was = a->lr[i];
            c->is = b->lr[i];
            return "an ICH_LR";
        }
    }
    if (a->ich_hcr != b->ich_hcr) {
        c->was = a->ich_hcr;
        c->is = b->ich_hcr;
        return "ICH_HCR_EL2";
    }
    return NULL;
}

static void s2r_cpu_set(struct s2r_cpu *c, u32 state)
{
    __atomic_store_n(&c->state, state, __ATOMIC_RELEASE);
}

/*
 * The last steps, on the core's own stack below the kept context.  In the order of the Linux
 * driver's core power-down on this SoC: the stop request, the core's own interrupt sources
 * quiet (a pending one ends the WFI, masked or not), the power-down enables, debug's hold on the
 * core released.  Returns only if it is told to give up.
 */
static u64 s2r_cpu_down(void *arg)
{
    struct s2r_cpu *c = arg;
    int cpu = smp_id();
    u64 sp = (u64)__builtin_frame_address(0) & ~(u64)15;
    u64 debug = hv_s2r_cpu_debug_base(mrs(MPIDR_EL1));

    /* Failure modes 5 and 6.  `state` comes after, so that DOWN means all of this is done. */
    dc_civac_range((void *)sp, hv_secondary_stack_top(cpu) - sp);
    dc_civac_range(c, sizeof(*c));
    sysop("dsb sy");

    smp_cycle_stop_self(cpu);

    msr(CNTP_CTL_EL0, S2R_TIMER_MASKED);
    msr(CNTV_CTL_EL0, S2R_TIMER_MASKED);
    reg_set(SYS_IMP_APL_C1_6_EL1, C1_6_POWER_DOWN);
    msr(SYS_CNTP_CTL_EL02, S2R_TIMER_MASKED);
    msr(SYS_CNTV_CTL_EL02, S2R_TIMER_MASKED);
    msr(SYS_IMP_APL_PMCR0, 0);
    sysop("isb");
    write32(debug + ED_EDLAR, ED_KEY);
    write32(debug + ED_EDPRCR, 0);
    reg_set(SYS_IMP_APL_DEEP_SLEEP_EL1, DEEP_SLEEP_ENABLE);
    s2r_cpu_set(c, HV_S2R_CPU_DOWN);

    while (!__atomic_load_n(&c->cancel, __ATOMIC_ACQUIRE)) {
        cpu_wfi_stateless(); /* a WFI that does return can have lost the registers */
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }
    return 0;
}

/*
 * From the reset vector through smp_cycle_wake(): EL2 with exceptions set up, the MMU off, on the
 * wake stack.  EL2's translation as it was, then back onto the core's own stack.
 */
static void s2r_cpu_wake(void *arg)
{
    struct s2r_cpu *c = arg;

    msr(DAIF, 0xf << 6);
    msr(MAIR_EL1, c->mair);
    msr(TCR_EL1, c->tcr);
    msr(TTBR0_EL1, c->ttbr0);
    msr(TTBR1_EL1, c->ttbr1);
    if (supports_pan())
        msr(PAN, 0);
    sysop("isb");
    sysop("dsb sy");
    sysop("tlbi alle2");
    sysop("dsb nsh");
    sysop("isb");
    msr(SCTLR_EL1, c->sctlr);
    sysop("isb");
    hv_s2r_ctx_resume(&c->sp);
}

static void s2r_cpu_cycle(struct s2r_cpu *c)
{
    u32 want = HV_S2R_CPU_REQUEST;

    /* Failure mode 2. */
    if (!__atomic_compare_exchange_n(&c->state, &want, HV_S2R_CPU_SAVING, false, __ATOMIC_ACQ_REL,
                                     __ATOMIC_RELAXED))
        return;

    c->refusal = hv_vcpu_snapshot_save(&c->guest);
    if (c->refusal != HV_VCPU_OK) {
        s2r_cpu_set(c, HV_S2R_CPU_REFUSED);
        return;
    }
    s2r_el2_save(&c->el2);
    c->mair = mrs(MAIR_EL1); /* EL2's own, as HCR_EL2.E2H is set */
    c->tcr = mrs(TCR_EL1);
    c->ttbr0 = mrs(TTBR0_EL1);
    c->ttbr1 = mrs(TTBR1_EL1);
    c->sctlr = mrs(SCTLR_EL1);

    bool was_off = hv_s2r_ctx_call(&c->sp, s2r_cpu_down, c);

    if (was_off) {
        s2r_cpu_set(c, HV_S2R_CPU_MMU_ON);
        hv_vcpu_snapshot_restore_host(&c->guest);
    }
    s2r_el2_restore(&c->el2);
    hv_vcpu_snapshot_restore_guest(&c->guest);

    /* Failure mode 7. */
    s2r_el2_save(&c->el2_after);
    c->el2_diff = s2r_el2_diff(c);
    c->diff = HV_VCPU_DIFF_SHAPE;
    if (hv_vcpu_snapshot_save(&c->guest_after) == HV_VCPU_OK)
        c->diff = hv_vcpu_snapshot_diff(&c->guest, &c->guest_after);
    s2r_cpu_set(c, was_off ? HV_S2R_CPU_AWAKE : HV_S2R_CPU_ABORTED);
    smp_send_ipi(smp_id()); /* failure mode 8 */
}

/* ---- the boot core ---- */

static bool s2r_cpu_wait(struct s2r_cpu *c, bool (*done)(u32 state), u32 us)
{
    u64 timeout = timeout_calculate(us);

    while (!done(__atomic_load_n(&c->state, __ATOMIC_ACQUIRE)))
        if (timeout_expired(timeout))
            return done(__atomic_load_n(&c->state, __ATOMIC_ACQUIRE));
    return true;
}

static bool s2r_cpu_answered(u32 state)
{
    return state != HV_S2R_CPU_REQUEST;
}

static bool s2r_cpu_down_or_settled(u32 state)
{
    return state == HV_S2R_CPU_DOWN || hv_s2r_cpu_settled(state);
}

static bool s2r_cpu_settled(u32 state)
{
    return hv_s2r_cpu_settled(state);
}

static void s2r_cpu_stop_all(void)
{
    __atomic_store_n(&s2r_cpu_on, false, __ATOMIC_RELEASE);
}

static void s2r_cpu_report(int cpu, struct s2r_cpu *c, bool off, u64 off_us, u64 back_us)
{
    if (!off) {
        /* Failure mode 3: it is back, but this proves nothing. */
        s2r_cpu_stop_all();
        printf("HV: s2r: CPU %d did not power off (status 0x%lx), it came back as %u; stopped\n",
               cpu, smp_cycle_status(cpu), c->state);
        return;
    }
    if (c->el2_diff || c->diff >= 0) {
        s2r_cpu_stop_all();
        if (c->el2_diff)
            printf("HV: s2r: power cycle FAILED on CPU %d: %s was 0x%lx, came back 0x%lx; "
                   "stopped\n",
                   cpu, c->el2_diff, c->was, c->is);
        else if (c->diff < HV_VCPU_REG_COUNT)
            printf("HV: s2r: power cycle FAILED on CPU %d: %s was 0x%lx, came back 0x%lx; "
                   "stopped\n",
                   cpu, hv_vcpu_reg_name(c->diff), (u64)c->guest.reg[c->diff],
                   (u64)c->guest_after.reg[c->diff]);
        else
            printf("HV: s2r: power cycle FAILED on CPU %d: %s did not come back; stopped\n", cpu,
                   hv_vcpu_reg_name(c->diff));
        return;
    }
    s2r_cpu_ok++;
    s2r_cpu_ok_mask |= BIT(cpu);
    if (!(s2r_cpu_seen & BIT(cpu))) {
        s2r_cpu_seen |= BIT(cpu);
        printf("HV: s2r: CPU %d lost power and came back whole (off in %lu us, back in %lu us)\n",
               cpu, off_us, back_us);
    }
}

static void s2r_cpu_power_cycle(int cpu)
{
    struct s2r_cpu *c = s2r_cpus[cpu];
    u64 mhz = mrs(CNTFRQ_EL0) / 1000000;

    /* Failure mode 1. */
    if (!hv_s2r_cpu_debug_base(smp_get_mpidr(cpu)) ||
        !smp_cycle_arm(cpu, c->wake_stack + S2R_CPU_WAKE_STACK, s2r_cpu_wake, c))
        return;

    c->cancel = 0;
    s2r_cpu_set(c, HV_S2R_CPU_REQUEST);
    hv_kick_cpu(cpu);
    if (!s2r_cpu_wait(c, s2r_cpu_answered, S2R_CPU_ANSWER_US)) {
        u32 asked = HV_S2R_CPU_REQUEST;

        /* Failure mode 2; if the swap fails the core has just answered. */
        if (__atomic_compare_exchange_n(&c->state, &asked, HV_S2R_CPU_IDLE, false, __ATOMIC_ACQ_REL,
                                        __ATOMIC_ACQUIRE)) {
            smp_cycle_disarm(cpu);
            s2r_cpu_unanswered++;
            return;
        }
    }

    s2r_cpu_wait(c, s2r_cpu_down_or_settled, S2R_CPU_DOWN_US);
    if (c->state == HV_S2R_CPU_REFUSED) {
        s2r_cpu_refused++;
        s2r_cpu_last_refusal = c->refusal;
        smp_cycle_disarm(cpu);
        s2r_cpu_set(c, HV_S2R_CPU_IDLE);
        return;
    }

    u64 start = mrs(CNTPCT_EL0), timeout = timeout_calculate(S2R_CPU_OFF_US);
    bool off;

    while (!(off = smp_cycle_is_off(cpu)) && !timeout_expired(timeout))
        ;

    u64 down = mrs(CNTPCT_EL0);

    if (off)
        udelay(S2R_CPU_SETTLE_US);
    else
        __atomic_store_n(&c->cancel, 1, __ATOMIC_RELEASE); /* failure mode 3 */

    u64 restart = mrs(CNTPCT_EL0);

    smp_cycle_restart(cpu);
    if (!off)
        hv_kick_cpu(cpu);
    if (!s2r_cpu_wait(c, s2r_cpu_settled, S2R_CPU_BACK_US)) {
        /* Failure mode 4.  It stays armed: if it is only late, it still comes back whole. */
        s2r_cpu_stop_all();
        printf("HV: s2r: power cycle FAILED: CPU %d did not come back (state %u, off %d, status "
               "0x%lx); the guest has lost it\n",
               cpu, c->state, off, smp_cycle_status(cpu));
        return;
    }

    u64 back = mrs(CNTPCT_EL0);

    smp_cycle_disarm(cpu);
    s2r_cpu_report(cpu, c, off && c->state == HV_S2R_CPU_AWAKE, (down - start) / mhz,
                   (back - restart) / mhz);
    s2r_cpu_set(c, HV_S2R_CPU_IDLE);
}

void hv_s2r_cpu_idle(int standby, unsigned long long proven)
{
    if (!__atomic_load_n(&s2r_cpu_on, __ATOMIC_ACQUIRE))
        return;

    int me = smp_id();

    if (me != boot_cpu_idx) {
        struct s2r_cpu *c = s2r_cpus[me];

        if (c && __atomic_load_n(&c->state, __ATOMIC_ACQUIRE) == HV_S2R_CPU_REQUEST)
            s2r_cpu_cycle(c);
        return;
    }

    u64 now = mrs(CNTPCT_EL0);

    if (!standby || now < s2r_cpu_due)
        return;
    s2r_cpu_due = now + mrs(CNTFRQ_EL0);

    u64 idle = proven & __atomic_load_n(&hv_cpus_idle_el2, __ATOMIC_ACQUIRE) &
               __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE);

    for (int i = 0; i < MAX_CPUS; i++)
        if (!s2r_cpus[i])
            idle &= ~BIT(i);

    int cpu = hv_s2r_cpu_next(idle, s2r_cpu_last);

    if (cpu < 0)
        return;
    s2r_cpu_last = cpu;
    s2r_cpu_power_cycle(cpu);
}

void hv_s2r_cpu_epoch_end(void)
{
    if (!s2r_cpu_seen && !s2r_cpu_unanswered && !s2r_cpu_refused)
        return;
    printf("HV: s2r: epoch power cycles ok %u on cpus 0x%lx, no answer %u, refused %u (last "
           "reason %u)%s\n",
           s2r_cpu_ok, s2r_cpu_ok_mask, s2r_cpu_unanswered, s2r_cpu_refused, s2r_cpu_last_refusal,
           __atomic_load_n(&s2r_cpu_on, __ATOMIC_RELAXED) ? "" : ", stopped by a failure");
    s2r_cpu_ok = s2r_cpu_unanswered = s2r_cpu_refused = 0;
    s2r_cpu_ok_mask = 0;
}
