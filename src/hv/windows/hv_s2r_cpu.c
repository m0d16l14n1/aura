/* SPDX-License-Identifier: MIT */
/* Guest cores through a real power loss and back: see hv_s2r_cpu.h. */

#include "hv_s2r_cpu.h"
#include "cpu_regs.h"
#include "hv.h"
#include "hv_exit_record.h"
#include "hv_s2r.h"
#include "hv_s2r_soc.h"
#include "hv_s2r_test.h"
#include "hv_soc_sleep.h"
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

#define S2R_FREEZE_HOLD_US 5000

#define S2R_TIMER_MASKED BIT(1)

#define ED_EDPRCR 0x310
#define ED_EDLAR  0xfb0
#define ED_KEY    0xc5acce55

#define DBG_OSLAR_EL1  sys_reg(2, 0, 1, 0, 4)
#define DBG_OSLSR_EL1  sys_reg(2, 0, 1, 1, 4)
#define DBG_OSLSR_OSLK BIT(1)
#define DBG_OSDLR_EL1  sys_reg(2, 0, 1, 3, 4)
#define DBG_OSDLR_DLK  BIT(0)

#define UPMCR0_IMODE (7ULL << 16)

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
    u64 upmcr0; /* put back if the core gives up; its debug hold too */
    u32 edprcr;
    u32 release; /* take debug's hold off the core first (HV_S2R_TEST_RELEASE) */
    u32 debug;   /* what that found: HV_S2R_DEBUG_* */

    u32 state; /* enum hv_s2r_cpu_state */
    u32 cancel;
    u32 hold; /* stay at EL2 once back, until the boot core clears it (failure mode 13) */
    u32 refusal;
    u32 resets;           /* how often it came through the reset vector since the request */
    int diff;             /* what did not come back: a snapshot index, or */
    const char *el2_diff; /* the name of an EL2 register */
    u64 was, is;

    u8 *wake_stack;
    /* The boot core's only: run first on its wake, with the MMU off (hv_s2r_soc.h, 10). */
    void (*early)(void *arg);
    void *early_arg;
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
static struct s2r_cpu *s2r_boot; /* winsleep=5: the boot core's, apart from the others' */
static bool s2r_cpu_on;
static bool s2r_cpu_armed; /* s2r_cpu_on was set once: a later false is a stop */

/* The boot core's; the epoch's end, on any core, reads and clears the counts for its one line. */
static int s2r_cpu_last = -1;
static u64 s2r_cpu_due;
static u64 s2r_cpu_ok_mask, s2r_cpu_seen;
static u64 s2r_cpu_pmgr_ok; /* whose power-manager word followed it off (failure mode 11) */
static u32 s2r_cpu_ok, s2r_cpu_unanswered, s2r_cpu_refused, s2r_cpu_last_refusal;

/* The freeze.  `others` is every started core but the boot core, 0 if there is no freeze. */
static u64 s2r_freeze_others;
static u8 s2r_freeze_cluster[MAX_CPUS];
static bool s2r_freeze_part_ok, s2r_freeze_whole_ok, s2r_freeze_no_whole;
static u32 s2r_freeze_parts, s2r_freeze_wholes, s2r_freeze_undone;
static u32 s2r_freeze_not[HV_S2R_FREEZE_VERDICTS];

/* Not per epoch: for the marks of the attempts and the tick's record (hv_s2r_test.h). */
static u32 s2r_attempts, s2r_stayed_up, s2r_all_parts, s2r_all_wholes;
static u32 s2r_all_not[HV_S2R_FREEZE_VERDICTS];
static bool s2r_woke; /* a core came back by itself (failure mode 15) */
static u32 s2r_debug_seen; /* HV_S2R_DEBUG_*, of the last core that came back */

/* The attempt under way, or the last one. */
#define S2R_TRY_NONE 0xf
#define S2R_TRY_MANY 0xe
static struct {
    int core;
    u32 polls; /* looks at whether it is off */
    bool off;
} s2r_try = {.core = S2R_TRY_NONE};

/* The context and an uncached wake stack: read with the MMU off (failure mode 5). */
static struct s2r_cpu *s2r_cpu_alloc(void)
{
    struct s2r_cpu *c = memalign(__alignof__(*c), sizeof(*c));
    u8 *stack = memalign(SZ_16K, S2R_CPU_WAKE_STACK);

    if (!c || !stack) {
        free(c);
        free(stack);
        return NULL;
    }
    memset(c, 0, sizeof(*c));
    memset(stack, 0, S2R_CPU_WAKE_STACK);
    mmu_map_uncached((u64)stack, S2R_CPU_WAKE_STACK);
    mmu_flush_own_tlb();
    dc_civac_range(stack, S2R_CPU_WAKE_STACK);
    sysop("dsb sy");
    c->wake_stack = stack;
    return c;
}

void hv_s2r_cpu_init(int freeze)
{
    int n = 0;
    u64 others = 0;
    bool all = true;

    if (chip_id != T8142)
        return;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx || !smp_is_alive(i))
            continue;

        struct s2r_cpu *c = s2r_cpu_alloc();

        if (!c) {
            printf("HV: s2r: no memory to power-cycle CPU %d\n", i);
            all = false;
            break;
        }
        __atomic_store_n(&s2r_cpus[i], c, __ATOMIC_RELEASE);
        others |= BIT(i);
        n++;
    }
    if (!n)
        return;
    if (freeze && all) {
        for (int i = 0; i < MAX_CPUS; i++)
            if (i == boot_cpu_idx || (others & BIT(i)))
                s2r_freeze_cluster[i] = (smp_get_mpidr(i) >> 16) & 0xff;
        s2r_freeze_others = others;
    }
    s2r_cpu_armed = true;
    __atomic_store_n(&s2r_cpu_on, true, __ATOMIC_RELEASE);
    printf("HV: s2r: %d cores power-cycle one at a time during standby%s\n", n,
           s2r_freeze_others ? ", then together" : "");
}

void hv_s2r_cpu_limit(int cycle, int freeze)
{
    if (!freeze)
        s2r_freeze_others = 0;
    if (!cycle)
        __atomic_store_n(&s2r_cpu_on, false, __ATOMIC_RELEASE);
}

unsigned long long hv_s2r_cpu_cores(void)
{
    u64 cores = 0;

    for (int i = 0; i < MAX_CPUS; i++)
        if (s2r_cpus[i])
            cores |= BIT(i);
    return cores;
}

int hv_s2r_cpu_passed(unsigned int step)
{
    u64 cores = hv_s2r_cpu_cores();

    if (step == HV_S2R_TEST_CYCLE || step == HV_S2R_TEST_RELEASE)
        return s2r_cpu_ok_mask == cores && s2r_cpu_ok >= 2 * (u32)__builtin_popcountll(cores);
    if (step == HV_S2R_TEST_PART)
        return s2r_freeze_parts >= 5;
    return step == HV_S2R_TEST_WHOLE && s2r_freeze_wholes >= 5;
}

int hv_s2r_cpu_stopped(void)
{
    return s2r_cpu_armed && !__atomic_load_n(&s2r_cpu_on, __ATOMIC_ACQUIRE);
}

void hv_s2r_cpu_test_record(unsigned long *esr, unsigned long *addr)
{
    *esr = (u64)min(s2r_stayed_up, 15U) << 28 | ((u64)s2r_cpu_last & 0xf) << 24 |
           (u64)(s2r_attempts & 0xfff) << 12 | (u64)s2r_woke << 10 | (s2r_cpu_seen & 0x3ff);
    *addr = (u64)(s2r_debug_seen & 0xf) << 12 | (u64)min(s2r_all_parts, 255U) << 16 |
            (u64)min(s2r_all_wholes, 255U) << 24 | (u64)hv_s2r_freeze_not_byte(s2r_all_not) << 32;
}

/* From hv.c, for the record of an SError on this CPU. */
void hv_s2r_cpu_fault(struct hv_exit_s2r_serror *s)
{
    int core = s2r_try.core == S2R_TRY_MANY ? smp_id() : s2r_try.core;
    struct s2r_cpu *c = core < MAX_CPUS ? s2r_cpus[core] : NULL;

    s->core = (u32)s2r_try.core;
    s->attempts = s2r_attempts;
    s->polls = s2r_try.polls;
    s->off = s2r_try.off;
    if (c) {
        s->state = __atomic_load_n(&c->state, __ATOMIC_RELAXED);
        s->resets = __atomic_load_n(&c->resets, __ATOMIC_RELAXED);
        s->release = c->release;
        s->debug = __atomic_load_n(&c->debug, __ATOMIC_RELAXED);
    }
}

static void s2r_attempt_begin(int core)
{
    s2r_attempts++;
    s2r_try.polls = 0;
    s2r_try.off = false;
    s2r_try.core = core;
}

/*
 * A core that is not off in time and runs on.  In standby nothing should keep one up, so that is a
 * failure there.  On the desktop of the test an interrupt may: counted, and tried again.
 */
static bool s2r_may_stay_up(void)
{
    if (!hv_s2r_test_now())
        return false;
    if (!s2r_stayed_up++)
        printf("HV: s2r: test: a core stayed up; tried again\n");
    return true;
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

static void s2r_cpu_stop_all(void)
{
    __atomic_store_n(&s2r_cpu_on, false, __ATOMIC_RELEASE);
}

static void s2r_cpu_set(struct s2r_cpu *c, u32 state)
{
    __atomic_store_n(&c->state, state, __ATOMIC_RELEASE);
}

/*
 * The Linux driver also takes debug's hold off a core before its last WFI.  Under Windows the first
 * of these accesses ended in an L2 error, which another core of the cluster took as an SError; the
 * core went off all the same.  So only HV_S2R_TEST_RELEASE does it, with the core's debug locks
 * open, as they are under Linux.  The guest's come back with its other registers.
 */
static void s2r_debug_release(struct s2r_cpu *c, u64 debug)
{
    u32 found = (mrs(DBG_OSLSR_EL1) & DBG_OSLSR_OSLK ? HV_S2R_DEBUG_OSLK : 0) |
                (mrs(DBG_OSDLR_EL1) & DBG_OSDLR_DLK ? HV_S2R_DEBUG_DLK : 0);

    __atomic_store_n(&c->debug, found, __ATOMIC_RELEASE);
    msr(DBG_OSLAR_EL1, 0);
    msr(DBG_OSDLR_EL1, 0);
    sysop("isb");
    sysop("dsb sy");
    write32(debug + ED_EDLAR, ED_KEY);
    c->edprcr = read32(debug + ED_EDPRCR);
    write32(debug + ED_EDPRCR, 0);
    sysop("dsb sy");
    found |= HV_S2R_DEBUG_DONE | (c->edprcr & 1 ? HV_S2R_DEBUG_HELD : 0);
    __atomic_store_n(&c->debug, found, __ATOMIC_RELEASE);
}

/*
 * The last steps, on the core's own stack below the kept context.  In the order of the Linux
 * driver's core power-down on this SoC: the stop request, the core's own interrupt sources
 * quiet (a pending one ends the WFI, masked or not), the power-down enables.  Returns only if it
 * is told to give up.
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
    c->upmcr0 = mrs(SYS_IMP_APL_UPMCR0);
    msr(SYS_IMP_APL_UPMCR0, c->upmcr0 & ~UPMCR0_IMODE);
    sysop("isb");
    if (c->release)
        s2r_debug_release(c, debug);
    reg_set(SYS_IMP_APL_DEEP_SLEEP_EL1, DEEP_SLEEP_ENABLE);
    s2r_cpu_set(c, HV_S2R_CPU_DOWN);
    /* Writing c->state dirties the cache line holding mair..sp; clean it again before power-off. */
    dc_civac_range(c, sizeof(*c));
    sysop("dsb sy");

    while (!__atomic_load_n(&c->cancel, __ATOMIC_ACQUIRE)) {
        cpu_wfi_stateless(); /* a WFI that does return can have lost the registers */
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }
    /* It stays up: the two that are not among the EL2 registers put back below. */
    reg_set(SYS_IMP_APL_UPMCR0, c->upmcr0 & UPMCR0_IMODE);
    if (c->release)
        write32(debug + ED_EDPRCR, c->edprcr);
    return 0;
}

/*
 * Failure mode 15.  What is at c->sp went with the first return, so there is nothing to go back to:
 * the core stays here, on its wake stack.
 */
static void __attribute__((noreturn)) s2r_cpu_twice(struct s2r_cpu *c)
{
    int cpu = smp_id();

    s2r_cpu_stop_all();
    hv_windows_s2r_fail(cpu, hv_s2r_test_fail_word(HV_S2R_FAIL_TWICE, c->state & 0xff), BIT(cpu), 0,
                        true);
    while (1)
        sysop("wfe");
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
    if (__atomic_fetch_add(&c->resets, 1, __ATOMIC_ACQ_REL))
        s2r_cpu_twice(c);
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

    bool was_off = false;

    /* Keep this core marked idle in EL2 while saving, powered off, and held, so hv_soc_sleep_query()
     * does not count frozen secondary cores as HV_SOC_SLEEP_VCPU_AWAKE. */
    __atomic_or_fetch(&hv_cpus_idle_el2, BIT(smp_id()), __ATOMIC_RELEASE);
    was_off = hv_s2r_ctx_call(&c->sp, s2r_cpu_down, c);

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
    while (__atomic_load_n(&c->hold, __ATOMIC_ACQUIRE)) /* failure mode 13 */
        sysop("yield");
    __atomic_and_fetch(&hv_cpus_idle_el2, ~BIT(smp_id()), __ATOMIC_RELEASE);
    smp_send_ipi(smp_id()); /* failure mode 8 */
}

/* ---- the boot core's own power loss, in a sleep of the SoC (winsleep=5) ---- */

extern u8 _stack_bot[];

int hv_s2r_cpu_boot_init(void)
{
    if (chip_id != T8142 || s2r_boot)
        return s2r_boot ? 0 : -1;
    s2r_boot = s2r_cpu_alloc();
    return s2r_boot ? 0 : -1;
}

/* As s2r_cpu_wake(), after the sleep's own first steps. */
static void s2r_boot_wake(void *arg)
{
    struct s2r_cpu *c = arg;

    msr(DAIF, 0xf << 6);
    if (c->early)
        c->early(c->early_arg); /* returns only if the sleep is the one that was armed */
    s2r_cpu_wake(c);
}

int hv_s2r_cpu_boot_arm(void)
{
    struct s2r_cpu *c = s2r_boot;

    return c && smp_cycle_arm_boot(c->wake_stack + S2R_CPU_WAKE_STACK, s2r_boot_wake, c);
}

/* Failure mode 5: the frames the wake returns to, and the context, from here up. */
void hv_s2r_cpu_boot_clean(void)
{
    u64 sp = (u64)__builtin_frame_address(0) & ~(u64)15;

    dc_civac_range((void *)sp, (u64)_stack_bot - sp);
    dc_civac_range(s2r_boot, sizeof(*s2r_boot));
    sysop("dsb sy");
}

/* A saved core's timers, for a counter that moved by @add (hv_s2r_soc.h, 13). */
static void s2r_cpu_shift(struct s2r_cpu *c, u64 add)
{
    c->el2.v_CNTP_CVAL_EL0 = hv_s2r_soc_shift(c->el2.v_CNTP_CVAL_EL0, add);
    c->el2.v_CNTV_CVAL_EL0 = hv_s2r_soc_shift(c->el2.v_CNTV_CVAL_EL0, add);
    c->guest.reg[HV_VCPU_REG_CNTP_CVAL_EL02] =
        hv_s2r_soc_shift(c->guest.reg[HV_VCPU_REG_CNTP_CVAL_EL02], add);
    /* An offset, not a deadline: it wraps, as stolen_time does (hv_add_time()). */
    c->guest.reg[HV_VCPU_REG_CNTVOFF_EL2] += add;
    dc_cvac_range(c, sizeof(*c));
}

void hv_s2r_cpu_shift_saved(unsigned long long cores, unsigned long long add)
{
    if (!add)
        return;
    for (int i = 0; i < MAX_CPUS; i++)
        if ((cores & BIT(i)) && s2r_cpus[i])
            s2r_cpu_shift(s2r_cpus[i], add);
    if (s2r_boot)
        s2r_cpu_shift(s2r_boot, add);
    sysop("dsb sy");
}

/*
 * As s2r_cpu_cycle(), on the boot core: down(arg) runs on the saved context and does not
 * return once it committed; the reset comes back through early(arg), and up(arg) runs with the
 * MMU on, before anything of the guest's or EL2's is put back.
 */
enum hv_s2r_cpu_boot hv_s2r_cpu_boot_cycle(u64 (*down)(void *arg), void (*early)(void *arg),
                                           void (*up)(void *arg), void *arg)
{
    struct s2r_cpu *c = s2r_boot;

    if (!c)
        return HV_S2R_CPU_BOOT_REFUSED;
    c->refusal = hv_vcpu_snapshot_save(&c->guest);
    if (c->refusal != HV_VCPU_OK)
        return HV_S2R_CPU_BOOT_REFUSED;
    s2r_el2_save(&c->el2);
    c->mair = mrs(MAIR_EL1);
    c->tcr = mrs(TCR_EL1);
    c->ttbr0 = mrs(TTBR0_EL1);
    c->ttbr1 = mrs(TTBR1_EL1);
    c->sctlr = mrs(SCTLR_EL1);
    c->early = early;
    c->early_arg = arg;
    c->resets = 0;
    s2r_cpu_set(c, HV_S2R_CPU_DOWN);

    bool slept = hv_s2r_ctx_call(&c->sp, down, arg);

    smp_cycle_disarm_boot();
    if (slept) {
        s2r_cpu_set(c, HV_S2R_CPU_MMU_ON);
        up(arg);
        hv_vcpu_snapshot_restore_host(&c->guest);
    }
    s2r_el2_restore(&c->el2);
    hv_vcpu_snapshot_restore_guest(&c->guest);

    s2r_el2_save(&c->el2_after);
    c->el2_diff = s2r_el2_diff(c);
    c->diff = HV_VCPU_DIFF_SHAPE;
    if (hv_vcpu_snapshot_save(&c->guest_after) == HV_VCPU_OK)
        c->diff = hv_vcpu_snapshot_diff(&c->guest, &c->guest_after);
    s2r_cpu_set(c, HV_S2R_CPU_IDLE);
    if (!slept)
        return HV_S2R_CPU_BOOT_NOT_DOWN;
    if (!c->el2_diff && c->diff < 0)
        return HV_S2R_CPU_BOOT_WHOLE;
    if (c->el2_diff)
        printf("HV: s2r: soc sleep FAILED on the boot core: %s was 0x%lx, came back 0x%lx\n",
               c->el2_diff, c->was, c->is);
    else
        printf("HV: s2r: soc sleep FAILED on the boot core: %s did not come back\n",
               hv_vcpu_reg_name(c->diff));
    return HV_S2R_CPU_BOOT_DIFF;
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

/* Failure mode 7.  Whether everything the core compared came back; says what did not. */
static bool s2r_cpu_whole(int cpu, struct s2r_cpu *c)
{
    if (!c->el2_diff && c->diff < 0)
        return true;
    s2r_cpu_stop_all();
    if (c->el2_diff)
        printf("HV: s2r: power cycle FAILED on CPU %d: %s was 0x%lx, came back 0x%lx; stopped\n",
               cpu, c->el2_diff, c->was, c->is);
    else if (c->diff < HV_VCPU_REG_COUNT)
        printf("HV: s2r: power cycle FAILED on CPU %d: %s was 0x%lx, came back 0x%lx; stopped\n",
               cpu, hv_vcpu_reg_name(c->diff), (u64)c->guest.reg[c->diff],
               (u64)c->guest_after.reg[c->diff]);
    else
        printf("HV: s2r: power cycle FAILED on CPU %d: %s did not come back; stopped\n", cpu,
               hv_vcpu_reg_name(c->diff));
    bool guest = !c->el2_diff && c->diff < HV_VCPU_REG_COUNT;
    hv_windows_s2r_fail(
        cpu, hv_s2r_test_fail_word(HV_S2R_FAIL_DIFFERS, c->el2_diff ? 0xffff : (u32)c->diff),
        guest ? c->guest.reg[c->diff] : c->was, guest ? c->guest_after.reg[c->diff] : c->is, false);
    return false;
}

/* Ask one core to go down.  The way back is in place before it can see the request. */
static bool s2r_cpu_ask(int cpu, bool hold)
{
    struct s2r_cpu *c = s2r_cpus[cpu];

    /* Failure mode 1. */
    if (!hv_s2r_cpu_debug_base(smp_get_mpidr(cpu)) ||
        !smp_cycle_arm(cpu, c->wake_stack + S2R_CPU_WAKE_STACK, s2r_cpu_wake, c))
        return false;
    c->cancel = 0;
    c->resets = 0;
    c->hold = hold;
    c->release = hv_s2r_test_now() == HV_S2R_TEST_RELEASE;
    c->debug = 0;
    s2r_cpu_set(c, HV_S2R_CPU_REQUEST);
    hv_kick_cpu(cpu);
    return true;
}

/* Whether the core asked is on its way down.  If not, it is as it was before the request. */
static bool s2r_cpu_going(int cpu)
{
    struct s2r_cpu *c = s2r_cpus[cpu];

    if (!s2r_cpu_wait(c, s2r_cpu_answered, S2R_CPU_ANSWER_US)) {
        u32 asked = HV_S2R_CPU_REQUEST;

        /* Failure mode 2; if the swap fails the core has just answered. */
        if (__atomic_compare_exchange_n(&c->state, &asked, HV_S2R_CPU_IDLE, false, __ATOMIC_ACQ_REL,
                                        __ATOMIC_ACQUIRE)) {
            smp_cycle_disarm(cpu);
            s2r_cpu_unanswered++;
            return false;
        }
    }

    s2r_cpu_wait(c, s2r_cpu_down_or_settled, S2R_CPU_DOWN_US);
    if (c->state != HV_S2R_CPU_REFUSED)
        return true;
    s2r_cpu_refused++;
    s2r_cpu_last_refusal = c->refusal;
    smp_cycle_disarm(cpu);
    s2r_cpu_set(c, HV_S2R_CPU_IDLE);
    return false;
}

/* Failure mode 3: one that may not be off gives up, and is started all the same. */
static bool s2r_cpu_back(int cpu, bool off)
{
    struct s2r_cpu *c = s2r_cpus[cpu];

    if (!off)
        __atomic_store_n(&c->cancel, 1, __ATOMIC_RELEASE);
    smp_cycle_restart(cpu);
    if (!off)
        hv_kick_cpu(cpu);
    if (s2r_cpu_wait(c, s2r_cpu_settled, S2R_CPU_BACK_US))
        return true;

    /* Failure mode 4.  It stays armed: if it is only late, it still comes back whole. */
    s2r_cpu_stop_all();

    bool off_now = smp_cycle_pmgr_off(cpu);

    hv_windows_s2r_fail(cpu,
                        hv_s2r_test_fail_word(HV_S2R_FAIL_LOST, (c->state & 0xff) | (u32)off << 8 |
                                                                    (u32)off_now << 9),
                        BIT(cpu), 0, true);
    printf("HV: s2r: power cycle FAILED: CPU %d did not come back (state %u, off before %d, off "
           "now %d); the guest has lost it\n",
           cpu, c->state, off, off_now);
    return false;
}

static void s2r_cpu_done(int cpu)
{
    smp_cycle_disarm(cpu);
    s2r_cpu_set(s2r_cpus[cpu], HV_S2R_CPU_IDLE);
}

static void s2r_cpu_power_cycle(int cpu)
{
    struct s2r_cpu *c = s2r_cpus[cpu];
    u64 mhz = mrs(CNTFRQ_EL0) / 1000000;
    bool pmgr_on = !smp_cycle_pmgr_off(cpu);

    const u32 step =
        hv_s2r_test_now() == HV_S2R_TEST_RELEASE ? HV_S2R_TEST_RELEASE : HV_S2R_TEST_CYCLE;

    s2r_attempt_begin(cpu);
    hv_windows_s2r_mark(step, cpu, BIT(cpu), s2r_attempts);
    if (!s2r_cpu_ask(cpu, false) || !s2r_cpu_going(cpu)) {
        hv_windows_s2r_mark_end();
        return;
    }
    hv_windows_s2r_phase(step, HV_S2R_PHASE_OFF);

    u64 start = hv_host_counter(), timeout = timeout_calculate(S2R_CPU_OFF_US);
    bool off;

    /* The core's own status, not the power manager's word: the two are compared here. */
    while (!(off = smp_cycle_is_off(cpu)) && !timeout_expired(timeout)) {
        u32 now = __atomic_load_n(&c->state, __ATOMIC_ACQUIRE);

        s2r_try.polls++;
        if (now == HV_S2R_CPU_MMU_ON || now == HV_S2R_CPU_AWAKE)
            s2r_woke = true; /* failure mode 15 */
    }

    u64 down = hv_host_counter();
    bool pmgr_off = false;

    s2r_try.off = off;
    if (off) {
        udelay(S2R_CPU_SETTLE_US);
        pmgr_off = smp_cycle_pmgr_off(cpu);
    }

    hv_windows_s2r_phase(step, HV_S2R_PHASE_START);

    u64 restart = hv_host_counter();

    if (!s2r_cpu_back(cpu, off)) {
        hv_windows_s2r_mark_end();
        return;
    }

    u64 back = hv_host_counter();

    hv_windows_s2r_phase(step, HV_S2R_PHASE_COMPARE);
    s2r_debug_seen = c->debug;

    u32 state = c->state;
    bool whole = s2r_cpu_whole(cpu, c);

    s2r_cpu_done(cpu);
    hv_windows_s2r_mark_end();
    if (!off && whole && s2r_may_stay_up())
        return;
    if (!off || state != HV_S2R_CPU_AWAKE) {
        /* Failure mode 3: it is back, but this proves nothing. */
        s2r_cpu_stop_all();
        hv_windows_s2r_fail(cpu, hv_s2r_test_fail_word(HV_S2R_FAIL_NOT_OFF, state & 0xff), BIT(cpu),
                            BIT(cpu), false);
        printf("HV: s2r: CPU %d did not power off (status 0x%lx), it came back as %u; stopped\n",
               cpu, smp_cycle_status(cpu), state);
        return;
    }
    if (!whole)
        return;
    s2r_cpu_ok++;
    s2r_cpu_ok_mask |= BIT(cpu);
    if (pmgr_on && pmgr_off)
        s2r_cpu_pmgr_ok |= BIT(cpu);
    else
        s2r_cpu_pmgr_ok &= ~BIT(cpu);
    if (!(s2r_cpu_seen & BIT(cpu))) {
        s2r_cpu_seen |= BIT(cpu);
        printf("HV: s2r: CPU %d lost power and came back whole (off in %lu us, back in %lu us, "
               "power word %s)\n",
               cpu, (down - start) / mhz, (back - restart) / mhz,
               pmgr_on && pmgr_off ? "follows" : "does NOT follow");
    }
}

/* ---- all of them together ---- */

/* Failure mode 11: which of `cores` are off, once all are or the time is up. */
static u64 s2r_freeze_wait_off(u64 cores)
{
    u64 timeout = timeout_calculate(S2R_CPU_OFF_US);
    u64 off = 0;

    for (;;) {
        bool last = timeout_expired(timeout);

        for (int i = 0; i < MAX_CPUS; i++)
            if ((cores & ~off & BIT(i)) && smp_cycle_pmgr_off(i))
                off |= BIT(i);
        s2r_try.polls++;
        if (off == cores || last)
            return off;
    }
}

static void s2r_freeze(u64 cores, bool whole)
{
    const u32 step = whole ? HV_S2R_TEST_WHOLE : HV_S2R_TEST_PART;
    u64 mhz = mrs(CNTFRQ_EL0) / 1000000;

    s2r_attempt_begin(S2R_TRY_MANY);
    hv_windows_s2r_mark(step, 0xf, cores, s2r_attempts);

    u64 start = hv_host_counter();
    u64 asked = 0, down = 0, off = 0, back = 0;
    u32 word[2] = {0, 0};

    for (int i = 0; i < MAX_CPUS; i++) {
        if (!(cores & BIT(i)))
            continue;
        if (!s2r_cpu_ask(i, true))
            break;
        asked |= BIT(i);
    }
    for (int i = 0; i < MAX_CPUS; i++)
        if ((asked & BIT(i)) && s2r_cpu_going(i))
            down |= BIT(i);

    hv_windows_s2r_phase(step, HV_S2R_PHASE_OFF);

    bool frozen = down == cores && (off = s2r_freeze_wait_off(cores)) == cores;
    u64 at = hv_host_counter();

    s2r_try.off = frozen;

    bool slept = false;

    if (frozen) {
        hv_windows_s2r_phase(step, HV_S2R_PHASE_HOLD);
        udelay(S2R_FREEZE_HOLD_US);
        word[0] = smp_cycle_cluster_word(0);
        word[1] = smp_cycle_cluster_word(1);
        /* winsleep=5: the SoC's sleep, before any of them starts again (hv_s2r_soc.h, 4). */
        if (whole && s2r_boot && !hv_s2r_test_now())
            slept = hv_s2r_soc_try(cores, s2r_freeze_whole_ok);
    }

    hv_windows_s2r_phase(step, HV_S2R_PHASE_START);

    /* Failure modes 10 and 12: all of them, whatever became of the one before. */
    u64 restart = hv_host_counter();

    for (int i = 0; i < MAX_CPUS; i++)
        if ((down & BIT(i)) && s2r_cpu_back(i, !!(off & BIT(i))))
            back |= BIT(i);

    u64 end = hv_host_counter();
    bool good = back == down;

    hv_windows_s2r_phase(step, HV_S2R_PHASE_COMPARE);
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!(back & BIT(i)))
            continue;
        if (frozen && s2r_cpus[i]->state != HV_S2R_CPU_AWAKE)
            good = false;
        if (!s2r_cpu_whole(i, s2r_cpus[i]))
            good = false;
    }
    for (int i = 0; i < MAX_CPUS; i++)
        if (down & BIT(i))
            __atomic_store_n(&s2r_cpus[i]->hold, 0, __ATOMIC_RELEASE);
    for (int i = 0; i < MAX_CPUS; i++)
        if (back & BIT(i))
            s2r_cpu_done(i);
    hv_windows_s2r_mark_end();

    if (slept)
        hv_s2r_soc_cpus_back(good); /* hv_s2r_soc.h, 12 */
    if (!good || (down == cores && !frozen && !s2r_may_stay_up())) {
        s2r_cpu_stop_all();
        hv_windows_s2r_fail(
            0xf, hv_s2r_test_fail_word(HV_S2R_FAIL_FREEZE, (down & 0x3ff) | (off & 0x3ff) << 10),
            cores, back, false);
        printf("HV: s2r: freeze FAILED: wanted cpus 0x%lx, down 0x%lx, off 0x%lx, back 0x%lx; "
               "stopped\n",
               cores, down, off, back);
        return;
    }
    if (!frozen) {
        s2r_freeze_undone++;
        return;
    }

    bool *first = whole ? &s2r_freeze_whole_ok : &s2r_freeze_part_ok;

    if (whole) {
        s2r_freeze_wholes++;
        s2r_all_wholes++;
    } else {
        s2r_freeze_parts++;
        s2r_all_parts++;
    }
    if (*first)
        return;
    *first = true;
    printf("HV: s2r: cpus 0x%lx lost power together and came back whole (off in %lu us, back in "
           "%lu us, cluster words 0x%x 0x%x)\n",
           cores, (at - start) / mhz, (end - restart) / mhz, word[0], word[1]);
}

/* step: the test's, or HV_S2R_TEST_NONE in a standby of the guest's. */
static void s2r_freeze_try(enum hv_s2r_test_step step, u64 proven, u64 now)
{
    u64 others = s2r_freeze_others;
    /* The test does not count on single cycles before a freeze: whether the power manager's words
     * follow the cores, the freeze itself tells then. */
    bool cycled = !step;
    struct hv_s2r_freeze_state s = {
        .others = others,
        .proven = cycled ? proven & s2r_cpu_seen : proven,
        .in_guest = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE),
        .idle = __atomic_load_n(&hv_cpus_idle_el2, __ATOMIC_ACQUIRE),
        .deadline = hv_soc_sleep_nearest_deadline(others | BIT(boot_cpu_idx)),
        .now = now,
        .freq = mrs(CNTFRQ_EL0),
        .pending = mrs(ISR_EL1) != 0,
    };

    if (step && s.deadline < ~0ULL >> 1)
        s.deadline += s.freq / 1000 * (HV_S2R_FREEZE_HEADROOM_MS - HV_S2R_TEST_HEADROOM_MS);

    enum hv_s2r_freeze_verdict verdict = hv_s2r_freeze_decide(&s);

    if (verdict != HV_S2R_FREEZE_OK) {
        s2r_freeze_not[verdict]++;
        s2r_all_not[verdict]++;
        s2r_cpu_due = now + s.freq / 100; /* the moment may come soon */
        return;
    }

    u64 part = hv_s2r_freeze_partial(others, s2r_freeze_cluster, MAX_CPUS, boot_cpu_idx);

    /* Failure mode 11. */
    if (step ? step == HV_S2R_TEST_WHOLE : part != others && s2r_freeze_part_ok) {
        if (!cycled || !(others & ~s2r_cpu_pmgr_ok)) {
            s2r_freeze(others, true);
            return;
        }
        if (!s2r_freeze_no_whole) {
            s2r_freeze_no_whole = true;
            printf("HV: s2r: the power words of cpus 0x%lx do not follow them, so no whole "
                   "cluster goes down\n",
                   others & ~s2r_cpu_pmgr_ok);
        }
        if (step)
            return;
    }
    s2r_freeze(part, false);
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

    u64 now = hv_host_counter();

    if (!standby || now < s2r_cpu_due)
        return;

    enum hv_s2r_test_step step = hv_s2r_test_now();

    if (step == HV_S2R_TEST_REHEARSE)
        return;
    s2r_cpu_due = now + mrs(CNTFRQ_EL0);

    if (step ? step == HV_S2R_TEST_PART || step == HV_S2R_TEST_WHOLE
             : s2r_freeze_others && !(s2r_freeze_others & ~s2r_cpu_seen)) {
        s2r_freeze_try(step, proven, now);
        return;
    }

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

void hv_s2r_cpu_epoch_end(struct hv_s2r_report *r)
{
    r->cycled = s2r_cpu_ok_mask;
    r->cycle_stopped = s2r_cpu_armed && !__atomic_load_n(&s2r_cpu_on, __ATOMIC_RELAXED);
    r->freezes_part = s2r_freeze_parts;
    r->freezes_whole = s2r_freeze_wholes;
    if (!s2r_cpu_seen && !s2r_cpu_unanswered && !s2r_cpu_refused)
        return;
    printf("HV: s2r: epoch power cycles ok %u on cpus 0x%lx, no answer %u, refused %u (last "
           "reason %u)%s\n",
           s2r_cpu_ok, s2r_cpu_ok_mask, s2r_cpu_unanswered, s2r_cpu_refused, s2r_cpu_last_refusal,
           __atomic_load_n(&s2r_cpu_on, __ATOMIC_RELAXED) ? "" : ", stopped by a failure");
    if (s2r_freeze_others)
        printf("HV: s2r: epoch freezes ok %u in part, %u whole, undone %u; not taken: unproven %u, "
               "not in guest %u, awake %u, timer %u, interrupt %u\n",
               s2r_freeze_parts, s2r_freeze_wholes, s2r_freeze_undone,
               s2r_freeze_not[HV_S2R_FREEZE_NOT_PROVEN], s2r_freeze_not[HV_S2R_FREEZE_NOT_GUEST],
               s2r_freeze_not[HV_S2R_FREEZE_AWAKE], s2r_freeze_not[HV_S2R_FREEZE_TIMER],
               s2r_freeze_not[HV_S2R_FREEZE_PENDING]);
    s2r_cpu_ok = s2r_cpu_unanswered = s2r_cpu_refused = 0;
    s2r_cpu_ok_mask = 0;
    s2r_freeze_parts = s2r_freeze_wholes = s2r_freeze_undone = 0;
    memset(s2r_freeze_not, 0, sizeof(s2r_freeze_not));
}
