/* SPDX-License-Identifier: MIT */
/*
 * The read-only SoC sleep query for the Windows guest: see hv_soc_sleep.h for what it answers
 * and the ways it could go wrong.  Set up once at boot from the ADT; the query itself reads
 * PMGR power-state words and aura's own state, and nothing else.
 */

#include "hv_soc_sleep.h"
#include "adt.h"
#include "ctxr_exec.h"
#include "hv.h"
#include "hv_platform.h"
#include "mtp_handoff.h"
#include "pcie.h"
#include "pmgr.h"
#include "smp.h"
#include "utils.h"
#include "wdt.h"

extern u64 hv_cpus_in_guest;
extern u64 hv_cpus_idle_el2;

struct hv_soc_sleep_coproc_entry {
    const char *name; /* under /arm-io */
    u64 psreg[HV_SOC_SLEEP_MAX_GATES];
    u32 ngates;
};

/*
 * The coprocessors the Linux T8142 sleep stops or hands over, found here by ADT name.  The
 * must-stop ones count by their PMGR power gates; the protocol ones by their presence only, as
 * their sleep is their owner's (the ADT lists no gate for them).
 */
static struct hv_soc_sleep_coproc_entry hv_soc_sleep_table[HV_SOC_SLEEP_COPROC_COUNT] = {
    [HV_SOC_SLEEP_COPROC_DCP] = {"dcp"},         [HV_SOC_SLEEP_COPROC_DCPEXT0] = {"dcpext0"},
    [HV_SOC_SLEEP_COPROC_DCPEXT1] = {"dcpext1"}, [HV_SOC_SLEEP_COPROC_PMP] = {"pmp"},
    [HV_SOC_SLEEP_COPROC_GPU] = {"gfx-asc"},     [HV_SOC_SLEEP_COPROC_ANS] = {"ans"},
    [HV_SOC_SLEEP_COPROC_MTP] = {"mtp"},         [HV_SOC_SLEEP_COPROC_AOP] = {"aop"},
    [HV_SOC_SLEEP_COPROC_SMC] = {"smc"},         [HV_SOC_SLEEP_COPROC_SEP] = {"sep"},
};

static bool hv_soc_sleep_ready;
static u64 hv_soc_sleep_boot_reasons;
static u64 hv_soc_sleep_unresolved;
static u64 hv_soc_sleep_last;
static u64 hv_soc_sleep_next; /* CNTPCT of the idle-path sampler's next sample */

/* All of a must-stop node's power gates, or false: one it cannot resolve leaves it unresolved. */
static bool hv_soc_sleep_resolve_gates(const char *path, struct hv_soc_sleep_coproc_entry *e)
{
    int node = adt_path_offset(adt, path);
    u32 len = 0;

    if (node < 0 || !adt_getprop(adt, node, "power-gates", &len) || !len || len % 4 ||
        len / 4 > HV_SOC_SLEEP_MAX_GATES)
        return false;
    for (u32 i = 0; i < len / 4; i++) {
        struct pmgr_gate gate;

        if (pmgr_adt_gate(path, "power-gates", i, &gate) < 0 || !gate.found || gate.virt ||
            !gate.psreg)
            return false;
        e->psreg[i] = gate.psreg;
    }
    e->ngates = len / 4;
    return true;
}

void hv_soc_sleep_init(void)
{
    char path[32];
    u64 lower, upper;

    if (!hv_soc_caps_get()->supports_soc_sleep_query)
        return;

    for (int i = 0; i < HV_SOC_SLEEP_COPROC_COUNT; i++) {
        struct hv_soc_sleep_coproc_entry *e = &hv_soc_sleep_table[i];

        snprintf(path, sizeof(path), "/arm-io/%s", e->name);
        e->ngates = 0;
        if (i < HV_SOC_SLEEP_COPROC_FIRST_PROTOCOL ? !hv_soc_sleep_resolve_gates(path, e)
                                                   : adt_path_offset(adt, path) < 0) {
            hv_soc_sleep_unresolved |= BIT(i);
            printf("HV: soc sleep: %s is not resolved; it blocks\n", path);
        }
        /* Logged so a first boot can check them against the Linux table. */
        for (u32 g = 0; g < e->ngates; g++)
            printf("HV: soc sleep: %s gate %u ps 0x%lx\n", path, g, (u64)e->psreg[g]);
    }

    /* The checks the Linux boot path makes before it offers an S2R mailbox, without writes. */
    if (!smp_resets_would_return_here())
        hv_soc_sleep_boot_reasons |= HV_SOC_SLEEP_RVBAR;
    if ((ctxr_range(CTXR_RANGE_D, &lower, &upper) || ctxr_exec_expected()) &&
        !ctxr_exec_window(NULL, NULL))
        hv_soc_sleep_boot_reasons |= HV_SOC_SLEEP_CTXR;
    if (pcie_sleep_reinit_possible() && !wdt_s2r_guard_supported())
        hv_soc_sleep_boot_reasons |= HV_SOC_SLEEP_PCIE_WDT;

    __atomic_store_n(&hv_soc_sleep_ready, true, __ATOMIC_RELEASE);
    printf("HV: soc sleep query offered (boot reasons 0x%lx, unresolved 0x%lx)\n",
           hv_soc_sleep_boot_reasons, hv_soc_sleep_unresolved);
}

int hv_soc_sleep_supported(void)
{
    return hv_soc_caps_get()->supports_soc_sleep_query &&
           __atomic_load_n(&hv_soc_sleep_ready, __ATOMIC_ACQUIRE);
}

/* AURASTBY op 3.  Unlocked: a snapshot, see hv_soc_sleep.h. */
struct hv_soc_sleep_answer hv_soc_sleep_query(void)
{
    struct hv_soc_sleep_state s = {
        .qualified = hv_soc_sleep_supported(),
        .self = smp_id(),
    };

    if (s.qualified) {
        s.boot_reasons = hv_soc_sleep_boot_reasons;
        s.unresolved = hv_soc_sleep_unresolved;
        s.standby_active = hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1;
        s.in_guest = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE);
        s.idle_at_el2 = __atomic_load_n(&hv_cpus_idle_el2, __ATOMIC_ACQUIRE);
        s.el2_user = hv_windows_mtp_active() || hv_fb_shadow_running();
        for (int i = 0; i < HV_SOC_SLEEP_COPROC_FIRST_PROTOCOL; i++) {
            const struct hv_soc_sleep_coproc_entry *e = &hv_soc_sleep_table[i];

            if (s.unresolved & BIT(i))
                continue;
            /* Power words only: never the coprocessor's own registers. */
            for (u32 g = 0; g < e->ngates; g++)
                if (!hv_soc_sleep_ps_off(read32(e->psreg[g])))
                    s.coproc_on |= BIT(i);
        }
    }

    struct hv_soc_sleep_answer a = hv_soc_sleep_decide(&s);
    /* Logged when the reasons or the coprocessors change.  Which cores are awake changes on
     * nearly every call, so neither the mask nor its reason bit is part of the key. */
    u64 seen = (a.reasons & ~HV_SOC_SLEEP_VCPU_AWAKE) ^ (a.coprocs << 16);
    if (__atomic_exchange_n(&hv_soc_sleep_last, seen, __ATOMIC_RELAXED) != seen)
        printf("HV: soc sleep query: reasons 0x%lx coprocs 0x%lx vcpus 0x%lx\n", (u64)a.reasons,
               (u64)a.coprocs, (u64)a.vcpus);
    return a;
}

/*
 * From hv_guest_idle_wait(), before the core marks itself idle: during a standby epoch, one
 * core runs the query at most once a second, and the query logs what changed (failure mode 10).
 */
void hv_soc_sleep_sample(void)
{
    if (!__atomic_load_n(&hv_soc_sleep_ready, __ATOMIC_ACQUIRE))
        return;

    u64 now = mrs(CNTPCT_EL0);
    u64 next = __atomic_load_n(&hv_soc_sleep_next, __ATOMIC_RELAXED);

    if (!hv_soc_sleep_sample_due(1, hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1, now, next))
        return;
    if (!__atomic_compare_exchange_n(&hv_soc_sleep_next, &next, now + mrs(CNTFRQ_EL0), false,
                                     __ATOMIC_RELAXED, __ATOMIC_RELAXED))
        return;
    hv_soc_sleep_query();
}
