/* SPDX-License-Identifier: MIT */
/*
 * Suspend to RAM under a Windows guest, the part that decides when and in which mode.
 *
 * Windows on Arm knows no S3, so the sleep is aura's own: during Modern Standby, once every core
 * in the guest waits at EL2, aura saves the cores, sleeps the SoC and puts everything back, and
 * the guest only sees a long wait (hv_vcpu_snapshot.h).  It is an opt-in, in steps, so that each
 * step can be proven on the machine before the next one is allowed:
 *
 *   winsleep=1  Modern Standby only
 *   winsleep=2  and, during standby, each idle core saves, clobbers and restores its registers
 *               and checks that all came back.  The SoC never sleeps.
 *   winsleep=3  and each core that passed that also loses power for real and comes back, one at
 *               a time (hv_s2r_cpu.h).  The SoC never sleeps.
 *   winsleep=4  and, once each core did that, all of them but the boot core lose power together
 *               and come back, which is the state a sleep is committed from.  The SoC never
 *               sleeps.
 *
 * Nothing here commits a sleep yet; hv_soc_sleep_query() says so (HV_SOC_SLEEP_NO_COMMIT).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. A typo or an option from a newer build could turn on more than was asked.  Only the exact
 *     values above count; anything else is off.
 *  2. winsleep=2 and up must still offer Modern Standby, or there is no standby to rehearse in.
 *  3. The idle path is hot and runs on every core.  Below winsleep=2 the hook is one load;
 *     from there, each core rehearses at most once a second and only during a standby epoch.
 *  4. Two cores rehearse at the same time.  Each has its own two snapshots and next time.
 *  5. A register that does not come back leaves the guest with the wrong value.  The first
 *     failure is printed with both values and stops all rehearsals until the next boot, so one
 *     bad register cannot be hit again on every core.
 *  6. A core that refuses (hv_vcpu_refusal()) would refuse once a second.  It is counted and
 *     reported once with the epoch, not printed each time.
 *  7. No memory for the snapshots means no rehearsal, not a failed boot.
 *
 * Kept free of other aura headers so the host tests can compile it alone.
 */

#ifndef HV_S2R_H
#define HV_S2R_H

enum hv_s2r_mode {
    HV_S2R_OFF = 0,
    HV_S2R_STANDBY = 1,
    HV_S2R_REHEARSE = 2,
    HV_S2R_CYCLE = 3,
    HV_S2R_FREEZE = 4,
};

/* The value of winsleep=, ended by the string's or the line's end (failure mode 1). */
static inline enum hv_s2r_mode hv_s2r_parse_mode(const char *val)
{
    if (val[0] < '1' || val[0] > '4' || (val[1] != '\0' && val[1] != '\n'))
        return HV_S2R_OFF;
    return (enum hv_s2r_mode)(val[0] - '0');
}

/* Whether this core rehearses now (failure mode 3). */
static inline int hv_s2r_rehearsal_due(int on, int standby_active, unsigned long long now,
                                       unsigned long long next)
{
    return on && standby_active && now >= next;
}

/* hv_s2r.c, at EL2 */
void hv_s2r_set_mode(enum hv_s2r_mode mode);
int hv_s2r_standby_wanted(void);
void hv_s2r_init(void);
void hv_s2r_idle(void);
void hv_s2r_epoch_end(void);

#endif
