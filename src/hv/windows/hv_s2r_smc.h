/* SPDX-License-Identifier: MIT */
/*
 * The SMC's part of a sleep of the SoC under Windows: the warning and the commit's notices on the
 * way down, the notices back after the wake.  Follows the Linux SMC driver's last stop and wake for
 * the M5 (drivers/mfd/macsmc.c, apple_smc_last_stop() and apple_smc_sleep_wake() with
 * apple_smc_t8142_hw; GPL-2.0-only OR MIT).  Nothing in aura calls this yet.  The gaps and the pmVC
 * values are the M5's: only the T8142 path may call it until another SoC's are checked.
 *
 * The SMC keeps running through the sleep, on the session Windows's SMC driver opened.  Windows is
 * frozen for all of this and never learns that the SoC slept, so both halves are sent from here,
 * polled, on the guest's own mailbox:
 *
 *     hv_s2r_smc_prepare()    may refuse; the SMC is sent nothing
 *       the SEP's sleep request, the other coprocessors' stops: no refusal after this point
 *     hv_s2r_smc_stop()       slpw, 40 ms, pmVC = 0x101, 152 ms, slpa, 1 ms, AP idle, 1 ms
 *       hv_s2r_t8142.h / hv_s2r_t8142_commit.h: the domains, the commit
 *   -- sleep, wake --
 *     hv_s2r_smc_wake()       AP on, MBSE and MBSW read, waka, 15 ms, pmVC = 0x100
 *
 * Each gap starts at the answer of the command before it, as in Linux.  Linux also reads MSLD (the
 * lid) after the wake, for its display; that is the guest's to read, so it is not read here.
 * Two choices differ from Linux: pmVC is taken back after the wake whenever it went out, answered
 * or not (Linux only when answered, though it notes the request may have landed either way), and
 * wake() waits for an answer still owed before it sends more (Linux lets it fail the next
 * command's id check).
 *
 * Ways this can go wrong, and what each part does about it:
 *
 *  1. The SMC is warned and then the SoC does not sleep.  A warned SMC has been seen to stop its
 *     fans until a later sleep completes.  prepare() makes every check; stop() has no way out, and
 *     the caller calls it only after its own last refusal.  Once stop() ran, the sleep or a reset
 *     follows, and wake() follows either way.
 *  2. The SMC reads a key's value from the buffer its session's INITIALIZE gave.  Sending another
 *     INITIALIZE here could move it under the guest's driver, so none is sent: the caller passes
 *     the guest's buffer, and prepare() refuses one that is 0, or whose 8 bytes are not inside the
 *     SMC's SRAM window the caller took from the ADT.
 *  3. A command of the guest's is under way at the freeze: its answer would be taken here.
 *     prepare() refuses while a message waits in the outbox or the inbox cannot take one, and
 *     takes nothing from either.  The guest's driver votes only with nothing in flight.
 *  4. An event (lid, button, battery) arrives during stop(): it is taken from the outbox here and
 *     never reaches the guest.  It is counted (@events, @last_event).  After a sleep the guest
 *     re-reads its state instead of relying on events; @mbsw says what woke it.
 *  5. A system endpoint waits for its answer (syslog, ioreport) and the SMC does not go idle.
 *     Those are answered as the guest's RTKit would, ahead of anything else, when the inbox takes
 *     them (held meanwhile, up to HV_S2R_SMC_OWED, never waited for); anything else is counted
 *     (@foreign).
 *  6. A dead SMC holds the boot core.  Each command waits at most HV_S2R_SMC_REPLY_US, for a free
 *     inbox and its answer together; the first one unanswered leaves out the rest of that half, as
 *     Linux does.  stop() as a whole stays within HV_S2R_SMC_STOP_MAX_US.
 *  7. An answer given up on arrives after the wake and matches one of the guest's 4-bit ids.
 *     wake() first waits (bounded) for any answer still owed; if one stays missing, @late is set,
 *     @wake_failed names the step it belongs to, nothing more goes to the SMC, and the caller has
 *     the guest's driver start its session over.  The SMC may then still be warned (@warned) and
 *     hold pmVC (@pmvc_sent): the caller passes both on, and the guest's driver sends waka and
 *     pmVC = 0x100 on its new session.
 *  8. The idle notice was sent and the wake half is not: every later SMC command fails.  wake()
 *     sends the AP on notice whenever stop() sent (or tried) the idle notice, and waka (and pmVC
 *     back) whenever slpw went out.  It does nothing when stop() sent nothing.
 *  9. The SMC's own processor must keep running: nothing here changes its power state or its CPU
 *     (rtkit_idle(), rtkit_sleep() and smc_shutdown() would; they are not used).
 * 10. Message ids: the guest's driver keeps its own count, which is not known here.  The ids used
 *     here run on from @next_id.  The firmware echoes them; whether it checks their order is not
 *     known (none of aura's, Linux's or Glass's sessions start from the others' count).
 */

#ifndef HV_S2R_SMC_H
#define HV_S2R_SMC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HV_S2R_SMC_ENDPOINT 0x20

/* The T8142 gaps (apple_smc_t8142_hw), in microseconds. */
#define HV_S2R_SMC_WARN_US      192000 /* slpw to slpa */
#define HV_S2R_SMC_PMVC_US      40000  /* slpw to pmVC = 0x101, within the warning */
#define HV_S2R_SMC_ARM_US       1000   /* slpa to the idle notice */
#define HV_S2R_SMC_IDLE_US      1000   /* after the idle notice */
#define HV_S2R_SMC_WAKE_PMVC_US 15000  /* waka to pmVC = 0x100 */
#define HV_S2R_SMC_PMVC_SLEEP   0x101
#define HV_S2R_SMC_PMVC_WAKE    0x100

/* Linux allows 5 s per command; one of those would outlast the commit's 5 s watchdog. */
#define HV_S2R_SMC_REPLY_US 100000
#define HV_S2R_SMC_POLL_US  100
#define HV_S2R_SMC_OWED     4 /* answers to syslog/ioreport the inbox has not taken yet */
/* slpw + pmVC + slpa + the idle notice, each to its full wait, and the gaps. */
#define HV_S2R_SMC_STOP_MAX_US                                                                     \
    (HV_S2R_SMC_WARN_US + HV_S2R_SMC_ARM_US + HV_S2R_SMC_IDLE_US + 4 * HV_S2R_SMC_REPLY_US)

/* The guest's mailbox to the SMC, and its SRAM.  Plain functions, so a host test can stand in. */
struct hv_s2r_smc_io {
    void *ctx;
    bool (*can_send)(void *ctx);
    bool (*can_recv)(void *ctx); /* a message waits; takes nothing */
    bool (*send)(void *ctx, uint64_t msg0, uint32_t ep);
    bool (*recv)(void *ctx, uint64_t *msg0, uint32_t *ep); /* false: nothing waiting */
    void (*sram_write)(void *ctx, uint64_t pa, const void *buf, size_t size);
    void (*sram_read)(void *ctx, uint64_t pa, void *buf, size_t size);
    void (*udelay)(void *ctx, uint32_t us);
};

enum hv_s2r_smc_refusal {
    HV_S2R_SMC_OK = 0,
    HV_S2R_SMC_NO_BUFFER,  /* 0, or its 8 bytes not inside the SRAM window */
    HV_S2R_SMC_BUSY,       /* a message waits in the outbox */
    HV_S2R_SMC_INBOX_FULL, /* the SMC does not take a message now */
};

/* The step where a half stopped: the first command not answered, or none. */
enum hv_s2r_smc_step {
    HV_S2R_SMC_STEP_NONE = 0,
    HV_S2R_SMC_STEP_SLPW,
    HV_S2R_SMC_STEP_PMVC,
    HV_S2R_SMC_STEP_SLPA,
    HV_S2R_SMC_STEP_IDLE,
    HV_S2R_SMC_STEP_AP_ON,
    HV_S2R_SMC_STEP_MBSE,
    HV_S2R_SMC_STEP_MBSW,
    HV_S2R_SMC_STEP_WAKA,
    HV_S2R_SMC_STEP_PMVC_BACK,
};

struct hv_s2r_smc {
    /* in */
    uint64_t sram_base, sram_size; /* from the ADT */
    uint64_t shmem;                /* the guest's session buffer */
    uint32_t next_id;              /* prepare() sets 0; the caller may set it after */

    bool ready; /* prepare() passed; stop() and wake() do nothing otherwise */

    /* what stop() sent; wake() goes by these */
    bool warned;    /* slpw went out */
    bool pmvc_sent; /* pmVC = 0x101 went out */
    bool idle_sent; /* the idle notice went out, answered or not */

    /* the command waiting for its answer, if any */
    bool pending;
    uint8_t pending_id;
    uint64_t answer; /* the last answer taken */

    /* answers owed to the SMC's system endpoints, sent first whenever the inbox takes one */
    struct {
        uint64_t msg;
        uint32_t ep;
    } owed[HV_S2R_SMC_OWED];
    uint32_t owed_n;

    /* results */
    enum hv_s2r_smc_step stop_failed, wake_failed;
    uint8_t first_result; /* first nonzero SMC result byte */
    bool late;            /* an answer still owed when wake() returned */
    bool idle_acked, on_acked;
    uint32_t mbse; /* read after the wake */
    uint64_t mbsw; /* the wake record */
    bool mbsw_valid;
    uint32_t events, last_event, foreign, echoed;
    uint32_t stop_us, wake_us; /* the sum of the waits each half made */
};

enum hv_s2r_smc_refusal hv_s2r_smc_prepare(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io,
                                           uint64_t sram_base, uint64_t sram_size, uint64_t shmem);
void hv_s2r_smc_stop(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io);
void hv_s2r_smc_wake(struct hv_s2r_smc *s, const struct hv_s2r_smc_io *io);

#endif
