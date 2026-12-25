/* SPDX-License-Identifier: MIT */
/*
 * The external display coprocessors (DCPEXT0, DCPEXT1) put to rest before Windows starts:
 * payload.c's winextoff=1, off by default.
 *
 * The boot loader starts both, for a display on a port, and leaves them running and idle.  Their
 * firmware then keeps its own power domains on (blend, timing, compression: the "pipes"), and a
 * sleep of the SoC is refused over them (hv_s2r_t8142_dispext.h, 11).  Only the firmware may
 * take them down, and only when its driver powers it down.  Linux's driver does that for a port
 * with no cable a few seconds after it started; Windows' driver maps nothing for such a port, so
 * there nobody does.  aura does it here, while it still owns the machine.
 *
 * Which part of the power-down lowers the pipes the first time is not known, so the steps are
 * taken one at a time, the smallest first, with a look at the pipes after each:
 *
 *     session 1   the RTKit handshake; the AP and the IOP idle; the CPU stopped
 *     session 2   the handshake; the display powered off through the boot loader's own service
 *                 (endpoint 0x23); the AP's link released through the display service (0x37);
 *                 idle; stopped
 *
 * A port whose pipes went off in session 1 has no session 2.  Once one port has needed session
 * 2, the other one starts with it, so at most one firmware is started twice.
 *
 * Ways this can go wrong, and what is done about it:
 *
 *  1. The firmware does not answer the handshake, or crashes.  Every wait is bounded.  The port
 *     is given up: nothing more is sent to it, it is not started again, and its pipes stay on,
 *     so the sleeps stay refused, as without this.
 *  2. A step of session 2 crashes the first port's firmware.  The second port leaves that step
 *     out.
 *  3. A step is not there (no such endpoint, a firmware version whose call is not known) or is
 *     refused.  The firmware still answers: go on to the idle.
 *  4. The firmware does not go idle.  Its CPU is not stopped under it; as 1.
 *  5. The boot hangs in here (a bus stall: nothing in this file can take one back).  The log is
 *     saved right before the first step, and in a trial boot the stage's watchdog restarts the
 *     Mac.  That is why this is a line in the payload of its own, and off without it.
 *  6. A coprocessor's registers read below full power stall the bus.  running() reads its power
 *     word first, and nothing of the firmware's is read once it was stopped.
 *  7. The firmware is still given pages that go away.  Everything it was given (its logs, the
 *     shared memory) stays allocated and mapped for good, also after it was stopped.
 *  8. Those pages collide with what is mapped already, or with what the guest's driver will
 *     map: they get addresses the boot loader's tables have free, outside of the guest driver's
 *     range (the platform's part).
 *  9. A display plugged in later finds the firmware stopped.  The guest's driver starts it cold
 *     then; whether that works is not known.  Another reason for a line of its own.
 * 10. The firmware stops, and its pipes stay on: the port is reported so and the sleeps stay
 *     refused.  The pipes' own words are never written.
 */

#ifndef HV_S2R_EXTOFF_H
#define HV_S2R_EXTOFF_H

#ifndef __ASSEMBLER__
#include <stdbool.h>
#include <stdint.h>
#endif

#define HV_S2R_EXTOFF_PORTS     2
#define HV_S2R_EXTOFF_SETTLE_US 20000 /* for the pipes to go off after a step */

enum hv_s2r_extoff_step {
    HV_S2R_EXTOFF_START,       /* the handshake */
    HV_S2R_EXTOFF_DISPLAY_OFF, /* endpoint 0x23 */
    HV_S2R_EXTOFF_LINK_OFF,    /* endpoint 0x37 */
    HV_S2R_EXTOFF_IDLE,        /* idle, then the CPU stopped */
    HV_S2R_EXTOFF_STEPS,
};

enum hv_s2r_extoff_answer {
    HV_S2R_EXTOFF_DONE,
    HV_S2R_EXTOFF_NOT_DONE, /* 3: the firmware still answers */
    HV_S2R_EXTOFF_GONE,     /* 1, 4 */
};

enum hv_s2r_extoff_end {
    HV_S2R_EXTOFF_NOT_RUNNING, /* nothing to do: its CPU is stopped or off */
    HV_S2R_EXTOFF_ALREADY,     /* nothing to do: its pipes are off */
    HV_S2R_EXTOFF_OFF,         /* the firmware stopped, its pipes off */
    HV_S2R_EXTOFF_STILL_ON,    /* 10 */
    HV_S2R_EXTOFF_LOST,        /* 1, 2, 4 */
};

struct hv_s2r_extoff_ops {
    void *ctx;
    bool (*running)(void *ctx, unsigned int port); /* 6 */
    /* The port's pipes that are on, after at most @wait_us of waiting for them to go off. */
    uint32_t (*pipes)(void *ctx, unsigned int port, uint32_t wait_us);
    enum hv_s2r_extoff_answer (*step)(void *ctx, unsigned int port, enum hv_s2r_extoff_step step);
    /* For the log: @step's answer, and the pipes that are on after it. */
    void (*note)(void *ctx, unsigned int port, enum hv_s2r_extoff_step step,
                 enum hv_s2r_extoff_answer answer, uint32_t pipes);
};

struct hv_s2r_extoff_result {
    enum hv_s2r_extoff_end end[HV_S2R_EXTOFF_PORTS];
    /* The step after which the port's pipes were first seen off; HV_S2R_EXTOFF_STEPS: none. */
    enum hv_s2r_extoff_step off_after[HV_S2R_EXTOFF_PORTS];
    uint8_t sessions[HV_S2R_EXTOFF_PORTS];
    uint8_t left_out; /* 2: steps the other port does not take, by bit */
};

/* The ports in @ports (by bit), one after the other. */
void hv_s2r_extoff_run(struct hv_s2r_extoff_result *r, const struct hv_s2r_extoff_ops *ops,
                       uint32_t ports);

/* The platform's part (hv_s2r_extoff_t8142.c): payload.c's line, and its place in the boot. */
void hv_s2r_extoff_set(bool on);
void hv_s2r_extoff_boot(void);

#endif
