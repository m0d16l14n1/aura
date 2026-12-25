/* SPDX-License-Identifier: MIT */
/* The order of the external display coprocessors' power-down.  See hv_s2r_extoff.h. */

#include "hv_s2r_extoff.h"

/* One step and the look after it.  False when the port is lost (1, 2, 4). */
static bool take(struct hv_s2r_extoff_result *r, const struct hv_s2r_extoff_ops *ops,
                 unsigned int port, enum hv_s2r_extoff_step step, uint32_t *pipes)
{
    enum hv_s2r_extoff_answer answer = ops->step(ops->ctx, port, step);

    /* The start raises pipes, if anything: no wait for them to go off. */
    *pipes = ops->pipes(ops->ctx, port, step == HV_S2R_EXTOFF_START ? 0 : HV_S2R_EXTOFF_SETTLE_US);
    ops->note(ops->ctx, port, step, answer, *pipes);

    if (*pipes)
        r->off_after[port] = HV_S2R_EXTOFF_STEPS; /* also when an earlier step had them off */
    else if (r->off_after[port] == HV_S2R_EXTOFF_STEPS)
        r->off_after[port] = step;
    if (answer != HV_S2R_EXTOFF_GONE)
        return true;
    /* 2: the start and the idle can't be left out, and a port takes them at most twice */
    if (step == HV_S2R_EXTOFF_DISPLAY_OFF || step == HV_S2R_EXTOFF_LINK_OFF)
        r->left_out |= 1U << step;
    return false;
}

/* False when the port is lost. */
static bool session(struct hv_s2r_extoff_result *r, const struct hv_s2r_extoff_ops *ops,
                    unsigned int port, bool full, uint32_t *pipes)
{
    r->sessions[port]++;
    if (!take(r, ops, port, HV_S2R_EXTOFF_START, pipes))
        return false;
    if (full)
        for (enum hv_s2r_extoff_step s = HV_S2R_EXTOFF_DISPLAY_OFF; s <= HV_S2R_EXTOFF_LINK_OFF;
             s++)
            if (*pipes && !(r->left_out & 1U << s) && !take(r, ops, port, s, pipes))
                return false;
    return take(r, ops, port, HV_S2R_EXTOFF_IDLE, pipes);
}

void hv_s2r_extoff_run(struct hv_s2r_extoff_result *r, const struct hv_s2r_extoff_ops *ops,
                       uint32_t ports)
{
    bool full = false; /* a port's session 1 was not enough */

    *r = (struct hv_s2r_extoff_result){0};
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++) {
        uint32_t pipes;

        r->off_after[port] = HV_S2R_EXTOFF_STEPS;
        if (!(ports & 1U << port) || !ops->running(ops->ctx, port)) {
            r->end[port] = HV_S2R_EXTOFF_NOT_RUNNING;
            continue;
        }
        if (!ops->pipes(ops->ctx, port, 0)) {
            r->end[port] = HV_S2R_EXTOFF_ALREADY;
            continue;
        }

        for (;;) {
            bool was_full = full;

            if (!session(r, ops, port, full, &pipes)) {
                r->end[port] = HV_S2R_EXTOFF_LOST;
                break;
            }
            if (!pipes) {
                r->end[port] = HV_S2R_EXTOFF_OFF;
                break;
            }
            full = true;
            if (was_full) {
                r->end[port] = HV_S2R_EXTOFF_STILL_ON;
                break;
            }
        }
    }
}
