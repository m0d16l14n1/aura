/* SPDX-License-Identifier: MIT */
/* The order of the external display coprocessors' power-down.  See hv_s2r_extoff.h. */

#include "hv_s2r_extoff.h"

bool hv_s2r_extoff_parse(const char *val, uint8_t how[HV_S2R_EXTOFF_PORTS])
{
    uint8_t got[HV_S2R_EXTOFF_PORTS];

    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++)
        how[port] = HV_S2R_EXTOFF_LEAVE;
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++) {
        if (val[port] < '0' || val[port] >= '0' + HV_S2R_EXTOFF_HOWS)
            return false;
        got[port] = val[port] - '0';
    }
    if (val[HV_S2R_EXTOFF_PORTS] != '\0' && val[HV_S2R_EXTOFF_PORTS] != '\n')
        return false;
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++)
        how[port] = got[port];
    return true;
}

static enum hv_s2r_extoff_end run_port(struct hv_s2r_extoff_result *r,
                                       const struct hv_s2r_extoff_ops *ops, unsigned int port,
                                       uint8_t how)
{
    uint32_t pipes;

    if (how == HV_S2R_EXTOFF_LEAVE)
        return HV_S2R_EXTOFF_LEFT;
    if (!ops->running(ops->ctx, port))
        return HV_S2R_EXTOFF_NOT_RUNNING;
    pipes = ops->pipes(ops->ctx, port, 0);
    if (!pipes)
        return HV_S2R_EXTOFF_ALREADY;

    for (enum hv_s2r_extoff_step step = 0; step < HV_S2R_EXTOFF_STEPS; step++) {
        enum hv_s2r_extoff_answer answer;

        if (step == HV_S2R_EXTOFF_RELEASE && how != HV_S2R_EXTOFF_RELEASED)
            continue;
        if (step == HV_S2R_EXTOFF_CYCLE && !pipes)
            break;
        answer = ops->step(ops->ctx, port, step);
        /* The start raises pipes, if anything: no wait for them to go off. */
        pipes =
            ops->pipes(ops->ctx, port, step == HV_S2R_EXTOFF_START ? 0 : HV_S2R_EXTOFF_SETTLE_US);
        ops->note(ops->ctx, port, step, answer, pipes);

        if (pipes)
            r->off_after[port] = HV_S2R_EXTOFF_STEPS; /* also when an earlier step had them off */
        else if (r->off_after[port] == HV_S2R_EXTOFF_STEPS)
            r->off_after[port] = step;
        if (answer == HV_S2R_EXTOFF_GONE)
            return HV_S2R_EXTOFF_LOST;
        if (answer == HV_S2R_EXTOFF_NOT_DONE && step == HV_S2R_EXTOFF_START)
            return HV_S2R_EXTOFF_LEFT; /* 2 */
    }
    return pipes ? HV_S2R_EXTOFF_STILL_ON : HV_S2R_EXTOFF_OFF;
}

void hv_s2r_extoff_run(struct hv_s2r_extoff_result *r, const struct hv_s2r_extoff_ops *ops,
                       const uint8_t how[HV_S2R_EXTOFF_PORTS])
{
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++) {
        r->off_after[port] = HV_S2R_EXTOFF_STEPS;
        r->end[port] = run_port(r, ops, port, how[port]);
    }
}
