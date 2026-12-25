/* SPDX-License-Identifier: MIT */
/* The PMP across a sleep of the SoC: see hv_s2r_pmp.h for the list of failures. */

#include "hv_s2r_pmp.h"

#define PMP_MSG(type, low) (((uint64_t)(type) << HV_S2R_ANS_TYPE_SHIFT) | (uint64_t)(low))

/* 5 */
static bool pmp_drain(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io)
{
    const struct hv_s2r_ans_io *r = io->rtkit;

    for (unsigned int i = 0; i < 16; i++) {
        if (hv_s2r_ans_drain(&s->rtkit, r))
            return true;
        if (r->faulted(r->ctx) || !s->rtkit.other || s->rtkit.other_ep == HV_S2R_ANS_EP_MGMT ||
            s->rtkit.other_ep >= HV_S2R_PMP_EP_APP ||
            !io->handle(r->ctx, s->rtkit.other_msg, s->rtkit.other_ep))
            return false;
    }
    return false;
}

enum hv_s2r_pmp_check hv_s2r_pmp_check(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io,
                                       bool owned, bool given_up, bool first)
{
    const struct hv_s2r_ans_io *r = io->rtkit;
    uint32_t control;

    s->rtkit.checked = false; /* a refusal takes back an earlier OK */
    if (first)
        s->sigs = false;
    s->given_up = given_up;
    if (given_up) {
        s->rtkit.stopped = false;
        return HV_S2R_PMP_GIVEN_UP; /* 2 */
    }
    if (!owned)
        return HV_S2R_PMP_NOT_OWNED; /* 1 */
    if (!r->powered(r->ctx))
        return HV_S2R_PMP_OFF; /* 3 */

    control = r->cpu_r32(r->ctx, HV_S2R_ANS_CPU_CONTROL);
    if (r->faulted(r->ctx))
        return HV_S2R_PMP_FAULT; /* 6 */
    s->control = control;
    if (!(control & HV_S2R_ANS_CPU_CONTROL_RUN))
        return HV_S2R_PMP_NOT_RUNNING; /* 4 */
    if (!pmp_drain(s, io))
        return r->faulted(r->ctx) ? HV_S2R_PMP_FAULT : HV_S2R_PMP_BUSY; /* 5 */

    if (first) {
        s->dart_sig = io->dart_sig(r->ctx);
        s->sram_sig = io->sram_sig(r->ctx);
        if (r->faulted(r->ctx))
            return HV_S2R_PMP_FAULT;
        s->sigs = true;
    } else if (!s->sigs) {
        return HV_S2R_PMP_NOT_OWNED; /* a second check with no first: nothing to compare to */
    }

    hv_s2r_ans_arm(&s->rtkit);
    return HV_S2R_PMP_OK;
}

void hv_s2r_pmp_stop(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io)
{
    if (s->given_up)
        return;                            /* 2: stopped since the wake that gave it up */
    hv_s2r_ans_stop(&s->rtkit, io->rtkit); /* 7 */
}

/* 12: the end of a stop again, for a firmware that may be half up */
static enum hv_s2r_pmp_wake pmp_give_up(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io,
                                        enum hv_s2r_pmp_wake why, bool started)
{
    if (started) {
        const struct hv_s2r_ans_io *r = io->rtkit;

        r->recv_enable(r->ctx, false);
        for (int i = 0; i < 2; i++) {
            uint32_t control = r->cpu_r32(r->ctx, HV_S2R_ANS_CPU_CONTROL);
            r->cpu_w32(r->ctx, HV_S2R_ANS_CPU_CONTROL, control & ~HV_S2R_ANS_CPU_CONTROL_RUN);
        }
    }
    s->wake = why;
    return why;
}

static void pmp_tick(struct hv_s2r_pmp *s, const struct hv_s2r_ans_io *r)
{
    r->delay_us(r->ctx, HV_S2R_ANS_POLL_US);
    s->wake_us += HV_S2R_ANS_POLL_US;
}

/* Room, then the message; inside the one deadline */
static enum hv_s2r_pmp_wake pmp_send(struct hv_s2r_pmp *s, const struct hv_s2r_ans_io *r,
                                     uint64_t msg)
{
    while (!r->can_send(r->ctx)) {
        if (r->faulted(r->ctx))
            return HV_S2R_PMP_WAKE_FAULT;
        if (s->wake_us >= HV_S2R_PMP_WAKE_US)
            return HV_S2R_PMP_WAKE_ROOM;
        pmp_tick(s, r);
    }
    return r->send(r->ctx, msg, HV_S2R_ANS_EP_MGMT) ? HV_S2R_PMP_WOKE : HV_S2R_PMP_WAKE_SEND;
}

/* The warm half of Linux's management endpoint (rtkit.c): 12, 13 */
static enum hv_s2r_pmp_wake pmp_mgmt(struct hv_s2r_pmp *s, const struct hv_s2r_ans_io *r,
                                     uint64_t msg)
{
    uint32_t type = HV_S2R_ANS_TYPE(msg);

    if (type == HV_S2R_PMP_HELLO) {
        uint32_t min = (uint32_t)(msg & 0xffff), max = (uint32_t)((msg >> 16) & 0xffff);
        uint32_t ver = max < HV_S2R_PMP_VERSION ? max : HV_S2R_PMP_VERSION;

        if (ver < min)
            return HV_S2R_PMP_WAKE_HELLO;
        s->hello = true;
        s->version = ver;
        return pmp_send(s, r, PMP_MSG(HV_S2R_PMP_HELLO_ACK, ((uint64_t)ver << 16) | ver));
    }
    if (type == HV_S2R_PMP_EPMAP) {
        uint64_t base = (msg >> 32) & 0x7, bitmap = msg & 0xffffffffULL;
        bool last = msg & HV_S2R_PMP_EPMAP_LAST;
        /* echoed, no endpoint started; the parts before the last get bit 1 too, as macOS's */
        uint64_t reply =
            PMP_MSG(HV_S2R_PMP_EPMAP, base << 32) |
            (last ? HV_S2R_PMP_EPMAP_LAST | bitmap : HV_S2R_PMP_EPMAP_MORE | bitmap | (1ULL << 1));

        s->epmap_parts++;
        if (last)
            s->epmap_done = true;
        return pmp_send(s, r, reply);
    }
    if (type == HV_S2R_ANS_IOP_PWR_ACK) {
        s->iop_state = HV_S2R_ANS_STATE(msg); /* 13: kept until the map is done */
        if ((s->iop_state & 0xff) == HV_S2R_PMP_PWR_ON)
            s->iop_acked = true;
    } else if (type == HV_S2R_ANS_AP_PWR && s->ap_sent) {
        s->ap_state = HV_S2R_ANS_STATE(msg); /* 13: one from before the request is not the answer */
    }
    return HV_S2R_PMP_WOKE;
}

enum hv_s2r_pmp_wake hv_s2r_pmp_woke(struct hv_s2r_pmp *s, const struct hv_s2r_pmp_io *io)
{
    const struct hv_s2r_ans_io *r = io->rtkit;
    enum hv_s2r_pmp_wake e;
    uint64_t msg;
    uint32_t ep, control;

    s->hello = s->epmap_done = s->iop_acked = s->ap_sent = false;
    s->version = s->epmap_parts = s->iop_state = s->ap_state = 0;
    s->wake_us = s->seen = s->handled = 0;
    if (!s->rtkit.stopped) {
        s->wake = HV_S2R_PMP_WAKE_NOT_STOPPED; /* 8 */
        return s->wake;
    }
    s->rtkit.stopped = false;
    s->rtkit.woke_off = !r->powered(r->ctx);
    if (s->rtkit.woke_off) {
        s->sigs = false;
        s->wake = HV_S2R_PMP_WAKE_OFF; /* 9: nothing touched behind it */
        return s->wake;
    }

    if (!io->dapf_replay(r->ctx)) {
        s->sigs = false;
        return pmp_give_up(s, io, HV_S2R_PMP_WAKE_DAPF, false); /* 10 */
    }
    /* 11: reads only, before anything is started */
    bool dart_ok = s->sigs && io->dart_sig(r->ctx) == s->dart_sig;
    if (r->faulted(r->ctx)) {
        s->sigs = false;
        return pmp_give_up(s, io, HV_S2R_PMP_WAKE_FAULT, false);
    }
    bool sram_ok = dart_ok && io->sram_sig(r->ctx) == s->sram_sig;

    s->sigs = false; /* this try's; the next sleep takes its own */
    if (r->faulted(r->ctx))
        return pmp_give_up(s, io, HV_S2R_PMP_WAKE_FAULT, false);
    if (!dart_ok)
        return pmp_give_up(s, io, HV_S2R_PMP_WAKE_DART, false);
    if (!sram_ok)
        return pmp_give_up(s, io, HV_S2R_PMP_WAKE_SRAM, false);

    /* Linux's apple_rtkit_warm_restart(): receive on, then RUN */
    r->recv_enable(r->ctx, true);
    control = r->cpu_r32(r->ctx, HV_S2R_ANS_CPU_CONTROL);
    r->cpu_w32(r->ctx, HV_S2R_ANS_CPU_CONTROL, control | HV_S2R_ANS_CPU_CONTROL_RUN);

    for (;;) {
        for (unsigned int i = 0; i < 64 && r->can_recv(r->ctx) && r->recv(r->ctx, &msg, &ep); i++) {
            if (r->faulted(r->ctx))
                return pmp_give_up(s, io, HV_S2R_PMP_WAKE_FAULT, true);
            s->seen++;
            if (ep == HV_S2R_ANS_EP_MGMT) {
                e = pmp_mgmt(s, r, msg);
            } else {
                s->handled++; /* 14 */
                e = io->handle(r->ctx, msg, ep) ? HV_S2R_PMP_WOKE : HV_S2R_PMP_WAKE_CRASHED;
            }
            if (e != HV_S2R_PMP_WOKE)
                return pmp_give_up(s, io, e, true);
            if (s->ap_sent && s->ap_state == HV_S2R_PMP_PWR_ON) {
                s->wake = HV_S2R_PMP_WOKE; /* 15 */
                return s->wake;
            }
        }
        if (r->faulted(r->ctx))
            return pmp_give_up(s, io, HV_S2R_PMP_WAKE_FAULT, true);
        /* 13: Linux's apple_rtkit_boot(): the map, then the IOP's acknowledgment, then AP ON */
        if (s->epmap_done && s->iop_acked && !s->ap_sent) {
            e = pmp_send(s, r, PMP_MSG(HV_S2R_ANS_AP_PWR, HV_S2R_PMP_PWR_ON));
            if (e != HV_S2R_PMP_WOKE)
                return pmp_give_up(s, io, e, true);
            s->ap_sent = true;
        }
        if (s->wake_us >= HV_S2R_PMP_WAKE_US)
            return pmp_give_up(s, io, HV_S2R_PMP_WAKE_TIMEOUT, true); /* 12 */
        pmp_tick(s, r);
    }
}
