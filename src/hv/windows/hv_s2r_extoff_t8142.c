/* SPDX-License-Identifier: MIT */
/*
 * The M5's external display coprocessors put to rest before Windows starts.  See
 * hv_s2r_extoff.h for the order and for what can go wrong here.
 *
 * The messages and the call are those of the Linux display driver for this Mac
 * (drivers/gpu/drm/apple: iomfb.h, iomfb.c, dcp.c, GPL-2.0-only OR MIT).
 */

#include "../../../build/build_cfg.h"

#include "hv_s2r_extoff.h"
#include "hv_s2r_t8142_dispext.h"
#include "string.h"
#include "winmu_log.h"

#include "../../adt.h"
#include "../../asc.h"
#include "../../dart.h"
#include "../../firmware.h"
#include "../../iova.h"
#include "../../memory.h"
#include "../../rtkit.h"
#include "../../soc.h"
#include "../../utils.h"

#define EXTOFF_WAIT_US  1000000 /* for one message of the display service */
#define EXTOFF_BOOT_US  2000000 /* for a power state of the RTKit handshake */
#define EXTOFF_QUIET_US 5000    /* 11: nothing sent for this long, as Linux waits */
#define EXTOFF_SERVE_US 100000  /* 11: at most */

/*
 * 8: the second 32 MiB from the DART's vm-base.  The boot loader's tables already have an L2
 * table there (dart_setup_pt_region()), with the firmware's own pages at most; the guest's
 * driver maps from the ninth on.
 */
#define EXTOFF_IOVA_START SZ_32M
#define EXTOFF_IOVA_END   (2UL * SZ_32M)

#define PS_TARGET_OF(v) ((v) & 0xf)
#define PS_ACTUAL_OF(v) (((v) >> 4) & 0xf)
#define PS_AUTO         BIT(28)

#define ASC_CPU_CONTROL_RUN BIT(4)

#define CACHE_LINE 64

#define REMOTE_ALLOC_ENDPOINT 0x2d
#define IOMFB_ENDPOINT        0x37

/* Linux's iomfb.h */
#define IOMFB_TYPE             GENMASK(3, 0)
#define IOMFB_TYPE_SET_SHMEM   0
#define IOMFB_TYPE_INITIALIZED 1
#define IOMFB_TYPE_MSG         2
#define IOMFB_SHMEM_FLAG       GENMASK(7, 4)
#define IOMFB_SHMEM_FLAG_VALUE 4
#define IOMFB_SHMEM_DVA        GENMASK(63, 16)
#define IOMFB_MSG_ACK          BIT(6)
#define IOMFB_MSG_CONTEXT      GENMASK(11, 8)
#define IOMFB_MSG_OFFSET       GENMASK(31, 16)
#define IOMFB_MSG_LENGTH       GENMASK(63, 32)
#define IOMFB_CONTEXT_CMD      2 /* its packets start at the shared memory's */
#define IOMFB_SHMEM_SIZE       0x100000
#define IOMFB_AREA_SIZE        0x8000

/* What the AP's link is released with, as Linux's idle-off and its suspend send it */
#define IOMFB_LINK_OFF_ARG 0xaaaa0000

struct iomfb_header {
    char tag[4]; /* last character first */
    u32 in_len;
    u32 out_len;
} PACKED;

struct ext_port {
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtk;
    bool live;                  /* between the handshake and the idle */
    struct rtkit_buffer shmem;  /* the display service's */
    bool initialized, released; /* its answers to that, and to the release */
};

static u8 extoff_how[HV_S2R_EXTOFF_PORTS];
static struct ext_port ext[HV_S2R_EXTOFF_PORTS];

void hv_s2r_extoff_set(const char *val)
{
    if (!hv_s2r_extoff_parse(val, extoff_how))
        printf("HV: extoff: not two of the digits 0 to 2: left off\n");
}

static u32 ext_r32(void *ctx, u64 pa)
{
    UNUSED(ctx);
    return read32(pa);
}

static void ext_w32(void *ctx, u64 pa, u32 val)
{
    UNUSED(ctx);
    write32(pa, val);
}

static void ext_delay(void *ctx, u32 us)
{
    UNUSED(ctx);
    udelay(us);
}

/* For hv_s2r_t8142_dispext.c only: it writes the port's own words, never the pipes' (10). */
static const struct hv_s2r_t8142_io ext_io = {
    .r32 = ext_r32, .w32 = ext_w32, .delay_us = ext_delay};

static bool ext_running(void *ctx, unsigned int port)
{
    const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_dispext_windows[port];
    u32 cpu = read32(hv_s2r_t8142_dispext_cpu_word(port));

    UNUSED(ctx);
    /* 6: an idle domain that wakes for an access (AUTO) reads 4 at the least */
    if (PS_TARGET_OF(cpu) != 0xf ||
        !(PS_ACTUAL_OF(cpu) == 0xf || ((cpu & PS_AUTO) && PS_ACTUAL_OF(cpu) >= 4))) {
        printf("HV: extoff: dcpext%u: its CPU's power reads 0x%08x: nothing to do\n", port, cpu);
        return false;
    }
    u32 control = read32(w->reg_base + w->offset);
    printf("HV: extoff: dcpext%u: CPU power 0x%08x, control 0x%x, pipes 0x%02x\n", port, cpu,
           control, (hv_s2r_t8142_dispext_pipes(&ext_io) >> (8 * port)) & 0xff);
    return control & ASC_CPU_CONTROL_RUN;
}

/* The calls, D001 and on, Linux's driver for this firmware answers with a one: "it is there". */
static bool iomfb_says_yes(const char tag[4])
{
    static const u32 yes[] = {1, 107, 108, 109, 110, 112, 413, 415, 552, 561, 563, 565, 567};
    u32 number = (tag[2] - '0') * 100 + (tag[1] - '0') * 10 + (tag[0] - '0');

    for (unsigned int i = 0; i < ARRAY_SIZE(yes); i++)
        if (tag[3] == 'D' && number == yes[i])
            return true;
    return false;
}

/* 11: a call of the firmware's, answered in its own context. */
static void ext_answer(struct ext_port *p, u64 msg)
{
    /* where the shared memory has the firmware's packets, by context (0: it sends none there) */
    static const u32 areas[] = {0x60000, 0x40000, 0, 0x40000, 0x68000, 0x48000, 0, 0x48000};
    u32 context = FIELD_GET(IOMFB_MSG_CONTEXT, msg);
    u32 offset = FIELD_GET(IOMFB_MSG_OFFSET, msg);
    u32 length = FIELD_GET(IOMFB_MSG_LENGTH, msg);
    struct iomfb_header call;

    if (context >= ARRAY_SIZE(areas) || !areas[context] || length < sizeof(call) ||
        offset >= IOMFB_AREA_SIZE || length > IOMFB_AREA_SIZE - offset) {
        printf("HV: extoff: a call that cannot be read: 0x%lx\n", msg);
        return;
    }

    void *packet = p->shmem.bfr + areas[context] + offset;
    u32 into = offset & (CACHE_LINE - 1);
    dc_ivac_range(packet - into, length + into); /* 12: from the start of a line */
    sysop("dsb sy");
    memcpy(&call, packet, sizeof(call));
    if ((u64)sizeof(call) + call.in_len + call.out_len > length) {
        printf("HV: extoff: a call longer than its packet: %u, %u of %u\n", call.in_len,
               call.out_len, length);
        return;
    }
    if (call.out_len) {
        u8 *out = packet + sizeof(call) + call.in_len;

        memset(out, 0, call.out_len);
        out[0] = iomfb_says_yes(call.tag);
        dc_cvac_range(out, call.out_len);
        sysop("dsb sy");
    }

    struct rtkit_message ack = {
        .ep = IOMFB_ENDPOINT,
        .msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_MSG) | FIELD_PREP(IOMFB_MSG_CONTEXT, context) |
               IOMFB_MSG_ACK,
    };
    bool sent = rtkit_send(p->rtk, &ack);
    printf("HV: extoff: its call %c%c%c%c (%u, %u) in context %u: %s\n", call.tag[3], call.tag[2],
           call.tag[1], call.tag[0], call.in_len, call.out_len, context,
           sent ? "answered" : "the answer was not sent");
}

static void ext_message(struct ext_port *p, const struct rtkit_message *msg)
{
    if (msg->ep == IOMFB_ENDPOINT && p->shmem.bfr) {
        switch (FIELD_GET(IOMFB_TYPE, msg->msg)) {
            case IOMFB_TYPE_INITIALIZED:
                p->initialized = true;
                return;
            case IOMFB_TYPE_MSG:
                if (!(msg->msg & IOMFB_MSG_ACK)) {
                    ext_answer(p, msg->msg);
                    return;
                }
                if (FIELD_GET(IOMFB_MSG_CONTEXT, msg->msg) == IOMFB_CONTEXT_CMD) {
                    p->released = true;
                    return;
                }
        }
    }
    printf("HV: extoff: left unanswered: 0x%lx for endpoint 0x%02x\n", msg->msg, msg->ep);
}

/*
 * Takes and answers what the firmware sends until @until is set, or without one until it has
 * been quiet for a while (11).  NOT_DONE: neither within @wait_us.
 */
static enum hv_s2r_extoff_answer ext_serve(struct ext_port *p, const bool *until, u32 wait_us)
{
    u64 timeout = timeout_calculate(wait_us), quiet = timeout_calculate(EXTOFF_QUIET_US);
    struct rtkit_message msg;

    for (;;) {
        int ret = rtkit_recv(p->rtk, &msg);

        if (ret < 0)
            return HV_S2R_EXTOFF_GONE;
        if (ret) {
            ext_message(p, &msg);
            quiet = timeout_calculate(EXTOFF_QUIET_US);
        }
        if (until ? *until : timeout_expired(quiet))
            return HV_S2R_EXTOFF_DONE;
        if (timeout_expired(timeout))
            return HV_S2R_EXTOFF_NOT_DONE;
    }
}

static u32 ext_pipes(void *ctx, unsigned int port, u32 wait_us)
{
    u64 timeout = timeout_calculate(wait_us);
    struct ext_port *p = &ext[port];

    UNUSED(ctx);
    for (;;) {
        bool last = timeout_expired(timeout);
        u32 on = (hv_s2r_t8142_dispext_pipes(&ext_io) >> (8 * port)) & 0xff;

        if (!on || last)
            return on;
        /* 11: a firmware that went away meanwhile is told by the next step */
        if (p->live)
            ext_serve(p, NULL, EXTOFF_QUIET_US);
        else
            udelay(10);
    }
}

/* The stream the firmware's own pages are mapped for: the DART's mapper node has it. */
static int ext_stream(const char *dart_path)
{
    int node = adt_path_offset(adt, dart_path);
    u32 sid;

    if (node < 0)
        return -1;
    ADT_FOREACH_CHILD(adt, node)
    {
        if (adt_is_compatible(adt, node, "iommu-mapper") &&
            ADT_GETPROP(adt, node, "reg", &sid) >= 0 && sid < 256)
            return sid;
    }
    return -1;
}

static bool ext_open(struct ext_port *p, unsigned int port)
{
    char path[32];
    u64 base;

    snprintf(path, sizeof(path), "/arm-io/dart-dcpext%u", port);
    int sid = ext_stream(path);
    if (sid < 0 || !(p->dart = dart_init_adt_display(path, 0, sid))) {
        printf("HV: extoff: %s stream %d cannot be used\n", path, sid);
        return false;
    }

    /*
     * The firmware is given whole addresses.  On a locked stream dart_vm_base() leaves out the
     * bits above the tables' reach, which the maps ignore: take them from the ADT.
     */
    if (ADT_GETPROP(adt, adt_path_offset(adt, path), "vm-base", &base) < 0) {
        printf("HV: extoff: %s does not say where its pages start\n", path);
        return false;
    }
    p->iovad = iovad_init(base + EXTOFF_IOVA_START, base + EXTOFF_IOVA_END);
    if (!p->iovad)
        return false;
    /* 8 */
    unsigned int taken = 0;
    for (u64 iova = base + EXTOFF_IOVA_START; iova < base + EXTOFF_IOVA_END; iova += SZ_16K) {
        if (!dart_translate_silent(p->dart, iova))
            continue;
        if (!iova_reserve(p->iovad, iova, SZ_16K))
            return false;
        taken++;
    }

    snprintf(path, sizeof(path), "/arm-io/dcpext%u", port);
    p->asc = asc_init(path);
    printf("HV: extoff: dcpext%u: stream %d from 0x%lx, %u of its pages in aura's range\n", port,
           sid, base, taken);
    return p->asc;
}

static enum hv_s2r_extoff_answer ext_start(struct ext_port *p, unsigned int port)
{
    static const char *const names[HV_S2R_EXTOFF_PORTS] = {"dcpext0", "dcpext1"};
    struct asc_message old;

    if (!ext_open(p, port))
        return HV_S2R_EXTOFF_NOT_DONE;
    /* 7: never given back */
    p->rtk = rtkit_init(names[port], p->asc, p->dart, p->iovad, NULL, false);
    if (!p->rtk)
        return HV_S2R_EXTOFF_NOT_DONE;

    /* What was sent to the boot loader is no answer to the handshake */
    for (unsigned int i = 0; i < 64 && asc_recv(p->asc, &old); i++)
        printf("HV: extoff: dcpext%u: an old message: 0x%lx for endpoint 0x%x\n", port, old.msg0,
               old.msg1);
    p->live = rtkit_boot_timed(p->rtk, EXTOFF_BOOT_US);
    return p->live ? HV_S2R_EXTOFF_DONE : HV_S2R_EXTOFF_GONE;
}

static enum hv_s2r_extoff_answer ext_release(struct ext_port *p)
{
    enum hv_s2r_extoff_answer ret;
    const char *tag;

    /* As kboot.c names it to Linux.  A call it does not know crashes it: only what Linux drives. */
    switch (os_firmware.version) {
        case V27_0:
            tag = "005A";
            break;
        case V27_2:
            tag = "055A";
            break;
        default:
            printf("HV: extoff: no call known for firmware %s\n", os_firmware.string);
            return HV_S2R_EXTOFF_NOT_DONE;
    }
    if (!rtkit_has_endpoint(p->rtk, IOMFB_ENDPOINT) ||
        !rtkit_alloc_buffer(p->rtk, &p->shmem, IOMFB_SHMEM_SIZE))
        return HV_S2R_EXTOFF_NOT_DONE;
    dc_cvac_range(p->shmem.bfr, p->shmem.sz); /* 12: its zeroes */
    sysop("dsb sy");

    struct rtkit_message msg = {
        .ep = IOMFB_ENDPOINT,
        .msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_SET_SHMEM) |
               FIELD_PREP(IOMFB_SHMEM_FLAG, IOMFB_SHMEM_FLAG_VALUE) |
               FIELD_PREP(IOMFB_SHMEM_DVA, p->shmem.dva),
    };
    /* The display service wants the allocator's endpoint started before its own */
    if (rtkit_has_endpoint(p->rtk, REMOTE_ALLOC_ENDPOINT) &&
        !rtkit_start_ep(p->rtk, REMOTE_ALLOC_ENDPOINT))
        return HV_S2R_EXTOFF_NOT_DONE;
    if (!rtkit_start_ep(p->rtk, IOMFB_ENDPOINT) || !rtkit_send(p->rtk, &msg))
        return HV_S2R_EXTOFF_NOT_DONE;
    ret = ext_serve(p, &p->initialized, EXTOFF_WAIT_US);
    if (ret != HV_S2R_EXTOFF_DONE) {
        printf("HV: extoff: the display service did not take its memory\n");
        return ret;
    }

    struct {
        struct iomfb_header header;
        u32 in;
    } PACKED call = {.header = {.in_len = sizeof(call.in)}, .in = IOMFB_LINK_OFF_ARG};
    memcpy(call.header.tag, tag, sizeof(call.header.tag));
    memcpy(p->shmem.bfr, &call, sizeof(call));
    dc_cvac_range(p->shmem.bfr, sizeof(call));
    sysop("dsb sy");
    msg.msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_MSG) |
              FIELD_PREP(IOMFB_MSG_CONTEXT, IOMFB_CONTEXT_CMD) | FIELD_PREP(IOMFB_MSG_OFFSET, 0) |
              FIELD_PREP(IOMFB_MSG_LENGTH, sizeof(call));
    if (!rtkit_send(p->rtk, &msg))
        return HV_S2R_EXTOFF_NOT_DONE;
    ret = ext_serve(p, &p->released, EXTOFF_WAIT_US);
    if (ret == HV_S2R_EXTOFF_NOT_DONE)
        printf("HV: extoff: the release was not answered\n");
    return ret;
}

static enum hv_s2r_extoff_answer ext_idle(struct ext_port *p)
{
    enum hv_s2r_extoff_answer ret = ext_serve(p, NULL, EXTOFF_SERVE_US); /* 11 */

    p->live = false;
    if (ret == HV_S2R_EXTOFF_GONE)
        return ret;
    if (ret != HV_S2R_EXTOFF_DONE)
        printf("HV: extoff: the firmware is not quiet\n");
    /* 4: stops the CPU only once it idles */
    if (rtkit_idle(p->rtk))
        return HV_S2R_EXTOFF_DONE;
    asc_i2a_enable(p->asc, true); /* rtkit_idle() can end with it off, and the CPU runs on */
    return HV_S2R_EXTOFF_GONE;
}

static enum hv_s2r_extoff_answer ext_cycle(unsigned int port)
{
    struct hv_s2r_t8142_dispext d;

    printf("HV: extoff: dcpext%u: its power words are lowered next\n", port);
    winmu_log_save("before an external display coprocessor's power words are lowered"); /* 5 */
    int ret = hv_s2r_t8142_dispext_cycle(&d, &ext_io, port);
    printf("HV: extoff: dcpext%u: with its power words down: pipes 0x%02x; CPU stuck 0x%x, ADMA "
           "stuck 0x%x, %u words late\n",
           port, d.pipes >> (8 * port), d.stuck, d.adma_stuck, d.late);
    return ret ? HV_S2R_EXTOFF_NOT_DONE : HV_S2R_EXTOFF_DONE;
}

static enum hv_s2r_extoff_answer ext_step(void *ctx, unsigned int port,
                                          enum hv_s2r_extoff_step step)
{
    struct ext_port *p = &ext[port];

    UNUSED(ctx);
    switch (step) {
        case HV_S2R_EXTOFF_START:
            return ext_start(p, port);
        case HV_S2R_EXTOFF_RELEASE:
            return ext_release(p);
        case HV_S2R_EXTOFF_IDLE:
            return ext_idle(p);
        case HV_S2R_EXTOFF_CYCLE:
            return ext_cycle(port);
        default:
            return HV_S2R_EXTOFF_NOT_DONE;
    }
}

static const char *ext_step_name(enum hv_s2r_extoff_step step)
{
    static const char *const names[] = {"start", "release", "idle", "power cycle", "no step"};

    return names[min(step, ARRAY_SIZE(names) - 1)];
}

static void ext_note(void *ctx, unsigned int port, enum hv_s2r_extoff_step step,
                     enum hv_s2r_extoff_answer answer, u32 pipes)
{
    static const char *const answers[] = {"done", "not done", "the firmware is gone"};

    UNUSED(ctx);
    printf("HV: extoff: dcpext%u: %s: %s; pipes 0x%02x, CPU power 0x%08x\n", port,
           ext_step_name(step), answers[answer], pipes,
           read32(hv_s2r_t8142_dispext_cpu_word(port)));
}

/* The table's window of the port's ASC is this machine's */
static bool ext_window_ok(unsigned int port)
{
    const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_dispext_windows[port];
    int path[8];
    u64 base, size;

    if (adt_path_offset_trace(adt, w->node, path) < 0 ||
        adt_get_reg(adt, path, "reg", w->idx, &base, &size) < 0)
        return false;
    return base == w->reg_base && size >= w->offset + w->size;
}

void hv_s2r_extoff_boot(void)
{
    static const char *const ends[] = {"left as it was",
                                       "not running",
                                       "its pipes were off",
                                       "off",
                                       "stopped, its pipes still on",
                                       "lost"};
    const struct hv_s2r_extoff_ops ops = {
        .running = ext_running, .pipes = ext_pipes, .step = ext_step, .note = ext_note};
    struct hv_s2r_extoff_result r;
    bool any = false;

    if (chip_id != T8142)
        return;
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++) {
        if (extoff_how[port] != HV_S2R_EXTOFF_LEAVE && !ext_window_ok(port)) {
            printf("HV: extoff: dcpext%u is not where it is expected\n", port);
            extoff_how[port] = HV_S2R_EXTOFF_LEAVE;
        }
        any |= extoff_how[port] != HV_S2R_EXTOFF_LEAVE;
    }
    if (!any)
        return;

    /* 5: a hang from here on is told by the log ending with the next line */
    printf("HV: extoff: the external display coprocessors, as %u%u, firmware %s\n", extoff_how[0],
           extoff_how[1], os_firmware.string);
    winmu_log_save("before the external display coprocessors are stopped");

    u64 start = get_ticks();
    hv_s2r_extoff_run(&r, &ops, extoff_how);
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++)
        printf("HV: extoff: dcpext%u: %s, after %s\n", port, ends[r.end[port]],
               ext_step_name(r.off_after[port]));
    printf("HV: extoff: domains on now 0x%04x, %lu us\n", hv_s2r_t8142_dispext_pipes(&ext_io),
           ticks_to_usecs(get_ticks() - start));
}
