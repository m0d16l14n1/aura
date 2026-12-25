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
#include "../../afk.h"
#include "../../asc.h"
#include "../../dart.h"
#include "../../dcp.h"
#include "../../dcp_iboot.h"
#include "../../firmware.h"
#include "../../iova.h"
#include "../../rtkit.h"
#include "../../soc.h"
#include "../../utils.h"

#define EXTOFF_WAIT_US 1000000 /* for one message of the display service */
#define EXTOFF_BOOT_US 2000000 /* for a power state of the RTKit handshake */

/*
 * 8: the second 32 MiB from the DART's vm-base.  The boot loader's tables already have an L2
 * table there (dart_setup_pt_region()), with the firmware's own pages at most; the guest's
 * driver maps from the ninth on.
 */
#define EXTOFF_IOVA_START SZ_32M
#define EXTOFF_IOVA_END   (2UL * SZ_32M)

#define PS_ACTUAL_OF(v) (((v) >> 4) & 0xf)
#define PS_TARGET_OF(v) ((v) & 0xf)

#define ASC_CPU_CONTROL_RUN BIT(4)

#define IBOOT_ENDPOINT 0x23
#define IOMFB_ENDPOINT 0x37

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

/* What the AP's link is released with, as Linux's idle-off and its suspend send it */
#define IOMFB_LINK_OFF_ARG 0xaaaa0000

struct iomfb_call {
    char tag[4]; /* last character first */
    u32 in_len;
    u32 out_len;
    u32 in;
} PACKED;

struct ext_port {
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtk;
    dcp_dev_t dcp; /* for dcp_ib_init(), which uses the endpoints' transport of it only */
    bool stopped;  /* aura's stop: nothing of the firmware's is read until the next start */
};

static bool extoff_wanted;
static struct ext_port ext[HV_S2R_EXTOFF_PORTS];

void hv_s2r_extoff_set(bool on)
{
    extoff_wanted = on;
}

static u32 ext_r32(void *ctx, u64 pa)
{
    UNUSED(ctx);
    return read32(pa);
}

static const struct hv_s2r_t8142_io ext_io = {.r32 = ext_r32};

static bool ext_running(void *ctx, unsigned int port)
{
    const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_dispext_windows[port];
    u32 cpu = read32(hv_s2r_t8142_dispext_cpu_word(port));

    UNUSED(ctx);
    /* 6: the domain idles itself down to 4 between messages, where Linux talks to it too */
    if (PS_TARGET_OF(cpu) != 0xf || PS_ACTUAL_OF(cpu) < 4) {
        printf("HV: extoff: dcpext%u: its CPU's power reads 0x%08x: nothing to do\n", port, cpu);
        return false;
    }
    u32 control = read32(w->reg_base + w->offset);
    printf("HV: extoff: dcpext%u: CPU power 0x%08x, control 0x%x, pipes 0x%02x\n", port, cpu,
           control, (hv_s2r_t8142_dispext_pipes(&ext_io) >> (8 * port)) & 0xff);
    return control & ASC_CPU_CONTROL_RUN;
}

static u32 ext_pipes(void *ctx, unsigned int port, u32 wait_us)
{
    u64 timeout = timeout_calculate(wait_us);

    UNUSED(ctx);
    for (;;) {
        bool last = timeout_expired(timeout);
        u32 on = (hv_s2r_t8142_dispext_pipes(&ext_io) >> (8 * port)) & 0xff;

        if (!on || last)
            return on;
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

    snprintf(path, sizeof(path), "/arm-io/dart-dcpext%u", port);
    int sid = ext_stream(path);
    if (sid < 0 || !(p->dart = dart_init_adt_display(path, 0, sid))) {
        printf("HV: extoff: %s stream %d cannot be used\n", path, sid);
        return false;
    }

    u64 base = dart_vm_base(p->dart);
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

/* Whether the firmware still runs, with what it sent meanwhile taken. */
static enum hv_s2r_extoff_answer ext_alive(struct ext_port *p, enum hv_s2r_extoff_answer answer)
{
    struct rtkit_message msg;
    int ret;

    for (unsigned int i = 0; i < 64; i++) {
        ret = rtkit_recv(p->rtk, &msg);
        if (ret < 0)
            return HV_S2R_EXTOFF_GONE;
        if (!ret)
            break;
        printf("HV: extoff: left unanswered: 0x%lx for endpoint 0x%02x\n", msg.msg, msg.ep);
    }
    return answer;
}

static enum hv_s2r_extoff_answer ext_start(struct ext_port *p, unsigned int port)
{
    static const char *const names[HV_S2R_EXTOFF_PORTS] = {"dcpext0", "dcpext1"};
    struct asc_message old;

    if (!p->asc && !ext_open(p, port))
        return HV_S2R_EXTOFF_GONE;
    /* rtkit_idle() turned it off, and the handshake expects it on */
    if (p->stopped)
        asc_i2a_enable(p->asc, true);
    p->stopped = false;
    /* What was sent to the boot loader is no answer to the handshake */
    for (unsigned int i = 0; i < 64 && asc_recv(p->asc, &old); i++)
        printf("HV: extoff: dcpext%u: an old message: 0x%lx for endpoint 0x%x\n", port, old.msg0,
               old.msg1);

    /* 7: a session's own object and buffers, never given back */
    p->rtk = rtkit_init(names[port], p->asc, p->dart, p->iovad, NULL, false);
    if (!p->rtk || !rtkit_boot_timed(p->rtk, EXTOFF_BOOT_US))
        return HV_S2R_EXTOFF_GONE;
    return HV_S2R_EXTOFF_DONE;
}

/* As dcp_shutdown() does with a display the boot loader started */
static enum hv_s2r_extoff_answer ext_display_off(struct ext_port *p)
{
    if (!rtkit_has_endpoint(p->rtk, IBOOT_ENDPOINT))
        return HV_S2R_EXTOFF_NOT_DONE;
    p->dcp.afk = afk_epic_init(p->rtk);
    if (!p->dcp.afk)
        return HV_S2R_EXTOFF_NOT_DONE;

    dcp_iboot_if_t *iboot = dcp_ib_init(&p->dcp);
    if (!iboot)
        return ext_alive(p, HV_S2R_EXTOFF_NOT_DONE);
    int ret = dcp_ib_set_power(iboot, false);
    printf("HV: extoff: display power off: %d\n", ret);
    /* An endpoint that did not stop keeps its interface and its buffers */
    if (dcp_ib_shutdown(iboot) >= 0)
        afk_epic_shutdown(p->dcp.afk);
    return ext_alive(p, ret ? HV_S2R_EXTOFF_NOT_DONE : HV_S2R_EXTOFF_DONE);
}

/*
 * The display service's next message of @type (for MSG: the answer to a call).  Calls the
 * firmware makes of its own are said and not answered: none is known this early.
 */
static enum hv_s2r_extoff_answer ext_iomfb_wait(struct ext_port *p, u32 type)
{
    u64 timeout = timeout_calculate(EXTOFF_WAIT_US);
    struct rtkit_message msg;

    while (!timeout_expired(timeout)) {
        int ret = rtkit_recv(p->rtk, &msg);

        if (ret < 0)
            return HV_S2R_EXTOFF_GONE;
        if (!ret)
            continue;
        if (msg.ep == IOMFB_ENDPOINT && FIELD_GET(IOMFB_TYPE, msg.msg) == type &&
            (type != IOMFB_TYPE_MSG ||
             ((msg.msg & IOMFB_MSG_ACK) &&
              FIELD_GET(IOMFB_MSG_CONTEXT, msg.msg) == IOMFB_CONTEXT_CMD)))
            return HV_S2R_EXTOFF_DONE;
        printf("HV: extoff: not waited for: 0x%lx for endpoint 0x%02x\n", msg.msg, msg.ep);
    }
    printf("HV: extoff: the display service did not send its message %u\n", type);
    return HV_S2R_EXTOFF_NOT_DONE;
}

static enum hv_s2r_extoff_answer ext_link_off(struct ext_port *p)
{
    struct rtkit_buffer shmem = {0};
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
        !rtkit_alloc_buffer(p->rtk, &shmem, IOMFB_SHMEM_SIZE))
        return HV_S2R_EXTOFF_NOT_DONE;

    struct rtkit_message msg = {
        .ep = IOMFB_ENDPOINT,
        .msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_SET_SHMEM) |
               FIELD_PREP(IOMFB_SHMEM_FLAG, IOMFB_SHMEM_FLAG_VALUE) |
               FIELD_PREP(IOMFB_SHMEM_DVA, shmem.dva),
    };
    if (!rtkit_start_ep(p->rtk, IOMFB_ENDPOINT) || !rtkit_send(p->rtk, &msg))
        return ext_alive(p, HV_S2R_EXTOFF_NOT_DONE);
    enum hv_s2r_extoff_answer ret = ext_iomfb_wait(p, IOMFB_TYPE_INITIALIZED);
    if (ret != HV_S2R_EXTOFF_DONE)
        return ret;

    struct iomfb_call *call = shmem.bfr;
    memcpy(call->tag, tag, sizeof(call->tag));
    call->in_len = sizeof(call->in);
    call->out_len = 0;
    call->in = IOMFB_LINK_OFF_ARG;
    sysop("dsb sy");
    msg.msg = FIELD_PREP(IOMFB_TYPE, IOMFB_TYPE_MSG) |
              FIELD_PREP(IOMFB_MSG_CONTEXT, IOMFB_CONTEXT_CMD) | FIELD_PREP(IOMFB_MSG_OFFSET, 0) |
              FIELD_PREP(IOMFB_MSG_LENGTH, sizeof(*call));
    if (!rtkit_send(p->rtk, &msg))
        return ext_alive(p, HV_S2R_EXTOFF_NOT_DONE);
    return ext_iomfb_wait(p, IOMFB_TYPE_MSG);
}

static enum hv_s2r_extoff_answer ext_step(void *ctx, unsigned int port,
                                          enum hv_s2r_extoff_step step)
{
    struct ext_port *p = &ext[port];

    UNUSED(ctx);
    switch (step) {
        case HV_S2R_EXTOFF_START:
            return ext_start(p, port);
        case HV_S2R_EXTOFF_DISPLAY_OFF:
            return ext_display_off(p);
        case HV_S2R_EXTOFF_LINK_OFF:
            return ext_link_off(p);
        case HV_S2R_EXTOFF_IDLE:
            /* 4: rtkit_idle() stops the CPU only once it idles */
            if (!rtkit_idle(p->rtk))
                return HV_S2R_EXTOFF_GONE;
            p->stopped = true;
            return HV_S2R_EXTOFF_DONE;
        default:
            return HV_S2R_EXTOFF_NOT_DONE;
    }
}

static const char *ext_step_name(enum hv_s2r_extoff_step step)
{
    static const char *const names[] = {"start", "display off", "link off", "idle", "no step"};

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
    static const char *const ends[] = {"not running", "its pipes were off", "off",
                                       "stopped, its pipes still on", "lost"};
    const struct hv_s2r_extoff_ops ops = {
        .running = ext_running, .pipes = ext_pipes, .step = ext_step, .note = ext_note};
    struct hv_s2r_extoff_result r;
    u32 ports = 0;

    if (!extoff_wanted || chip_id != T8142)
        return;
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++)
        if (ext_window_ok(port))
            ports |= BIT(port);

    /* 5: a hang from here on is told by the log ending with the next line */
    printf("HV: extoff: the external display coprocessors, ports 0x%x, firmware %s\n", ports,
           os_firmware.string);
    winmu_log_save("before the external display coprocessors are stopped");

    u64 start = get_ticks();
    hv_s2r_extoff_run(&r, &ops, ports);
    for (unsigned int port = 0; port < HV_S2R_EXTOFF_PORTS; port++)
        printf("HV: extoff: dcpext%u: %s, after %s, %u sessions\n", port, ends[r.end[port]],
               ext_step_name(r.off_after[port]), r.sessions[port]);
    printf("HV: extoff: domains on now 0x%04x, %lu us\n", hv_s2r_t8142_dispext_pipes(&ext_io),
           ticks_to_usecs(get_ticks() - start));
}
