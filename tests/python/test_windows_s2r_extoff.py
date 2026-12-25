# SPDX-License-Identifier: MIT
"""The external display coprocessors put to rest before Windows starts
(src/hv/windows/hv_s2r_extoff.h), simulated.

Behind the ops is a firmware that goes away at a chosen step, does not have a chosen step, and
takes its power domains down at a chosen one.  Every pair of such firmwares is run, and the rules
of the header's list of failures are checked for each call.  Nothing here touches hardware.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hv_s2r_extoff.h"

#define START HV_S2R_EXTOFF_START
#define DISP  HV_S2R_EXTOFF_DISPLAY_OFF
#define LINK  HV_S2R_EXTOFF_LINK_OFF
#define IDLE  HV_S2R_EXTOFF_IDLE
#define STEPS HV_S2R_EXTOFF_STEPS

struct fw {
    /* what it is */
    int runs, gone_at, missing, off_at, off_needs;
    /* where it is */
    int on, session, stopped, gone, did, taken[STEPS];
    uint32_t pipes;
};

static struct fw fw[2];
static int noted, stepped;

static bool running(void *ctx, unsigned int port)
{
    (void)ctx;
    return fw[port].runs;
}

static uint32_t pipes(void *ctx, unsigned int port, uint32_t wait_us)
{
    (void)ctx;
    assert(wait_us <= HV_S2R_EXTOFF_SETTLE_US);
    return fw[port].pipes;
}

static enum hv_s2r_extoff_answer step(void *ctx, unsigned int port, enum hv_s2r_extoff_step s)
{
    struct fw *f = &fw[port];

    (void)ctx;
    assert(f->runs && !f->gone); /* 1: nothing is sent to a firmware given up */
    assert(s < STEPS);
    assert(noted == stepped++); /* each answer is said before the next step */
    f->taken[s]++;
    if (s == START) {
        assert(!f->on);
        f->on = 1;
        f->stopped = 0;
        f->session++;
        f->did = 0;
    } else {
        assert(f->on); /* 6 */
    }
    /* 2: what cost the first port its firmware is not tried on the second */
    if (port && (s == DISP || s == LINK) && fw[0].gone)
        assert(fw[0].gone_at != (int)s);
    if (f->gone_at == (int)s) {
        f->gone = 1;
        return HV_S2R_EXTOFF_GONE;
    }
    if (f->missing & 1 << s)
        return HV_S2R_EXTOFF_NOT_DONE;
    f->did |= 1 << s;
    if (f->off_at == (int)s && (f->did & f->off_needs) == f->off_needs)
        f->pipes = 0;
    if (s == IDLE) {
        f->on = 0;
        f->stopped = 1;
    }
    return HV_S2R_EXTOFF_DONE;
}

static void note(void *ctx, unsigned int port, enum hv_s2r_extoff_step s,
                 enum hv_s2r_extoff_answer a, uint32_t p)
{
    (void)ctx;
    (void)s;
    (void)a;
    assert(p == fw[port].pipes);
    noted++;
}

static const struct hv_s2r_extoff_ops ops = {NULL, running, pipes, step, note};

/* gone at a step or never; steps it lacks; what takes the pipes down, and after which others */
static int kinds(struct fw *out)
{
    static const int off[][2] = {{STEPS, 0},          {START, 0},
                                 {IDLE, 0},           {DISP, 0},
                                 {LINK, 0},           {IDLE, 1 << DISP},
                                 {IDLE, 1 << LINK},   {LINK, 1 << DISP},
                                 {IDLE, 1 << DISP | 1 << LINK}};
    int n = 0;

    for (int gone = START; gone <= STEPS; gone++)
        for (int missing = 0; missing < 4; missing++)
            for (unsigned int i = 0; i < sizeof(off) / sizeof(off[0]); i++)
                out[n++] = (struct fw){.runs = 1,
                                       .gone_at = gone,
                                       .missing = missing << DISP,
                                       .off_at = off[i][0],
                                       .off_needs = off[i][1],
                                       .pipes = 0x5f};
    out[n++] = (struct fw){.runs = 0, .gone_at = STEPS, .off_at = STEPS, .pipes = 0x5f};
    out[n++] = (struct fw){.runs = 1, .gone_at = STEPS, .off_at = STEPS, .pipes = 0};
    return n;
}

static void check(const struct hv_s2r_extoff_result *r, uint32_t ports)
{
    for (int j = 0; j < 2; j++) {
        const struct fw *f = &fw[j];

        assert(r->sessions[j] == f->session && f->session <= 2);
        switch (r->end[j]) {
            case HV_S2R_EXTOFF_NOT_RUNNING:
                assert(!f->runs || !(ports & 1u << j));
                assert(!f->session);
                break;
            case HV_S2R_EXTOFF_ALREADY:
                assert(!f->pipes && !f->session);
                break;
            case HV_S2R_EXTOFF_OFF:
                assert(!f->pipes && f->stopped && !f->gone);
                assert(r->off_after[j] < STEPS);
                break;
            case HV_S2R_EXTOFF_STILL_ON: /* 10: only after everything there is was tried */
                assert(f->pipes && f->stopped && !f->gone);
                assert(r->off_after[j] == STEPS);
                for (int s = DISP; s <= LINK; s++)
                    assert(f->taken[s] || (r->left_out & 1 << s));
                break;
            case HV_S2R_EXTOFF_LOST:
                assert(f->gone && !f->stopped);
                break;
        }
        assert(!(f->gone && r->end[j] != HV_S2R_EXTOFF_LOST));
    }
    /* at most one firmware is started twice */
    assert(!(fw[0].session == 2 && fw[1].session == 2));
}

int main(void)
{
    static struct fw all[512];
    struct hv_s2r_extoff_result r;
    int n = kinds(all), ends[5] = {0};

    for (int a = 0; a < n; a++)
        for (int b = 0; b < n; b++)
            for (uint32_t ports = 0; ports < 4; ports++) {
                fw[0] = all[a];
                fw[1] = all[b];
                noted = stepped = 0;
                memset(&r, 0xff, sizeof(r));
                hv_s2r_extoff_run(&r, &ops, ports);
                assert(noted == stepped);
                check(&r, ports);
                ends[r.end[0]]++;
                ends[r.end[1]]++;
            }
    for (int i = 0; i < 5; i++)
        assert(ends[i]);

    /* The smallest way is enough: neither service is spoken to, on either port. */
    fw[0] = fw[1] = (struct fw){.runs = 1, .gone_at = STEPS, .off_at = IDLE, .pipes = 0x5f};
    noted = stepped = 0;
    hv_s2r_extoff_run(&r, &ops, 3);
    assert(r.end[0] == HV_S2R_EXTOFF_OFF && r.end[1] == HV_S2R_EXTOFF_OFF);
    assert(r.sessions[0] == 1 && r.sessions[1] == 1 && r.off_after[0] == IDLE);
    assert(!fw[0].taken[DISP] && !fw[1].taken[DISP] && !fw[0].taken[LINK] && !fw[1].taken[LINK]);

    /* It needs the display off: the second port goes there at once. */
    fw[0] = fw[1] = (struct fw){.runs = 1, .gone_at = STEPS, .off_at = DISP, .pipes = 0x5f};
    noted = stepped = 0;
    hv_s2r_extoff_run(&r, &ops, 3);
    assert(r.end[0] == HV_S2R_EXTOFF_OFF && r.end[1] == HV_S2R_EXTOFF_OFF);
    assert(r.sessions[0] == 2 && r.sessions[1] == 1);
    assert(r.off_after[0] == DISP && r.off_after[1] == DISP && !fw[1].taken[LINK]);
    puts("ok");
    return 0;
}
"""


def test_every_pair_of_firmwares(tmp_path):
    src = tmp_path / "harness.c"
    src.write_text(HARNESS)
    exe = tmp_path / "harness"
    subprocess.run([*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all", f"-I{WIN}",
                    str(src), str(WIN / "hv_s2r_extoff.c"), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True)
    assert out.returncode == 0 and out.stdout == "ok\n", out.stdout + out.stderr


def test_the_line_is_an_opt_in_of_the_windows_stage2():
    payload = (REPO / "src/payload.c").read_text()
    names = payload[payload.index("config_names[] = {"):]
    names = names[:names.index("};")]
    guarded = re.search(r"#if defined\(AURA_WINDOWS\) && defined\(ESP_STAGE2\)(.*?)#endif", names,
                        re.S)
    assert guarded and '"winextoff="' in guarded.group(1)
    assert names.count('"winextoff="') == 1
    assert "hv_s2r_extoff_set(val[0] == '1' && (val[1] == '\\0' || val[1] == '\\n'));" in payload


def test_it_runs_while_the_log_can_still_be_saved():
    """5: how it went is only in the ESP log, which is written for the last time right after it."""
    payload = (REPO / "src/payload.c").read_text()
    assert payload.count("hv_s2r_extoff_boot();") == 1
    run = payload.index("hv_s2r_extoff_boot();")
    save = payload.index("winmu_log_save_at_handoff();")
    assert run < save < payload.index("nvme_prepare_wake_handoff(NULL)")
    glue = (WIN / "hv_s2r_extoff_t8142.c").read_text()
    boot = glue[glue.index("void hv_s2r_extoff_boot(void)"):]
    assert boot.index("if (!extoff_wanted") < boot.index("winmu_log_save(") < boot.index(
        "hv_s2r_extoff_run(")


def test_the_pipes_words_are_never_written():
    """10: they are the firmware's.  The glue has no writer at all."""
    glue = (WIN / "hv_s2r_extoff_t8142.c").read_text()
    assert not re.search(r"\b(write32|write64|set32|clear32|mask32|pmgr_)", glue)
