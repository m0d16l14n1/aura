# SPDX-License-Identifier: MIT
"""Suspend to RAM under a Windows guest: the opt-in and the register snapshot
(src/hv/windows/hv_s2r.h, hv_vcpu_snapshot.h).

The decisions are compiled from the headers; the order and the hook are source rules, as they
only run at EL2.  What the snapshot really brings back is proven on the machine, by the
rehearsal that winsleep=2 turns on.  Nothing here touches hardware.
"""

from pathlib import Path
import re
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <string.h>
#include "hv_s2r.h"
#include "hv_vcpu_snapshot.h"

#define FPEN (3ULL << 20)
#define SMEN(v) ((unsigned long long)(v) << 24)
#define ZEN(v) ((unsigned long long)(v) << 16)

static void modes(void)
{
    /* only the exact values count: a typo or a newer build's value is off, never "more" */
    assert(hv_s2r_parse_mode("1") == HV_S2R_STANDBY);
    assert(hv_s2r_parse_mode("1\nboot=") == HV_S2R_STANDBY);
    assert(hv_s2r_parse_mode("2") == HV_S2R_REHEARSE);
    assert(hv_s2r_parse_mode("2\n") == HV_S2R_REHEARSE);
    assert(hv_s2r_parse_mode("") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("\n") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("0") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("3") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("12") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("2 ") == HV_S2R_OFF);
    assert(hv_s2r_parse_mode("yes") == HV_S2R_OFF);

    assert(hv_s2r_rehearsal_due(1, 1, 100, 100));
    assert(!hv_s2r_rehearsal_due(1, 1, 99, 100));
    assert(!hv_s2r_rehearsal_due(1, 0, 100, 0));
    assert(!hv_s2r_rehearsal_due(0, 1, 100, 0));
}

static void features(void)
{
    struct hv_vcpu_ids id;

    /* a core with nothing optional, and no SIMD access from EL2 */
    memset(&id, 0, sizeof(id));
    assert(hv_vcpu_features(&id) == HV_VCPU_HAS_BASE);
    assert(hv_vcpu_num_brps(&id) == 1 && hv_vcpu_num_wrps(&id) == 1);

    id.cptr_el2 = FPEN;
    assert(hv_vcpu_features(&id) == (HV_VCPU_HAS_BASE | HV_VCPU_HAS_FP));
    id.pfr0 = 0xfULL << 20; /* no SIMD at all */
    assert(!(hv_vcpu_features(&id) & HV_VCPU_HAS_FP));

    /* SME: the guest can have live state as soon as SMEN bit 0 is set */
    memset(&id, 0, sizeof(id));
    id.pfr1 = 1ULL << 24;
    for (int v = 0; v < 4; v++) {
        id.cptr_el2 = SMEN(v);
        assert(hv_vcpu_features(&id) & HV_VCPU_HAS_TPIDR2);
        assert(!!(hv_vcpu_features(&id) & HV_VCPU_HAS_SME) == (v & 1));
    }
    /* SVE: anything but fully trapped counts as possibly live */
    memset(&id, 0, sizeof(id));
    id.pfr0 = 1ULL << 32;
    assert(!(hv_vcpu_features(&id) & HV_VCPU_HAS_SVE));
    id.cptr_el2 = ZEN(1);
    assert(hv_vcpu_features(&id) & HV_VCPU_HAS_SVE);

    /* fields that need more than "present" */
    memset(&id, 0, sizeof(id));
    id.pfr1 = 1ULL << 8;
    assert(!(hv_vcpu_features(&id) & HV_VCPU_HAS_MTE)); /* instructions only, no registers */
    id.pfr1 = 2ULL << 8;
    assert(hv_vcpu_features(&id) & HV_VCPU_HAS_MTE);
    id.mmfr0 = 1ULL << 56;
    assert((hv_vcpu_features(&id) & (HV_VCPU_HAS_FGT | HV_VCPU_HAS_FGT2)) == HV_VCPU_HAS_FGT);
    id.mmfr0 = 2ULL << 56;
    assert(hv_vcpu_features(&id) & HV_VCPU_HAS_FGT2);
    id.dfr0 = (5ULL << 12) | (3ULL << 20);
    assert(hv_vcpu_num_brps(&id) == 6 && hv_vcpu_num_wrps(&id) == 4);
}

static void refusals(void)
{
    unsigned long long has = HV_VCPU_HAS_BASE | HV_VCPU_HAS_FP;

    assert(hv_vcpu_refusal(has, 0, 0, 1) == HV_VCPU_OK);
    assert(hv_vcpu_refusal(has, 0, 0, 0) == HV_VCPU_REFUSE_IRQS_ON);
    assert(hv_vcpu_refusal(has, 1, 0, 1) == HV_VCPU_REFUSE_NESTED);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SVE, 0, 0, 1) == HV_VCPU_REFUSE_SVE);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SME, 0, 0, 1) == HV_VCPU_OK);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SME, 0, 1, 1) == HV_VCPU_REFUSE_STREAMING);
    assert(hv_vcpu_refusal(has | HV_VCPU_HAS_SME, 0, 2, 1) == HV_VCPU_REFUSE_STREAMING);
    assert(hv_vcpu_refusal(HV_VCPU_HAS_BASE, 0, 0, 1) == HV_VCPU_REFUSE_FP);
}

static void differences(void)
{
    static struct hv_vcpu_snapshot a, b;

    a.has = HV_VCPU_HAS_BASE;
    a.brps = 6;
    a.wrps = 4;
#define SAME() (b = a, hv_vcpu_snapshot_diff(&a, &b))
    assert(SAME() == -1);

    /* every register is compared, and named */
    for (int i = 0; i < HV_VCPU_REG_COUNT; i++) {
        SAME();
        b.reg[i] ^= 1ULL << 63;
        assert(hv_vcpu_snapshot_diff(&a, &b) == i);
        assert(hv_vcpu_reg_name(i)[0]);
    }
    /* a timer's status moves by itself; its enable does not */
    SAME();
    b.reg[HV_VCPU_REG_CNTV_CTL_EL02] ^= 4;
    b.reg[HV_VCPU_REG_CNTP_CTL_EL02] ^= 4;
    assert(hv_vcpu_snapshot_diff(&a, &b) == -1);
    b.reg[HV_VCPU_REG_CNTV_CTL_EL02] ^= 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_REG_CNTV_CTL_EL02);

    /* the parts past the table, each under its own name */
    SAME(), b.dbgbvr[5] = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_DEBUG);
    SAME(), b.dbgwcr[3] = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_DEBUG);
    SAME(), b.dbgwcr[4] = 1; /* not one this core has */
    assert(hv_vcpu_snapshot_diff(&a, &b) == -1);
    SAME(), b.actlr = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_ACTLR);
    SAME(), b.oslk = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_OSLK);
    SAME(), b.simd[511] = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_FP);
    SAME(), b.hcr = 1;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_HCR);
    SAME(), b.has |= HV_VCPU_HAS_MTE;
    assert(hv_vcpu_snapshot_diff(&a, &b) == HV_VCPU_DIFF_SHAPE);

    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_REG_SCTLR_EL12), "SCTLR_EL12"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_REG_CNTHCTL_EL2), "CNTHCTL_EL2"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_DIFF_DEBUG), "debug registers"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_DIFF_HCR), "HCR_EL2"));
    assert(!strcmp(hv_vcpu_reg_name(-1), "nothing"));
    assert(!strcmp(hv_vcpu_reg_name(HV_VCPU_DIFF_SHAPE + 1), "nothing"));
}

int main(void)
{
    modes();
    features();
    refusals();
    differences();
    return 0;
}
"""


def body(text, signature):
    start = text.index("{", text.index(signature))
    depth = 0
    for i in range(start, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(signature)


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def table(name):
    text = no_comments((WIN / "hv_vcpu_snapshot.h").read_text())
    block = re.search(rf"#define {name}\(X\)((?:.*\\\n)*.*)", text).group(1)
    return re.findall(r"X\((\w+), (\d), (\d), (\d+), (\d+), (\d), (\w+), (\w+)\)", block)


def test_decisions(tmp_path):
    src = tmp_path / "s2r.c"
    src.write_text(HARNESS)
    exe = tmp_path / "s2r"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", f"-I{WIN}",
                    str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_guest_registers_go_through_the_redirected_names():
    """Failure mode 2: with E2H set a plain _EL1 name is EL2's own register, so one that has a
    redirected form must use it."""
    redirected = {"SCTLR", "CPACR", "TTBR0", "TTBR1", "TCR", "TCR2", "SCTLR2", "AFSR0", "AFSR1",
                  "ESR", "FAR", "MAIR", "AMAIR", "VBAR", "CONTEXTIDR", "CNTKCTL", "ELR", "SPSR",
                  "SCXTNUM", "SMCR", "TFSR", "PIR", "PIRE0", "POR", "GCSCR", "GCSPR"}
    rows = table("HV_VCPU_GUEST_REGS")
    names = [r[0] for r in rows]
    for base in redirected:
        assert f"{base}_EL12" in names, base
        assert f"{base}_EL1" not in names, base
    for row in rows:
        if row[0].endswith(("_EL12", "_EL02")):
            assert row[2] == "5", row  # op1 of the redirected space
    everything = names + [r[0] for r in table("HV_VCPU_HOST_REGS")]
    assert len(everything) == len(set(everything))


def test_restore_order():
    """Failure mode 4."""
    names = [r[0] for r in table("HV_VCPU_GUEST_REGS")]
    at = names.index
    for reg in ("MAIR_EL12", "TCR_EL12", "TCR2_EL12", "TTBR0_EL12", "TTBR1_EL12", "PIR_EL12",
                "PIRE0_EL12", "SCTLR2_EL12"):
        assert at(reg) < at("SCTLR_EL12"), reg
    assert at("CNTVOFF_EL2") < at("CNTV_CVAL_EL02") < at("CNTV_CTL_EL02")
    assert at("CNTP_CVAL_EL02") < at("CNTP_CTL_EL02")

    src = no_comments((WIN / "hv_vcpu_snapshot.c").read_text())
    fn = body(src, "int hv_vcpu_snapshot_restore_guest(")
    # a stale snapshot is refused, and used once
    assert fn.index("if (!s->valid)") < fn.index("s->valid = 0;") < fn.index("snap_simd_restore(")
    # the debug pairs before the table, which holds MDSCR; the guest's TLB entries last
    assert fn.index("snap_debug_write(s, false);") < fn.index("HV_VCPU_GUEST_REGS(X)")
    assert fn.index("HV_VCPU_GUEST_REGS(X)") < fn.index("tlbi vmalls12e1")

    save = body(src, "enum hv_vcpu_refusal hv_vcpu_snapshot_save(")
    assert save.index("s->valid = 0;") < save.index("return no;") < save.index("s->valid = 1;")

    clobber = body(src, "static void snap_clobber_guest(")
    assert clobber.index("msr(SYS_SCTLR_EL12, 0);") < clobber.index("HV_VCPU_GUEST_REGS(X)")


def test_rehearsal_never_touches_the_host_registers():
    """Failure mode 9: aura runs on them."""
    src = no_comments((WIN / "hv_vcpu_snapshot.c").read_text())
    for fn in ("static void snap_clobber_guest(", "int hv_vcpu_snapshot_restore_guest("):
        assert "HV_VCPU_HOST_REGS" not in body(src, fn), fn
    rehearse = body(src, "enum hv_vcpu_refusal hv_vcpu_snapshot_rehearse(")
    assert "restore_host" not in rehearse
    # nothing runs between the clobber and the restore
    assert re.search(r"snap_clobber_guest\(s\);\s*hv_vcpu_snapshot_restore_guest\(s\);", rehearse)
    s2r = no_comments((WIN / "hv_s2r.c").read_text())
    assert "restore_host" not in s2r


def test_hook_is_gated_and_outside_the_idle_window():
    s2r = no_comments((WIN / "hv_s2r.c").read_text())
    fn = body(s2r, "void hv_s2r_idle(void)")
    # off: one load and out, before the epoch query and the counter
    assert fn.index("&hv_s2r_rehearsing") < fn.index("return;") < fn.index("mrs(CNTPCT_EL0)")
    assert fn.index("hv_s2r_rehearsal_due(") < fn.index("hv_vcpu_snapshot_rehearse(")
    assert "printf" not in fn

    # only the explicit mode turns it on, and only where the SoC is qualified
    init = body(s2r, "void hv_s2r_init(void)")
    assert re.search(r"if \(hv_s2r_mode < HV_S2R_REHEARSE \|\| "
                     r"!hv_soc_caps_get\(\)->supports_soc_sleep_query\)\s*return;", init)
    assert s2r.count("&hv_s2r_rehearsing, true") == 1

    # the first failure stops all of them
    failed = body(s2r, "static void hv_s2r_rehearsal_failed(")
    assert failed.index("__atomic_exchange_n(&hv_s2r_rehearsing, false") < failed.index("printf")

    exc = no_comments((WIN / "hv_exc.c").read_text())
    wait = body(exc, "void hv_guest_idle_wait(void)")
    assert wait.count("hv_s2r_idle();") == 1
    assert wait.index("hv_s2r_idle();") < wait.index("__atomic_or_fetch(&hv_cpus_idle_el2")
