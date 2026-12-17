# SPDX-License-Identifier: MIT
"""The end of a standalone Windows session (src/hv/windows/hv.c) and the T8142 PMP start
(src/hv/windows/hv_pmp_t8142.c): source rules, nothing here touches hardware."""

from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def code(path):
    text = re.sub(r"/\*.*?\*/", "", (REPO / path).read_text(), flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def body(text, start):
    head = text.index(start)
    return text[head:text.index("\n}\n", head)]


def in_order(text, items):
    at = 0
    for item in items:
        at = text.index(item, at) + len(item)


HV = code("src/hv/windows/hv.c")
PMP = code("src/hv/windows/hv_pmp_t8142.c")


def define(text, name):
    return int(re.search(rf"#define {name}\s+(\d+)", text).group(1))


def test_nvme_close_has_its_own_watchdog_budget():
    nvme = code("src/nvme.c")
    ahci = code("src/hv/windows/hv_ahci_nvme.c")
    lock = int(re.search(r"#define LOCK_WAIT_US\s+(\d+)", ahci).group(1)) // 1000000
    flush = int(re.search(r"#define NVME_WRITE_TIMEOUT\s+(\d+)", nvme).group(1)) // 1000000
    # lock, flush, two queue commands, two CC.SHN waits, the guest's CC.SHN
    worst = lock + flush + 2 + 2 * 5 + 5
    budget = define(HV, "HV_WINDOWS_RESTART_NVME_S")
    assert worst < budget <= 178
    fn = body(HV, "static void hv_windows_standalone_restart(void)")
    in_order(fn, ["wdt_arm_backstop(HV_WINDOWS_RESTART_BACKSTOP_S)",
                  "wdt_arm_backstop(HV_WINDOWS_RESTART_NVME_S)",
                  "hv_guest_nvme_reset_close()", "hv_ahci_nvme_reset_close()",
                  "wdt_arm_backstop(own_nvme_down ?", "SMC_MBSE_PHRA"])


def test_every_exit_step_has_its_own_note():
    head = code("src/pmu_counter.h")
    steps = re.findall(r"#define (PMU_WIN_\w+)\s+(0x[0-9a-f]+)", head)
    assert len({v for _, v in steps}) == len(steps) == 13
    for name, _ in steps:
        assert HV.count(name) >= 1, name
    fn = body(HV, "static void hv_windows_standalone_power_off(void)")
    in_order(fn, ["PMU_WIN_OFF)", "hv_ahci_nvme_reset_close()", "PMU_WIN_OFF_NVME",
                  "smc_init_adopt_timed(", "PMU_WIN_OFF_NO_SMC", "SMC_MBSE_OFFW", "PMU_WIN_OFF1",
                  "SMC_MBSE_OFF1", "PMU_WIN_OFF_FAILED"])
    fn = body(HV, "void hv_windows_system_exit(bool reset)")
    in_order(fn, ["standalone_mu_active", "PMU_WIN_OFF_CALL", "hv_windows_standalone_end(",
                  "hv_exit_guest()"])


def test_pmp_pool_is_checked_uncached_before_use():
    fn = body(PMP, "static bool pmp_pool_uncached(void)")
    in_order(fn, ["dc_civac_range(", "mmu_add_mapping(pool, pool", "REGION_RWX_EL0",
                  "REGION_RW_EL0", "REGION_RX_EL1", "mmu_flush_own_tlb()", "mmu_probe_attr(",
                  "return false", "dc_civac_range(", "memset("])


def test_pmp_runs_only_after_its_endpoint_answered():
    fn = body(PMP, "int hv_pmp_t8142_prepare(void)")
    in_order(fn, ["pmp_ep_bitmap & BIT(PMP_ENDPOINT)", "!pmp_send(", "break;",
                  "ep20_started = true", "!ep20_rx && !pmp_started_seen", "return -1",
                  "pmp_ready = true"])


def test_pmp_pool_fits_the_bits_the_stream_walks():
    """A vm-base above a two-table stream's 36 bits is a tag, not an error (J815: 1 TiB)."""
    fn = body(PMP, "int hv_pmp_t8142_prepare(void)")
    in_order(fn, ["dart_iova_mask(pmp_dart)", "(pmp_dva_base & walked) > walked + 1 - PMP_POOL_SZ",
                  "dart_map(pmp_dart"])
    pool = 8 << 20

    def fits(base, bits):
        walked = (1 << bits) - 1
        return not (base & walked) > walked + 1 - pool

    assert fits(1 << 40, 36) and fits(1 << 40, 42)
    assert fits((1 << 36) - pool, 36) and not fits((1 << 36) - pool + 0x4000, 36)
    assert not fits((1 << 42) - 0x4000, 42)
