# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for J804 (T8152) Touch ID EL2 support (src/hv/windows/hv_sep_j804.c).

Compiles production src/hv/windows/hv_sep_j804.c unchanged (with -DHV_SEP_J804_HOST_TEST)
under Clang + ASan/UBSan and verifies:
  - SEPFW carveout is denied from Stage-2 guest access.
  - dart-sep SID 0 2-table-level (ias=36, TCR=1) L1->L2 mapping for 4 MiB arena at
    IOVA 0x100_0000_4000, W1S ENABLE_STREAMS bit 0, Gen3 TLBI on SID 0, while SID 1
    (SEPFW) and SID 2 (esm) TCR/TTBR stay completely unchanged.
  - Handoff buffer mapped RO with J804_MESA_HANDOFF_MAGIC, lpol/ibot copied, and
    win_os_uuid deterministically derived and distinct from /chosen/apfs-preboot-uuid.
  - Mailbox alias supports 128-bit LDP/STP (width==4), split 64-bit (width==3 -> LDP/STP),
    and 32-bit status (width==2), while blocking OOB offsets.
  - GPIO/PMGR alias exposes ONLY NUB pin 37 (RW), AP pin 164 (RO), ps_spi_p (RW), and
    ps_spi2 (RW) as 32-bit registers; all other offsets/widths are RAZ/WI.
  - J8XART HVC enforces read-only default, alignment/bounds, WINXART1 arming magic,
    and refuses writes when AHCI-NVMe is read-only.
On the T8142 (J813, J815) the same FIFO is emulated over an ASC mailbox: messages aura kept from a
sleep of the SoC come first, and a SEP that was lost there is never touched again.
"""

from pathlib import Path
import shutil
import subprocess

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]

SEP_STUBS = {
    "types.h": """
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
""",
    "soc.h": "#pragma once\n#define T8142 0x8142\n#define T8152 0x8152\n",
    "string.h": "#pragma once\n#include <string.h>\n",
    "malloc.h": """
#pragma once
#include <stdint.h>
#include <stdlib.h>
static inline void *memalign(size_t align, size_t size)
{
    uintptr_t p = (uintptr_t)malloc(size + align);
    return p ? (void *)((p + align - 1) & ~(uintptr_t)(align - 1)) : NULL;
}
""",
    "cpu_regs.h": "#pragma once\n",
    "dart.h": """
#pragma once
#include "types.h"
typedef struct dart_dev dart_dev_t;
enum dart_type_t { DART_T8110 };
dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type);
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len);
""",
    "memory.h": """
#pragma once
#include "types.h"
#define MAIR_IDX_NORMAL_NC 1
#define PERM_RW 0
static inline void dc_cvac_range(void *p, size_t sz) { (void)p; (void)sz; }
static inline void dc_civac_range(void *p, size_t sz) { (void)p; (void)sz; }
static inline void mmu_add_mapping(u64 from, u64 to, u64 sz, int mair, int perm)
{ (void)from; (void)to; (void)sz; (void)mair; (void)perm; }
""",
    "mtp_dart_t8152.h": """
#pragma once
#include "types.h"
#define MTP_DART_PAGE 0x4000ULL
#define MTP_DART_ENTRIES 2048U
static inline u64 mtp_dart_leaf_pte(u64 pa) { return (pa & ~0x3FFFULL) | 3ULL; }
static inline u64 mtp_dart_table_pte(u64 pa) { return (pa & ~0x3FFFULL) | 3ULL; }
""",
    "exception.h": """
#pragma once
enum exc_guard_t { GUARD_OFF, GUARD_SKIP, GUARD_MARK, GUARD_RETURN, GUARD_SILENT = 0x100 };
extern volatile enum exc_guard_t exc_guard;
extern volatile int exc_count;
""",
    "adt.h": """
#pragma once
#include "types.h"
extern void *adt;
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *lenp);
#define ADT_GETPROP(a, n, k, out) adt_getprop_copy(a, n, k, out, sizeof(*(out)))
#define ADT_GETPROP_ARRAY(a, n, k, out) adt_getprop_copy(a, n, k, out, sizeof(out))
int adt_getprop_copy(const void *adt, int node, const char *name, void *out, u32 size);
""",
    "hv_t8152.h": """
#pragma once
#include "types.h"
bool hv_t8152_policy_armed(void);
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name);
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name);
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name);
""",
    "hv.h": """
#pragma once
#include "types.h"
struct exc_info { int dummy; };
typedef bool(hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
int hv_map_hw(u64 from, u64 to, u64 size);
int hv_map_hw_ro(u64 from, u64 to, u64 size);
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size);
""",
    "hv_ahci_nvme.h": """
#pragma once
#include "types.h"
bool hv_ahci_nvme_read_only(void);
bool hv_ahci_nvme_xart_read(u64 lba, void *buf);
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf);
""",
    "nvme.h": """
#pragma once
#include "types.h"
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable);
void nvme_xart_set_writable(bool writable);
bool nvme_read_blocks(u32 nsid, u64 lba, void *buffer, u32 count);
bool nvme_identify_ns(u32 nsid, void *buffer);
bool nvme_xart_read_block(u64 lba, void *buffer);
void nvme_clear_fence(void);
""",
    "utils.h": """
#pragma once
#include <stdio.h>
#include "types.h"
#define BIT(n) (1ULL << (n))
#define SZ_4K  0x1000UL
#define SZ_16K 0x4000UL
#define GENMASK(h, l) ((~0ULL >> (63 - (h))) & (~0ULL << (l)))
#define ALIGN_UP(x, a) (((u64)(x) + ((a) - 1)) & ~((u64)(a) - 1)) /* UL is 32 bits on Windows */
#define ALIGN_DOWN(x, a) ((u64)(x) & ~((u64)(a) - 1))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define UNUSED(x) ((void)(x))
extern u32 chip_id, board_id;
static inline void sysop(const char *op) { (void)op; }
void udelay(u32 us);
u32 read32(u64 addr);
u64 read64(u64 addr);
void write32(u64 addr, u32 val);
void write64(u64 addr, u64 val);
""",
}

SEP_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "exception.h"
#include "hv.h"
#include "dart.h"
#include "hv_ahci_nvme.h"
#include "hv_sep_j804.h"
#include "malloc.h"
#include "hv_t8152.h"
#include "nvme.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T8152, board_id = 0x22;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
void *adt = (void *)1;

/* Fake DRAM holding lpol & ibot manifests + SEPFW range */
static u8 *fake_dram;
#define FAKE_DRAM_SIZE 0x20000
static const u8 fake_preboot_uuid[16] = {
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
    0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
};

/* Fake register file for dart-sep, GPIO, PMGR, mailbox */
struct regcell { u64 pa; u32 val; };
static struct regcell regs[64];
static unsigned regs_n;
static u32 t8142_read(u64 pa);
static bool t8142_write(u64 pa, u32 val);

static u32 *find_reg(u64 pa, bool create)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs[i].pa == pa)
            return &regs[i].val;
    if (!create)
        return NULL;
    assert(regs_n < 64);
    regs[regs_n].pa = pa;
    regs[regs_n].val = 0;
    return &regs[regs_n++].val;
}

u32 read32(u64 addr)
{
    if (chip_id == T8142)
        return t8142_read(addr);
    u32 *r = find_reg(addr, false);
    return r ? *r : 0;
}
void write32(u64 addr, u32 val)
{
    if (chip_id == T8142 && t8142_write(addr, val))
        return;
    /* Model W1S on dart-sep ENABLE_STREAMS (0x288C80C00) */
    if (addr == 0x288C80C00UL) {
        *find_reg(addr, true) |= val;
        return;
    }
    *find_reg(addr, true) = val;
}
u64 read64(u64 addr) { return (u64)read32(addr) | ((u64)read32(addr + 4) << 32); }
void write64(u64 addr, u64 val) { write32(addr, (u32)val); write32(addr + 4, (u32)(val >> 32)); }

static u64 last_tlbi_lo, last_tlbi_hi;
static unsigned tlbi_calls;
void host_sep_tlbi(u64 lo, u64 hi) { last_tlbi_lo = lo; last_tlbi_hi = hi; tlbi_calls++; }

static u64 mbox_rx_lo = 0x1122334455667788ULL, mbox_rx_hi = 0xaabbccddeeff0011ULL;
static u64 mbox_tx_lo, mbox_tx_hi;
static unsigned mbox_ldp_calls, mbox_stp_calls;
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi)
{
    assert(pa == 0x28A710080UL);
    *lo = mbox_rx_lo;
    *hi = mbox_rx_hi;
    mbox_ldp_calls++;
}
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi)
{
    assert(pa == 0x28A710090UL);
    mbox_tx_lo = lo;
    mbox_tx_hi = hi;
    mbox_stp_calls++;
}

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    /* Deterministic stand-in hash for host test */
    memset(digest, 0, 32);
    const u8 *p = data;
    for (size_t i = 0; i < size; i++)
        digest[i & 31] ^= (u8)(p[i] + (u8)(i * 17U + 3U));
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/chosen")) return 1;
    if (!strcmp(path, "/chosen/memory-map")) return 2;
    if (!strcmp(path, "/chosen/boot-object-manifests")) return 3;
    return -1;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    if (node == 1 && !strcmp(name, "apfs-preboot-uuid")) {
        if (lenp) *lenp = 16;
        return fake_preboot_uuid;
    }
    return NULL;
}
int adt_getprop_copy(const void *a, int node, const char *name, void *out, u32 size)
{
    (void)a;
    u64 base = (u64)(uintptr_t)fake_dram;
    if (node == 1 && !strcmp(name, "dram-base") && size == 8) {
        u64 v = base; memcpy(out, &v, 8); return 8;
    }
    if (node == 1 && !strcmp(name, "dram-size") && size == 8) {
        u64 v = FAKE_DRAM_SIZE; memcpy(out, &v, 8); return 8;
    }
    if (node == 2 && !strcmp(name, "SEPFW") && size == 16) {
        u64 v[2] = { base + 0x10000, 0x8000 }; memcpy(out, v, 16); return 16;
    }
    if (node == 3 && !strcmp(name, "lpol") && size == 16) {
        u64 v[2] = { base + 0x1000, 0x120 }; memcpy(out, v, 16); return 16;
    }
    if (node == 3 && !strcmp(name, "ibot") && size == 16) {
        u64 v[2] = { base + 0x2000, 0x240 }; memcpy(out, v, 16); return 16;
    }
    return -1;
}

static u64 denied_start, denied_end;
static struct { u64 ipa, pa, size; bool ro; } allowed[8];
static unsigned allowed_n;
static struct { u64 base, size; hv_hook_t *fn; } hooks[8];
static unsigned hooks_n;
static u64 mmio_spi_base, mmio_spi_size;
static u64 handoff_pa, arena_pa;

bool hv_t8152_policy_armed(void) { return true; }
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name)
{ (void)name; denied_start = start; denied_end = end; return 0; }
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name)
{
    (void)name;
    assert(allowed_n < 8);
    allowed[allowed_n].ipa = ipa;
    allowed[allowed_n].pa = pa;
    allowed[allowed_n].size = size;
    allowed[allowed_n].ro = ro;
    allowed_n++;
    if (ipa == HV_MESA_HANDOFF_BASE) handoff_pa = pa;
    if (ipa == HV_MESA_ARENA_IPA) arena_pa = pa;
    return 0;
}
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{ (void)name; mmio_spi_base = base; mmio_spi_size = size; return 0; }
int hv_map_hw(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; return 0; }
int hv_map_hw_ro(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; return 0; }
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    assert(hooks_n < 8);
    hooks[hooks_n].base = from;
    hooks[hooks_n].size = size;
    hooks[hooks_n].fn = hook;
    hooks_n++;
    return 0;
}

static bool fake_ro = true;
bool hv_ahci_nvme_read_only(void) { return fake_ro; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; memset(buf, 0x5A, 4096); return true; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf) { (void)lba; (void)buf; return true; }
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)first; (void)last; (void)writable; }
void nvme_xart_set_writable(bool writable) { (void)writable; }
bool nvme_read_blocks(u32 nsid, u64 lba, void *buffer, u32 count)
{ (void)nsid; (void)lba; (void)buffer; (void)count; return false; }
bool nvme_identify_ns(u32 nsid, void *buffer) { (void)nsid; (void)buffer; return false; }
bool nvme_xart_read_block(u64 lba, void *buffer) { (void)lba; (void)buffer; return false; }
void nvme_clear_fence(void) {}

/* ---- T8142: dart-sep, the SEP's power word and its ASC mailbox ---- */
#define SEP_DART 0x308B80000UL
#define SEP_MBOX 0x30A608000UL
#define SEP_PS   0x380700C00UL
#define SEP_DIS  BIT(10)

static unsigned now_us, gate_us, sep_touches;
static bool t8142_silent;
static u64 t8142_rx[8][2], t8142_tx[8][2];
static unsigned t8142_rx_n, t8142_rx_at, t8142_tx_n;

static void t8142_post(u64 lo, u64 hi)
{
    t8142_rx[t8142_rx_n][0] = lo;
    t8142_rx[t8142_rx_n++][1] = hi;
}

static bool t8142_gated(void) { return *find_reg(SEP_PS, true) & SEP_DIS; }

void udelay(u32 us)
{
    now_us += us;
    if (gate_us && now_us >= gate_us) {
        *find_reg(SEP_PS, true) |= SEP_DIS;
        gate_us = 0;
    }
}

static u32 t8142_read(u64 pa)
{
    if ((pa & ~0x3fffULL) == SEP_MBOX || (pa & ~0x3fffULL) == SEP_DART) {
        assert(!t8142_gated()); /* it would hang */
        sep_touches++;
    }
    bool empty = t8142_rx_at == t8142_rx_n;
    switch (pa) {
        case SEP_MBOX + 0x110: return BIT(17);
        case SEP_MBOX + 0x114: return *find_reg(pa, true) | (empty ? BIT(17) : 0);
        case SEP_MBOX + 0x830: case SEP_MBOX + 0x834:
            assert(!empty);
            return (u32)(t8142_rx[t8142_rx_at][0] >> (pa & 4 ? 32 : 0));
        case SEP_MBOX + 0x838: return (u32)t8142_rx[t8142_rx_at][1];
        case SEP_MBOX + 0x83c: return (u32)(t8142_rx[t8142_rx_at++][1] >> 32);
        case SEP_DART + 0x80: return 0;
    }
    u32 *r = find_reg(pa, false);
    return r ? *r : 0;
}

static bool t8142_write(u64 pa, u32 val)
{
    if ((pa & ~0x3fffULL) == SEP_MBOX || (pa & ~0x3fffULL) == SEP_DART) {
        assert(!t8142_gated());
        sep_touches++;
    }
    if (pa == SEP_DART + 0xc00) {
        *find_reg(pa, true) |= val;
        return true;
    }
    if (pa == SEP_MBOX + 0x114) {
        *find_reg(pa, true) = val & BIT(0); /* the rest is the block's */
        return true;
    }
    if (pa >= SEP_MBOX + 0x800 && pa < SEP_MBOX + 0x810) {
        u64 *w = &t8142_tx[t8142_tx_n][(pa >> 3) & 1];
        *w = pa & 4 ? *w | ((u64)val << 32) : val;
        if ((pa & 15) == 12 && t8142_tx[t8142_tx_n++][0] == 0x020c0800 && !t8142_silent) {
            t8142_post(0x5555000012ULL, 7); /* the guest's, before the answer */
            t8142_post(0x00010800ULL, 0);
            gate_us = now_us + 500;
        } else if ((pa & 15) == 12 && t8142_tx[t8142_tx_n - 1][0] == 0xffffffffa4829303ULL) {
            t8142_post(0x000d0000ULL, 0);
            t8142_post(0x6666000012ULL, 8); /* the guest's, while it wakes */
            t8142_post(0x00100000ULL, 0);
        }
        return true;
    }
    return false;
}

dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{
    assert(base == SEP_DART && device == 0 && !keep_pts && type == DART_T8110);
    write32(SEP_DART + 0x1400, 0x00777001);
    write32(SEP_DART + 0x1000, 1);
    write32(SEP_DART + 0xc00, 1);
    return (dart_dev_t *)&now_us;
}

int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{
    assert(dart && iova == 0x4000 && bfr && len == HV_MESA_ARENA_SIZE);
    return 0;
}

static int t8142(u32 board)
{
    u64 val[2] = {0, 0};
    bool lost = true;

    chip_id = T8142;
    board_id = board;
    /* no handoff yet: the SEP is not looked at */
    assert(!hv_sep_soc_save() && !sep_touches);

    *find_reg(SEP_MBOX + 0x114, true) = 1;
    *find_reg(SEP_PS, true) = 0x1000230f;
    *find_reg(SEP_DART + 0xc00, true) = 6;
    for (unsigned sid = 1; sid < 3; sid++) {
        *find_reg(SEP_DART + 0x1000 + 4 * sid, true) = 1;
        *find_reg(SEP_DART + 0x1400 + 4 * sid, true) = 0x00123001 + sid * 0x100;
    }
    assert(hv_sep_j804_prepare() == 0 && hv_sep_j804_ready());
    hv_hook_t *mbox = NULL;
    for (unsigned i = 0; i < hooks_n; i++)
        if (hooks[i].base == HV_MESA_MBOX_ALIAS_BASE)
            mbox = hooks[i].fn;
    assert(mbox);
    const u64 A = HV_MESA_MBOX_ALIAS_BASE;
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x100);

    /* a message for the guest: no sleep, and it stays the guest's */
    t8142_post(0x1111000034ULL, 5);
    assert(!hv_sep_soc_save() && t8142_rx_at == 0 && t8142_tx_n == 0);
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x101);
    assert(mbox(NULL, A + 0x00, val, false, 4) && val[0] == 0x1111000034ULL && val[1] == 5);

    /* a whole sleep: the request, the domain, the wake message */
    assert(hv_sep_soc_save() && hv_sep_soc_stop(&lost) && !lost);
    assert(t8142_gated() && t8142_tx_n == 1 && t8142_tx[0][0] == 0x020c0800 && t8142_tx[0][1] == 0);
    assert(*find_reg(SEP_MBOX + 0x114, true) == 0);
    *find_reg(SEP_DART + 0x1400, true) = 0; /* the sleep took aura's table */
    assert(hv_sep_soc_woke() && !t8142_gated() && t8142_tx_n == 2);
    assert(t8142_tx[1][0] == 0xffffffffa4829303ULL && t8142_tx[1][1] == 0);
    assert(*find_reg(SEP_MBOX + 0x114, true) == 1);
    assert(*find_reg(SEP_DART + 0x1400, true) == 0x00777001);
    assert(*find_reg(SEP_PS, true) == 0x1000230f);

    /* what came in meanwhile is the guest's, oldest first, before what the mailbox has */
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x101);
    t8142_post(0x7777000012ULL, 9);
    const u64 want[3][2] = {{0x5555000012ULL, 7}, {0x6666000012ULL, 8}, {0x7777000012ULL, 9}};
    for (unsigned i = 0; i < 3; i++) {
        assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x101);
        assert(mbox(NULL, A + 0x00, val, false, 3) && val[0] == want[i][0]);
        assert(mbox(NULL, A + 0x08, val, false, 3) && val[0] == want[i][1]);
    }
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0x100);

    /* no answer: lost, and nothing the guest does touches it again */
    t8142_silent = true;
    assert(hv_sep_soc_save() && !hv_sep_soc_stop(&lost) && lost);
    sep_touches = 0;
    unsigned sent = t8142_tx_n;
    assert(mbox(NULL, A + 0x20, val, false, 2) && val[0] == 0);
    val[0] = val[1] = 9;
    assert(mbox(NULL, A + 0x00, val, false, 4) && val[0] == 0 && val[1] == 0);
    val[0] = 1; val[1] = 2;
    assert(mbox(NULL, A + 0x10, val, true, 4) && t8142_tx_n == sent);
    assert(!hv_sep_soc_save() && hv_sep_soc_woke() && !sep_touches);
    puts("SEP T8142 HOST TEST OK");
    return 0;
}

int main(int argc, char **argv)
{
    fake_dram = memalign(0x4000, FAKE_DRAM_SIZE);
    memset(fake_dram, 0, FAKE_DRAM_SIZE);
    if (argc > 1)
        return t8142((u32)strtoul(argv[1], NULL, 0));

    /* Seed fake dart-sep registers: SID 1 and SID 2 active, SID 0 unused. */
    *find_reg(0x288C80200UL, true) = 0x0;
    *find_reg(0x288C80C00UL, true) = 0x6; /* SID 1 & SID 2 enabled */
    *find_reg(0x288C81004UL, true) = 0x00000001U; /* SID 1 TCR */
    *find_reg(0x288C81404UL, true) = 0x12345601U; /* SID 1 TTBR */
    *find_reg(0x288C81008UL, true) = 0x00000001U; /* SID 2 TCR */
    *find_reg(0x288C81408UL, true) = 0x23456701U; /* SID 2 TTBR */
    *find_reg(0x288C84604UL, true) = 0x3U;        /* Gen3 route */

    /* Seed fake GPIO/PMGR and mailbox status */
    *find_reg(0x3081F0094UL, true) = 0xA1;
    *find_reg(0x31A000290UL, true) = 0xB2;
    *find_reg(0x300700D40UL, true) = 0xC3;
    *find_reg(0x3007010C0UL, true) = 0xD4;
    *find_reg(0x28A7100A0UL, true) = 0x00000401U; /* status: 1 RX, 4 TX free */

    /* Seed fake lpol / ibot */
    memset(fake_dram + 0x1000, 0x33, 0x120);
    memset(fake_dram + 0x2000, 0x44, 0x240);

    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());

    /* Verify SEPFW carveout denied */
    assert(denied_start == (u64)(uintptr_t)(fake_dram + 0x10000));
    assert(denied_end == (u64)(uintptr_t)(fake_dram + 0x18000));

    /* Verify dart-sep SID 1 and SID 2 completely untouched, SID 0 enabled + TLBI fired */
    assert(read32(0x288C81004UL) == 0x00000001U);
    assert(read32(0x288C81404UL) == 0x12345601U);
    assert(read32(0x288C81008UL) == 0x00000001U);
    assert(read32(0x288C81408UL) == 0x23456701U);
    assert(read32(0x288C81000UL) == 0x1U);
    assert((read32(0x288C81400UL) & 1U) == 1U);
    assert(read32(0x288C80C00UL) == 0x7U); /* bit 0 added without clearing bits 1,2 */
    assert(tlbi_calls == 1 && (last_tlbi_lo & BIT(60)) && last_tlbi_hi == 0);

    /* Verify RO handoff mapping & contents */
    assert(handoff_pa != 0 && arena_pa != 0);
    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->magic == J804_MESA_HANDOFF_MAGIC && h->version == 1);
    assert((h->flags & J804_MESA_FLAG_LPOL_VALID) && h->lpol_size == 0x120);
    assert((h->flags & J804_MESA_FLAG_IBOT_VALID) && h->ibot_size == 0x240);
    assert((h->flags & J804_MESA_FLAG_OS_UUID_VALID));
    assert((h->flags & J804_MESA_FLAG_DART_MAPPED));
    assert(memcmp(h->win_os_uuid, fake_preboot_uuid, 16) != 0);
    assert((h->win_os_uuid[6] & 0xF0) == 0x50 && (h->win_os_uuid[8] & 0xC0) == 0x80);
    assert(h->sid1_tcr_before == h->sid1_tcr_after && h->sid1_ttbr_before == h->sid1_ttbr_after);
    assert(h->sid2_tcr_before == h->sid2_tcr_after && h->sid2_ttbr_before == h->sid2_ttbr_after);

    /* Verify SPI2, mailbox, and GPIO hooks */
    assert(hooks_n == 3);
    hv_hook_t *spi2_hook = hooks[0].fn;
    hv_hook_t *mbox_hook = hooks[1].fn;
    hv_hook_t *gpio_hook = hooks[2].fn;
    assert(hooks[0].base == 0x331108000UL && hooks[1].base == HV_MESA_MBOX_ALIAS_BASE &&
           hooks[2].base == HV_MESA_GPIO_ALIAS_BASE);

    u64 val[2] = {0, 0};
    val[0] = 0x12345678U;
    assert(spi2_hook(NULL, 0x331108004UL, val, true, 2) && read32(0x331108004UL) == 0x12345678U);
    val[0] = 0;
    assert(spi2_hook(NULL, 0x331108004UL, val, false, 2) && val[0] == 0x12345678U);
    val[0] = 0xCAFEBABEU;
    assert(spi2_hook(NULL, 0x331108200UL, val, false, 2) && val[0] == 0);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x20, val, false, 2) && val[0] == 0x401U);
    val[0] = val[1] = 0;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, val, false, 4));
    assert(val[0] == mbox_rx_lo && val[1] == mbox_rx_hi && mbox_ldp_calls == 1);
    val[0] = 0x1234ULL; val[1] = 0x5678ULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, val, true, 4));
    assert(mbox_tx_lo == 0x1234ULL && mbox_tx_hi == 0x5678ULL && mbox_stp_calls == 1);
    /* Split 64-bit read + write */
    val[0] = 0;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, val, false, 3) && val[0] == mbox_rx_lo);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x08, val, false, 3) && val[0] == mbox_rx_hi);
    assert(mbox_ldp_calls == 2);
    val[0] = 0xAAAAULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, val, true, 3));
    assert(mbox_stp_calls == 1); /* latched, not yet sent */
    val[0] = 0xBBBBULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x18, val, true, 3));
    assert(mbox_stp_calls == 2 && mbox_tx_lo == 0xAAAAULL && mbox_tx_hi == 0xBBBBULL);

    /* Verify GPIO/PMGR hook: pin37 RW, pin164 RO, ps_spi_p RW, ps_spi2 RW, rest RAZ/WI */
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, val, false, 2) && val[0] == 0xA1);
    val[0] = 0xA2;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, val, true, 2) && read32(0x3081F0094UL) == 0xA2);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, val, false, 2) && val[0] == 0xB2);
    val[0] = 0x99;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, val, true, 2) && read32(0x31A000290UL) == 0xB2);
    val[0] = 0xDEADBEEF;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x10, val, false, 2) && val[0] == 0);

    /* Verify J8XART HVC refuses writes when not discovered/armed and ignores wrong magic */
    u64 r[4] = { HV_WINDOWS_J804_SEP_XART_CALL, HV_SEP_XART_OP_INFO, 0, 0 };
    assert(hv_sep_j804_xart_hvc(r) && r[0] == HV_WINDOWS_J804_SEP_XART_ACK && r[1] == 0 && r[2] == 0 && r[3] == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 0; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES; r[2] = 0; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    puts("SEP J804 HOST TEST OK");
    return 0;
}
"""


def _sanitizers(tmp_path):
    """ASan/UBSan where the host compiler has them."""
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    (tmp_path / "probe.c").write_text("int main(void) { return 0; }\n")
    probe = [*host_cc(), *flags, str(tmp_path / "probe.c"), "-o", str(tmp_path / "probe.exe")]
    if subprocess.run(probe, capture_output=True, stdin=subprocess.DEVNULL).returncode:
        return []
    return flags if not subprocess.run([str(tmp_path / "probe.exe")], capture_output=True,
                                       stdin=subprocess.DEVNULL).returncode else []


@pytest.fixture(scope="module")
def sep_host(tmp_path_factory):
    tmp_path = tmp_path_factory.mktemp("sep")
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for name, text in SEP_STUBS.items():
        (stubs / name).write_text(text)
    for name in ("hv_sep_j804.c", "hv_sep_j804.h", "hv_s2r_sep.c", "hv_s2r_sep.h"):
        shutil.copyfile(REPO / "src/hv/windows" / name, stubs / name)
    harness = tmp_path / "harness.c"
    harness.write_text(SEP_HARNESS)
    exe = tmp_path / "sep-host.exe"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-format",
         "-DHV_SEP_J804_HOST_TEST", *_sanitizers(tmp_path),
         "-iquote", str(stubs), str(stubs / "hv_sep_j804.c"), str(stubs / "hv_s2r_sep.c"),
         str(harness), "-o", str(exe)],
        check=True, stdin=subprocess.DEVNULL,
    )
    return exe


J813, J815 = "0x24", "0x26"  # board ids


@pytest.mark.parametrize("args, says", [([], "SEP J804 HOST TEST OK"),
                                        ([J813], "SEP T8142 HOST TEST OK"),
                                        ([J815], "SEP T8142 HOST TEST OK")])
def test_hv_sep_host(sep_host, args, says):
    out = subprocess.run([str(sep_host), *args], capture_output=True, text=True,
                         stdin=subprocess.DEVNULL)
    assert out.returncode == 0 and says in out.stdout, out.stdout + out.stderr
